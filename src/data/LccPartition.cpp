#include "data/LccPartition.h"

#include "core/CameraModel.h"
#include "core/DistanceTransform.h"
#include "core/ImageOrient.h"
#include "data/MaskDecode.h"
#include "data/PointCloudFile.h"
#include "data/RegionMesh.h"
#include "data/SceneProjection.h"
#include "external/stb_image_write.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <limits>
#include <map>
#include <queue>
#include <random>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace spirula {

std::array<int, 2> lcc_raster_dimensions(int width, int height) {
    if (width <= 0 || height <= 0) return {0, 0};
    const double scale = double(kLccRasterSize) / std::max(width, height);
    return {std::clamp((int)std::ceil(width * scale), 1, kLccRasterSize),
            std::clamp((int)std::ceil(height * scale), 1, kLccRasterSize)};
}

bool lcc_is_fisheye(int camera_model) {
    const auto model = static_cast<CameraModelType>(camera_model);
    return model == CameraModelType::FISHEYE || model == CameraModelType::EQUISOLID;
}

std::vector<uint8_t> lcc_raster_aperture(int width, int height, double cx, double cy, double rx, double ry) {
    std::vector<uint8_t> pixels((size_t)width * height);
    const double hx = 0.5 / width, hy = 0.5 / height;
    for (int y = 0; y < height; ++y) {
        const double dy = (std::abs((y + 0.5) / height - cy) + hy) / ry;
        for (int x = 0; x < width; ++x) {
            const double dx = (std::abs((x + 0.5) / width - cx) + hx) / rx;
            pixels[(size_t)y * width + x] = dx * dx + dy * dy <= 1.0;
        }
    }
    return pixels;
}

namespace {

constexpr double kCoverage = 0.03;
constexpr double kGiPixel = 1073741824.0;
constexpr int64_t kMinPercentileSeeds = 101;  // One sample per 1% tail with the rank based on n - 1.
constexpr double kLidarLasFraction = 0.03;
constexpr double kLidarPlyFraction = 0.2;

// Lixel L2 Pro patch_config_v2, measured in COLMAP camera coordinates. See docs/notes/scene-partition.md.
constexpr int kPatchSize = 1024;
constexpr double kPatchRotations[][9] = {
    {0.707106339925, 0.408249121811, 0.577350221770,
    -0.000000865842, 0.816496504237, -0.577350377647,
    -0.707107222447, 0.408247612498, 0.577350208152},
    {0.707106781187, 0.408248394427, 0.577350195676,
    -0.707106781187, 0.408248394427, 0.577350195676,
     0.0, -0.816496476964, 0.577350416216},
    {0.707106339925, -0.408249121811, -0.577350221770,
     0.000000865842, 0.816496504237, -0.577350377647,
     0.707107222447, 0.408247612498, 0.577350208152},
};

struct Voxel {
    std::array<double, 3> center;
    double load = 0;
};

struct SkyCoverage {
    int valid_pixels = 0;
    std::vector<int> part_pixels;
};

struct ImageCoverage {
    std::vector<std::pair<int, int>> cells;
    int cols = 0, rows = 0;
    int valid_pixels = 0;
    double cell_load = 0;
    std::unique_ptr<LccRasterMask> occupied;
    SkyCoverage sky;
};

struct SeedRows {
    int64_t count;
    std::vector<int64_t> kept;

    int64_t operator[](int64_t i) const { return kept.empty() ? i : kept[(size_t)i]; }
};

void check_cancel(const std::atomic<bool>* cancel) {
    if (cancel && cancel->load(std::memory_order_relaxed)) throw PartitionCancelled();
}

std::vector<double> sample_lidar(const ParsedDataset& ds, const PartitionOptions& opt,
                                 const std::vector<double>& full,
                                 const PartitionLog& log, const std::atomic<bool>* cancel) {
    check_cancel(cancel);
    std::unique_ptr<cloud::Reader> reader;
    if (full.empty()) reader = std::make_unique<cloud::Reader>(opt.lcc_lidar_cloud);
    std::string ext = std::filesystem::u8path(opt.lcc_lidar_cloud).extension().u8string();
    for (char& ch : ext) ch = (char)std::tolower((unsigned char)ch);
    const double fraction = opt.lcc_lidar_sample_fraction > 0 ? opt.lcc_lidar_sample_fraction :
        (ext == ".ply" ? kLidarPlyFraction : kLidarLasFraction);
    const uint64_t limit = (uint64_t)opt.max_projected_points;
    uint64_t pcg_state = 0x853c49e6748fea9bULL;
    std::mt19937_64 reservoir(42);
    uint64_t selected = 0, valid = 0;
    std::vector<double> xyz;
    const uint64_t count = reader ? (uint64_t)std::max<int64_t>(0, reader->info().points) : full.size() / 3;
    xyz.reserve((size_t)std::min(limit, count) * 3);
    const auto add = [&](const double* point) {
        const double q[] = {point[0] - ds.center[0], point[1] - ds.center[1], point[2] - ds.center[2]};
        if (!std::all_of(q, q + 3, [](double v) { return std::isfinite(v); })) return;
        ++valid;
        const uint64_t old = pcg_state;
        pcg_state = old * 0x5851f42d4c957f2dULL + 0xda3e39cb94b95bdbULL;
        const uint32_t bits = (uint32_t)(((old >> 18) ^ old) >> 27);
        const unsigned rot = (unsigned)(old >> 59);
        const uint32_t draw = (bits >> rot) | (bits << ((32 - rot) % 32));
        if ((double)draw / 4294967296.0 >= fraction) return;
        ++selected;
        if (selected <= limit) xyz.insert(xyz.end(), q, q + 3);
        else {
            const uint64_t row = std::uniform_int_distribution<uint64_t>(0, selected - 1)(reservoir);
            if (row < limit) std::copy(q, q + 3, xyz.data() + (size_t)row * 3);
        }
    };
    if (reader) {
        const bool finished = reader->read([&](const e57::Point* points, size_t n) {
            for (size_t i = 0; i < n; ++i) {
                if (i % 4096 == 0) check_cancel(cancel);
                add(points[i].xyz);
            }
        }, cancel);
        if (!finished) throw PartitionCancelled();
    } else {
        for (size_t i = 0; i < count; ++i) {
            if (i % 4096 == 0) check_cancel(cancel);
            add(full.data() + i * 3);
        }
    }
    if (xyz.empty()) throw std::runtime_error("partition: no LiDAR points sampled; check the scan or raise the sample fraction");
    if (log) log("LCC: sampled " + std::to_string(xyz.size() / 3) + " of " + std::to_string(valid) +
                 " LiDAR points for voxelization");
    return xyz;
}

Aabb bound_points(const double* xyz, SeedRows& rows, bool robust, const char* name,
                  const PartitionLog& log, const std::atomic<bool>* cancel) {
    Aabb bounds;
    for (int64_t i = 0; i < rows.count; ++i) {
        if (i % 4096 == 0) check_cancel(cancel);
        const double* q = &xyz[(size_t)rows[i] * 3];
        if (!std::all_of(q, q + 3, [](double v) { return std::isfinite(v); }))
            throw std::runtime_error("partition: LCC requires finite point coordinates");
        bounds.expand(q);
    }
    if (!robust || rows.count == 0) return bounds;
    if (rows.count < kMinPercentileSeeds) {
        if (log) log(std::string("LCC: robust bounds kept all ") + name + " in a cloud with fewer than 101 points");
        return bounds;
    }

    check_cancel(cancel);
    const Aabb clip = robust_bounds(xyz, rows.count, rows.kept.empty() ? nullptr : rows.kept.data());
    SeedRows clipped{0, {}};
    clipped.kept.reserve((size_t)rows.count);
    bounds = {};
    for (int64_t i = 0; i < rows.count; ++i) {
        if (i % 4096 == 0) check_cancel(cancel);
        const int64_t row = rows[i];
        const double* q = &xyz[(size_t)row * 3];
        if (!clip.contains(q)) continue;
        clipped.kept.push_back(row);
        bounds.expand(q);
    }
    clipped.count = (int64_t)clipped.kept.size();
    if (log) log("LCC: kept " + std::to_string(clipped.count) + " of " + std::to_string(rows.count) +
                 " " + name + " within robust bounds");
    if (clipped.count == 0)
        throw std::runtime_error(std::string("partition: LCC robust bounds removed all ") + name);
    rows = std::move(clipped);
    return bounds;
}

std::vector<Voxel> make_voxels(const double* xyz, const SeedRows& seeds, const double origin[3],
                              double size, int limit, const std::atomic<bool>* cancel) {
    const int64_t stride = 1 + (seeds.count - 1) / limit;
    std::map<std::array<int64_t, 3>, Voxel> grid;
    for (int64_t i = 0; i < seeds.count; i += stride) {
        if ((i / stride) % 4096 == 0) check_cancel(cancel);
        const double* q = &xyz[(size_t)seeds[i] * 3];
        std::array<int64_t, 3> cell;
        Voxel voxel;
        for (int axis = 0; axis < 3; ++axis) {
            const double coordinate = (q[axis] - origin[axis]) / size;
            if (std::abs(coordinate) >= double(int64_t(1) << 62))
                throw std::runtime_error("partition: voxel size is too small for the scene");
            cell[axis] = (int64_t)std::floor(coordinate);
            voxel.center[axis] = origin[axis] + (double(cell[axis]) + 0.5) * size;
        }
        grid.try_emplace(cell, voxel);
    }
    std::vector<Voxel> voxels;
    voxels.reserve(grid.size());
    for (const auto& entry : grid) voxels.push_back(entry.second);
    return voxels;
}

struct VoxelizedScene {
    Aabb bounds;
    double size;
    std::vector<Voxel> voxels;
};

VoxelizedScene voxelize_scene(const ParsedDataset& ds, SeedRows& seeds, const PartitionOptions& opt,
                              LccLidarCache* cache, const PartitionLog& log, const std::atomic<bool>* cancel) {
    Aabb bounds = bound_points(ds.points.xyz.data(), seeds, opt.lcc_robust_bounds, "seed points", log, cancel);
    SeedRows lidar_rows{0, {}};
    const double* xyz = ds.points.xyz.data();
    const SeedRows* rows = &seeds;
    LccLidarCache local_cache;
    const bool use_lidar = !opt.lcc_lidar_cloud.empty();
    if (use_lidar) {
        const auto& lidar = (cache ? *cache : local_cache).sample(ds, opt, log, cancel);
        lidar_rows.count = (int64_t)(lidar.size() / 3);
        xyz = lidar.data();
        rows = &lidar_rows;
        bounds = bound_points(xyz, lidar_rows, opt.lcc_robust_bounds, "LiDAR points", log, cancel);
    }
    const double extent = std::max({bounds.hi[0] - bounds.lo[0], bounds.hi[1] - bounds.lo[1],
                                    bounds.hi[2] - bounds.lo[2]});
    const double size = opt.lcc_voxel_size > 0 ? opt.lcc_voxel_size : extent / 256.0;
    if (!(size > 0) || !std::isfinite(extent) || !std::isfinite(extent + size))
        throw std::runtime_error("partition: LCC cannot determine a voxel size for this cloud");
    const double centered_origin[3] = {0, 0, 0};
    return {bounds, size, make_voxels(xyz, *rows, use_lidar ? centered_origin : bounds.lo,
                                     size, opt.max_projected_points, cancel)};
}

LccMaskGeometry mask_geometry(const std::vector<Voxel>& voxels, double size, const ParsedDataset& ds) {
    LccMaskGeometry geometry{size, {}};
    geometry.centers.reserve(voxels.size());
    for (const Voxel& voxel : voxels)
        geometry.centers.push_back({voxel.center[0] + ds.center[0], voxel.center[1] + ds.center[1],
                                    voxel.center[2] + ds.center[2]});
    return geometry;
}

ImageCoverage rasterize(const FrameView& view, const std::vector<Voxel>& voxels, double size,
                        std::vector<int>& counts, const std::atomic<bool>* cancel,
                        const LccRasterMask* mask, bool keep_occupied = false,
                        std::vector<int>* pixel_voxel = nullptr) {
    const int w = view.cam.width, h = view.cam.height;
    ImageCoverage result;
    const auto [cols, rows] = lcc_raster_dimensions(w, h);
    if (cols == 0) return result;
    result.cols = cols;
    result.rows = rows;
    const int area = cols * rows;
    result.valid_pixels = mask ? (int)mask->count() : area;
    if (result.valid_pixels == 0) {
        if (pixel_voxel) pixel_voxel->assign((size_t)area, -1);
        return result;
    }
    // A kept raster cell represents the same number of source pixels regardless of the mask.
    result.cell_load = 1.15 * double(w) * h / (kGiPixel * area);
    const double scale = double(kLccRasterSize) / std::max(w, h);
    const double focal = std::max(std::abs(view.cam.fx), std::abs(view.cam.fy));
    const bool wrap = camhost::full_longitude(view.cam);
    std::vector<double> depth((size_t)area, std::numeric_limits<double>::infinity());
    std::vector<int> owner(depth.size(), -1);
    for (size_t i = 0; i < voxels.size(); ++i) {
        if (i % 4096 == 0 && cancel && cancel->load(std::memory_order_relaxed)) return {};
        double xy[2], distance;
        if (!frame_sees(view, voxels[i].center.data(), xy, &distance)) continue;
        const double u = xy[0] * cols / w, v = xy[1] * rows / h;
        const int x = std::clamp((int)u, 0, cols - 1), y = std::clamp((int)v, 0, rows - 1);
        const double radius = std::clamp(0.5 * focal * size * scale / distance, 0.75, 4.0);
        const int reach = (int)std::ceil(radius);
        const int x0 = wrap ? x - reach : std::max(0, x - reach);
        const int x1 = wrap ? x + reach : std::min(cols - 1, x + reach);
        for (int row = std::max(0, y - reach); row <= std::min(rows - 1, y + reach); ++row)
            for (int col = x0; col <= x1; ++col) {
                const int px = wrap ? (col % cols + cols) % cols : col;
                const size_t at = (size_t)row * cols + px;
                if (mask && !(*mask)[at]) continue;
                const double dx = col + 0.5 - u, dy = row + 0.5 - v;
                if (distance < depth[at] &&
                    ((row == y && col == x) || dx * dx + dy * dy <= radius * radius)) {
                    depth[at] = distance;
                    owner[at] = (int)i;
                }
            }
    }
    if (keep_occupied) result.occupied = std::make_unique<LccRasterMask>();
    for (size_t pixel = 0; pixel < owner.size(); ++pixel) {
        const int i = owner[pixel];
        if (i < 0) continue;
        if (result.occupied) result.occupied->set(pixel);
        if (counts[(size_t)i]++ == 0) result.cells.emplace_back(i, 0);
    }
    for (auto& [i, count] : result.cells) {
        count = counts[(size_t)i];
        counts[(size_t)i] = 0;
    }
    if (pixel_voxel) *pixel_voxel = std::move(owner);
    return result;
}

ImageCoverage rasterize_fisheye_budget(const FrameView& source, const std::vector<Voxel>& voxels,
                                        double size, std::vector<int>& counts,
                                        const std::atomic<bool>* cancel, const LccRasterMask* mask) {
    ImageCoverage budget;
    const auto [cols, rows] = lcc_raster_dimensions(source.cam.width, source.cam.height);
    if (cols == 0 || (mask && mask->none())) return budget;
    for (const auto& rotation : kPatchRotations) {
        if (cancel && cancel->load(std::memory_order_relaxed)) return {};
        FrameView view{};
        std::copy_n(source.t, 3, view.t);
        view.cam.width = view.cam.height = kPatchSize;
        view.cam.fx = view.cam.fy = view.cam.cx = view.cam.cy = kPatchSize * 0.5;
        for (int row = 0; row < 3; ++row)
            for (int axis = 0; axis < 3; ++axis)
                view.R[row * 3 + axis] = rotation[row * 3] * source.R[axis] +
                    rotation[row * 3 + 1] * source.R[3 + axis] + rotation[row * 3 + 2] * source.R[6 + axis];

        LccRasterMask patch_mask;
        for (int y = 0; y < kLccRasterSize; ++y) {
            const double v = (y + 0.5) * (2.0 / kLccRasterSize) - 1.0;
            for (int x = 0; x < kLccRasterSize; ++x) {
                const double u = (x + 0.5) * (2.0 / kLccRasterSize) - 1.0;
                double ray[3], pixel[2];
                for (int axis = 0; axis < 3; ++axis)
                    ray[axis] = rotation[axis] * u + rotation[axis + 3] * v + rotation[axis + 6];
                if (!camhost::ray_in_frame(source.cam, ray, pixel)) continue;
                const int col = std::min(cols - 1, (int)(pixel[0] * cols / source.cam.width));
                const int row = std::min(rows - 1, (int)(pixel[1] * rows / source.cam.height));
                if (!mask || (*mask)[(size_t)row * cols + col])
                    patch_mask.set((size_t)y * kLccRasterSize + x);
            }
        }
        const ImageCoverage patch = rasterize(view, voxels, size, counts, cancel, &patch_mask);
        budget.valid_pixels += patch.valid_pixels;
        if (patch.valid_pixels > 0) budget.cell_load = patch.cell_load;
        budget.cells.insert(budget.cells.end(), patch.cells.begin(), patch.cells.end());
    }
    return budget;
}

struct AxisLoads {
    std::vector<std::pair<double, double>> prefix;

    void accumulate() {
        std::sort(prefix.begin(), prefix.end());
        double sum = 0;
        size_t distinct = 0;
        for (const auto item : prefix) {
            sum += item.second;
            if (distinct && prefix[distinct - 1].first == item.first)
                prefix[distinct - 1].second = sum;
            else
                prefix[distinct++] = {item.first, sum};
        }
        prefix.resize(distinct);
    }
    double total() const { return prefix.empty() ? 0 : prefix.back().second; }
    size_t quantile(double fraction) const {
        const auto it = std::lower_bound(prefix.begin(), prefix.end(), fraction * total(),
                                         [](const auto& item, double weight) { return item.second < weight; });
        return std::min((size_t)(it - prefix.begin()), prefix.size() - 1);
    }
    double before(double coordinate) const {
        const auto it = std::lower_bound(prefix.begin(), prefix.end(), coordinate,
                                         [](const auto& item, double value) { return item.first < value; });
        return it == prefix.begin() ? 0 : (it - 1)->second;
    }
};

double score_cut(double parent, double left, double right, double target) {
    const auto improvement = [&](double load) {
        return load > target ? std::min(1.0, 0.1 + 10.0 * (parent - load) / parent) : 1.0;
    };
    const auto balance = [&](double load) {
        const double ratio = load / target;
        return std::max(0.001, ratio < 1.0 ? ratio : std::min(1.0, 0.4 * ratio - 0.3));
    };
    const double waste = std::max(0.001, std::max(0.0, left + right - parent) + 0.05 * target);
    return -waste / std::max(0.001, std::min(left, right))
                  / improvement(left) / improvement(right) / balance(left) / balance(right);
}

bool split_block(const SpatialPart& parent, const std::vector<Voxel>& voxels, double voxel_size,
                 double overlap_limit, double target, SpatialPart& left, SpatialPart& right,
                 const std::atomic<bool>* cancel) {
    std::array<AxisLoads, 3> core;
    for (const Voxel& voxel : voxels)
        if (voxel.load > 0 && parent.owns(voxel.center.data()))
            for (int axis = 0; axis < 3; ++axis)
                core[axis].prefix.emplace_back(voxel.center[axis], voxel.load);
    if (core[0].prefix.size() < 2) return false;
    double span[3];
    std::array<int, 3> axes{0, 1, 2};
    for (int axis : axes) {
        core[axis].accumulate();
        span[axis] = core[axis].prefix[core[axis].quantile(0.95)].first -
                     core[axis].prefix[core[axis].quantile(0.05)].first;
    }
    std::stable_sort(axes.begin(), axes.end(), [&](int a, int b) { return span[a] > span[b]; });
    double overlap = std::min(overlap_limit, std::max(span[axes.front()] * 0.05, 3.0 * voxel_size));
    constexpr int samples[] = {150, 100, 50};
    const auto find_cut = [&](double padding) {
        const Aabb expanded = SpatialPart{parent.core, padding}.expanded();
        const bool exhaustive = padding == 0;
        double best = -std::numeric_limits<double>::infinity();
        for (int rank = 0; rank < 3; ++rank) {
            check_cancel(cancel);
            const int axis = axes[(size_t)rank];
            const AxisLoads& inner = core[axis];
            if (inner.prefix.size() < 2) continue;
            AxisLoads outer;
            if (!exhaustive) {
                for (const Voxel& voxel : voxels)
                    if (voxel.load > 0 && expanded.contains(voxel.center.data()))
                        outer.prefix.emplace_back(voxel.center[axis], voxel.load);
                outer.accumulate();
            }
            double last = -std::numeric_limits<double>::infinity();
            const size_t count = exhaustive ? inner.prefix.size() - 1 : samples[rank];
            for (size_t i = 0; i < count; ++i) {
                if (i % 4096 == 0) check_cancel(cancel);
                const size_t j = exhaustive ? i : inner.quantile(double(i + 1) / (count + 1));
                if (j + 1 == inner.prefix.size()) continue;
                const double a = inner.prefix[j].first, b = inner.prefix[j + 1].first;
                const double cut = a * 0.5 + b * 0.5;
                if (cut <= a || cut >= b || cut <= last ||
                    cut <= parent.core.lo[axis] || cut >= parent.core.hi[axis]) continue;
                last = cut;
                const double l = exhaustive ? inner.prefix[j].second :
                    outer.before(std::nextafter(cut + padding, std::numeric_limits<double>::infinity()));
                const double r = exhaustive ? inner.total() - l :
                    outer.total() - outer.before(cut - padding);
                const double peak = std::max(l, r);
                if (!(l > 0 && r > 0 && peak < parent.gpixels)) continue;
                const double score = exhaustive ? -peak : score_cut(parent.gpixels, l, r, target);
                if (score <= best || !std::isfinite(score)) continue;
                best = score;
                left = {parent.core, padding, l};
                right = {parent.core, padding, r};
                left.core.hi[axis] = cut;
                right.core.lo[axis] = cut;
            }
        }
        return exhaustive ? std::isfinite(best) : best >= -10.0;
    };
    for (int attempt = 0; attempt < 4 && overlap > 0; ++attempt, overlap *= 0.5)
        if (find_cut(overlap)) return true;
    return find_cut(0);
}

bool trim_overlap(SpatialPart& block, const std::vector<Voxel>& voxels, double target,
                  const std::atomic<bool>* cancel) {
    if (!(block.overlap > 0)) return false;
    const auto load_at = [&](double overlap) {
        check_cancel(cancel);
        const Aabb box = SpatialPart{block.core, overlap}.expanded();
        double sum = 0;
        for (const Voxel& voxel : voxels)
            if (box.contains(voxel.center.data())) sum += voxel.load;
        return sum;
    };
    double lo = 0, hi = block.overlap, load = load_at(0);
    if (load > target) return false;
    for (int i = 0; i < 12; ++i) {
        const double mid = lo * 0.5 + hi * 0.5;
        const double candidate = load_at(mid);
        if (candidate > target) hi = mid;
        else { lo = mid; load = candidate; }
    }
    block.overlap = lo;
    block.gpixels = load;
    return true;
}

std::vector<SpatialPart> split_space(const std::vector<Voxel>& voxels, SpatialPart root, double size,
                                     const PartitionOptions& opt, const std::atomic<bool>* cancel) {
    const auto lower_priority = [](const SpatialPart& a, const SpatialPart& b) {
        if (a.gpixels != b.gpixels) return a.gpixels < b.gpixels;
        return std::lexicographical_compare(b.core.lo, b.core.lo + 3, a.core.lo, a.core.lo + 3);
    };
    std::priority_queue<SpatialPart, std::vector<SpatialPart>, decltype(lower_priority)> queue(lower_priority);
    queue.push(root);
    const double cap = opt.lcc_overlap > 0 ? opt.lcc_overlap : std::numeric_limits<double>::infinity();
    while (queue.top().gpixels > opt.lcc_gpixels) {
        check_cancel(cancel);
        SpatialPart block = queue.top();
        const double overlap_limit = queue.size() == 1 ? cap : std::min(cap, block.overlap);
        SpatialPart left, right;
        if (split_block(block, voxels, size, overlap_limit, opt.lcc_gpixels, left, right, cancel)) {
            if (queue.size() >= 254) throw std::runtime_error("partition: more than 254 parts");
            queue.pop();
            queue.push(left);
            queue.push(right);
        } else if (trim_overlap(block, voxels, opt.lcc_gpixels, cancel)) {
            queue.pop();
            queue.push(block);
        } else {
            std::ostringstream error;
            error << "partition: LCC cannot split a " << block.gpixels << " GPixels block to fit "
                  << opt.lcc_gpixels << " GPixels at voxel size " << size;
            throw std::runtime_error(error.str());
        }
    }
    std::vector<SpatialPart> out;
    while (!queue.empty()) {
        out.push_back(queue.top());
        queue.pop();
    }
    return out;
}

void count_part_pixels(const ImageCoverage& image, const std::vector<std::vector<int>>& voxel_parts,
                       std::vector<int>& counts) {
    std::fill(counts.begin(), counts.end(), 0);
    for (const auto& [voxel, count] : image.cells)
        for (int part : voxel_parts[(size_t)voxel]) counts[(size_t)part] += count;
}

using Direction = std::array<double, 3>;

double dot(const Direction& a, const double* b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

bool faces_block(const FrameView& view, const Aabb& box, double min_cosine) {
    Direction to;
    for (int axis = 0; axis < 3; ++axis)
        to[axis] = std::clamp(view.t[axis], box.lo[axis], box.hi[axis]) - view.t[axis];
    const double distance = std::sqrt(dot(to, to.data()));
    if (distance > 0) return dot(to, view.R + 6) >= min_cosine * distance;
    double nearest = std::numeric_limits<double>::infinity();
    double facing = -1.0;
    for (int axis = 0; axis < 3; ++axis) {
        const double low = view.t[axis] - box.lo[axis];
        const double high = box.hi[axis] - view.t[axis];
        const double step = std::min(low, high);
        const double cosine = low == high ? std::abs(view.R[6 + axis]) :
            (low < high ? -view.R[6 + axis] : view.R[6 + axis]);
        if (step < nearest || (step == nearest && cosine > facing)) {
            nearest = step;
            facing = cosine;
        }
    }
    return nearest == 0.0 || facing >= min_cosine;
}

struct SkyPrism {
    Aabb footprint;
    double roof = 0;

    bool hit(const Direction& origin, const Direction& ray, double enter) const {
        double exit = std::numeric_limits<double>::infinity();
        for (int axis = 0; axis < 3; ++axis) {
            if (ray[axis] == 0.0) {
                if (origin[axis] < footprint.lo[axis] || origin[axis] > footprint.hi[axis]) return false;
                continue;
            }
            const double a = (footprint.lo[axis] - origin[axis]) / ray[axis];
            const double b = (footprint.hi[axis] - origin[axis]) / ray[axis];
            enter = std::max(enter, std::min(a, b));
            exit = std::min(exit, std::max(a, b));
            if (exit < enter) return false;
        }
        return exit > 0;
    }
};

void estimate_sky_coverage(const ParsedDataset& ds, const std::vector<SpatialPart>& parts,
                           const LccProjectionMasks* masks, double max_angle,
                            std::vector<ImageCoverage>& images, const std::atomic<bool>* cancel,
                            std::vector<LccRasterMask>* sky_pixels = nullptr) {
    const Direction up = ds.gauge_oriented ? Direction{0, 0, 1} :
        Direction{ds.normalized_rotation[6], ds.normalized_rotation[7], ds.normalized_rotation[8]};
    // The projected box footprint has edge normals up × each box axis.
    const Direction axes[] = {{0, up[2], -up[1]}, {-up[2], 0, up[0]}, {up[1], -up[0], 0}};
    const auto project_ground = [&](const double* v) -> Direction {
        return {dot(axes[0], v), dot(axes[1], v), dot(axes[2], v)};
    };
    std::vector<SkyPrism> prisms(parts.size());
    for (size_t k = 0; k < parts.size(); ++k) {
        auto& prism = prisms[k];
        prism.roof = -std::numeric_limits<double>::infinity();
        const Aabb& box = parts[k].core;
        for (int bits = 0; bits < 8; ++bits) {
            const double corner[] = {(bits & 1) ? box.hi[0] : box.lo[0],
                                     (bits & 2) ? box.hi[1] : box.lo[1],
                                     (bits & 4) ? box.hi[2] : box.lo[2]};
            prism.footprint.expand(project_ground(corner).data());
            prism.roof = std::max(prism.roof, dot(up, corner));
        }
    }
    const double min_cosine = std::cos(max_angle * (3.14159265358979323846 / 180.0));
#pragma omp parallel for schedule(dynamic, 4)
    for (int64_t i = 0; i < ds.num_cameras; ++i) {
        if (cancel && cancel->load(std::memory_order_relaxed)) continue;
        ImageCoverage& image = images[(size_t)i];
        if (image.valid_pixels == 0) continue;
        const FrameView view = frame_view(ds, i);
        const bool fisheye = lcc_is_fisheye(view.cam.model);
        auto& sky = image.sky;
        sky.part_pixels.assign(parts.size(), -1);
        std::vector<size_t> candidates;
        for (size_t k = 0; k < parts.size(); ++k) {
            if (fisheye && !faces_block(view, parts[k].core, min_cosine)) continue;
            sky.part_pixels[k] = 0;
            candidates.push_back(k);
        }
        if (candidates.empty()) continue;

        const auto* keep = masks && !masks->frames.empty() ? masks->frames[(size_t)i].get() : nullptr;
        const auto* aperture = fisheye && masks && !masks->apertures.empty() ? masks->apertures[(size_t)i].get() : nullptr;
        std::vector<uint8_t> fallback;
        if (fisheye && !aperture) {
            const double radius = 0.5 * std::min(view.cam.width, view.cam.height);
            fallback = lcc_raster_aperture(image.cols, image.rows, 0.5, 0.5,
                                            radius / view.cam.width, radius / view.cam.height);
        }
        const Direction origin = project_ground(view.t);
        const double height = dot(up, view.t);
        for (int y = 0; y < image.rows; ++y) {
            if (cancel && cancel->load(std::memory_order_relaxed)) break;
            for (int x = 0; x < image.cols; ++x) {
                const size_t at = (size_t)y * image.cols + x;
                if ((keep && !(*keep)[at]) || (aperture && !(*aperture)[at]) ||
                    (!fallback.empty() && !fallback[at])) continue;
                ++sky.valid_pixels;
                if (image.occupied && (*image.occupied)[at]) continue;
                const double px[] = {(x + 0.5) * view.cam.width / image.cols,
                                     (y + 0.5) * view.cam.height / image.rows};
                double local[3];
                if (!camhost::pixel_ray(view.cam, px, local)) continue;
                double ray[3];
                for (int axis = 0; axis < 3; ++axis)
                    ray[axis] = view.R[axis] * local[0] + view.R[3 + axis] * local[1] + view.R[6 + axis] * local[2];
                const double rise = dot(up, ray);
                if (!(rise > 0)) continue;
                const Direction ground_ray = project_ground(ray);
                for (size_t k : candidates) {
                    const SkyPrism& prism = prisms[k];
                    if (prism.hit(origin, ground_ray, std::max(0.0, (prism.roof - height) / rise))) {
                        ++sky.part_pixels[k];
                        if (sky_pixels) (*sky_pixels)[(size_t)i].set(at);
                    }
                }
            }
        }
    }
    check_cancel(cancel);
}

std::vector<std::vector<int>> assign_training_data(const ParsedDataset& ds, const SeedRows& seeds,
                                                   const std::vector<Voxel>& voxels,
                                                    const std::vector<ImageCoverage>& images,
                                                    const std::vector<ImageCoverage>& patch_images, ScenePartition& p,
                                                   const PartitionLog& log, const std::atomic<bool>* cancel) {
    std::vector<Aabb> expanded;
    for (const SpatialPart& block : p.spatial_parts) expanded.push_back(block.expanded());
    std::vector<std::vector<int>> in_voxel(voxels.size());
    for (size_t i = 0; i < voxels.size(); ++i) {
        if (i % 4096 == 0) check_cancel(cancel);
        if (patch_images.empty() && voxels[i].load <= 0) continue;
        for (size_t k = 0; k < expanded.size(); ++k)
            if (expanded[k].contains(voxels[i].center.data())) in_voxel[i].push_back((int)k);
    }
    const size_t n = expanded.size();
    p.frame_label.assign(images.size(), -1);
    p.ring.resize(n);
    p.part_points.resize(n);
    p.core_pieces.assign(n, 0);
    p.view_share.assign(n, 0.0f);
    std::vector<int> best_frame(n, -1), frame_count(n, 0), coverage(n);
    std::vector<double> best_share(n, 0), share_sum(n, 0);
    std::vector<int> sky_added(n, 0);
    const double sky_min = p.options.lcc_sky_min_percent / 100.0;
    for (size_t c = 0; c < images.size(); ++c) {
        check_cancel(cancel);
        const ImageCoverage& image = images[c];
        if (image.valid_pixels == 0) continue;
        count_part_pixels(image, in_voxel, coverage);
        const auto primary = std::max_element(coverage.begin(), coverage.end());
        if (*primary > kCoverage * image.valid_pixels) p.frame_label[c] = (int32_t)(primary - coverage.begin());
        for (size_t k = 0; k < n; ++k) {
            const double share = double(coverage[k]) / image.valid_pixels;
            if (share > best_share[k]) {
                best_share[k] = share;
                best_frame[k] = (int)c;
            }
            const bool visible = share > kCoverage;
            const bool sky = image.sky.valid_pixels > 0 &&
                image.sky.part_pixels[k] > sky_min * image.sky.valid_pixels;
            if (p.frame_label[c] != (int32_t)k && (visible || sky)) {
                p.ring[k].push_back((int32_t)c);
                if (!visible) ++sky_added[k];
            }
            if (!visible) continue;
            ++frame_count[k];
            share_sum[k] += share;
        }
    }
    std::vector<size_t> missing;
    for (size_t k = 0; k < n; ++k)
        if (best_frame[k] < 0) missing.push_back(k);
    // Patch pixels can resolve geometry hidden by the coarser fish-eye projection.
    if (!missing.empty()) {
        for (size_t c = 0; c < patch_images.size(); ++c) {
            check_cancel(cancel);
            const auto& image = patch_images[c];
            if (image.cells.empty()) continue;
            count_part_pixels(image, in_voxel, coverage);
            for (size_t k : missing) {
                const double share = double(coverage[k]) / image.valid_pixels;
                if (share > best_share[k]) {
                    best_share[k] = share;
                    best_frame[k] = (int)c;
                }
            }
        }
    }
    for (size_t k = 0; k < n; ++k) {
        if (best_frame[k] < 0) throw std::runtime_error("partition: LCC block has no visible training image");
        if (frame_count[k] == 0) {
            auto& ring = p.ring[k];
            const auto first = std::lower_bound(ring.begin(), ring.end(), best_frame[k]);
            if (first == ring.end() || *first != best_frame[k]) ring.insert(first, best_frame[k]);
            else --sky_added[k];
        }
        p.view_share[k] = (float)(frame_count[k] ? share_sum[k] / frame_count[k] : best_share[k]);
        if (log && sky_added[k] > 0)
            log("LCC part " + std::to_string(k) + ": added " + std::to_string(sky_added[k]) + " sky ring images");
    }
    p.point_label.assign((size_t)ds.points.num(), -1);
    for (int64_t i = 0; i < seeds.count; ++i) {
        if (i % 4096 == 0) check_cancel(cancel);
        const int64_t row = seeds[i];
        const double* q = &ds.points.xyz[(size_t)row * 3];
        for (size_t k = 0; k < n; ++k) {
            if (expanded[k].contains(q)) p.part_points[k].push_back(row);
            if (p.spatial_parts[k].owns(q)) p.point_label[(size_t)row] = (int32_t)k;
        }
    }
    return in_voxel;
}

}  // namespace

struct LccProjectionDebug::Data {
    std::vector<Voxel> voxels;
    std::vector<std::vector<int>> voxel_parts;
    LccProjectionMasks masks;
    std::vector<SkyCoverage> sky;
    double voxel_size;
    int num_parts;
};

LccFrameProjection LccProjectionDebug::project(const ParsedDataset& ds, int64_t camera,
                                                const std::atomic<bool>* cancel) const {
    if (!_data || camera < 0 || camera >= ds.num_cameras) return {};
    check_cancel(cancel);
    LccFrameProjection frame;
    std::vector<int> counts(_data->voxels.size(), 0);
    const auto& masks = _data->masks.frames;
    const auto* mask = masks.empty() ? nullptr : masks[(size_t)camera].get();
    const ImageCoverage image = rasterize(frame_view(ds, camera), _data->voxels, _data->voxel_size,
                                          counts, cancel, mask, false, &frame.pixel_voxel);
    check_cancel(cancel);
    frame.width = image.cols;
    frame.height = image.rows;
    frame.valid_pixels = image.valid_pixels;
    frame.part_pixels.resize((size_t)_data->num_parts);
    count_part_pixels(image, _data->voxel_parts, frame.part_pixels);
    if (!_data->sky.empty()) {
        const auto& sky = _data->sky[(size_t)camera];
        frame.sky_valid_pixels = sky.valid_pixels;
        frame.part_sky_pixels = sky.part_pixels;
    }
    return frame;
}

const std::vector<int>& LccProjectionDebug::voxel_parts(int voxel) const {
    return _data->voxel_parts[(size_t)voxel];
}

void LccLidarCache::prepare(const std::string& path) {
    const auto file = std::filesystem::u8path(path);
    const auto modified = std::filesystem::last_write_time(file);
    const auto size = std::filesystem::file_size(file);
    if (_path == path && _modified == modified && _size == size) return;
    *this = {};
    _path = path;
    _modified = modified;
    _size = size;
}

void LccLidarCache::retain_full(std::vector<double> xyz) {
    _full = std::move(xyz);
    _sample.clear();
}

const std::vector<double>& LccLidarCache::sample(const ParsedDataset& ds, const PartitionOptions& opt,
                                                const PartitionLog& log, const std::atomic<bool>* cancel) {
    check_cancel(cancel);
    prepare(opt.lcc_lidar_cloud);
    if (!_sample.empty() && _center == ds.center && _limit == opt.max_projected_points &&
        _fraction == opt.lcc_lidar_sample_fraction) {
        if (log) log("LCC: using cached LiDAR sample (" + std::to_string(_sample.size() / 3) + " points)");
        return _sample;
    }
    if (!_full.empty() && log) log("LCC: sampling LiDAR points from memory");
    _sample = sample_lidar(ds, opt, _full, log, cancel);
    _center = ds.center;
    _limit = opt.max_projected_points;
    _fraction = opt.lcc_lidar_sample_fraction;
    return _sample;
}

LccMaskGeometry lcc_training_mask_geometry(const ParsedDataset& ds, const ScenePartition& part,
                                           const PartitionLog& log) {
    if (!part.lcc_mask_geometry.centers.empty()) return part.lcc_mask_geometry;

    PartitionOptions opt = part.options;
    std::error_code ec;
    if (!opt.lcc_lidar_cloud.empty() && !std::filesystem::is_regular_file(
            std::filesystem::u8path(opt.lcc_lidar_cloud), ec)) {
        if (log) log("LCC: saved partition has no voxels and its LiDAR is unavailable; using dataset seed points");
        opt.lcc_lidar_cloud.clear();
    }
    SeedRows seeds{ds.points.num(), {}};
    if (part.filters_seed_points() && part.point_label.size() == (size_t)seeds.count) {
        for (int64_t i = 0; i < seeds.count; ++i)
            if (part.point_label[(size_t)i] >= 0) seeds.kept.push_back(i);
        seeds.count = (int64_t)seeds.kept.size();
        opt.lcc_robust_bounds = !opt.lcc_lidar_cloud.empty() && opt.lcc_robust_bounds;
    }
    auto scene = voxelize_scene(ds, seeds, opt, nullptr, log, nullptr);
    return mask_geometry(scene.voxels, scene.size, ds);
}

std::vector<std::string> write_lcc_training_masks(const ParsedDataset& ds, const LccMaskGeometry& geometry,
                                                 const SpatialPart& part, const Region& region,
                                                 double relative_scale, std::optional<double> sky_angle,
                                                 const std::string& dir, bool flip_existing, double* masked_share) {
    constexpr int kMaskScale = 4;
    const size_t n = (size_t)ds.num_cameras;
    const double size = geometry.voxel_size * relative_scale;
    if (!(size > 0) || geometry.centers.empty()) throw std::runtime_error("LCC: missing training mask voxels");
    std::vector<Voxel> voxels;
    voxels.reserve(geometry.centers.size());
    std::vector<uint8_t> inside(geometry.centers.size());
    std::vector<double> world;
    world.reserve(geometry.centers.size() * 3);
    for (const auto& xyz : geometry.centers) {
        world.insert(world.end(), xyz.begin(), xyz.end());
        voxels.push_back({{(xyz[0] - ds.center[0]) * relative_scale,
                           (xyz[1] - ds.center[1]) * relative_scale,
                           (xyz[2] - ds.center[2]) * relative_scale}, 0});
    }
    region.contains_many(world.data(), (int64_t)inside.size(), inside.data());
    std::vector<ImageCoverage> images(n);
    LccProjectionMasks masks;
    masks.frames.resize(n);
    masks.apertures.resize(n);
    std::vector<std::string> paths(n), errors(n);
#pragma omp parallel
    {
        std::vector<int> counts(voxels.size());
#pragma omp for schedule(dynamic, 4)
        for (int64_t i = 0; i < ds.num_cameras; ++i) {
            try {
                const size_t row = (size_t)i;
                const auto view = frame_view(ds, i);
                const auto [w, h] = lcc_raster_dimensions(view.cam.width, view.cam.height);
                if (w == 0) throw std::runtime_error("LCC: invalid training mask camera size");
                const int turns = ds.exif_quarter_turns.empty() ? 0 : ds.exif_quarter_turns[row];
                std::vector<uint8_t> valid;
                if (!ds.mask_filenames.empty() && !ds.mask_filenames[row].empty()) {
                    valid.resize((size_t)w * h);
                    decode_mask_into(ds.mask_filenames[row], h, w, flip_existing, 0, valid.data(), turns);
                } else if (lcc_is_fisheye(view.cam.model)) {
                    const double radius = 0.5 * std::min(view.cam.width, view.cam.height);
                    valid = lcc_raster_aperture(w, h, 0.5, 0.5, radius / view.cam.width, radius / view.cam.height);
                }
                if (!valid.empty()) {
                    auto bits = std::make_shared<LccRasterMask>();
                    for (size_t k = 0; k < valid.size(); ++k) (*bits)[k] = valid[k] != 0;
                    masks.frames[row] = std::move(bits);
                    if (ds.mask_filenames.empty() || ds.mask_filenames[row].empty())
                        masks.apertures[row] = masks.frames[row];
                }
                auto image = rasterize(view, voxels, size, counts, nullptr, masks.frames[row].get(),
                                       sky_angle.has_value());
                const auto outside = [&](const auto& cell) { return !inside[(size_t)cell.first]; };
                image.cells.erase(std::remove_if(image.cells.begin(), image.cells.end(), outside), image.cells.end());
                if (image.cells.empty() && lcc_is_fisheye(view.cam.model)) {
                    auto patch = rasterize_fisheye_budget(view, voxels, size, counts, nullptr, masks.frames[row].get());
                    patch.cells.erase(std::remove_if(patch.cells.begin(), patch.cells.end(), outside), patch.cells.end());
                    image.cells = std::move(patch.cells);
                }
                images[row] = std::move(image);
            } catch (const std::exception& e) {
                errors[(size_t)i] = e.what();
            }
        }
    }
    for (const std::string& error : errors)
        if (!error.empty()) throw std::runtime_error(error);

    std::vector<LccRasterMask> sky_pixels;
    if (sky_angle) {
        sky_pixels.resize(n);
        SpatialPart centered = part;
        for (int axis = 0; axis < 3; ++axis) {
            centered.core.lo[axis] = (part.core.lo[axis] - ds.center[axis]) * relative_scale;
            centered.core.hi[axis] = (part.core.hi[axis] - ds.center[axis]) * relative_scale;
        }
        estimate_sky_coverage(ds, {centered}, &masks, *sky_angle, images, nullptr, &sky_pixels);
    }

    std::filesystem::create_directories(std::filesystem::u8path(dir));
    uint64_t kept = 0, total = 0;
#pragma omp parallel for schedule(dynamic, 4) reduction(+ : kept, total)
    for (int64_t i = 0; i < ds.num_cameras; ++i) {
        try {
            const size_t row = (size_t)i;
            const auto view = frame_view(ds, i);
            const auto& image = images[row];
            const int turns = ds.exif_quarter_turns.empty() ? 0 : ds.exif_quarter_turns[row];
            const int w = (view.cam.width + kMaskScale - 1) / kMaskScale;
            const int h = (view.cam.height + kMaskScale - 1) / kMaskScale;
            const int stride = w + 1;
            std::vector<int> changes((size_t)(h + 1) * stride);
            const double sx = (double)w / view.cam.width, sy = (double)h / view.cam.height;
            for (const auto& cell : image.cells) {
                double pixel[2], depth;
                if (!frame_sees(view, voxels[(size_t)cell.first].center.data(), pixel, &depth)) continue;
                const double extent = 0.5 * size / depth;
                const double rx = std::max(0.5, std::abs(view.cam.fx) * extent * sx);
                const double ry = std::max(0.5, std::abs(view.cam.fy) * extent * sy);
                const double x = pixel[0] * sx, y = pixel[1] * sy;
                const int x0 = (int)std::clamp(std::floor(x - rx), 0.0, (double)(w - 1));
                const int x1 = (int)std::clamp(std::ceil(x + rx), 1.0, (double)w);
                const int y0 = (int)std::clamp(std::floor(y - ry), 0.0, (double)(h - 1));
                const int y1 = (int)std::clamp(std::ceil(y + ry), 1.0, (double)h);
                ++changes[(size_t)y0 * stride + x0];
                --changes[(size_t)y0 * stride + x1];
                --changes[(size_t)y1 * stride + x0];
                ++changes[(size_t)y1 * stride + x1];
            }
            std::vector<uint8_t> keep((size_t)w * h);
            for (int y = 0; y < h; ++y) {
                int run = 0;
                for (int x = 0; x < w; ++x) {
                    int& coverage = changes[(size_t)y * stride + x];
                    run += coverage;
                    coverage = run + (y > 0 ? changes[(size_t)(y - 1) * stride + x] : 0);
                    keep[(size_t)y * w + x] = coverage > 0;
                }
            }
            const float edge = std::max(1.0f, std::ceil(0.003f * std::min(w, h)));
            edt::apply_mask_boundary_offset_in_place(keep.data(), h, w, edge);
            const auto* aperture = masks.apertures.empty() ? nullptr : masks.apertures[row].get();
            std::vector<uint8_t> existing;
            if (!ds.mask_filenames.empty() && !ds.mask_filenames[row].empty()) {
                existing.resize(keep.size());
                decode_mask_into(ds.mask_filenames[row], h, w, flip_existing, 0, existing.data(), turns);
            }
            for (int y = 0; y < h; ++y)
                for (int x = 0; x < w; ++x) {
                    const size_t at = (size_t)y * w + x;
                    const size_t cell = (size_t)(y * image.rows / h) * image.cols + x * image.cols / w;
                    const bool sky = !sky_pixels.empty() && sky_pixels[row][cell];
                    const bool valid = (!aperture || (*aperture)[cell]) && (existing.empty() || existing[at]);
                    const bool keep_pixel = valid && (keep[at] || sky);
                    kept += keep_pixel;
                    keep[at] = (keep_pixel != flip_existing) ? 255 : 0;
                }
            total += keep.size();
            char name[32];
            std::snprintf(name, sizeof name, "%06lld.png", (long long)i);
            paths[row] = (std::filesystem::u8path(dir) / name).u8string();
            int out_w = w, out_h = h;
            if (turns != 0) {
                std::vector<uint8_t> raw(keep.size());
                orient_pixels(keep.data(), w, h, 1, -turns, false, raw.data());
                keep.swap(raw);
                oriented_size(turns, out_w, out_h);
            }
            if (!stbi_write_png(paths[row].c_str(), out_w, out_h, 1, keep.data(), out_w))
                throw std::runtime_error("cannot write LCC mask " + paths[row]);
        } catch (const std::exception& e) {
            errors[(size_t)i] = e.what();
        }
    }
    for (const std::string& error : errors)
        if (!error.empty()) throw std::runtime_error(error);
    if (kept == 0) throw std::runtime_error("LCC: training block masks exclude all pixels");
    if (masked_share) *masked_share = double(total - kept) / total;
    return paths;
}

void partition_lcc(const ParsedDataset& ds, const SparseStats* tracks, ScenePartition& p,
                   const PartitionLog& log, const std::atomic<bool>* cancel,
                   LccLidarCache* lidar_cache, LccProjectionDebug* projection, const LccProjectionMasks* masks) {
    const PartitionOptions& opt = p.options;
    const bool use_lidar = !opt.lcc_lidar_cloud.empty();
    if (opt.parts != 0 || opt.max_projected_points < 1 || !std::isfinite(opt.lcc_gpixels) ||
        opt.lcc_gpixels <= 0 || !std::isfinite(opt.lcc_voxel_size) || opt.lcc_voxel_size < 0 ||
        !std::isfinite(opt.lcc_overlap) || opt.lcc_overlap < 0)
        throw std::runtime_error("partition: invalid LCC pixel budget, voxel size, overlap or part count");
    if (use_lidar && (!std::isfinite(opt.lcc_lidar_sample_fraction) || opt.lcc_lidar_sample_fraction < 0 ||
                      opt.lcc_lidar_sample_fraction > 1))
        throw std::runtime_error("partition: LCC LiDAR sample fraction must be between 0 and 1");
    if (!use_lidar && ds.points.num() == 0)
        throw std::runtime_error("partition: LCC needs a seed point cloud");
    if (opt.lcc_min_track_length < 0)
        throw std::runtime_error("partition: LCC minimum track length must be nonnegative");
    if (!std::isfinite(opt.lcc_sky_max_angle) || opt.lcc_sky_max_angle < 0 || opt.lcc_sky_max_angle > 180 ||
        !std::isfinite(opt.lcc_sky_min_percent) || opt.lcc_sky_min_percent < 0 || opt.lcc_sky_min_percent > 100)
        throw std::runtime_error("partition: invalid LCC sky ring angle or percentage");
    SeedRows seeds{ds.points.num(), {}};
    if (opt.lcc_min_track_length > 0) {
        if (!tracks || !tracks_usable(ds, *tracks))
            throw std::runtime_error("partition: LCC track filtering requires matching COLMAP tracks");
        const auto& begins = tracks->track_beg;
        for (int64_t i = 0; i < ds.points.num(); ++i) {
            if (i % 4096 == 0) check_cancel(cancel);
            if (begins[(size_t)i + 1] - begins[(size_t)i] >= opt.lcc_min_track_length)
                seeds.kept.push_back(i);
        }
        seeds.count = (int64_t)seeds.kept.size();
        if (log) log("LCC: kept " + std::to_string(seeds.count) + " of " +
                     std::to_string(ds.points.num()) + " seed points after track filtering");
        if (seeds.count == 0)
            throw std::runtime_error("partition: LCC track filtering removed all seed points");
    }
    const size_t n = (size_t)ds.num_cameras;
    const bool masked = masks && !masks->frames.empty();
    if (masked && masks->frames.size() != n) throw std::runtime_error("partition: LCC mask count mismatch");
    if (masks && !masks->apertures.empty() && masks->apertures.size() != n)
        throw std::runtime_error("partition: LCC aperture count mismatch");
    if (ds.image_filenames.size() != n || ds.widths.size() != n || ds.heights.size() != n || ds.intrins.size() != 4 * n ||
        ds.c2w.size() != 12 * n || (!ds.camera_models.empty() && ds.camera_models.size() != n) ||
        (!ds.camera_distortions.empty() && ds.camera_distortions.size() != n) ||
        (!ds.dist_coeffs.empty() && ds.dist_coeffs.size() != 8 * n))
        throw std::runtime_error("partition: LCC needs calibrated cameras");
    auto [bounds, size, voxels] = voxelize_scene(ds, seeds, opt, lidar_cache, log, cancel);
    std::vector<ImageCoverage> images(n);
    const bool has_fisheye = std::any_of(ds.camera_models.begin(), ds.camera_models.end(), lcc_is_fisheye);
    std::vector<ImageCoverage> patch_images(has_fisheye ? n : 0);
    if (log) log("LCC: projecting " + std::to_string(voxels.size()) + " voxels");
#pragma omp parallel
    {
        std::vector<int> counts(voxels.size(), 0);
#pragma omp for schedule(dynamic, 4)
        for (int64_t i = 0; i < ds.num_cameras; ++i) {
            if (cancel && cancel->load(std::memory_order_relaxed)) continue;
            const auto* mask = masked ? masks->frames[(size_t)i].get() : nullptr;
            const FrameView view = frame_view(ds, i);
            images[(size_t)i] = rasterize(view, voxels, size, counts, cancel, mask, opt.lcc_sky_ring);
            if (lcc_is_fisheye(view.cam.model))
                patch_images[(size_t)i] = rasterize_fisheye_budget(view, voxels, size, counts, cancel, mask);
        }
    }
    check_cancel(cancel);
    if (masked && std::none_of(images.begin(), images.end(),
                               [](const ImageCoverage& image) { return image.valid_pixels > 0; }))
        throw std::runtime_error("partition: LCC masks exclude all image pixels");
    SpatialPart root;
    root.core = bounds;
    for (int axis = 0; axis < 3; ++axis) {
        const double infinity = std::numeric_limits<double>::infinity();
        root.core.lo[axis] = std::nextafter(bounds.lo[axis] - size * 0.5, -infinity);
        root.core.hi[axis] = std::nextafter(bounds.hi[axis] + size * 0.5, infinity);
    }
    for (size_t c = 0; c < n; ++c) {
        check_cancel(cancel);
        const ImageCoverage& image = has_fisheye && lcc_is_fisheye(ds.camera_models[c]) ? patch_images[c] : images[c];
        for (const auto& [voxel, count] : image.cells) {
            const double load = count * image.cell_load;
            voxels[(size_t)voxel].load += load;
            root.gpixels += load;
        }
    }
    if (root.gpixels <= 0)
        throw std::runtime_error(use_lidar ? "partition: no sampled LiDAR points are visible; check scan alignment and sampling"
                                           : "partition: LCC found no visible seed geometry");
    const auto heaviest = std::max_element(voxels.begin(), voxels.end(),
        [](const Voxel& a, const Voxel& b) { return a.load < b.load; });
    if (heaviest->load > opt.lcc_gpixels) {
        std::ostringstream error;
        error << "partition: one LCC voxel carries " << heaviest->load << " GPixels, above the "
              << opt.lcc_gpixels << " GPixels budget at voxel size " << size
              << ". Use a smaller voxel size.";
        throw std::runtime_error(error.str());
    }
    p.spatial_parts = split_space(voxels, root, size, opt, cancel);
    p.num_parts = (int)p.spatial_parts.size();
    p.source = CovisibilitySource::Projection;
    if (opt.lcc_sky_ring) {
        if (log) log("LCC: estimating sky coverage for the outer ring");
        estimate_sky_coverage(ds, p.spatial_parts, masks, opt.lcc_sky_max_angle, images, cancel);
    }
    auto voxel_parts = assign_training_data(ds, seeds, voxels, images, patch_images, p, log, cancel);
    p.lcc_mask_geometry = mask_geometry(voxels, size, ds);
    for (SpatialPart& block : p.spatial_parts)
        for (int axis = 0; axis < 3; ++axis) {
            block.core.lo[axis] += ds.center[(size_t)axis];
            block.core.hi[axis] += ds.center[(size_t)axis];
        }
    if (log)
        for (int k = 0; k < p.num_parts; ++k)
            log("LCC part " + std::to_string(k) + ": " +
                std::to_string(p.spatial_parts[(size_t)k].gpixels) + " GPixels");
    if (projection) {
        std::vector<SkyCoverage> sky;
        if (opt.lcc_sky_ring) {
            sky.reserve(images.size());
            for (auto& image : images) sky.push_back(std::move(image.sky));
        }
        projection->_data = std::make_shared<LccProjectionDebug::Data>(
            LccProjectionDebug::Data{std::move(voxels), std::move(voxel_parts),
                                    masked ? LccProjectionMasks{masks->frames, {}} : LccProjectionMasks{},
                                    std::move(sky), size, p.num_parts});
    }
}

}  // namespace spirula
