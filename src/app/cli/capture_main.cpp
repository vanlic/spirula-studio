#include "app/AppPaths.h"
#include "app/FrameMaskSvg.h"
#include "app/LccImageMasks.h"
#include "app/PoseSurvey.h"
#include "app/Tools.h"
#include "app/gui/Subprocess.h"
#include "checkpoint/SplatMerge.h"
#include "config/TrainConfig.h"
#include "data/DatasetParser.h"
#include "data/JsonWrite.h"
#include "data/PointCloudFile.h"
#include "data/ScenePartition.h"
#include "external/stb_image_write.h"
#include "i18n/Locale.h"

#ifdef SS_TOOL_SAM
#include "app/Camera360MaskPrompts.h"
#include "app/FrameLook.h"
#include "app/WriterPool.h"
#include "app/cli/LicenseCli.h"
#include "core/LicenseFamilies.h"
#include "nn/Device.h"
#include "sam/Masking.h"
#endif

#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <set>
#include <stdexcept>

namespace {

namespace fs = std::filesystem;
using namespace spirula;

constexpr char kConfigFile[] = "spirula-capture.json";
constexpr float kFisheyeBorderShrink = 0.02f;
std::atomic<bool> interrupted{false};

struct Options {
    Options() {
        TrainConfig preset;
        train_apply_preset(preset, kLidarPinholePreset);
        sh_degree = preset.sh_degree;
        cap_max = preset.cap_max;
        num_iterations = preset.num_iterations;
        lidar_weight = preset.lidar_weight;
    }

    std::string partition = "lcc";
    std::string partition_mask = "spirula";
    double gpixels = 8.0;
    double voxel_size = 0.2;
    int voronoi_parts = 0;
    int voronoi_max_images = PartitionOptions{}.max_images;
    int sh_degree;
    int cap_max;
    int num_iterations;
    bool progressive_resolution = true;
    double lidar_weight;
    std::string trajectory_frame = "camera0";
    std::string frame_stencil;
    std::string sam3_model;
};

#define SS_CAPTURE_OPTIONS(X) \
    X(partition) X(partition_mask) X(gpixels) X(voxel_size) X(voronoi_parts) X(voronoi_max_images) \
    X(sh_degree) X(cap_max) X(num_iterations) X(progressive_resolution) X(lidar_weight) X(trajectory_frame) \
    X(frame_stencil) X(sam3_model)

std::string options_json(const Options& opt) {
    JsonWriter w;
    w.object();
#define SS_WRITE(member) w.field(#member, opt.member);
    SS_CAPTURE_OPTIONS(SS_WRITE)
#undef SS_WRITE
    return w.end().str();
}

void read_option(const JsonValue& v, std::string& out, const std::string& key) {
    if (v.type != JsonValue::Type::String) throw std::runtime_error(key + " must be a string");
    out = v.str;
}

void read_option(const JsonValue& v, bool& out, const std::string& key) {
    if (v.type != JsonValue::Type::Bool) throw std::runtime_error(key + " must be a boolean");
    out = v.b;
}

void read_option(const JsonValue& v, double& out, const std::string& key) {
    if (v.type != JsonValue::Type::Number || !std::isfinite(v.num))
        throw std::runtime_error(key + " must be a finite number");
    out = v.num;
}

void read_option(const JsonValue& v, int& out, const std::string& key) {
    double n;
    read_option(v, n, key);
    if (n < 0 || n > std::numeric_limits<int>::max() || std::floor(n) != n)
        throw std::runtime_error(key + " must be a nonnegative integer");
    out = int(n);
}

Options read_options(const fs::path& path) {
    Options opt;
    if (path.empty()) return opt;
    const auto root = json_parse_file(path.u8string());
    if (!root.is_object()) throw std::runtime_error("Capture config must be a JSON object");
    std::set<std::string> keys;
    for (const auto& [key, v] : root.obj) {
        if (!keys.insert(key).second) throw std::runtime_error("Duplicate capture option: " + key);
#define SS_READ(member) if (key == #member) { read_option(v, opt.member, key); continue; }
        SS_CAPTURE_OPTIONS(SS_READ)
#undef SS_READ
        throw std::runtime_error("Unknown capture option: " + key);
    }
    for (auto* asset : {&opt.frame_stencil, &opt.sam3_model}) {
        if (!asset->empty())
            *asset = fs::absolute(path.parent_path() / fs::u8path(*asset)).lexically_normal().u8string();
    }
    return opt;
}
#undef SS_CAPTURE_OPTIONS

PartitionOptions partition_options(const Options& opt) {
    PartitionOptions result;
    if (opt.partition == "lcc") result.method = PartitionMethod::Lcc;
    else if (opt.partition == "voronoi") result.method = PartitionMethod::Voronoi;
    else throw std::runtime_error("partition must be lcc or voronoi");
    if (!train_choice_valid(opt.partition_mask, kPartitionMaskChoices))
        throw std::runtime_error("partition_mask must be auto, spirula, or lcc");
    if (opt.trajectory_frame != "camera0" && opt.trajectory_frame != "lidar")
        throw std::runtime_error("trajectory_frame must be camera0 or lidar");
    if (opt.gpixels <= 0 || opt.voxel_size <= 0 || opt.voronoi_parts > 254 || opt.voronoi_max_images < 1 ||
        opt.sh_degree > 4 || opt.cap_max < 1 || opt.num_iterations < 1 ||
        opt.lidar_weight <= 0 || opt.lidar_weight > std::numeric_limits<float>::max() || float(opt.lidar_weight) == 0)
        throw std::runtime_error("Capture config contains an out-of-range partition or training option");
    result.lcc_gpixels = opt.gpixels;
    result.lcc_voxel_size = opt.voxel_size;
    if (result.method == PartitionMethod::Voronoi) {
        result.parts = opt.voronoi_parts;
        result.max_images = opt.voronoi_max_images;
    }
    return result;
}

fs::path find_scan(const fs::path& root) {
    fs::path scan;
    for (const auto& entry : fs::directory_iterator(root)) {
        if (!entry.is_regular_file()) continue;
        std::string ext = entry.path().extension().u8string();
        for (char& c : ext) c = char(std::tolower(static_cast<unsigned char>(c)));
        if (ext != ".laz") continue;
        if (!scan.empty()) throw std::runtime_error("Capture directory contains more than one LAZ file");
        scan = entry.path();
    }
    if (scan.empty()) throw std::runtime_error("Capture directory needs a LAZ file");
    if (cloud::Reader(scan.u8string()).info().points <= 0) throw std::runtime_error("LAZ file is empty");
    return scan;
}

void log(const std::string& line) {
    std::puts(line.c_str());
    std::fflush(stdout);
}

void check_cancelled() {
    if (interrupted.load()) throw PartitionCancelled{};
}

void run_child(const std::string& stage, std::vector<std::string> args) {
    check_cancelled();
    args.insert(args.begin(), app::exe_path());
    args.insert(args.end(), {"--lang", i18n::code(i18n::current())});
    log("[capture] " + stage);
    const int rc = gui::run_process(args, "", log, interrupted);
    check_cancelled();
    if (rc != 0) throw std::runtime_error(stage + " failed (exit " + std::to_string(rc) + ")");
}

app::MaskSet read_capture_stencil(const fs::path& dir) {
    app::MaskSet set;
    for (const auto& file : fs::directory_iterator(dir)) {
        if (!file.is_regular_file() || file.path().extension() != ".svg") continue;
        std::string title, camera, error;
        std::vector<app::MaskShape> shapes;
        if (!app::load_mask_svg(file.path().u8string(), shapes, title, error, &camera))
            throw std::runtime_error(file.path().u8string() + ": " + error);
        if ((camera != "0" && camera != "1") || shapes.empty() ||
            !set.cameras.emplace(camera, std::move(shapes)).second)
            throw std::runtime_error("Expected one nonempty SVG per camera (data-camera=0 or 1): " +
                                     file.path().u8string());
    }
    if (set.cameras.size() != 2)
        throw std::runtime_error("frame_stencil needs SVGs for cameras 0 and 1: " + dir.u8string());
    return set;
}

fs::path mask_name(const std::string& image_name) {
    fs::path name = fs::u8path(image_name);
    return name.replace_extension(".png");
}

#ifdef SS_TOOL_SAM
void write_sam3_masks(const std::string& model, const fs::path& images, const fs::path& masks,
                      const fs::path& features, const std::vector<std::string>& names) {
    struct ReleaseDevice {
        ~ReleaseDevice() { nn::shutdown(); }
    } release;
    sam::MaskOptions options;
    options.model = model;
    options.text = app::kCamera360MaskPrompt;
    options.neg_text = app::kCamera360NegativeMaskPrompt;
    options.feature_text = app::kCamera360FeatureMaskPrompt;
    options.video = false;
    sam::Masker masker;
    std::string error;
    if (!masker.init(options, error)) throw std::runtime_error("SAM 3: " + error);
    if (!masker.hasFeatureMask()) throw std::runtime_error("sam3_model must be a SAM 3 checkpoint");

    app::WriterPool writers(4);
    size_t done = 0;
    for (const auto& name : names) {
        check_cancelled();
        const auto source = (images / fs::u8path(name)).u8string();
        sfm::ExifTransform turn;
        const auto image = app::load_upright(source, "", std::nullopt, {}, turn);
        if (image.empty()) throw std::runtime_error("Cannot read image for SAM 3: " + source);
        sam::Mask mask, feature;
        if (!masker.run(image, mask, nullptr, -1, &feature))
            throw std::runtime_error(source + ": " + masker.lastError());

        auto write = [&](sam::Mask& pixels, const fs::path& output, bool merge) {
            if (pixels.width != image.width || pixels.height != image.height ||
                pixels.data.size() != (size_t)image.width * image.height)
                throw std::runtime_error("Invalid SAM 3 mask dimensions for " + source);
            app::turn_pixels(app::inverse_turn(turn), 1, pixels.data, pixels.width, pixels.height);
            const auto path = output.u8string();
            if (merge && fs::exists(output) &&
                !app::intersect_mask_file(pixels.data, pixels.width, pixels.height, path, false))
                throw std::runtime_error("Cannot read capture mask: " + path);
            fs::create_directories(output.parent_path());
            app::WriteJob job;
            job.path = path;
            job.mask = std::move(pixels);
            writers.submit(std::move(job));
        };
        const auto rel = mask_name(name);
        write(mask, masks / rel, true);
        write(feature, features / rel, false);
        if (++done == names.size() || done % 25 == 0)
            log("[capture] SAM 3 masks " + std::to_string(done) + "/" + std::to_string(names.size()));
    }
    writers.finish();
    check_cancelled();
    if (writers.failures()) throw std::runtime_error("Cannot write SAM 3 masks");
}
#endif

std::string prepare_capture_masks(const fs::path& root, const fs::path& dataset,
                                  const Options& opt, const app::MaskSet& stencil) {
    const auto input = root / "masks";
    const auto images = dataset / "images";
    const auto masks = dataset / "masks";
    const auto groups = app::group_frames_by_camera(images.u8string());
    std::vector<std::string> names;
    for (const auto& [camera, files] : groups) {
        for (const auto& file : files)
            names.push_back((fs::u8path(camera) / fs::u8path(file).filename()).generic_u8string());
    }
    if (names.empty()) throw std::runtime_error("No capture images to mask");
    const auto sources = dsparse::find_aux_files(input.u8string(), names, "mask");
    for (size_t i = 0; i < sources.size(); ++i) {
        check_cancelled();
        if (sources[i].empty()) continue;
        const auto output = masks / mask_name(names[i]);
        int width, height;
        std::vector<uint8_t> pixels;
        if (!app::load_stencil(sources[i], width, height, pixels))
            throw std::runtime_error("Cannot read capture mask: " + sources[i]);
        fs::create_directories(output.parent_path());
        if (!stbi_write_png(output.u8string().c_str(), width, height, 1, pixels.data(), width))
            throw std::runtime_error("Cannot write capture mask: " + output.u8string());
    }

    log("[capture] Applying fisheye border masks (2% inward) and frame stencils");
    app::FrameStencilRun run;
    run.image_dir = images.u8string();
    run.mask_dir = masks.u8string();
    run.stencil.shrink = kFisheyeBorderShrink;
    app::apply_mask_set(run.stencil, stencil);
    run.stencil.detect_border = true;
    for (auto& [camera, setting] : run.stencil.cameras) setting.detect_border = true;
    run.detect.refine_dark_rim = true;
    run.intersect_border = true;
    app::FrameStencilSinks sinks;
    sinks.cancel = &interrupted;
    int64_t expected = 0;
    sinks.resolved = [&](const std::string& camera, const app::FrameMask& mask, const app::BorderDetect& border) {
        if (border.found || !mask.empty()) expected += (int64_t)groups.at(camera).size();
        log("[capture] Camera " + camera + (border.found ? ": fitted fisheye border" : ": no fisheye border found"));
    };
    std::string error;
    const auto written = app::apply_frame_stencil(run, sinks, error);
    check_cancelled();
    if (written != expected)
        throw std::runtime_error("Could not write capture frame masks " + error);

#ifdef SS_TOOL_SAM
    if (!opt.sam3_model.empty()) {
        log("[capture] Generating SAM 3 masks");
        write_sam3_masks(opt.sam3_model, images, masks, dataset / "feature_masks", names);
    }
#endif
    return fs::is_directory(masks) ? masks.u8string() : std::string{};
}

void usage(const char* program) {
    std::printf("Usage: %s <capture-folder> [--config FILE] [--partition lcc|voronoi] [--output DIR]\n"
                "       [--partition-mask auto|spirula|lcc] [--progressive-resolution true|false]\n"
                "       %s --print-config\n"
                "Reads 0/, 1/, frames.csv, extrinsics TXT and one LAZ from the capture folder.\n"
                "Loads spirula-capture.json from the capture folder when present.\n"
                "Fits a fisheye mask per lens. Set frame_stencil and sam3_model for extra masks.\n"
                "Runs bundle adjustment, partitioning, training and ownership merge.\n",
                program, program);
}

int run_capture(const fs::path& root, fs::path out, const Options& opt) {
    PartitionOptions partition = partition_options(opt);
    if (!fs::is_directory(root / "0") || !fs::is_directory(root / "1") ||
        !fs::is_regular_file(root / "frames.csv"))
        throw std::runtime_error("Capture directory needs 0/, 1/ and frames.csv");
    app::MaskSet stencil;
    if (!opt.frame_stencil.empty()) stencil = read_capture_stencil(fs::u8path(opt.frame_stencil));
    if (!opt.sam3_model.empty()) {
#ifdef SS_TOOL_SAM
        if (!fs::is_regular_file(fs::u8path(opt.sam3_model)))
            throw std::runtime_error("Cannot find SAM 3 checkpoint: " + opt.sam3_model);
        app::require_license(license::family::kSam3);
#else
        throw std::runtime_error("sam3_model requires a build with SS_BUILD_SAM=ON");
#endif
    }
    const auto scan = find_scan(root).u8string();
    if (out.empty()) {
        const fs::path parent = root / "spirula-capture";
        fs::create_directories(parent);
        const auto stamp = std::chrono::system_clock::now().time_since_epoch().count();
        for (int i = 0; out.empty(); ++i) {
            const auto candidate = parent / ("run-" + std::to_string(stamp) + "-" + std::to_string(i));
            if (fs::create_directory(candidate)) out = candidate;
        }
    } else {
        fs::create_directories(out.parent_path());
        if (!fs::create_directory(out)) throw std::runtime_error("Output directory already exists: " + out.u8string());
    }
    log("[capture] Output " + out.u8string());
    const auto dataset = out / "dataset";
    fs::create_directory(dataset);
    const auto data = dataset.u8string();
    std::ofstream settings(out / kConfigFile);
    settings << options_json(opt) << '\n';
    settings.close();
    if (!settings) throw std::runtime_error("Cannot write capture config in " + out.u8string());

    log("[capture] Preparing capture");
    const auto input = app::survey::prepareCapture(root.u8string(), data, opt.trajectory_frame == "lidar",
                                                   interrupted);
    check_cancelled();
    const auto masks = prepare_capture_masks(root, dataset, opt, stencil);
    std::vector<std::string> ba{"sfm", "survey", "--images", input.images, "--output", data,
        "--poses", input.camera_poses, "0", "1", "0", "0", "1", "2", "3", "4", "5", "6", "7",
        "--rig", "0", "1", input.rig, "--scan", scan, "--plane-ba"};
    if (!masks.empty()) ba.insert(ba.end(), {"--masks", masks});
    if (!opt.sam3_model.empty())
        ba.insert(ba.end(), {"--feature-masks", (dataset / "feature_masks").u8string()});
    if (fs::is_regular_file(root / "intrinsics.txt"))
        ba.insert(ba.end(), {"--intrinsics", (root / "intrinsics.txt").u8string()});
    run_child("Bundle adjustment", std::move(ba));

    log("[capture] Partitioning (" + opt.partition + ")");
    const bool lcc = partition.method == PartitionMethod::Lcc;
    if (lcc) partition.lcc_lidar_cloud = scan;
    const auto part = [&] {
        const auto ds = parse_dataset(data, DatasetParserConfig{}, "colmap");
        const auto tracks = lcc ? SparseStats{} : read_sparse_stats(data);
        const auto cov = build_covisibility(ds, &tracks, partition, log, &interrupted);
        const auto masks = lcc ? app::load_lcc_image_masks(ds, false, partition.lcc_sky_ring, log, &interrupted)
                               : LccProjectionMasks{};
        return partition_scene(ds, cov, partition, log, &interrupted, &tracks, nullptr, nullptr, &masks);
    }();
    const auto partition_path = (out / "partition.json").u8string();
    write_partition(part, partition_path, data);

    std::vector<std::string> runs;
    const auto runs_dir = out / "parts";
    for (int k = 0; k < part.num_parts; ++k) {
        const std::string name = "part-" + std::to_string(k);
        run_child("Training part " + std::to_string(k + 1) + "/" + std::to_string(part.num_parts),
            {"train", kLidarPinholePreset, "--data", data, "--partition", partition_path,
             "--partition-part", std::to_string(k), "--partition-mask", opt.partition_mask,
             "--lidar-scan", scan, "--lidar-poses", input.lidar_poses,
             "--lidar-weight", json_number_exact(opt.lidar_weight), "--sh-degree", std::to_string(opt.sh_degree),
             "--cap-max", std::to_string(opt.cap_max), "--num-iterations", std::to_string(opt.num_iterations),
             "--progressive-resolution", opt.progressive_resolution ? "true" : "false",
             "--disable-viewer", "true", "--output-dir-prefix", runs_dir.u8string(), "--output-dir-name", name});
        runs.push_back((runs_dir / name).u8string());
    }
    check_cancelled();
    log("[capture] Merging parts");
    MergeStats stats;
    const auto output = (out / "merged.ply").u8string();
    merge_partition_splats_file(part, runs, output, stats, [](const std::string& line) {
        check_cancelled();
        log(line);
    });
    log("[capture] " + std::to_string(stats.total) + " merged splats");
    log("[capture] Model " + output);
    return 0;
}

}  // namespace

int spirula_capture_main(int argc, char** argv) try {
    if (argc == 2 && std::string(argv[1]) == "--print-config") {
        std::puts(options_json(Options{}).c_str());
        return 0;
    }
    fs::path root, config, output;
    std::string method, mask;
    std::optional<bool> progressive;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto next = [&]() -> std::string {
            if (++i >= argc || !argv[i][0]) throw std::runtime_error(arg + " needs a value");
            return argv[i];
        };
        if (arg == "--help" || arg == "-h") { usage(argv[0]); return 0; }
        if (arg == "--config") config = fs::u8path(next());
        else if (arg == "--partition") method = next();
        else if (arg == "--partition-mask") mask = next();
        else if (arg == "--progressive-resolution") {
            const std::string value = next();
            if (value == "true" || value == "1") progressive = true;
            else if (value == "false" || value == "0") progressive = false;
            else throw std::runtime_error("--progressive-resolution expects true or false");
        }
        else if (arg == "--output") output = fs::absolute(fs::u8path(next())).lexically_normal();
        else if (!arg.empty() && arg[0] != '-' && root.empty()) root = fs::u8path(arg);
        else throw std::runtime_error("Unexpected argument: " + arg);
    }
    if (root.empty()) { usage(argv[0]); return 2; }
    root = fs::absolute(root).lexically_normal();
    if (config.empty() && fs::exists(root / kConfigFile)) config = root / kConfigFile;
    auto opt = read_options(config);
    if (!method.empty()) opt.partition = method;
    if (!mask.empty()) opt.partition_mask = mask;
    if (progressive) opt.progressive_resolution = *progressive;
    std::signal(SIGINT, [](int) { interrupted.store(true); });
    return run_capture(root, output, opt);
} catch (const PartitionCancelled&) {
    std::fprintf(stderr, "Capture cancelled\n");
    return 130;
} catch (const std::exception& e) {
    std::fprintf(stderr, "Capture failed: %s\n", e.what());
    return 1;
}
