#include "app/AppPaths.h"
#include "app/AerialTraining.h"
#include "app/Tools.h"
#include "app/gui/Subprocess.h"
#include "checkpoint/Resume.h"
#include "checkpoint/SplatMerge.h"
#include "core/AtomicFile.h"
#include "core/FileLock.h"
#include "core/OwnedDirectory.h"
#include "core/Sha256.h"
#include "data/CameraMath.h"
#include "data/DatasetParser.h"
#include "data/JsonWrite.h"
#include "data/PointCloudFile.h"
#include "data/ScenePartition.h"
#include "data/SourceCamera.h"
#include "data/SparseEdit.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>

namespace {
namespace fs = std::filesystem;
using spirula::sha256_file;
using Paths = std::vector<fs::path>;
using Args = std::vector<std::string>;

std::atomic<bool> interrupted{false};
void interrupt(int) { interrupted.store(true); }

struct Options {
    fs::path photos, output;
    std::string colmap = "colmap";
    std::string gps = "auto";
    int cap = 2000000;
    int mvs_size = 1280;
    int train_size = 4608;
    double gpixels = 21.0;
    app::AerialTraining training = app::aerial_training_defaults();
    std::vector<std::pair<std::string, std::string>> training_overrides;
    bool resume = false;
};

void help() {
    std::printf(
        "Usage: %s PHOTOS [--out DIR] [--quality standard]\n"
        "       %s --resume DIR [--colmap EXE] [training options]\n"
        "  --colmap EXE            CUDA COLMAP executable (default: colmap on PATH)\n"
        "  --metric-gps MODE       auto, none, horizontal or full (default: auto)\n"
        "  --steps N               Steps per block (0: 19999 + 48 * views)\n"
        "  --sh-degree N           Spherical harmonics degree (0-4, default: 3)\n"
        "  --total-cap-max N       Total splat budget (0: use the per-block cap)\n"
        "  --cap-max N             Splat capacity per block (default: 2000000)\n"
        "  --depth-median-huber-weight W   Depth agreement (default: 0.01)\n"
        "  --transmittance-binary-weight W Transmittance binarization (default: 0.2)\n"
        "  --transmittance-smooth-weight W Transmittance smoothing (default: 0.1)\n"
        "  --mvs-size N            MVS longest edge (default: 1280)\n"
        "  --train-size N          Training longest edge (default: 4608)\n"
        "  --gpixels N             Visible-pixel budget per block (default: 21)\n"
        "  --no-photo-geometry     Set the three geometry weights to zero\n",
        app::program_name().c_str(), app::program_name().c_str());
}

int integer(const std::string& text, int lo, int hi) {
    size_t end = 0;
    const long long n = std::stoll(text, &end);
    if (end != text.size() || n < lo || n > hi) throw std::runtime_error("invalid number: " + text);
    return int(n);
}

void set_training_option(app::AerialTraining& training, const std::string& flag, const std::string& value) {
    if (flag == "--steps") training.steps = integer(value, 0, app::AerialTraining::max_steps);
    else if (flag == "--sh-degree") training.sh_degree = integer(value, 0, ColorBasis::kMaxShDegree);
    else if (flag == "--total-cap-max") {
        training.total_cap = integer(value, 0, app::AerialTraining::max_splats);
        if (training.total_cap == 1) throw std::runtime_error("total splat budget must be zero or at least two");
    }
    else if (flag == "--no-photo-geometry") training.depth = training.binary = training.smooth = 0;
    else {
        size_t end = 0;
        const float weight = std::stof(value, &end);
        if (end != value.size() || !std::isfinite(weight) || weight < 0)
            throw std::runtime_error("invalid geometry weight: " + value);
        if (flag == "--depth-median-huber-weight") training.depth = weight;
        else if (flag == "--transmittance-binary-weight") training.binary = weight;
        else training.smooth = weight;
    }
}

Options parse(int argc, char** argv) {
    Options o;
    const bool resume = argc >= 2 && std::string(argv[1]) == "--resume";
    if (resume) o.colmap.clear();
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto next = [&]() -> std::string {
            if (++i >= argc) throw std::runtime_error("missing value for " + arg);
            return argv[i];
        };
        if (arg == "--colmap") o.colmap = next();
        else if (arg == "--resume" && i == 1) {
            o.resume = true;
            o.output = fs::u8path(next());
        } else if (arg == "--steps" || arg == "--sh-degree" || arg == "--total-cap-max" ||
                   arg == "--depth-median-huber-weight" || arg == "--transmittance-binary-weight" ||
                   arg == "--transmittance-smooth-weight" || arg == "--no-photo-geometry") {
            const auto value = arg == "--no-photo-geometry" ? std::string{} : next();
            set_training_option(o.training, arg, value);
            if (resume) o.training_overrides.emplace_back(arg, value);
        } else if (resume) throw std::runtime_error("only --colmap and training options can be set when resuming");
        else if (arg == "--out") o.output = fs::u8path(next());
        else if (arg == "--metric-gps") o.gps = next();
        else if (arg == "--quality") {
            if (next() != "standard") throw std::runtime_error("supported aerial quality: standard");
        } else if (arg == "--cap-max") o.cap = integer(next(), 2, app::AerialTraining::max_splats);
        else if (arg == "--mvs-size") o.mvs_size = integer(next(), 128, 16384);
        else if (arg == "--train-size") o.train_size = integer(next(), 128, 16384);
        else if (arg == "--gpixels") {
            size_t end = 0;
            const auto value = next();
            o.gpixels = std::stod(value, &end);
            if (end != value.size() || !std::isfinite(o.gpixels) || o.gpixels <= 0)
                throw std::runtime_error("invalid visible-pixel budget");
        } else if (!arg.empty() && arg.front() != '-' && o.photos.empty()) o.photos = fs::u8path(arg);
        else throw std::runtime_error("unexpected argument: " + arg);
    }
    const std::vector<std::string> modes{"auto", "none", "horizontal", "full"};
    if (std::find(modes.begin(), modes.end(), o.gps) == modes.end())
        throw std::runtime_error("invalid GPS mode: " + o.gps);
    const auto colmap = fs::u8path(o.colmap);
    if (colmap.has_parent_path()) o.colmap = fs::absolute(colmap).u8string();
    if (o.resume) {
        o.output = fs::canonical(o.output);
        return o;
    }
    if (o.photos.empty() || !fs::is_directory(o.photos)) throw std::runtime_error("select a photo directory");
    o.photos = fs::canonical(o.photos);
    if (o.output.empty()) o.output = o.photos.parent_path() / (o.photos.filename().u8string() + "-aerial");
    o.output = fs::weakly_canonical(fs::absolute(o.output));
    if (o.output.empty()) throw std::runtime_error("select an output directory");
    const auto relative = o.output.lexically_relative(o.photos);
    if (!relative.empty() && *relative.begin() != "..")
        throw std::runtime_error("the workspace must be outside the photo directory");
    return o;
}

void check_cancel() {
    if (interrupted.load()) throw std::runtime_error("cancelled");
}

void publish_text(const fs::path& dest, const std::string& text) {
    const auto temp = dest.parent_path() / (dest.filename().u8string() + ".part");
    std::ofstream out(temp, std::ios::binary | std::ios::trunc);
    out << text;
    out.close();
    if (!out) throw std::runtime_error("cannot write " + temp.u8string());
    spirula::replace_file(temp, dest);
}

Paths photos_in(const fs::path& directory) {
    Paths files;
    for (const auto& entry : fs::recursive_directory_iterator(directory)) {
        check_cancel();
        if (!entry.is_regular_file() || entry.is_symlink()) continue;
        auto ext = entry.path().extension().u8string();
        for (auto& c : ext) if (c >= 'A' && c <= 'Z') c = char(c - 'A' + 'a');
        if (ext == ".jpg" || ext == ".jpeg" || ext == ".png")
            files.push_back(entry.path().lexically_relative(directory));
    }
    std::sort(files.begin(), files.end());
    return files;
}

std::string fingerprint(const fs::path& directory, const Paths& files) {
    spirula::Sha256 hash;
    for (const auto& file : files) {
        check_cancel();
        const auto digest = file.generic_u8string() + '\0' + sha256_file((directory / file).u8string());
        hash.update(reinterpret_cast<const uint8_t*>(digest.data()), digest.size());
    }
    return hash.hex();
}

std::string text_field(const JsonValue& object, const char* name) {
    const auto* value = object.find(name);
    if (!value) throw std::runtime_error(std::string("invalid aerial workspace field: ") + name);
    return value->as_string();
}

void save_options(const Options& o, const std::string& photos_hash) {
    JsonWriter json;
    json.object().field("version", 1).field("photos", o.photos.u8string())
        .field("photos_sha256", photos_hash).field("colmap", o.colmap).field("metric_gps", o.gps)
        .field("steps", o.training.steps).field("cap", o.cap).field("mvs_size", o.mvs_size)
        .field("train_size", o.train_size).field("gpixels", o.gpixels)
        .field("sh_degree", o.training.sh_degree).field("total_cap", o.training.total_cap)
        .field("depth_median_huber_weight", o.training.depth)
        .field("transmittance_binary_weight", o.training.binary)
        .field("transmittance_smooth_weight", o.training.smooth).end();
    publish_text(o.output / "aerial.json", json.str());
}

std::string load_options(Options& o) {
    const auto state = json_parse_file((o.output / "aerial.json").u8string());
    if (state.get_double("version", 0) != 1) throw std::runtime_error("unsupported aerial workspace");
    o.photos = fs::u8path(text_field(state, "photos"));
    o.colmap = text_field(state, "colmap");
    o.gps = text_field(state, "metric_gps");
    o.training = app::read_aerial_training(state);
    o.cap = int(state.get_double("cap", o.cap));
    o.mvs_size = int(state.get_double("mvs_size", o.mvs_size));
    o.train_size = int(state.get_double("train_size", o.train_size));
    o.gpixels = state.get_double("gpixels", o.gpixels);
    return text_field(state, "photos_sha256");
}

class StageClock {
public:
    void enter(const char* name) {
        check_cancel();
        if (stage_) {
            const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start_;
            std::cout << "aerial seconds " << stage_ << ' ' << elapsed.count() << std::endl;
        }
        stage_ = name;
        start_ = std::chrono::steady_clock::now();
        if (name) std::cout << "aerial stage " << name << std::endl;
    }
private:
    const char* stage_ = nullptr;
    std::chrono::steady_clock::time_point start_;
};

int child(const fs::path& log, const Args& args, const std::function<void(const std::string&)>& observe = {}) {
    std::ofstream file(log, std::ios::app | std::ios::binary);
    if (!file) throw std::runtime_error("cannot open " + log.u8string());
    file << "\n";
    for (const auto& arg : args) file << json_quote(arg) << ' ';
    file << "\n";
    return gui::run_process(args, "", [&](const std::string& line) {
        file << line << '\n';
        std::cout << line << std::endl;
        if (observe) observe(line);
    }, interrupted);
}

void run(const fs::path& log, const Args& args) {
    check_cancel();
    const int code = child(log, args);
    check_cancel();
    if (code != 0) throw std::runtime_error("command exit " + std::to_string(code) + "; see " + log.u8string());
}

void verify_colmap(const Options& o) {
    if (!gui::command_exists(o.colmap))
        throw std::runtime_error("CUDA COLMAP is required; use --colmap EXE");
    bool cuda = false;
    const auto log = o.output / "colmap.log";
    const auto code = child(log, {o.colmap, "help"}, [&](const std::string& line) {
        cuda |= line.find("with CUDA") != std::string::npos;
    });
    check_cancel();
    if (code || !cuda) throw std::runtime_error("COLMAP must report CUDA support; see " + log.u8string());
}

bool reusable(const fs::path& marker, const fs::path& directory, const Paths& outputs,
              const std::string& upstream) {
    if (!fs::exists(marker)) return false;
    std::ifstream in(marker, std::ios::binary);
    std::string recorded;
    std::getline(in, recorded);
    if (recorded != upstream + ":" + fingerprint(directory, outputs))
        throw std::runtime_error("changed aerial stage output: " + marker.u8string());
    return true;
}

void complete(const fs::path& marker, const fs::path& directory, const Paths& outputs,
              const std::string& upstream) {
    publish_text(marker, upstream + ":" + fingerprint(directory, outputs) + "\n");
}

void stage_photos(const Options& o, const std::string& expected) {
    const auto images = o.output / "images";
    if (fs::is_directory(images)) {
        if (fingerprint(images, photos_in(images)) != expected)
            throw std::runtime_error("workspace photos changed; start a new workspace");
        return;
    }
    const auto files = photos_in(o.photos);
    if (fingerprint(o.photos, files) != expected) throw std::runtime_error("source photos changed");
    const auto pending = o.output / "images.pending";
    spirula::remove_owned_directory(pending, o.output, "images.pending");
    fs::create_directory(pending);
    for (const auto& file : files) {
        check_cancel();
        fs::create_directories((pending / file).parent_path());
        fs::copy_file(o.photos / file, pending / file);
    }
    if (fingerprint(pending, files) != expected) throw std::runtime_error("photos changed during import");
    fs::rename(pending, images);
}

Paths sparse_outputs(const fs::path& sparse) {
    Paths files{"cameras.bin", "images.bin", "points3D.bin"};
    for (const auto& file : {"rigs.bin", "frames.bin", "gauge.txt"})
        if (fs::is_regular_file(sparse / file)) files.emplace_back(file);
    return files;
}

bool camera_covers_image(const ColmapCamera& camera) {
    constexpr int grid = 9;
    constexpr int colmap_opencv = 4;
    const bool full = camera.model == "FULL_OPENCV";
    if (!full && camera.model != "OPENCV") return false;
    const int id = full ? srccam::kColmapFullOpenCV : colmap_opencv;
    PreviewIntrins fit;
    if (!colmap_preview_intrins(id, int(camera.width), int(camera.height), camera.params, fit)) return false;
    camhost::Camera model;
    model.model = fit.model;
    model.tier = fit.distortion;
    model.width = int(camera.width);
    model.height = int(camera.height);
    model.fx = fit.fx; model.fy = fit.fy; model.cx = fit.cx; model.cy = fit.cy;
    std::copy(fit.dist.begin(), fit.dist.end(), model.dist);
    if (full) {
        model.source_model = id;
        std::transform(camera.params.begin(), camera.params.end(), model.source_params,
                       [](double value) { return float(value); });
    }
    int valid = 0;
    for (int y = 0; y < grid; ++y) {
        for (int x = 0; x < grid; ++x) {
            const double pixel[] = {camera.width * (x + 0.5) / grid, camera.height * (y + 0.5) / grid};
            double ray[3], projected[2];
            if (camhost::pixel_ray(model, pixel, ray) && camhost::ray_pixel(model, ray, projected) &&
                std::hypot(pixel[0] - projected[0], pixel[1] - projected[1]) <= 2.0)
                ++valid;
        }
    }
    return valid * 100 >= grid * grid * 95;
}

bool enough_registered(size_t registered, size_t photos) {
    return registered >= 4 && registered * 10 >= photos * 9;
}

void run_sfm(const Options& o, const fs::path& images, const fs::path& sparse, size_t photos) {
    const auto log = o.output / "sfm.log";
    const auto model_covers_images = [&] {
        if (!enough_registered(read_images_binary(sparse.u8string()).size(), photos)) return false;
        const auto cameras = read_cameras_binary(sparse.u8string());
        return !cameras.empty() && std::all_of(cameras.begin(), cameras.end(), [](const auto& item) {
            return camera_covers_image(item.second);
        });
    };
    const auto solve = [&](const char* model) {
        check_cancel();
        const int code = child(log,
            {app::exe_path(), "--lang", "en", "sfm", "auto", images.u8string(), "-o", o.output.u8string(),
             "--features", "sift", "--max-features", "10000", "--max-image-size", "3200",
             "--camera-model", model, "--pairs", "prefilter", "--prefilter-neighbors", "75",
             "--prefilter-sequential", "--overlap", "10", "--metric-gps", o.gps, "--max-models", "1", "--resume"});
        check_cancel();
        // SfM writes a model on 3 (partial) and 4 (no metric fit).
        if (code != 0 && code != 3 && code != 4)
            throw std::runtime_error("SfM exit " + std::to_string(code) + "; see " + log.u8string());
        return code;
    };
    const auto usable = [&](int code) {
        return (code == 0 || (code == 4 && o.gps == "auto")) && model_covers_images();
    };
    bool retry_opencv = false;
    if (o.resume && fs::is_regular_file(sparse / "cameras.bin") &&
        fs::is_regular_file(sparse / "images.bin")) {
        try {
            const auto cameras = read_cameras_binary(sparse.u8string());
            const bool used_full = !cameras.empty() && cameras.begin()->second.model == "FULL_OPENCV";
            retry_opencv = used_full && !model_covers_images();
        } catch (const std::runtime_error&) {
            check_cancel();
        }
    }
    if (!retry_opencv && usable(solve("full-opencv"))) return;
    std::cout << "aerial FULL_OPENCV did not pass SfM or coverage checks; recalibrating with OPENCV" << std::endl;
    if (!usable(solve("opencv")))
        throw std::runtime_error("OPENCV did not pass SfM or coverage checks; see " + log.u8string());
}

void run_mvs(const Options& o, const fs::path& sparse, const fs::path& cloud) {
    const auto dense = cloud.parent_path();
    const auto workspace = dense / "mvs";
    const auto log = o.output / "dense.log";
    if (fs::exists(workspace)) spirula::remove_owned_directory(workspace, dense, "mvs");
    fs::create_directories(workspace);
    const auto limit = std::to_string(o.mvs_size);
    run(log, {o.colmap, "image_undistorter", "--image_path", (o.output / "images").u8string(),
              "--input_path", sparse.u8string(), "--output_path", workspace.u8string(),
              "--output_type", "COLMAP", "--max_image_size", limit});
    const auto stereo = workspace / "stereo";
    const auto cfg = stereo / "patch-match.cfg";
    std::ifstream list(cfg);
    const auto images = read_images_binary(sparse.u8string());
    for (const auto& [id, image] : images) {
        const auto folder = fs::u8path(image.name).parent_path();
        for (const auto* kind : {"depth_maps", "normal_maps", "consistency_graphs"})
            fs::create_directories(stereo / kind / folder);
    }
    std::string line, pairs;
    while (std::getline(list, line)) {
        if (line.rfind("__auto__,", 0) == 0) line = "__auto__, 12";
        pairs += line + '\n';
    }
    if (pairs.empty()) throw std::runtime_error("COLMAP produced no stereo pairs");
    list.close();
    publish_text(cfg, pairs);
    run(log, {o.colmap, "patch_match_stereo", "--workspace_path", workspace.u8string(),
              "--workspace_format", "COLMAP", "--PatchMatchStereo.gpu_index", "0",
              "--PatchMatchStereo.max_image_size", limit, "--PatchMatchStereo.geom_consistency", "1",
              "--PatchMatchStereo.filter_min_triangulation_angle", "1.5", "--PatchMatchStereo.num_iterations", "3",
              "--PatchMatchStereo.num_samples", "10", "--PatchMatchStereo.window_step", "2", "--PatchMatchStereo.cache_size", "8"});
    const auto pending = dense / "fused.pending.ply";
    run(log, {o.colmap, "stereo_fusion", "--workspace_path", workspace.u8string(), "--workspace_format", "COLMAP",
              "--input_type", "geometric", "--output_path", pending.u8string(), "--StereoFusion.min_num_pixels", "4",
              "--StereoFusion.max_reproj_error", "2", "--StereoFusion.max_depth_error", "0.006",
              "--StereoFusion.max_normal_error", "45"});
    {
        spirula::cloud::Reader reader(pending.u8string());
        if (!reader.info().has_color || reader.info().points <= 0)
            throw std::runtime_error("MVS produced no colored points");
    }
    spirula::replace_file(pending, cloud);
}

void merge_seeds(const fs::path& sparse, const fs::path& cloud, const fs::path& seeds, int cap) {
    const auto points = read_points3D_binary(sparse.u8string());
    if (points.num() <= 0 || points.num() >= cap) throw std::runtime_error("sparse points exceed the seed budget");
    spirula::cloud::Reader dense(cloud.u8string());
    uint64_t remaining = 0;
    if (!dense.read([&](const auto*, size_t n) { remaining += n; }, &interrupted)) check_cancel();
    const auto count = std::min(remaining / 5, uint64_t(cap - points.num()));
    if (count == 0) throw std::runtime_error("not enough MVS points for initialization");
    const auto pending = seeds.parent_path() / "seeds.pending.ply";
    spirula::PointCloudWriter writer(pending.u8string(), spirula::PlyCoordinates::Float64);
    for (int64_t i = 0; i < points.num(); ++i)
        writer.append(points.xyz.data() + 3 * i, points.rgb.data() + 3 * i);
    uint64_t needed = count;
    std::mt19937_64 random(20261202);
    if (!dense.read([&](const auto* batch, size_t n) {
        for (size_t i = 0; i < n; ++i) {
            if (std::uniform_int_distribution<uint64_t>(0, remaining - 1)(random) < needed) {
                writer.append(batch[i].xyz, batch[i].rgb);
                --needed;
            }
            --remaining;
        }
    }, &interrupted)) check_cancel();
    if (needed || remaining) throw std::runtime_error("MVS cloud changed while sampling");
    writer.finish();
    spirula::replace_file(pending, seeds);
    std::cout << "aerial seeds sparse=" << points.num() << " dense=" << count
              << " total=" << writer.count() << std::endl;
}

fs::path checkpoint_tar(const fs::path& run_dir) {
    if (!fs::is_directory(run_dir)) return {};
    try { return ckpt::resolve_checkpoint(run_dir).tar_path; }
    catch (const std::exception&) { return {}; }
}

fs::path train(const Options& o, const fs::path& seeds, int views, int index, int cap, const fs::path& partition) {
    const std::string name = partition.empty() ? "aerial" : "aerial-" + std::to_string(index);
    const auto outputs = o.output / "outputs";
    const auto run_dir = outputs / name;
    const auto log = o.output / (name + "-train.log");
    const auto& training = o.training;
    const int target = training.steps ? training.steps : 19999 + 48 * views;
    const auto archive = checkpoint_tar(run_dir);
    const auto result = run_dir / (name + ".ply");
    if (!archive.empty()) {
        const auto state = ckpt::read_state_json(archive);
        if (state.get_double("step", 0) >= target && fs::is_regular_file(result)) return result;
        ckpt::check_resumable(archive);
    }
    const bool geometry = training.depth > 0 || training.binary > 0 || training.smooth > 0;
    Args args{app::exe_path(), "--lang", "en", "train", geometry ? "photo-geometry" : "3dgs",
              "--data", o.output.u8string(), "--data-format", "colmap", "--seed-pointcloud", seeds.u8string(),
              "--num-iterations", std::to_string(target), "--max-steps", std::to_string(target),
              "--cap-max", std::to_string(cap), "--max-resolution", std::to_string(o.train_size),
              "--sh-degree", std::to_string(training.sh_degree),
              "--depth-median-huber-weight", json_number(training.depth),
              "--transmittance-binary-weight", json_number(training.binary),
              "--transmittance-smooth-weight", json_number(training.smooth),
              "--depth-supervision-weight", "0", "--disable-viewer", "1",
              "--random-init", "never", "--save-full-checkpoint", "1", "--steps-per-save", "1000",
              "--output-dir-prefix", outputs.u8string(), "--output-dir-name", name};
    if (!partition.empty())
        args.insert(args.end(), {"--partition", partition.u8string(), "--partition-part", std::to_string(index)});
    if (!archive.empty()) args.insert(args.end(), {"--resume", archive.u8string()});
    run(log, args);
    const auto saved = checkpoint_tar(run_dir);
    if (!fs::is_regular_file(result) || saved.empty() || ckpt::read_state_json(saved).get_double("step", 0) < target)
        throw std::runtime_error("training did not publish a final checkpoint");
    return result;
}

int reconstruct(Options o) {
    if (!o.resume) fs::create_directories(o.output);
    const spirula::FileLock lock(o.output / ".aerial.lock");
    std::string inputs;
    if (o.resume) {
        const auto colmap_override = o.colmap;
        inputs = load_options(o);
        const auto saved_training = app::aerial_training_args(o.training);
        for (const auto& [flag, value] : o.training_overrides) set_training_option(o.training, flag, value);
        bool changed = saved_training != app::aerial_training_args(o.training);
        if (changed && fs::exists(o.output / "outputs"))
            throw std::runtime_error("training settings are fixed once training has started");
        if (!colmap_override.empty() && !fs::exists(o.output / ".aerial-mvs")) {
            o.colmap = colmap_override;
            changed = true;
        }
        if (changed) save_options(o, inputs);
    } else {
        for (const auto& entry : fs::directory_iterator(o.output))
            if (entry.path().filename() != ".aerial.lock")
                throw std::runtime_error("workspace already contains files; use --resume or choose an empty output");
        const auto files = photos_in(o.photos);
        if (files.size() < 4) throw std::runtime_error("at least four JPG or PNG photos are required");
        inputs = fingerprint(o.photos, files);
        save_options(o, inputs);
    }
    const auto images = o.output / "images";
    const auto sparse = o.output / "sparse" / "0";
    const auto dense = o.output / "dense";
    const auto cloud = dense / "fused.ply";
    const auto seeds = dense / "seeds.ply";
    const auto result = o.output / "model.ply";
    StageClock clock;
    clock.enter("import");
    stage_photos(o, inputs);
    const auto sfm_done = o.output / ".aerial-sfm";
    const auto mvs_done = o.output / ".aerial-mvs";
    if (!fs::exists(mvs_done)) verify_colmap(o);
    clock.enter("sfm");
    const auto sfm_input = inputs + ":" + o.gps;
    const auto count = photos_in(images).size();
    if (!reusable(sfm_done, sparse, sparse_outputs(sparse), sfm_input)) {
        run_sfm(o, images, sparse, count);
        complete(sfm_done, sparse, sparse_outputs(sparse), sfm_input);
    }
    const auto cameras = read_cameras_binary(sparse.u8string());
    const auto registered = read_images_binary(sparse.u8string());
    std::cout << "aerial registered " << registered.size() << '/' << count << std::endl;
    if (!enough_registered(registered.size(), count))
        throw std::runtime_error("fewer than 90% of the photos registered; check the SfM log");
    const auto sfm_stamp = fingerprint(sparse, sparse_outputs(sparse)) + ":" + std::to_string(o.mvs_size);
    clock.enter("dense");
    fs::create_directories(dense);
    if (!reusable(mvs_done, dense, {cloud.filename()}, sfm_stamp)) {
        run_mvs(o, sparse, cloud);
        complete(mvs_done, dense, {cloud.filename()}, sfm_stamp);
    }
    clock.enter("seeds");
    const auto seed_done = o.output / ".aerial-seeds";
    const auto dense_stamp = sha256_file(cloud.u8string()) + ":" + std::to_string(o.cap);
    if (!reusable(seed_done, dense, {seeds.filename()}, dense_stamp)) {
        merge_seeds(sparse, cloud, seeds, o.cap);
        complete(seed_done, dense, {seeds.filename()}, dense_stamp);
    }
    clock.enter("partition");
    double pixels = 0;
    for (const auto& [id, view] : registered) {
        const auto& camera = cameras.at(view.camera_id);
        pixels += double(camera.width) * double(camera.height);
    }
    fs::path partition_path;
    spirula::ScenePartition partition;
    if (1.15 * pixels / double(uint64_t{1} << 30) > o.gpixels) {
        partition_path = o.output / "partition.json";
        const auto partition_done = o.output / ".aerial-partition";
        const Paths files{"partition.json", "partition.bin"};
        const auto seed_stamp = sha256_file(seeds.u8string()) + ":" + json_number_exact(o.gpixels);
        if (reusable(partition_done, o.output, files, seed_stamp)) {
            partition = spirula::read_partition(partition_path.u8string());
        } else {
            DatasetParserConfig config;
            config.seed_pointcloud = seeds.u8string();
            const auto dataset = parse_dataset(o.output.u8string(), config, "colmap");
            spirula::PartitionOptions opt;
            opt.method = spirula::PartitionMethod::Lcc;
            opt.lcc_gpixels = o.gpixels;
            partition = spirula::partition_scene(dataset, {}, opt, {}, &interrupted);
            spirula::write_partition(partition, partition_path.u8string(), o.output.u8string());
            complete(partition_done, o.output, files, seed_stamp);
        }
        if (partition.num_parts == 1) partition_path.clear();
    }
    clock.enter("train");
    std::vector<std::string> trained;
    const int parts = partition_path.empty() ? 1 : partition.num_parts;
    const int total = o.training.total_cap;
    if (total && total / parts < 2)
        throw std::runtime_error("total splat budget must allow at least two splats per block");
    for (int i = 0; i < parts; ++i) {
        const auto views = partition_path.empty() ? registered.size() : partition.frames_of(i).size();
        const int cap = total ? total / parts + (i < total % parts) : o.cap;
        trained.push_back(train(o, seeds, int(views), i, cap, partition_path).u8string());
    }
    clock.enter("export");
    const auto pending = o.output / "model.pending.ply";
    if (partition_path.empty()) {
        fs::copy_file(fs::u8path(trained.front()), pending, fs::copy_options::overwrite_existing);
    } else {
        spirula::MergeStats stats;
        spirula::merge_partition_splats_file(partition, trained, pending.u8string(), stats);
    }
    spirula::replace_file(pending, result);
    clock.enter(nullptr);
    std::cout << "aerial output " << result.u8string() << std::endl;
    return 0;
}
}  // namespace

int spirula_aerial_main(int argc, char** argv) try {
    app::set_program_name(argc ? argv[0] : nullptr, "spirula aerial");
    if (argc == 1 || (argc == 2 && (std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h"))) {
        help();
        return argc == 1 ? 2 : 0;
    }
    std::signal(SIGINT, interrupt);
    return reconstruct(parse(argc, argv));
} catch (const std::exception& error) {
    std::fprintf(stderr, "aerial error: %s\n", error.what());
    return interrupted.load() ? 130 : 1;
}
