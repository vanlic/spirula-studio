#include "engine/Engine.h"
#include "engine/EngineState.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <random>
#include <stdexcept>

namespace {

constexpr int count = 259;
constexpr int sh_count = 3;
constexpr int photo_size = 64;

TorchTensorView view(const void* ptr, std::vector<int64_t> dims, uint32_t bytes = 4) {
    return {(uint64_t)ptr, bytes, std::move(dims)};
}

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

void append(std::vector<uint8_t>& out, const void* ptr, size_t bytes) {
    const size_t at = out.size();
    out.resize(at + bytes);
    backend::memcpy_sync(out.data() + at, ptr, bytes, backend::MemcpyKind::DeviceToHost);
}

template<int Bits>
void append_state(std::vector<uint8_t>& out, const QuantizedAdamState<Bits, 256>& state) {
    append(out, state.packed_ptr(), state.packed_bytes());
    append(out, state.bounds_ptr(), state.bounds_bytes());
}

std::vector<uint8_t> color_state(bool fused, bool quantized) {
    const auto& e = engine();
    const auto& opt = e.optim;
    std::vector<uint8_t> bytes;
    append(bytes, e.world.features_dc.data_ptr(), count * sizeof(float3));
    if (quantized) {
        append_state(bytes, opt.features_dc_quant_state_fpbo);
        append_state(bytes, fused ? opt.sh_quant_state_fpbo : opt.sh_quant_state);
        const auto& values = fused ? e.world.features_sh_quant16_fpbo : e.world.features_sh_quant16;
        append(bytes, values.packed_ptr(), values.packed_bytes());
        append(bytes, values.bounds_ptr(), values.bounds_bytes());
    } else {
        append(bytes, opt.g1_features_dc.data_ptr(), count * sizeof(float3));
        append(bytes, opt.g2_features_dc.data_ptr(), count * sizeof(float3));
        append(bytes, opt.g1_features_sh.data_ptr(), count * sh_count * sizeof(float3));
        append(bytes, opt.g2_features_sh.data_ptr(), count * sh_count * sizeof(float3));
    }
    return bytes;
}

std::vector<uint8_t> geometry_state(bool quantized) {
    const auto& opt = engine().optim;
    std::vector<uint8_t> bytes;
    if (quantized) append_state(bytes, opt.opacities_quant_state_fpbo);
    else append(bytes, opt.g1_opacities.data_ptr(), count * sizeof(float));
    return bytes;
}

void check_steps(int expected, bool fused, bool quantized) {
    const auto& opt = engine().optim;
    require(opt.fused_state_active == fused, "Wrong optimizer layout");
    require(opt.non_sh_optim_bits == (quantized ? 16 : 32), "Wrong geometry precision");
    require(opt.sh_optim_bits == (quantized ? 8 : 32), "Wrong SH optimizer precision");
    require(engine().world.sh_value_bits == (quantized ? 16 : 32), "Wrong SH value precision");
    std::vector<int32_t> steps(count);
    backend::memcpy_sync(steps.data(), opt.bias_correction_steps.data_ptr(),
                         count * sizeof(int32_t), backend::MemcpyKind::DeviceToHost);
    require(std::all_of(steps.begin(), steps.end(), [=](int n) { return n == expected; }),
            "Adam update count reset or advanced out of order");
}

struct LidarSnapshot {
    std::vector<float> loss_and_moments;
    int64_t intersections = 0;
};

void check(bool fused, bool quantized, LidarSnapshot* snapshot = nullptr, int tile = 0,
           bool track = false, bool packed = true) {
    engine_reset();
    engine_set_bin_tile_size(tile);
    LidarTrainingView lidar;
    lidar.viewmat = {{{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}}};
    lidar.frame_points = count;
    std::vector<float3> means(count), scales(count, make_float3(-3.7f, -3.2f, -3.9f));
    std::vector<float4> quats(count, make_float4(1, 0, 0, 0));
    std::vector<float3> dc(count, make_float3(0.3f, 0.2f, 0.1f));
    std::vector<float3> sh(count * sh_count, make_float3(0.02f, -0.03f, 0.04f));
    std::vector<float> opacity(count, -0.4f);
    for (int i = 0; i < count; ++i) {
        float x = (i % 17 - 8) * 0.06f;
        float y = (i / 17 - 7) * 0.06f;
        float z = 2.0f + (i % 4) * 0.14f;
        if (snapshot && i < 72) {
            z = 1.0f + 0.01f * i;
            x = (i < 68 ? -7.5f : 7.5f) * z / lidar.focal;
            y = -7.5f * z / lidar.focal;
            opacity[i] = i < 68 ? -2.0f : 10.0f;
        }
        means[i] = make_float3(x, y, z);
        lidar.samples.push_back({lidar.size * 0.5f + lidar.focal * x / z,
                                 lidar.size * 0.5f + lidar.focal * y / z, z + 0.35f});
    }
    set_data_3dgs(count, view(means.data(), {count, 3}), view(quats.data(), {count, 4}),
                  view(scales.data(), {count, 3}), view(opacity.data(), {count, 1}),
                  view(dc.data(), {count, 3}), view(sh.data(), {count, sh_count, 3}), 0);

    EngineStepConfig cfg{};
    cfg.loss.weights[(int)LossWeightIndex::RgbSupL1] = 1.0f;
    cfg.densify.refine_start_iter = 1000;
    cfg.densify.max_screen_size = cfg.densify.max_world_size = std::numeric_limits<float>::infinity();
    auto& opt = cfg.optim;
    opt.use_fused_proj_bwd_optim = fused;
    opt.use_per_splat_bias_correction = true;
    opt.quantization_level = quantized ? 1 : 0;
    opt.sh_value_bits = opt.non_sh_optim_bits = opt.image_bits = quantized ? 16 : 32;
    opt.sh_optim_bits = quantized ? 8 : 32;
    opt.lr_means = opt.lr_quats = opt.lr_scales = opt.lr_opacities = 0.001f;
    opt.lr_features_dc = opt.lr_features_sh = 0.005f;

    const float intr[] = {54, 54, photo_size * 0.5f, photo_size * 0.5f};
    const float dist[8]{};
    std::vector<uint8_t> rgb(photo_size * photo_size * 3, 190);
    auto photo_step = [&](int step) {
        engine_train_step(step, 10, "3dgs", 1, true, photo_size, photo_size, "PINHOLE", "NONE",
            view(lidar.viewmat.data(), {1, 4, 4}), view(intr, {1, 4}), view(dist, {1, 8}),
            view(rgb.data(), {1, photo_size, photo_size, 3}, 1),
            {0, 4, {}}, {0, 4, {}}, {0, 4, {}}, {0, 4, {}}, cfg);
    };
    auto lidar_step = [&](int step) {
        float loss = engine_train_lidar_view(lidar, 0.25f, step, "3dgs", true, cfg);
        require(std::isfinite(loss) && loss > 0, "Invalid LiDAR loss");
    };

    if (snapshot) {
        lidar.samples = {{128.0f, 128.0f, 2.8f}, {0.1f, 255.9f, 3.0f},
                         {127.8f, 128.2f, 2.9f}, {255.8f, 255.9f, 3.0f},
                         {136.2f, 120.1f, 2.7f}, {128.0f, 128.0f, 2.8f},
                         {120.5f, 120.5f, 1.6f}, {135.5f, 120.5f, 1.9f}};
        if (track) {
            lidar.viewmat = {{{0,-1,0,0.04f}, {1,0,0,-0.03f}, {0,0,1,0.1f}, {0,0,0,1}}};
            auto& mw = engine().max_weight;
            mw.value.resize(PoolSlot::EngMaxWeight, count);
            mw.value.zero();
            mw.step_scale = 1.25f;
        }
        auto& output = snapshot->loss_and_moments;
        output.push_back(engine_train_lidar_view(lidar, 0.25f, 0, packed ? "3dgs" : "mip", packed, cfg));
        require(!engine().pending_lidar.active, "LiDAR pending state leaked");
        require(engine().bin_tile_request == tile, "LiDAR changed the photo tile setting");
        const auto copy = [&](const auto& values) {
            const size_t bytes = values.size() * sizeof(*values.data_ptr());
            const size_t offset = output.size();
            output.resize(offset + bytes / sizeof(float));
            backend::memcpy_sync(output.data() + offset, values.data_ptr(), bytes,
                                 backend::MemcpyKind::DeviceToHost);
        };
        copy(engine().optim.g1_means);
        copy(engine().optim.g1_quats);
        copy(engine().optim.g1_scales);
        copy(engine().optim.g1_opacities);
        copy(engine().optim.g2_means);
        copy(engine().optim.g2_quats);
        copy(engine().optim.g2_scales);
        copy(engine().optim.g2_opacities);
        if (track) {
            std::vector<float> mw_host(count);
            backend::memcpy_sync(mw_host.data(), engine().max_weight.value.data_ptr(),
                                 mw_host.size() * sizeof(float), backend::MemcpyKind::DeviceToHost);
            for (float v : mw_host) require(v == 0.0f, "LiDAR mutated max_weight.value");
        }
        return;
    }
    lidar_step(0);
    check_steps(1, fused, quantized);
    photo_step(0);
    check_steps(2, fused, quantized);
    const auto color = color_state(fused, quantized);
    const auto geometry = geometry_state(quantized);
    lidar_step(1);
    check_steps(3, fused, quantized);
    require(color == color_state(fused, quantized), "LiDAR modified photo-only state");
    require(geometry != geometry_state(quantized), "LiDAR skipped geometry Adam");
    photo_step(1);
    check_steps(4, fused, quantized);
    require(color != color_state(fused, quantized), "Photo update did not modify color state");

    // Joint photo + LiDAR fusion: accumulate -> photo_step merges into one Adam step.
    auto& mw = engine().max_weight;
    mw.value.resize(PoolSlot::EngMaxWeight, count);
    mw.value.zero();
    mw.step_scale = 1.0f;
    const float acc_loss = engine_accumulate_lidar_view(lidar, 0.25f, 2, "3dgs", true, cfg);
    require(std::isfinite(acc_loss) && acc_loss > 0, "Invalid accumulated LiDAR loss");
    require(engine().pending_lidar.active, "Accumulate did not stage pending LiDAR");
    {
        std::vector<float> mw_host(count);
        backend::memcpy_sync(mw_host.data(), mw.value.data_ptr(),
                             mw_host.size() * sizeof(float), backend::MemcpyKind::DeviceToHost);
        for (float v : mw_host) require(v == 0.0f, "Accumulate LiDAR mutated max_weight.value");
    }
    const auto color_before = color_state(fused, quantized);
    photo_step(2);
    check_steps(5, fused, quantized);
    require(!engine().pending_lidar.active, "Photo step did not consume/clear pending LiDAR");
    require(color_before != color_state(fused, quantized), "Joint photo step skipped color");
}

void compare(const std::vector<float>& actual, const std::vector<float>& reference) {
    require(actual.size() == reference.size(), "LiDAR gradient size mismatch");
    for (size_t i = 0; i < reference.size(); ++i) {
        if (!(std::abs(actual[i] - reference[i]) <= 1e-6f + 1e-4f * std::abs(reference[i]))) {
            std::fprintf(stderr, "LiDAR mismatch at %zu: %.9g vs %.9g\n", i, actual[i], reference[i]);
            throw std::runtime_error("LiDAR loss, geometry Adam or pruning weight mismatch");
        }
    }
}

void flag(const char* name, bool enabled) {
#ifdef _WIN32
    _putenv_s(name, enabled ? "1" : "0");
#else
    setenv(name, enabled ? "1" : "0", 1);
#endif
}

int bench() {
    constexpr int n = 7000000;
    std::mt19937 rng(42);
    auto unit = [&]() { return float(rng() & 0xffffff) / 16777216.0f; };
    LidarTrainingView lidar;
    lidar.viewmat = {{{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}}};
    lidar.frame_points = 1200;
    for (int i = 0; i < 400; ++i)
        lidar.samples.push_back({256 * unit(), 256 * unit(), 2 + 6 * unit()});
    {
        std::vector<float3> xyz(n), scales(n, make_float3(-4.6f, -4.4f, -5.0f)), dc(n);
        std::vector<float4> q(n, make_float4(1, 0, 0, 0));
        std::vector<float> opacity(n, -1.5f);
        for (auto& v : xyz)
            v = make_float3(30 * unit() - 15, 30 * unit() - 15, 16 * unit() - 8);
        set_data_3dgs(n, view(xyz.data(), {n, 3}), view(q.data(), {n, 4}),
                      view(scales.data(), {n, 3}), view(opacity.data(), {n, 1}),
                      view(dc.data(), {n, 3}), view(nullptr, {n, 0, 3}), 0);
    }
    // Allocate max_weight.value to mirror training steps 1..27,500.
    engine().max_weight.value.resize(PoolSlot::EngMaxWeight, n);
    engine().max_weight.value.zero();
    engine().max_weight.step_scale = 1.0f;

    // Zero learning rates keep the same projected geometry for every timed pass.
    EngineStepConfig cfg{};
    cfg.optim.use_fused_proj_bwd_optim = true;
    cfg.optim.use_per_splat_bias_correction = true;
    cfg.optim.quantization_level = 1;
    cfg.optim.sh_value_bits = cfg.optim.non_sh_optim_bits = cfg.optim.image_bits = 16;
    cfg.optim.sh_optim_bits = 8;
    std::vector<double> ms[3];
    using Clock = std::chrono::steady_clock;
    for (int round = 0; round < 12; ++round) {
        for (int mode = 0; mode < 3; ++mode) {
            const int m = (mode + round) % 3;
            flag("SS_NO_LIDAR_SPARSE", m == 0);
            backend::device_synchronize();
            const auto start = Clock::now();
            for (int j = 0; j < 10; ++j) {
                if (m == 2) {
                    engine_accumulate_lidar_view(lidar, 0.25f, 1, "3dgs", true, cfg);
                    engine_clear_pending_lidar();
                } else {
                    engine_train_lidar_view(lidar, 0.25f, 1, "3dgs", true, cfg);
                }
            }
            backend::device_synchronize();
            if (round) ms[m].push_back(
                std::chrono::duration<double, std::milli>(Clock::now() - start).count() / 10);
        }
    }
    flag("SS_NO_LIDAR_SPARSE", false);
    for (auto& times : ms) std::sort(times.begin(), times.end());
    std::printf("LiDAR 7M median ms: legacy_dense %.3f, sparse_standalone %.3f, accumulate_only %.3f\n",
                ms[0][5], ms[1][5], ms[2][5]);
    engine_reset();
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "bench") return bench();
    for (bool fused : {false, true}) {
        for (bool quantized : {false, true}) {
            try {
                check(fused, quantized);
                std::printf("LiDAR/photo Adam: fused=%d quantized=%d PASS\n", fused, quantized);
            } catch (const std::exception& e) {
                std::fprintf(stderr, "LiDAR/photo Adam: fused=%d quantized=%d: %s\n", fused, quantized, e.what());
                return 1;
            }
        }
    }
    const bool dump = argc == 3 && std::string(argv[1]) == "dump";
    const bool cross = argc == 3 && std::string(argv[1]) == "compare";
    if (argc != 1 && !dump && !cross) return 2;
    std::fstream file;
    if (dump || cross) file.open(argv[2], std::ios::binary | (dump ? std::ios::out : std::ios::in));
    for (bool packed : {true, false}) {
        for (bool track : {false, true}) {
            LidarSnapshot sparse, separate, reference;
            flag("SS_NO_TILE_SKIP", false);
            flag("SS_NO_LIDAR_SPARSE", false);
            flag("SS_NO_LIDAR_FUSION", false);
            check(false, false, &sparse, 0, track, packed);
            require(!engine().fwd.raw_rgb.data_ptr(), "Expected depth-only LiDAR raster");
            flag("SS_NO_LIDAR_FUSION", true);
            check(false, false, &separate, 8, track, packed);
            compare(sparse.loss_and_moments, separate.loss_and_moments);
            flag("SS_NO_LIDAR_SPARSE", true);
            check(false, false, &reference, 8, track, packed);
            auto& values = sparse.loss_and_moments;
            compare(values, reference.loss_and_moments);
            if (!track) {
                LidarSnapshot dense;
                flag("SS_NO_TILE_SKIP", true);
                check(false, false, &dense, 8, false, packed);
                compare(values, dense.loss_and_moments);
            }
            if (dump || cross) {
                std::vector<float> other(values.size());
                const size_t bytes = values.size() * sizeof(float);
                if (dump) file.write(reinterpret_cast<const char*>(values.data()), bytes);
                else file.read(reinterpret_cast<char*>(other.data()), bytes);
                if (!file) return 2;
                if (cross) compare(values, other);
            }
            std::printf("LiDAR raster: packed=%d track=%d PASS\n", packed, track);
        }
    }
    engine_reset();
    return 0;
}
