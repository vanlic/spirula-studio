#include "engine/Engine.h"
#include "engine/EngineState.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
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

void check(bool fused, bool quantized, LidarSnapshot* snapshot = nullptr) {
    engine_reset();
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
        lidar.samples = {{128.0f, 128.0f, 2.8f}, {0.1f, 255.9f, 3.0f}};
        auto& output = snapshot->loss_and_moments;
        output.push_back(engine_train_lidar_view(lidar, 0.25f, 0, "3dgs", true, cfg));
        snapshot->intersections = engine().isect_last_count;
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
}

}  // namespace

int main() {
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
    LidarSnapshot masked, dense;
    for (bool skip : {true, false}) {
#ifdef _WIN32
        _putenv_s("SS_NO_TILE_SKIP", skip ? "0" : "1");
#else
        setenv("SS_NO_TILE_SKIP", skip ? "0" : "1", 1);
#endif
        check(false, false, skip ? &masked : &dense);
    }
    require(masked.intersections > 0 && masked.intersections < dense.intersections,
            "LiDAR mask did not cull intersections");
    const auto& reference = dense.loss_and_moments;
    require(masked.loss_and_moments.size() == reference.size(), "LiDAR gradient size mismatch");
    for (size_t i = 0; i < reference.size(); ++i)
        require(std::abs(masked.loss_and_moments[i] - reference[i]) <= 1e-6f + 1e-4f * std::abs(reference[i]),
                "Masked LiDAR loss or geometry Adam moment differs from dense rendering");
    engine_reset();
    return 0;
}
