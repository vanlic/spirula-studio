#include "engine/Engine.h"
#include "engine/EngineState.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace {
constexpr int B = 2, H = 35, W = 41;

void require(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}

TorchTensorView tensor(const void* data, uint32_t elem, std::vector<int64_t> shape) {
    return {(uint64_t)data, elem, std::move(shape)};
}

template<class T>
std::vector<T> read(const void* data, size_t count) {
    std::vector<T> values(count);
    backend::memcpy_sync(values.data(), data, count * sizeof(T), backend::MemcpyKind::DeviceToHost);
    return values;
}

void seed() {
    const float means[] = {0, 0, 3, 0.2f, -0.15f, 3.8f};
    const float quats[] = {1, 0, 0, 0, 1, 0, 0, 0};
    const float scales[] = {-1.6f, -1.8f, -2, -1.5f, -2, -1.9f};
    const float opacity[] = {1, 0};
    const float colors[] = {.2f, .5f, .8f, .8f, .2f, .6f};
    set_data_3dgs(2, tensor(means, 4, {2, 3}), tensor(quats, 4, {2, 4}),
                  tensor(scales, 4, {2, 3}), tensor(opacity, 4, {2, 1}),
                  tensor(colors, 4, {2, 3}), tensor(nullptr, 4, {2, 0, 3}), 0);
}

void check_steps() {
    const float matrices[] = {
        1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1,
        1, 0, 0, .08f, 0, 1, 0, -.06f, 0, 0, 1, 0, 0, 0, 0, 1,
    };
    const float intr[] = {37, 36, 20.1f, 16.2f, 38, 37, 18.4f, 17.9f};
    const float distortion[B * kCameraDistortionParams] = {};
    std::vector<uint8_t> rgb(B * H * W * 3), mask(B * H * W);
    std::vector<float> depth(B * H * W), normal(B * H * W * 3);
    for (int i = 0; i < B * H * W; ++i) {
        rgb[3 * i] = (uint8_t)(i % 251);
        rgb[3 * i + 1] = (uint8_t)((i / 7) % 251);
        rgb[3 * i + 2] = (uint8_t)((i / 13) % 251);
        mask[i] = (i % 7 != 0);
        depth[i] = 2 + i * .001f;
        normal[3 * i] = i * .0001f;
        normal[3 * i + 1] = -.2f;
        normal[3 * i + 2] = -.9f;
    }

    EngineStepConfig cfg;
    cfg.loss.weights[(int)LossWeightIndex::RgbSupL1] = 1.0f;
    cfg.loss.weights[(int)LossWeightIndex::AlphaSup] = 0.1f;
    cfg.loss.w_ssim = 0.2f;
    cfg.loss.input_depth_is_ray_depth = true;
    cfg.optim.sh_value_bits = 32;
    cfg.densify.refine_start_iter = 1000;
    cfg.densify.refine_every = 1000;
    cfg.densify.max_world_size = std::numeric_limits<float>::infinity();
    cfg.densify.max_screen_size = std::numeric_limits<float>::infinity();

    const int32_t camera_indices[] = {0, 1};
    auto train = [&](int step, const TorchTensorView& target_depth, const char* primitive = "3dgut") {
        const auto losses = engine_train_step(
            step, 10, primitive, 0, true, W, H, "PINHOLE", "NONE",
            tensor(matrices, 4, {B, 4, 4}), tensor(intr, 4, {B, 4}),
            tensor(distortion, 4, {B, kCameraDistortionParams}), tensor(rgb.data(), 1, {B, H, W, 3}),
            target_depth, tensor(normal.data(), 4, {B, H, W, 3}),
            tensor(mask.data(), 1, {B, H, W, 1}), tensor(camera_indices, 4, {B, 1}), cfg);
        require(!losses.empty(), "training returned no losses");
        for (const auto& [name, loss] : losses) require(std::isfinite(loss), name.c_str());
    };

    auto& e = engine();
    const auto depth_view = tensor(depth.data(), 4, {B, H, W, 1});
    train(1, depth_view);
    auto full = read<float>(e.fwd.raw_rgb.data_ptr(), B * H * W * 3);
    float peak = 0;
    for (float x : full) peak = std::max(peak, x);
    require(peak > 0.05f, "full-resolution render is empty");

    cfg.strided_pixel_sampling = true;
    std::vector<int> coverage(B * H * W);
    for (int step = 2; step < 6; ++step) {
        train(step, depth_view);
        const int ox = step % 2, oy = step / 2 % 2;
        const int w = (W + 1 - ox) / 2, h = (H + 1 - oy) / 2;
        const size_t pixels = B * h * w;
        require(e.camera.width == w && e.camera.height == h, "incorrect compact dimensions");
        require(engine_get_render_rgb_shape() == std::make_tuple(int64_t(B), int64_t(h), int64_t(w), int64_t(3)),
                "raster output is not compact");
        const auto sampled_rgb = read<uint8_t>((const void*)std::get<0>(e.gt.rgb), pixels * 3);
        const auto sampled_mask = read<uint8_t>(e.gt.alpha.data_ptr(), pixels);
        const auto sampled_depth = read<float>(e.gt.depth.data_ptr(), pixels);
        const auto sampled_normal = read<float>(e.gt.normal.data_ptr(), pixels * 3);
        const auto rendered = read<float>(e.fwd.raw_rgb.data_ptr(), pixels * 3);
        for (int b = 0; b < B; ++b) {
            for (int y = 0; y < h; ++y) {
                for (int x = 0; x < w; ++x) {
                    const int src = (b * H + 2 * y + oy) * W + 2 * x + ox;
                    const int dst = (b * h + y) * w + x;
                    ++coverage[src];
                    require(sampled_mask[dst] == mask[src], "mask phase mismatch");
                    require(sampled_depth[dst] == depth[src], "depth phase mismatch");
                    for (int c = 0; c < 3; ++c) {
                        require(sampled_rgb[3 * dst + c] == rgb[3 * src + c], "RGB phase mismatch");
                        require(sampled_normal[3 * dst + c] == normal[3 * src + c], "normal phase mismatch");
                        require(std::abs(rendered[3 * dst + c] - full[3 * src + c]) < 2e-4f,
                                "ray-evaluated render differs from corresponding source pixel");
                    }
                }
            }
        }
    }
    for (int visits : coverage) require(visits == 1, "phase cycle missed or duplicated a source pixel");

    train(6, tensor(depth.data(), 4, {B, H - 1, W, 1}));
    require(e.camera.width == W && e.camera.height == H, "misaligned depth should use the full grid");
    cfg.strided_pixel_sampling = false;
    train(7, depth_view);
    require(e.camera.width == W && e.camera.height == H, "disabled sampling retained the compact grid");

    CalibWarpConfig calib;
    calib.grid = 3;
    calib.start_step = 0;
    engine_init_calib_warp(B, calib);
    cfg.strided_pixel_sampling = true;
    cfg.optim.split_batch = true;
    cfg.loss.weights[(int)LossWeightIndex::AlphaSup] = 0.0f;
    train(8, depth_view, "3dgs");
    require(e.calib_warp.active_this_step, "calibration skipped the sampled grid");
    require(e.camera.num == 1 && e.camera.width == (W + 1) / 2 && e.camera.height == (H + 1) / 2,
            "split training did not rasterize the compact grid");
}
}  // namespace

int main() {
    try {
        seed();
        check_steps();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
    std::puts("strided_pixel_sampling passed");
}
