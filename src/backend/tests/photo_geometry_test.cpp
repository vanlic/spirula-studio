#include "config/TrainConfig.h"
#include "kernels/pixelwise/PixelWise.cuh"

#include <array>
#include <cmath>
#include <cstdio>

namespace {

template<class T, size_t N>
DeviceTensor3D<T> upload(const char* key, const std::array<T, N>& values, int b, int h, int w) {
    DeviceTensor3D<T> buffer;
    buffer.resize_dynamic(VramCategory::Other, key, b, h, w);
    backend::memcpy_sync(buffer.data_ptr(), values.data(), N * sizeof(T),
                         backend::MemcpyKind::HostToDevice);
    return buffer;
}

template<size_t N>
bool check(const DeviceTensor3D<float>& buffer, const std::array<float, N>& expected) {
    std::array<float, N> values{};
    backend::memcpy_sync(values.data(), buffer.data_ptr(), N * sizeof(float),
                         backend::MemcpyKind::DeviceToHost);
    for (size_t i = 0; i < N; ++i) {
        if (std::abs(values[i] - expected[i]) <= 3e-6f) continue;
        std::fprintf(stderr, "Pixel %zu: expected %.8g, got %.8g\n",
                     i, expected[i], values[i]);
        return false;
    }
    return true;
}

bool check_gradients() {
    const auto depth = upload("test.depth", std::array{2.1f, 1.0f, 2.0f, 3.0f, 1.0f, 1.0f}, 1, 1, 6);
    const auto median = upload("test.median", std::array{2.0f, 2.0f, 0.0f, 2.0f, 2.0f, 2.0f}, 1, 1, 6);
    const auto t = upload("test.t", std::array{0.05f, 0.0f, 0.06f, 0.1f, 0.7f, 0.8f}, 1, 1, 6);
    const auto mask = upload("test.mask", std::array{true, true, false}, 1, 1, 3);
    const auto vd = upload("test.vd", std::array{1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f}, 1, 1, 6);
    const auto vt = upload("test.vt", std::array{2.0f, 2.0f, 2.0f, 2.0f, 2.0f, 2.0f}, 1, 1, 6);
    photo_geometry_grad_add(depth, median, t, mask, {18.0f, 3.6f, 1.8f}, vd, vt);
    return check(vd, std::array{1.45125f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f}) &&
           check(vt, std::array{1.1925f, 2.9f, 2.088f, 2.08f, 2.0f, 2.0f});
}

bool check_vertical_and_batch_edges() {
    const auto t = upload("test.t", std::array{0.2f, 0.4f, 0.9f, 0.8f}, 2, 2, 1);
    const auto vt = upload("test.vt", std::array{0.0f, 0.0f, 0.0f, 0.0f}, 2, 2, 1);
    photo_geometry_grad_add({}, {}, t, {}, {0.0f, 0.0f, 12.0f}, {}, vt);
    return check(vt, std::array{-1.0f, 1.0f, 1.0f, -1.0f});
}

bool check_preset() {
    TrainConfig general, geometry;
    if (!train_apply_preset(general, "3dgs") ||
        !train_apply_preset(geometry, "photo-geometry"))
        return false;
    if (geometry.depth_median_huber_weight != 0.01f ||
        geometry.transmittance_binary_weight != 0.2f ||
        geometry.transmittance_smooth_weight != 0.1f)
        return false;
    geometry.depth_median_huber_weight = 0.0f;
    geometry.transmittance_binary_weight = 0.0f;
    geometry.transmittance_smooth_weight = 0.0f;
#define SS_CHECK_FIELD(type, field, def, section, tier, choices) \
    if (general.field != geometry.field) { \
        std::fprintf(stderr, "Unexpected preset override: %s\n", #field); \
        return false; \
    }
    SS_CONFIG_FIELDS(SS_CHECK_FIELD)
#undef SS_CHECK_FIELD
    return true;
}

}  // namespace

int main() {
    if (!check_preset() || !check_gradients() || !check_vertical_and_batch_edges()) return 1;
    std::puts("Photo geometry: PASS");
}
