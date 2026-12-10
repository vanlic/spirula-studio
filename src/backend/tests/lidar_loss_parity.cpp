#include "core/Tensor.h"
#include "kernels/loss/LidarLoss.cuh"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <random>
#include <vector>

namespace {

constexpr int size = 256;
constexpr int pixels = size * size;
constexpr float focal = 73.900834f;
using Sample = std::array<float, 3>;
using backend::MemcpyKind;
using backend::kDefaultStream;

struct Fixture {
    std::vector<float> depth = std::vector<float>(pixels);
    std::vector<float> T = std::vector<float>(pixels);
    std::vector<Sample> samples;
    float weight;

    explicit Fixture(int count) : weight(0.25f / (count + 37)) {
        std::mt19937 rng(221);
        auto unit = [&] { return float(rng() >> 8) / 16777216.0f; };
        for (int i = 0; i < pixels; ++i) {
            depth[i] = 0.25f + 15.0f * unit();
            T[i] = i % 4 == 0 ? 0.009f : i % 4 == 1 ? 0.010f : unit();
        }
        for (int i = 0; i < count; ++i) {
            float u = unit() * size, v = unit() * size;
            if (i % 3 == 0) {
                u = 113.0f + 4.0f * unit();
                v = 71.0f + 4.0f * unit();
            }
            samples.push_back({u, v, 0.06f + 18.0f * unit()});
        }
        if (count >= 5) {
            samples[0] = {0.0f, size - 0.01f, 4.0f};
            samples[1] = {size - 0.01f, 0.0f, 2.0f};
            samples[2] = {size - 0.01f, size - 0.01f, 6.0f};
            samples[3] = {0.0f, 0.0f, 1.0f};
            samples[4] = {0.0f, 0.0f, 10.0f};
        }
    }
};

struct Result {
    std::vector<float> depth = std::vector<float>(pixels);
    std::vector<float> T = std::vector<float>(pixels);
    float loss = 0.0f;
};

Result cpu_loss(const Fixture& input, const std::vector<float>& depth, const std::vector<float>& T) {
    Result result;
    std::vector<float> axial(pixels);
    for (int i = 0; i < pixels; ++i) {
        const float x = (i % size + 0.5f - size * 0.5f) / focal;
        const float y = (i / size + 0.5f - size * 0.5f) / focal;
        axial[i] = 1.0f / std::sqrt(1 + x * x + y * y);
    }
    double loss = 0.0;
    for (const auto& p : input.samples) {
        const float x = std::clamp(p[0] - 0.5f, 0.0f, float(size - 1));
        const float y = std::clamp(p[1] - 0.5f, 0.0f, float(size - 1));
        const int x0 = int(x), y0 = int(y);
        const int x1 = std::min(x0 + 1, size - 1), y1 = std::min(y0 + 1, size - 1);
        const float dx = x - x0, dy = y - y0;
        const int pixel[] = {y0 * size + x0, y0 * size + x1, y1 * size + x0, y1 * size + x1};
        const float mix[] = {(1 - dx) * (1 - dy), dx * (1 - dy), (1 - dx) * dy, dx * dy};
        float prediction = 0.0f;
        for (int j = 0; j < 4; ++j) {
            const int i = pixel[j];
            const float alpha = T[i] < 0.01f ? 1.0f : 1.0f - T[i];
            prediction += mix[j] * alpha * axial[i] * depth[i];
        }
        const float err = prediction - p[2];
        const float w = input.weight / (1.0f - 0.4f * p[2] + 0.1f * p[2] * p[2]);
        loss += 0.1f * w * std::log1p(10.0f * std::abs(err));
        const float g = w * float((err > 0) - (err < 0)) / (1 + 10 * std::abs(err));
        for (int j = 0; j < 4; ++j) {
            const int i = pixel[j];
            const float derivative = g * mix[j] * axial[i];
            const bool cumulative = T[i] >= 0.01f;
            result.depth[i] += derivative * (cumulative ? 1.0f - T[i] : 1.0f);
            if (cumulative) result.T[i] -= derivative * depth[i];
        }
    }
    result.loss = float(loss);
    return result;
}

struct Buffer {
    explicit Buffer(size_t count) : ptr(static_cast<float*>(backend::device_malloc(count * sizeof(float)))) {}
    ~Buffer() { backend::device_free(ptr); }
    Buffer(const Buffer&) = delete;
    Buffer& operator=(const Buffer&) = delete;
    float* ptr;
};

struct DeviceFixture {
    const Fixture& input;
    Buffer depth{pixels}, T{pixels}, v_depth{pixels}, v_T{pixels}, v_rgb{3 * pixels}, loss{1};
    Buffer samples;
    AsyncReadout<float> readout{1};

    explicit DeviceFixture(const Fixture& input)
        : input(input), samples(std::max(size_t(1), 3 * input.samples.size())) {
        backend::memcpy_sync(depth.ptr, input.depth.data(), pixels * sizeof(float), MemcpyKind::HostToDevice);
        backend::memcpy_sync(T.ptr, input.T.data(), pixels * sizeof(float), MemcpyKind::HostToDevice);
    }

    float run_gpu() {
        backend::memcpy_async(samples.ptr, input.samples.data(), input.samples.size() * sizeof(Sample),
                              MemcpyKind::HostToDevice, kDefaultStream);
        backend::memset_async(v_rgb.ptr, 0, 3 * pixels * sizeof(float), kDefaultStream);
        lidar_loss_forward_backward(samples.ptr, uint32_t(input.samples.size()), size, focal,
            input.weight, depth.ptr, T.ptr, v_depth.ptr, v_T.ptr, loss.ptr);
        readout.issue(loss.ptr);
        return *readout.read_previous();
    }

    float run_cpu() {
        std::vector<float> ray(pixels), transmittance(pixels), rgb(3 * pixels);
        backend::memcpy_sync(ray.data(), depth.ptr, pixels * sizeof(float), MemcpyKind::DeviceToHost);
        backend::memcpy_sync(transmittance.data(), T.ptr, pixels * sizeof(float), MemcpyKind::DeviceToHost);
        const auto result = cpu_loss(input, ray, transmittance);
        backend::memcpy_sync(v_rgb.ptr, rgb.data(), 3 * pixels * sizeof(float), MemcpyKind::HostToDevice);
        backend::memcpy_sync(v_depth.ptr, result.depth.data(), pixels * sizeof(float), MemcpyKind::HostToDevice);
        backend::memcpy_sync(v_T.ptr, result.T.data(), pixels * sizeof(float), MemcpyKind::HostToDevice);
        return result.loss;
    }

    Result read() {
        Result result;
        result.loss = run_gpu();
        backend::memcpy_sync(result.depth.data(), v_depth.ptr, pixels * sizeof(float), MemcpyKind::DeviceToHost);
        backend::memcpy_sync(result.T.data(), v_T.ptr, pixels * sizeof(float), MemcpyKind::DeviceToHost);
        return result;
    }
};

bool compare(const char* label, int count, const Result& got, const Result& expected) {
    float error[3] = {};
    int bad = 0;
    auto check = [&](int channel, float actual, float reference) {
        const float diff = std::abs(actual - reference);
        error[channel] = std::max(error[channel], diff);
        if (!(diff <= 1e-7f + 5e-5f * std::abs(reference))) ++bad;
    };
    check(0, got.loss, expected.loss);
    for (int i = 0; i < pixels; ++i) {
        check(1, got.depth[i], expected.depth[i]);
        check(2, got.T[i], expected.T[i]);
    }
    std::printf("%s %d points: max abs loss %.3g, depth %.3g, T %.3g (%d failures)\n",
                label, count, error[0], error[1], error[2], bad);
    return bad == 0;
}

int bench() {
    constexpr int iterations = 300;
    using Clock = std::chrono::steady_clock;
    for (int count : {256, 4096, 16384}) {
        Fixture fixture(count);
        DeviceFixture device(fixture);
        auto measure = [&](auto run) {
            for (int i = 0; i < 20; ++i) run();
            backend::device_synchronize();
            auto start = Clock::now();
            for (int i = 0; i < iterations; ++i) run();
            backend::device_synchronize();
            return std::chrono::duration<double, std::micro>(Clock::now() - start).count() / iterations;
        };
        std::array<double, 3> cpu, gpu;
        for (size_t i = 0; i < cpu.size(); ++i) {
            cpu[i] = measure([&] { device.run_cpu(); });
            gpu[i] = measure([&] { device.run_gpu(); });
        }
        std::sort(cpu.begin(), cpu.end());
        std::sort(gpu.begin(), gpu.end());
        std::printf("%d points: CPU %.1f us, GPU %.1f us, %.2fx\n",
                    count, cpu[1], gpu[1], cpu[1] / gpu[1]);
    }
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::strcmp(argv[1], "bench") == 0) return bench();
    const bool dump = argc == 3 && std::strcmp(argv[1], "dump") == 0;
    const bool cross_check = argc == 3 && std::strcmp(argv[1], "compare") == 0;
    if (argc != 1 && !dump && !cross_check) return 2;
    std::fstream file;
    if (dump || cross_check) {
        file.open(argv[2], std::ios::binary | (dump ? std::ios::out : std::ios::in));
        if (!file) return 2;
    }
    bool ok = true;
    for (int count : {0, 5, 257, 16384}) {
        Fixture fixture(count);
        DeviceFixture device(fixture);
        auto result = device.read();
        ok &= compare("CPU reference", count, result, cpu_loss(fixture, fixture.depth, fixture.T));
        if (dump || cross_check) {
            Result reference;
            auto transfer = [&](float* data, size_t n) {
                if (dump) file.write(reinterpret_cast<const char*>(data), n * sizeof(float));
                else file.read(reinterpret_cast<char*>(data), n * sizeof(float));
            };
            auto& payload = dump ? result : reference;
            transfer(&payload.loss, 1);
            transfer(payload.depth.data(), pixels);
            transfer(payload.T.data(), pixels);
            if (!file) return 2;
            if (cross_check) ok &= compare("Backend reference", count, result, reference);
        }
    }
    return ok ? 0 : 1;
}
