#include "kernels/loss/LidarLoss.cuh"

#include "core/Common.cuh"
#include "generated/slang.cuh"

#include <cooperative_groups.h>
#include <cooperative_groups/reduce.h>

namespace cg = cooperative_groups;

namespace SlangLidarLoss {
#include "generated/set_namespace.cuh"
#include "generated/lidar_loss.cuh"
}

namespace {

__global__ void lidar_loss_kernel(const float* samples, uint32_t count, int size, float focal,
                                  float frame_weight, const float* depth, const float* T,
                                  float* grad_depth, float* grad_T, float* loss) {
    auto warp = cg::tiled_partition<32>(cg::this_thread_block());
    uint32_t i = blockIdx.x * blockDim.x + threadIdx.x;
    float value = 0.0f;
    if (i < count) {
        int4 pixels;
        float4 v_depth, v_T;
        const float* p = samples + 3ull * i;
        value = SlangLidarLoss::lidar_point_loss(make_float3(p[0], p[1], p[2]), size, focal,
            frame_weight, const_cast<float*>(depth), const_cast<float*>(T), &pixels, &v_depth, &v_T);
        #pragma unroll
        for (int j = 0; j < 4; ++j) {
            int pixel = _slang_vector_get_element(pixels, j);
            float d = _slang_vector_get_element(v_depth, j);
            float t = _slang_vector_get_element(v_T, j);
            if (d != 0.0f) atomicAdd(grad_depth + pixel, d);
            if (t != 0.0f) atomicAdd(grad_T + pixel, t);
        }
    }
    float sum = cg::reduce(warp, value, cg::plus<float>());
    if (warp.thread_rank() == 0 && sum != 0.0f) atomicAdd(loss, sum);
}

}  // namespace

/*[AutoHeaderGeneratorExport]*/
void lidar_loss_forward_backward(const float* samples, uint32_t count, int size, float focal,
                                  float frame_weight, const float* depth, const float* T,
                                  float* grad_depth, float* grad_T, float* loss) {
    const size_t bytes = size_t(size) * size * sizeof(float);
    backend::memset_async(grad_depth, 0, bytes, backend::kDefaultStream);
    backend::memset_async(grad_T, 0, bytes, backend::kDefaultStream);
    backend::memset_async(loss, 0, sizeof(float), backend::kDefaultStream);
    if (count != 0)
        lidar_loss_kernel<<<_LAUNCH_ARGS_1D(uint64_t(count), 128)>>>(samples, count, size, focal,
            frame_weight, depth, T, grad_depth, grad_T, loss);
}
