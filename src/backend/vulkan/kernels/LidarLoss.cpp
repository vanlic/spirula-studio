#include "backend/vulkan/kernels/KernelCommon.h"
#include "kernels/loss/LidarLoss.cuh"

void lidar_loss_forward_backward(const float* samples, uint32_t count, int size, float focal,
                                  float frame_weight, const float* depth, const float* T,
                                  float* grad_depth, float* grad_T, float* loss) {
    struct Params {
        uint64_t samples, depth, T, grad_depth, grad_T, loss;
        uint32_t count;
        int32_t size;
        float focal, frame_weight;
        uint32_t groups_per_row;
    } params{(uint64_t)samples, (uint64_t)depth, (uint64_t)T,
             (uint64_t)grad_depth, (uint64_t)grad_T, (uint64_t)loss,
             count, size, focal, frame_weight, 0};
    const size_t bytes = size_t(size) * size * sizeof(float);
    backend::memset_async(grad_depth, 0, bytes, backend::kDefaultStream);
    backend::memset_async(grad_T, 0, bytes, backend::kDefaultStream);
    backend::memset_async(loss, 0, sizeof(float), backend::kDefaultStream);
    vkk::dispatch_flat("lidar_loss.lidar_loss", {}, count, 128,
                       &params, sizeof(params), &params.groups_per_row);
}
