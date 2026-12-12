#pragma once

#include <array>
#include <cstdint>
#include "core/Tensor.h"
#include "shaders/lidar_raster_params.h"


/* == AUTO HEADER GENERATOR - DO NOT EDIT THIS LINE OR ANYTHING BELOW THIS LINE == */



int32_t lidar_project_forward(
    int64_t num_splats, bool antialiased,
    DeviceVector<float3> means, DeviceVector<float4> quats,
    DeviceVector<float3> scales, DeviceVector<float> opacities,
    const std::array<float, 12>& viewmat, float focal, int size,
    const std::array<uint32_t, 32>& active_rows,
    DeviceVector<uint32_t>& vis_bits, DeviceVector<int32_t>& gaussian_ids,
    DeviceTensor2D<uint2>& aabb, DeviceVector<float>& depths,
    DeviceVector<float>& screen
);


void lidar_raster_forward(LidarRasterParams p);


void lidar_raster_backward(LidarRasterParams p);


void lidar_project_backward_compact(
    int64_t num_splats, int32_t nnz, bool antialiased,
    DeviceVector<float3> means, DeviceVector<float4> quats,
    DeviceVector<float3> scales, DeviceVector<float> opacities,
    const std::array<float, 12>& viewmat, float focal, int size,
    DeviceVector<int32_t> gaussian_ids, DeviceVector<float> grad_screen,
    DeviceVector<int32_t> hit_flags,
    DeviceVector<uint32_t>& hit_bits, DeviceVector<int32_t>& hit_block_counts,
    DeviceVector<int32_t>& hit_block_scan, DeviceVector<float>& hit_grads
);
