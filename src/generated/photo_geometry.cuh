#pragma once

#include "generated/slang.cuh"

inline __device__ float clamp_0(float x_0, float minBound_0, float maxBound_0)
{
    return (F32_min(((F32_max((x_0), (minBound_0)))), (maxBound_0)));
}

inline __device__ float photo_transmittance_sign(float center_0, float neighbor_0)
{
    return float(center_0 > neighbor_0) - float(center_0 < neighbor_0);
}

inline __device__ float2  photo_geometry_gradient(float expected_depth_0, float median_depth_0, float transmittance_0, float depth_weight_0, float binary_weight_0, float smooth_weight_0, float neighbor_sign_sum_0)
{
    float v_transmittance_0 = binary_weight_0 * (0.5f - transmittance_0) + smooth_weight_0 * neighbor_sign_sum_0;
    bool _S1;
    if(depth_weight_0 != 0.0f)
    {
        _S1 = median_depth_0 > 0.0f;
    }
    else
    {
        _S1 = false;
    }
    if(_S1)
    {
        _S1 = transmittance_0 < 0.10000000149011612f;
    }
    else
    {
        _S1 = false;
    }
    float v_depth_0;
    float v_transmittance_1;
    if(_S1)
    {
        float opacity_0 = 1.0f - transmittance_0;
        float v_accumulated_0 = depth_weight_0 * (1.0f - 10.0f * transmittance_0) * clamp_0(10.0f * (opacity_0 * (expected_depth_0 - median_depth_0)), -1.0f, 1.0f);
        float v_transmittance_2 = v_transmittance_0 - expected_depth_0 * v_accumulated_0;
        v_depth_0 = opacity_0 * v_accumulated_0;
        v_transmittance_1 = v_transmittance_2;
    }
    else
    {
        v_depth_0 = 0.0f;
        v_transmittance_1 = v_transmittance_0;
    }
    return make_float2 (v_depth_0, v_transmittance_1);
}
