#pragma once

#include "generated/slang.cuh"

inline __device__ float clamp_0(float x_0, float minBound_0, float maxBound_0)
{
    return (F32_min(((F32_max((x_0), (minBound_0)))), (maxBound_0)));
}

inline __device__ float lidar_point_loss(float3  sample_0, int size_0, float focal_0, float frame_weight_0, float * depth_0, float * transmittance_0, int4  * pixels_0, float4  * v_depth_0, float4  * v_T_0)
{
    int _S1 = size_0 - int(1);
    float _S2 = float(_S1);
    float x_1 = clamp_0(sample_0.x - 0.5f, 0.0f, _S2);
    float y_0 = clamp_0(sample_0.y - 0.5f, 0.0f, _S2);
    int x0_0 = int(x_1);
    int y0_0 = int(y_0);
    int _S3 = (I32_min((x0_0 + int(1)), (_S1)));
    float dx_0 = x_1 - float(x0_0);
    float dy_0 = y_0 - float(y0_0);
    int _S4 = y0_0 * size_0;
    int _S5 = (I32_min((y0_0 + int(1)), (_S1))) * size_0;
    *pixels_0 = make_int4 (_S4 + x0_0, _S4 + _S3, _S5 + x0_0, _S5 + _S3);
    float _S6 = 1.0f - dx_0;
    float _S7 = 1.0f - dy_0;
    float _S8 = _S6 * _S7;
    float _S9 = dx_0 * _S7;
    float _S10 = _S6 * dy_0;
    float _S11 = dx_0 * dy_0;
    int i_0 = *&(pixels_0->x);
    int _S12 = *&(pixels_0->x) % size_0;
    float _S13 = float(size_0) * 0.5f;
    float px_0 = (float(_S12) + 0.5f - _S13) / focal_0;
    int _S14 = i_0 / size_0;
    float py_0 = (float(_S14) + 0.5f - _S13) / focal_0;
    float4  axial_0;
    *&((&axial_0)->x) = 1.0f / (F32_sqrt((1.0f + px_0 * px_0 + py_0 * py_0)));
    float4  ray_0;
    *&((&ray_0)->x) = *(depth_0 + i_0);
    float * _S15 = transmittance_0 + i_0;
    float T_0 = *_S15;
    bool4  cumulative_0;
    *&((&cumulative_0)->x) = (*_S15) >= 0.00999999977648258f;
    float4  alpha_0;
    float log_residual_0;
    if(T_0 < 0.00999999977648258f)
    {
        log_residual_0 = 1.0f;
    }
    else
    {
        log_residual_0 = 1.0f - T_0;
    }
    *&((&alpha_0)->x) = log_residual_0;
    float _S16 = _S8 * log_residual_0 * *&((&axial_0)->x) * *&((&ray_0)->x);
    int i_1 = *&(pixels_0->y);
    int _S17 = *&(pixels_0->y) % size_0;
    float px_1 = (float(_S17) + 0.5f - _S13) / focal_0;
    int _S18 = i_1 / size_0;
    float py_1 = (float(_S18) + 0.5f - _S13) / focal_0;
    *&((&axial_0)->y) = 1.0f / (F32_sqrt((1.0f + px_1 * px_1 + py_1 * py_1)));
    *&((&ray_0)->y) = *(depth_0 + i_1);
    float * _S19 = transmittance_0 + i_1;
    float T_1 = *_S19;
    *&((&cumulative_0)->y) = (*_S19) >= 0.00999999977648258f;
    if(T_1 < 0.00999999977648258f)
    {
        log_residual_0 = 1.0f;
    }
    else
    {
        log_residual_0 = 1.0f - T_1;
    }
    *&((&alpha_0)->y) = log_residual_0;
    float prediction_0 = _S16 + _S9 * log_residual_0 * *&((&axial_0)->y) * *&((&ray_0)->y);
    int i_2 = *&(pixels_0->z);
    int _S20 = *&(pixels_0->z) % size_0;
    float px_2 = (float(_S20) + 0.5f - _S13) / focal_0;
    int _S21 = i_2 / size_0;
    float py_2 = (float(_S21) + 0.5f - _S13) / focal_0;
    *&((&axial_0)->z) = 1.0f / (F32_sqrt((1.0f + px_2 * px_2 + py_2 * py_2)));
    *&((&ray_0)->z) = *(depth_0 + i_2);
    float * _S22 = transmittance_0 + i_2;
    float T_2 = *_S22;
    *&((&cumulative_0)->z) = (*_S22) >= 0.00999999977648258f;
    if(T_2 < 0.00999999977648258f)
    {
        log_residual_0 = 1.0f;
    }
    else
    {
        log_residual_0 = 1.0f - T_2;
    }
    *&((&alpha_0)->z) = log_residual_0;
    float prediction_1 = prediction_0 + _S10 * log_residual_0 * *&((&axial_0)->z) * *&((&ray_0)->z);
    int i_3 = *&(pixels_0->w);
    int _S23 = *&(pixels_0->w) % size_0;
    float px_3 = (float(_S23) + 0.5f - _S13) / focal_0;
    int _S24 = i_3 / size_0;
    float py_3 = (float(_S24) + 0.5f - _S13) / focal_0;
    *&((&axial_0)->w) = 1.0f / (F32_sqrt((1.0f + px_3 * px_3 + py_3 * py_3)));
    *&((&ray_0)->w) = *(depth_0 + i_3);
    float * _S25 = transmittance_0 + i_3;
    float T_3 = *_S25;
    *&((&cumulative_0)->w) = (*_S25) >= 0.00999999977648258f;
    if(T_3 < 0.00999999977648258f)
    {
        log_residual_0 = 1.0f;
    }
    else
    {
        log_residual_0 = 1.0f - T_3;
    }
    *&((&alpha_0)->w) = log_residual_0;
    float prediction_2 = prediction_1 + _S11 * log_residual_0 * *&((&axial_0)->w) * *&((&ray_0)->w);
    float _S26 = sample_0.z;
    float err_0 = prediction_2 - _S26;
    float weight_0 = frame_weight_0 / (1.0f - 0.40000000596046448f * _S26 + 0.10000000149011612f * _S26 * _S26);
    float residual_0 = 10.0f * (F32_abs((err_0)));
    float _S27 = 1.0f + residual_0;
    float _S28 = weight_0 * (float(err_0 > 0.0f) - float(err_0 < 0.0f)) / _S27;
    float derivative_0 = _S28 * _S8 * *&((&axial_0)->x);
    if(*&((&cumulative_0)->x))
    {
        log_residual_0 = 1.0f - *(transmittance_0 + *&(pixels_0->x));
    }
    else
    {
        log_residual_0 = 1.0f;
    }
    *&(v_depth_0->x) = derivative_0 * log_residual_0;
    if(*&((&cumulative_0)->x))
    {
        log_residual_0 = - derivative_0 * *&((&ray_0)->x);
    }
    else
    {
        log_residual_0 = 0.0f;
    }
    *&(v_T_0->x) = log_residual_0;
    float derivative_1 = _S28 * _S9 * *&((&axial_0)->y);
    if(*&((&cumulative_0)->y))
    {
        log_residual_0 = 1.0f - *(transmittance_0 + *&(pixels_0->y));
    }
    else
    {
        log_residual_0 = 1.0f;
    }
    *&(v_depth_0->y) = derivative_1 * log_residual_0;
    if(*&((&cumulative_0)->y))
    {
        log_residual_0 = - derivative_1 * *&((&ray_0)->y);
    }
    else
    {
        log_residual_0 = 0.0f;
    }
    *&(v_T_0->y) = log_residual_0;
    float derivative_2 = _S28 * _S10 * *&((&axial_0)->z);
    if(*&((&cumulative_0)->z))
    {
        log_residual_0 = 1.0f - *(transmittance_0 + *&(pixels_0->z));
    }
    else
    {
        log_residual_0 = 1.0f;
    }
    *&(v_depth_0->z) = derivative_2 * log_residual_0;
    if(*&((&cumulative_0)->z))
    {
        log_residual_0 = - derivative_2 * *&((&ray_0)->z);
    }
    else
    {
        log_residual_0 = 0.0f;
    }
    *&(v_T_0->z) = log_residual_0;
    float derivative_3 = _S28 * _S11 * *&((&axial_0)->w);
    if(*&((&cumulative_0)->w))
    {
        log_residual_0 = 1.0f - *(transmittance_0 + *&(pixels_0->w));
    }
    else
    {
        log_residual_0 = 1.0f;
    }
    *&(v_depth_0->w) = derivative_3 * log_residual_0;
    if(*&((&cumulative_0)->w))
    {
        log_residual_0 = - derivative_3 * *&((&ray_0)->w);
    }
    else
    {
        log_residual_0 = 0.0f;
    }
    *&(v_T_0->w) = log_residual_0;
    if(_S27 == 1.0f)
    {
        log_residual_0 = residual_0;
    }
    else
    {
        log_residual_0 = (F32_log((_S27))) * (residual_0 / (_S27 - 1.0f));
    }
    return 0.10000000149011612f * weight_0 * log_residual_0;
}

