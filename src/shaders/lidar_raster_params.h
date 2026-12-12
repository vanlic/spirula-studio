#pragma once

struct LidarRasterParams {
    int* pixels;
    int* offsets;
    int* ids;
    float* screen;
    float* depth;
    float* transmittance;
    int* last;
    float* grad_depth;
    float* grad_T;
    float* grad_screen;
    int* gaussian_ids;
    uint32_t* max_weight;
    int intersections;
    int count;
    float weight_scale;
    int packed;
    int* rows;
    int fused;
};
