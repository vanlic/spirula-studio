#pragma once

#define LIDAR_SCR_STRIDE 8
#define LIDAR_SCR_XY     0
#define LIDAR_SCR_DEPTH  2
#define LIDAR_SCR_CONIC  3
#define LIDAR_SCR_OPAC   6

#define LIDAR_PROJ_BLOCK 256
#define LIDAR_PROJ_WORDS 8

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
    int* hit_flags;
    int intersections;
    int count;
};
