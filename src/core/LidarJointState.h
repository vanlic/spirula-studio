#pragma once

#include <cstdint>

struct LidarOptim {
    bool shape_bias = false;
    bool geometry_only = false;
    const uint32_t* vis_bits = nullptr;
    const uint32_t* hit_bits = nullptr;
    const int32_t* hit_block_scan = nullptr;
    const float* hit_grads = nullptr;
};
