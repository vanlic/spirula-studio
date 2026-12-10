#pragma once

#include <cstdint>


/* == AUTO HEADER GENERATOR - DO NOT EDIT THIS LINE OR ANYTHING BELOW THIS LINE == */



void lidar_loss_forward_backward(const float* samples, uint32_t count, int size, float focal,
                                  float frame_weight, const float* depth, const float* T,
                                  float* grad_depth, float* grad_T, float* loss);
