#include "backend/vulkan/kernels/KernelCommon.h"
#include "kernels/raster/LidarRaster.cuh"

void lidar_raster_forward(LidarRasterParams p) {
    bool track = p.max_weight != nullptr;
    vkk::dispatch_budgeted(track ? "lidar_raster.lidar_raster_track" : "lidar_raster.lidar_raster_fwd", {},
                           track ? 256 : p.count, track ? 256 : 1, 1,
                           &p, sizeof(p), p.intersections);
}

void lidar_raster_backward(LidarRasterParams p) {
    vkk::dispatch_budgeted("lidar_raster.lidar_raster_bwd", {}, p.count, 1, 1,
                           &p, sizeof(p), p.intersections);
}
