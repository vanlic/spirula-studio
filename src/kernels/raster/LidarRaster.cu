#include "kernels/raster/LidarRaster.cuh"
#include "core/Common.cuh"

namespace {
#define lidar_exp __expf
#define lidar_ballot(hit) __ballot_sync(0xffffffffu, hit)
#define lidar_first(mask) (__ffs(mask) - 1)
#define lidar_read(value, lane) __shfl_sync(0xffffffffu, value, lane)
#define lidar_add atomicAddFVec
#define lidar_mark atomicExch
#define lidar_max(addr, value) atomicMax(addr, __float_as_uint(value))
#include "shaders/lidar_raster.h"

template<bool Backward>
__global__ void lidar_raster_kernel(LidarRasterParams p) {
    int i = blockIdx.x * 4 + threadIdx.x / 32;
    if (i >= p.count) return;
    bool track = !Backward && p.max_weight != nullptr;
    lidar_ray(p, track ? i : p.pixels[i], threadIdx.x % 32, 32, Backward, track);
}
}

/*[AutoHeaderGeneratorExport]*/
void lidar_raster_forward(LidarRasterParams p) {
    lidar_raster_kernel<false><<<(p.count + 3) / 4, 128>>>(p);
}

/*[AutoHeaderGeneratorExport]*/
void lidar_raster_backward(LidarRasterParams p) {
    lidar_raster_kernel<true><<<(p.count + 3) / 4, 128>>>(p);
}
