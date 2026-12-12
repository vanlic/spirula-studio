#include "atomic_float.slang"
#include "shaders/lidar_raster_params.h"

#define lidar_exp exp
#define lidar_ballot(hit) WaveActiveBallot(hit).x
#define lidar_first(mask) firstbitlow(mask)
#define lidar_read WaveReadLaneAt
[ForceInline]
void lidar_mark(int* row, int value) {
    int prev;
    InterlockedExchange(row[0], value, prev);
}

[ForceInline]
void lidar_add(float* addr, float value) {
    if ((asuint(value) & 0x7f800000u) != 0x7f800000u) atomic_add_f32(addr, value);
}

#define lidar_max atomic_max_f32_nonneg
#include "shaders/lidar_raster.h"

[[vk::push_constant]] LidarRasterParams p;

[shader("compute")]
[numthreads(32, 1, 1)]
void lidar_raster_fwd(uint3 group : SV_GroupID, uint tid : SV_GroupThreadID) {
    uint width = min(32u, WaveGetLaneCount());
    if (tid >= width) return;
    lidar_ray(p, p.pixels[group.x], WaveGetLaneIndex(), width, false, false);
}

[shader("compute")]
[numthreads(32, 1, 1)]
void lidar_raster_track(uint3 group : SV_GroupID, uint tid : SV_GroupThreadID) {
    uint width = min(32u, WaveGetLaneCount());
    if (tid >= width) return;
    lidar_ray(p, int(group.x + 256 * group.y), WaveGetLaneIndex(), width, false, true);
}

[shader("compute")]
[numthreads(32, 1, 1)]
void lidar_raster_bwd(uint3 group : SV_GroupID, uint tid : SV_GroupThreadID) {
    uint width = min(32u, WaveGetLaneCount());
    if (tid >= width) return;
    lidar_ray(p, p.pixels[group.x], WaveGetLaneIndex(), width, true, false);
}
