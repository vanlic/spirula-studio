// Lightweight LiDAR pinhole projection forward and compact world-gradient backward.

#define CudaDeviceExport ForceInline
#include "aabb16.slang"
#include "int64_compat.slang"
#include "shaders/lidar_raster_params.h"
#include "shaders/primitive_3dgs.slang"
#undef CudaDeviceExport

struct LidarProjParams {
    float* means;
    float* quats;
    float* scales;
    float* opacities;
    uint* vis_bits;
    uint* mask_bits;
    int* block_counts;
    int* block_scan;
    int* gaussian_ids;
    uint2* out_aabb;
    float* out_depths;
    float* out_screen;
    float4 vm0;
    float4 vm1;
    float4 vm2;
    uint4 active_rows[8];
    float focal;
    uint size;
    uint antialiased;
    uint N;
    uint wgs_per_row;
    uint _pad0;
};

struct LidarMarkHitsParams {
    int* gaussian_ids;
    int* hit_flags;
    uint* hit_bits;
    uint nnz;
    uint wgs_per_row;
};

struct LidarCountHitBlocksParams {
    uint* hit_bits;
    int* hit_block_counts;
    uint n_blocks;
    uint wgs_per_row;
};

struct LidarBwdCompactParams {
    float* means;
    float* quats;
    float* scales;
    float* opacities;
    int* gaussian_ids;
    float* grad_screen;
    int* hit_flags;
    uint* hit_bits;
    int* hit_block_scan;
    float* hit_grads;
    float4 vm0;
    float4 vm1;
    float4 vm2;
    float focal;
    uint size;
    uint antialiased;
    uint nnz;
    uint wgs_per_row;
    uint _pad0;
};

[ForceInline]
bool lidar_proj_one(LidarProjParams p, float3 mean, float4 quat, float3 scale,
                    float in_opac, out float4 aabb, out float sorting_depth,
                    out float radius, out float2 xy, out float depth,
                    out float3 conic, out float out_opac) {
    float3x3 R = float3x3(p.vm0.xyz, p.vm1.xyz, p.vm2.xyz);
    float3 t = float3(p.vm0.w, p.vm1.w, p.vm2.w);
    float half = 0.5f * float(p.size);
    float dist[1] = {0.0f};
    projection_3dgs<CameraModelType::PINHOLE, DistNone, false, false, false>(
        p.antialiased != 0, mean, quat, scale, in_opac, R, t,
        p.focal, p.focal, half, half, dist, p.size, p.size,
        aabb, sorting_depth, radius, xy, depth, conic, out_opac);
    float extent = float(p.size) - 1.0f;
    float x0 = clamp(aabb.x, 0.0f, extent);
    float y0 = clamp(aabb.y, 0.0f, extent);
    float x1 = clamp(aabb.z, 0.0f, extent);
    float y1 = clamp(aabb.w, 0.0f, extent);
    return (x1 - x0 > 1e-3f) && (y1 - y0 > 1e-3f) && (radius > 0.0f);
}

groupshared uint g_lvis[LIDAR_PROJ_WORDS];
groupshared uint g_lmask[LIDAR_PROJ_WORDS];

[shader("compute")]
[numthreads(LIDAR_PROJ_BLOCK, 1, 1)]
void lidar_project_mask(uint3 wg : SV_GroupID, uint tid : SV_GroupThreadID,
                        uniform LidarProjParams* pp) {
    LidarProjParams p = *pp;
    uint blk = wg.y * p.wgs_per_row + wg.x;
    if (blk * LIDAR_PROJ_BLOCK >= p.N) return;

    if (tid < LIDAR_PROJ_WORDS) {
        g_lvis[tid] = 0u;
        g_lmask[tid] = 0u;
    }
    GroupMemoryBarrierWithGroupSync();

    uint gid = blk * LIDAR_PROJ_BLOCK + tid;
    if (gid < p.N) {
        float3 mean = float3(p.means[3 * gid], p.means[3 * gid + 1], p.means[3 * gid + 2]);
        float cz = dot(p.vm2.xyz, mean) + p.vm2.w;
        if (cz > 0.0f) {
            float in_opac = p.opacities[gid];
            float opac = 1.0f / (1.0f + exp(-in_opac));
            if (opac >= (1.0f / 255.0f)) {
                float3 scale = float3(p.scales[3 * gid], p.scales[3 * gid + 1], p.scales[3 * gid + 2]);
                float extend = min(3.33f, sqrt(2.0f * log(opac * 255.0f)));
                float max_s = exp(max(scale.x, max(scale.y, scale.z)));
                float cx_c = dot(p.vm0.xyz, mean) + p.vm0.w;
                float cy_c = dot(p.vm1.xyz, mean) + p.vm1.w;
                float half = 0.5f * float(p.size);
                float u = p.focal * cx_c / cz + half;
                float v = p.focal * cy_c / cz + half;
                float max_j = 0.65f * float(p.size);
                float j0z = min(abs(u - half), max_j) / cz;
                float j1z = min(abs(v - half), max_j) / cz;
                float inv_z = p.focal / cz;
                float bx = extend * (sqrt(inv_z * inv_z + j0z * j0z) * max_s + 0.6f);
                float by = extend * (sqrt(inv_z * inv_z + j1z * j1z) * max_s + 0.6f);
                if (u + bx > 0.0f && u - bx < float(p.size) &&
                    v + by > 0.0f && v - by < float(p.size)) {
                    float4 quat = float4(p.quats[4 * gid], p.quats[4 * gid + 1],
                                         p.quats[4 * gid + 2], p.quats[4 * gid + 3]);
                    float4 aabb;
                    float sorting_depth, radius, depth, out_opac;
                    float2 xy;
                    float3 conic;
                    if (lidar_proj_one(p, mean, quat, scale, in_opac,
                                       aabb, sorting_depth, radius, xy, depth, conic, out_opac)) {
                        InterlockedOr(g_lvis[tid >> 5], 1u << (tid & 31));
                        int tx0 = min(max(0, int(floor((aabb.x + 0.5f - 0.005f) * 0.125f))), 32);
                        int ty0 = min(max(0, int(floor((aabb.y + 0.5f - 0.005f) * 0.125f))), 32);
                        int tx1 = min(max(0, int(ceil ((aabb.z + 0.5f + 0.005f) * 0.125f))), 32);
                        int ty1 = min(max(0, int(ceil ((aabb.w + 0.5f + 0.005f) * 0.125f))), 32);
                        if (tx1 > tx0 && ty1 > ty0) {
                            uint span = uint(tx1 - tx0);
                            uint xmask = (span >= 32u ? 0xffffffffu : ((1u << span) - 1u)) << tx0;
                            bool hit_tile = false;
                            for (int ty = ty0; ty < ty1; ++ty) {
                                uint row_bits = p.active_rows[ty >> 2][ty & 3];
                                if ((row_bits & xmask) != 0u) {
                                    hit_tile = true;
                                    break;
                                }
                            }
                            if (hit_tile)
                                InterlockedOr(g_lmask[tid >> 5], 1u << (tid & 31));
                        }
                    }
                }
            }
        }
    }
    GroupMemoryBarrierWithGroupSync();

    if (tid < LIDAR_PROJ_WORDS) {
        p.vis_bits[blk * LIDAR_PROJ_WORDS + tid] = g_lvis[tid];
        p.mask_bits[blk * LIDAR_PROJ_WORDS + tid] = g_lmask[tid];
    }
    if (tid == 0) {
        int n = 0;
        for (uint k = 0; k < LIDAR_PROJ_WORDS; ++k) n += int(countbits(g_lmask[k]));
        p.block_counts[blk] = n;
    }
}

groupshared uint g_lfwd_bits[LIDAR_PROJ_WORDS];

[shader("compute")]
[numthreads(LIDAR_PROJ_BLOCK, 1, 1)]
void lidar_project_fwd(uint3 wg : SV_GroupID, uint tid : SV_GroupThreadID,
                       uniform LidarProjParams* pp) {
    LidarProjParams p = *pp;
    uint blk = wg.y * p.wgs_per_row + wg.x;
    if (blk * LIDAR_PROJ_BLOCK >= p.N) return;

    if (tid < LIDAR_PROJ_WORDS)
        g_lfwd_bits[tid] = p.mask_bits[blk * LIDAR_PROJ_WORDS + tid];
    GroupMemoryBarrierWithGroupSync();

    uint word = g_lfwd_bits[tid >> 5];
    if (((word >> (tid & 31)) & 1u) == 0u) return;

    int out_idx = blk == 0 ? 0 : p.block_scan[blk - 1];
    for (uint k = 0; k < (tid >> 5); ++k) out_idx += int(countbits(g_lfwd_bits[k]));
    out_idx += int(countbits(word & ((1u << (tid & 31)) - 1u)));

    uint gid = blk * LIDAR_PROJ_BLOCK + tid;
    float3 mean = float3(p.means[3 * gid], p.means[3 * gid + 1], p.means[3 * gid + 2]);
    float4 quat = float4(p.quats[4 * gid], p.quats[4 * gid + 1],
                         p.quats[4 * gid + 2], p.quats[4 * gid + 3]);
    float3 scale = float3(p.scales[3 * gid], p.scales[3 * gid + 1], p.scales[3 * gid + 2]);
    float in_opac = p.opacities[gid];

    float4 aabb;
    float sorting_depth, radius, depth, out_opac;
    float2 xy;
    float3 conic;
    lidar_proj_one(p, mean, quat, scale, in_opac,
                   aabb, sorting_depth, radius, xy, depth, conic, out_opac);

    p.gaussian_ids[out_idx] = int(gid);
    p.out_aabb[out_idx] = aabb16_encode(aabb, p.size, p.size);
    p.out_depths[out_idx] = sorting_depth;
    float* row = elem_at(p.out_screen, gindex_t(out_idx) * LIDAR_SCR_STRIDE);
    row[LIDAR_SCR_XY] = xy.x;
    row[LIDAR_SCR_XY + 1] = xy.y;
    row[LIDAR_SCR_DEPTH] = depth;
    row[LIDAR_SCR_CONIC] = conic.x;
    row[LIDAR_SCR_CONIC + 1] = conic.y;
    row[LIDAR_SCR_CONIC + 2] = conic.z;
    row[LIDAR_SCR_OPAC] = out_opac;
}

[shader("compute")]
[numthreads(256, 1, 1)]
void lidar_mark_hits(uint3 wg : SV_GroupID, uint tid : SV_GroupThreadID,
                     uniform LidarMarkHitsParams p) {
    uint sid = (wg.y * p.wgs_per_row + wg.x) * 256u + tid;
    if (sid >= p.nnz || p.hit_flags[sid] == 0) return;
    uint gid = uint(p.gaussian_ids[sid]);
    InterlockedOr(p.hit_bits[gid >> 5], 1u << (gid & 31u));
}

[shader("compute")]
[numthreads(256, 1, 1)]
void lidar_count_hit_blocks(uint3 wg : SV_GroupID, uint tid : SV_GroupThreadID,
                            uniform LidarCountHitBlocksParams p) {
    uint blk = (wg.y * p.wgs_per_row + wg.x) * 256u + tid;
    if (blk >= p.n_blocks) return;
    int c = 0;
    uint base = blk * LIDAR_PROJ_WORDS;
    for (uint k = 0; k < LIDAR_PROJ_WORDS; ++k) c += int(countbits(p.hit_bits[base + k]));
    p.hit_block_counts[blk] = c;
}

[shader("compute")]
[numthreads(256, 1, 1)]
void lidar_proj_bwd_compact(uint3 wg : SV_GroupID, uint tid : SV_GroupThreadID,
                            uniform LidarBwdCompactParams* pp) {
    LidarBwdCompactParams p = *pp;
    uint sid = (wg.y * p.wgs_per_row + wg.x) * 256u + tid;
    if (sid >= p.nnz || p.hit_flags[sid] == 0) return;

    uint gid = uint(p.gaussian_ids[sid]);
    uint blk = gid >> 8;
    uint btid = gid & 255u;
    int slot = blk == 0u ? 0 : p.hit_block_scan[blk - 1u];
    uint widx = btid >> 5;
    for (uint k = 0u; k < widx; ++k)
        slot += int(countbits(p.hit_bits[blk * LIDAR_PROJ_WORDS + k]));
    slot += int(countbits(p.hit_bits[blk * LIDAR_PROJ_WORDS + widx] & ((1u << (btid & 31u)) - 1u)));

    float* v = elem_at(p.grad_screen, gindex_t(sid) * LIDAR_SCR_STRIDE);
    float3x3 R = float3x3(p.vm0.xyz, p.vm1.xyz, p.vm2.xyz);
    float3 t = float3(p.vm0.w, p.vm1.w, p.vm2.w);
    float half = 0.5f * float(p.size);
    float3 mean = float3(p.means[3 * gid], p.means[3 * gid + 1], p.means[3 * gid + 2]);
    float4 quat = float4(p.quats[4 * gid], p.quats[4 * gid + 1],
                         p.quats[4 * gid + 2], p.quats[4 * gid + 3]);
    float3 scale = float3(p.scales[3 * gid], p.scales[3 * gid + 1], p.scales[3 * gid + 2]);
    float in_opac = p.opacities[gid];

    float3 gd_mean = 0.0f, gd_scale = 0.0f, v_t = 0.0f;
    float4 gd_quat = 0.0f;
    float gd_opac = 0.0f;
    float3x3 v_R = float3x3(0.0f);
    float dist[1] = {0.0f};
    projection_3dgs_persp_none_vjp(
        p.antialiased != 0, mean, quat, scale, in_opac, R, t,
        p.focal, p.focal, half, half, dist, p.size, p.size,
        float2(v[LIDAR_SCR_XY], v[LIDAR_SCR_XY + 1]), v[LIDAR_SCR_DEPTH],
        float3(v[LIDAR_SCR_CONIC], v[LIDAR_SCR_CONIC + 1], v[LIDAR_SCR_CONIC + 2]),
        v[LIDAR_SCR_OPAC],
        gd_mean, gd_quat, gd_scale, gd_opac, v_R, v_t);

    gd_mean = select(isfinite(gd_mean), gd_mean, float3(0.0f));
    gd_quat = select(isfinite(gd_quat), gd_quat, float4(0.0f));
    gd_scale = select(isfinite(gd_scale), gd_scale, float3(0.0f));
    gd_opac = isfinite(gd_opac) ? gd_opac : 0.0f;

    float* dst = elem_at(p.hit_grads, gindex_t(slot) * 11);
    dst[0] = gd_mean.x;  dst[1] = gd_mean.y;  dst[2] = gd_mean.z;
    dst[3] = gd_quat.x;  dst[4] = gd_quat.y;  dst[5] = gd_quat.z;  dst[6] = gd_quat.w;
    dst[7] = gd_scale.x; dst[8] = gd_scale.y; dst[9] = gd_scale.z;
    dst[10] = gd_opac;
}
