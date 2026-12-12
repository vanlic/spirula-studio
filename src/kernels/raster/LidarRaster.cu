#include "kernels/raster/LidarRaster.cuh"
#include "core/AabbQuant.cuh"
#include "core/Common.cuh"

#include "generated/slang.cuh"
namespace SlangLidarProjection {
#include "generated/set_namespace.cuh"
#include "generated/primitive_3dgs.cuh"
}

#include <cub/cub.cuh>

namespace {
#define lidar_exp __expf
#define lidar_ballot(hit) __ballot_sync(0xffffffffu, hit)
#define lidar_first(mask) (__ffs(mask) - 1)
#define lidar_read(value, lane) __shfl_sync(0xffffffffu, value, lane)
#define lidar_add atomicAddFVec
#define lidar_mark atomicExch
#include "shaders/lidar_raster.h"

struct LidarProjCfg {
    float vm[12];
    uint32_t active_rows[32];
    float focal;
    int size;
    int antialiased;
};

__device__ __forceinline__ bool lidar_project_one(
    const LidarProjCfg& cfg, float3 mean, float4 quat, float3 scale, float in_opac,
    float4& aabb, float& sorting_depth, float& radius, float2& xy, float& depth,
    float3& conic, float& out_opac
) {
    float3x3 R = {
        cfg.vm[0], cfg.vm[1], cfg.vm[2],
        cfg.vm[4], cfg.vm[5], cfg.vm[6],
        cfg.vm[8], cfg.vm[9], cfg.vm[10],
    };
    float3 t = {cfg.vm[3], cfg.vm[7], cfg.vm[11]};
    float half = 0.5f * float(cfg.size);
    SlangLidarProjection::projection_3dgs_persp_none(
        cfg.antialiased != 0, mean, quat, scale, in_opac,
        R, t, cfg.focal, cfg.focal, half, half,
        FixedArray<float, 1>{}, uint(cfg.size), uint(cfg.size),
        &aabb, &sorting_depth, &radius, &xy, &depth, &conic, &out_opac);
    float extent = float(cfg.size - 1);
    float x0 = fminf(fmaxf(aabb.x, 0.0f), extent);
    float y0 = fminf(fmaxf(aabb.y, 0.0f), extent);
    float x1 = fminf(fmaxf(aabb.z, 0.0f), extent);
    float y1 = fminf(fmaxf(aabb.w, 0.0f), extent);
    return (x1 - x0 > 1e-3f) && (y1 - y0 > 1e-3f) && (radius > 0.0f);
}

__global__ void lidar_project_mask_kernel(
    const uint32_t N,
    const float3* __restrict__ means,
    const float4* __restrict__ quats,
    const float3* __restrict__ scales,
    const float* __restrict__ opacities,
    const LidarProjCfg cfg,
    uint32_t* __restrict__ vis_bits,
    uint32_t* __restrict__ mask_bits,
    int32_t* __restrict__ block_counts
) {
    __shared__ uint32_t sh_vis[LIDAR_PROJ_WORDS];
    __shared__ uint32_t sh_mask[LIDAR_PROJ_WORDS];
    const uint32_t tid = threadIdx.x;
    if (tid < LIDAR_PROJ_WORDS) {
        sh_vis[tid] = 0u;
        sh_mask[tid] = 0u;
    }
    __syncthreads();

    const uint32_t gid = blockIdx.x * LIDAR_PROJ_BLOCK + tid;
    if (gid < N) {
        float3 mean = means[gid];
        float cz = cfg.vm[8] * mean.x + cfg.vm[9] * mean.y + cfg.vm[10] * mean.z + cfg.vm[11];
        if (cz > 0.0f) {
            float in_opac = opacities[gid];
            float opac = 1.0f / (1.0f + __expf(-in_opac));
            if (opac >= (1.0f / 255.0f)) {
                float3 scale = scales[gid];
                float extend = fminf(3.33f, sqrtf(2.0f * __logf(opac * 255.0f)));
                float max_s = __expf(fmaxf(scale.x, fmaxf(scale.y, scale.z)));
                float cx_c = cfg.vm[0] * mean.x + cfg.vm[1] * mean.y + cfg.vm[2] * mean.z + cfg.vm[3];
                float cy_c = cfg.vm[4] * mean.x + cfg.vm[5] * mean.y + cfg.vm[6] * mean.z + cfg.vm[7];
                float half = 0.5f * float(cfg.size);
                float u = cfg.focal * cx_c / cz + half;
                float v = cfg.focal * cy_c / cz + half;
                float max_j = 0.65f * float(cfg.size);
                float j0z = fminf(fabsf(u - half), max_j) / cz;
                float j1z = fminf(fabsf(v - half), max_j) / cz;
                float inv_z = cfg.focal / cz;
                float bx = extend * (sqrtf(inv_z * inv_z + j0z * j0z) * max_s + 0.6f);
                float by = extend * (sqrtf(inv_z * inv_z + j1z * j1z) * max_s + 0.6f);
                if (u + bx > 0.0f && u - bx < float(cfg.size) &&
                    v + by > 0.0f && v - by < float(cfg.size)) {
                    float4 quat = quats[gid];
                    float4 aabb;
                    float sorting_depth, radius, depth, out_opac;
                    float2 xy;
                    float3 conic;
                    if (lidar_project_one(cfg, mean, quat, scale, in_opac,
                                          aabb, sorting_depth, radius, xy, depth, conic, out_opac)) {
                        atomicOr(&sh_vis[tid >> 5], 1u << (tid & 31));
                        int tx0 = min(max(0, int(floorf((aabb.x + 0.5f - 0.005f) * 0.125f))), 32);
                        int ty0 = min(max(0, int(floorf((aabb.y + 0.5f - 0.005f) * 0.125f))), 32);
                        int tx1 = min(max(0, int(ceilf ((aabb.z + 0.5f + 0.005f) * 0.125f))), 32);
                        int ty1 = min(max(0, int(ceilf ((aabb.w + 0.5f + 0.005f) * 0.125f))), 32);
                        if (tx1 > tx0 && ty1 > ty0) {
                            uint32_t span = uint32_t(tx1 - tx0);
                            uint32_t xmask = (span >= 32u ? 0xffffffffu : ((1u << span) - 1u)) << tx0;
                            bool hit_tile = false;
                            for (int ty = ty0; ty < ty1; ++ty) {
                                if (cfg.active_rows[ty] & xmask) {
                                    hit_tile = true;
                                    break;
                                }
                            }
                            if (hit_tile)
                                atomicOr(&sh_mask[tid >> 5], 1u << (tid & 31));
                        }
                    }
                }
            }
        }
    }
    __syncthreads();

    if (tid < LIDAR_PROJ_WORDS) {
        vis_bits[blockIdx.x * LIDAR_PROJ_WORDS + tid] = sh_vis[tid];
        mask_bits[blockIdx.x * LIDAR_PROJ_WORDS + tid] = sh_mask[tid];
    }
    if (tid == 0) {
        int32_t n = 0;
        for (int k = 0; k < LIDAR_PROJ_WORDS; ++k) n += __popc(sh_mask[k]);
        block_counts[blockIdx.x] = n;
    }
}

__global__ void lidar_project_fwd_kernel(
    const uint32_t N,
    const float3* __restrict__ means,
    const float4* __restrict__ quats,
    const float3* __restrict__ scales,
    const float* __restrict__ opacities,
    const LidarProjCfg cfg,
    const uint32_t* __restrict__ mask_bits,
    const int32_t* __restrict__ block_scan,
    int32_t* __restrict__ gaussian_ids,
    uint2* __restrict__ aabbs,
    float* __restrict__ depths,
    float* __restrict__ screen
) {
    __shared__ uint32_t sh_bits[LIDAR_PROJ_WORDS];
    const uint32_t tid = threadIdx.x;
    if (tid < LIDAR_PROJ_WORDS)
        sh_bits[tid] = mask_bits[blockIdx.x * LIDAR_PROJ_WORDS + tid];
    __syncthreads();

    const uint32_t word = sh_bits[tid >> 5];
    if (!((word >> (tid & 31)) & 1u)) return;

    int32_t out_idx = blockIdx.x == 0 ? 0 : block_scan[blockIdx.x - 1];
    for (uint32_t k = 0; k < (tid >> 5); ++k) out_idx += __popc(sh_bits[k]);
    out_idx += __popc(word & ((1u << (tid & 31)) - 1u));

    const uint32_t gid = blockIdx.x * LIDAR_PROJ_BLOCK + tid;
    float4 aabb;
    float sorting_depth, radius, depth, out_opac;
    float2 xy;
    float3 conic;
    lidar_project_one(cfg, means[gid], quats[gid], scales[gid], opacities[gid],
                      aabb, sorting_depth, radius, xy, depth, conic, out_opac);

    gaussian_ids[out_idx] = int32_t(gid);
    aabbs[out_idx] = aabb16_encode(aabb, uint32_t(cfg.size), uint32_t(cfg.size));
    depths[out_idx] = sorting_depth;
    float* row = screen + (int64_t)out_idx * LIDAR_SCR_STRIDE;
    row[LIDAR_SCR_XY] = xy.x;
    row[LIDAR_SCR_XY + 1] = xy.y;
    row[LIDAR_SCR_DEPTH] = depth;
    row[LIDAR_SCR_CONIC] = conic.x;
    row[LIDAR_SCR_CONIC + 1] = conic.y;
    row[LIDAR_SCR_CONIC + 2] = conic.z;
    row[LIDAR_SCR_OPAC] = out_opac;
}

template<bool Backward>
__global__ void lidar_raster_kernel(LidarRasterParams p) {
    int i = blockIdx.x * 4 + threadIdx.x / 32;
    if (i >= p.count) return;
    lidar_ray(p, p.pixels[i], threadIdx.x % 32, 32, Backward);
}

__global__ void lidar_mark_hits_kernel(
    const int32_t nnz,
    const int32_t* __restrict__ gaussian_ids,
    const int32_t* __restrict__ hit_flags,
    uint32_t* __restrict__ hit_bits
) {
    int32_t sid = int32_t(blockIdx.x * blockDim.x + threadIdx.x);
    if (sid >= nnz || !hit_flags[sid]) return;
    uint32_t gid = uint32_t(gaussian_ids[sid]);
    atomicOr(&hit_bits[gid >> 5], 1u << (gid & 31u));
}

__global__ void lidar_count_hit_blocks_kernel(
    const uint32_t n_blocks,
    const uint32_t* __restrict__ hit_bits,
    int32_t* __restrict__ hit_block_counts
) {
    uint32_t blk = blockIdx.x * blockDim.x + threadIdx.x;
    if (blk >= n_blocks) return;
    int32_t c = 0;
    const uint32_t base = blk * LIDAR_PROJ_WORDS;
    for (uint32_t k = 0; k < LIDAR_PROJ_WORDS; ++k) c += __popc(hit_bits[base + k]);
    hit_block_counts[blk] = c;
}

__global__ void lidar_proj_bwd_compact_kernel(
    const int32_t nnz,
    const float3* __restrict__ means,
    const float4* __restrict__ quats,
    const float3* __restrict__ scales,
    const float* __restrict__ opacities,
    const LidarProjCfg cfg,
    const int32_t* __restrict__ gaussian_ids,
    const float* __restrict__ grad_screen,
    const int32_t* __restrict__ hit_flags,
    const uint32_t* __restrict__ hit_bits,
    const int32_t* __restrict__ hit_block_scan,
    float* __restrict__ hit_grads
) {
    int32_t sid = int32_t(blockIdx.x * blockDim.x + threadIdx.x);
    if (sid >= nnz || !hit_flags[sid]) return;
    uint32_t gid = uint32_t(gaussian_ids[sid]);
    uint32_t blk = gid >> 8;
    uint32_t tid = gid & 255u;
    int32_t slot = blk == 0u ? 0 : hit_block_scan[blk - 1u];
    uint32_t widx = tid >> 5;
    for (uint32_t k = 0u; k < widx; ++k)
        slot += __popc(hit_bits[blk * LIDAR_PROJ_WORDS + k]);
    slot += __popc(hit_bits[blk * LIDAR_PROJ_WORDS + widx] & ((1u << (tid & 31u)) - 1u));

    const float* v = grad_screen + (int64_t)sid * LIDAR_SCR_STRIDE;
    float3x3 R = {
        cfg.vm[0], cfg.vm[1], cfg.vm[2],
        cfg.vm[4], cfg.vm[5], cfg.vm[6],
        cfg.vm[8], cfg.vm[9], cfg.vm[10],
    };
    float3 t = {cfg.vm[3], cfg.vm[7], cfg.vm[11]};
    float half = 0.5f * float(cfg.size);
    float3 gd_mean{}, gd_scale{}, v_t{};
    float4 gd_quat{};
    float gd_opac = 0.0f;
    float3x3 v_R{};
    SlangLidarProjection::projection_3dgs_persp_none_vjp(
        cfg.antialiased != 0, means[gid], quats[gid], scales[gid], opacities[gid],
        R, t, cfg.focal, cfg.focal, half, half,
        FixedArray<float, 1>{}, uint(cfg.size), uint(cfg.size),
        make_float2(v[LIDAR_SCR_XY], v[LIDAR_SCR_XY + 1]), v[LIDAR_SCR_DEPTH],
        make_float3(v[LIDAR_SCR_CONIC], v[LIDAR_SCR_CONIC + 1], v[LIDAR_SCR_CONIC + 2]),
        v[LIDAR_SCR_OPAC],
        &gd_mean, &gd_quat, &gd_scale, &gd_opac, &v_R, &v_t);

    auto fin = [](float x) { return isfinite(x) ? x : 0.0f; };
    float* dst = hit_grads + (int64_t)slot * 11;
    dst[0] = fin(gd_mean.x);  dst[1] = fin(gd_mean.y);  dst[2] = fin(gd_mean.z);
    dst[3] = fin(gd_quat.x);  dst[4] = fin(gd_quat.y);  dst[5] = fin(gd_quat.z);  dst[6] = fin(gd_quat.w);
    dst[7] = fin(gd_scale.x); dst[8] = fin(gd_scale.y); dst[9] = fin(gd_scale.z);
    dst[10] = fin(gd_opac);
}

LidarProjCfg make_proj_cfg(
    const std::array<float, 12>& viewmat, float focal, int size, bool antialiased,
    const std::array<uint32_t, 32>& active_rows
) {
    LidarProjCfg cfg{};
    for (int i = 0; i < 12; ++i) cfg.vm[i] = viewmat[(size_t)i];
    for (int i = 0; i < 32; ++i) cfg.active_rows[i] = active_rows[(size_t)i];
    cfg.focal = focal;
    cfg.size = size;
    cfg.antialiased = antialiased ? 1 : 0;
    return cfg;
}

}  // namespace

/*[AutoHeaderGeneratorExport]*/
int32_t lidar_project_forward(
    int64_t num_splats, bool antialiased,
    DeviceVector<float3> means, DeviceVector<float4> quats,
    DeviceVector<float3> scales, DeviceVector<float> opacities,
    const std::array<float, 12>& viewmat, float focal, int size,
    const std::array<uint32_t, 32>& active_rows,
    DeviceVector<uint32_t>& vis_bits, DeviceVector<int32_t>& gaussian_ids,
    DeviceTensor2D<uint2>& aabb, DeviceVector<float>& depths,
    DeviceVector<float>& screen
) {
    if (num_splats <= 0) return 0;
    const int64_t n_blocks = _CEIL_DIV(num_splats, (int64_t)LIDAR_PROJ_BLOCK);
    vis_bits.resize(PoolSlot::LidarVisBits, n_blocks * LIDAR_PROJ_WORDS);
    DeviceVector<uint32_t> mask_bits;
    mask_bits.resize(PoolSlot::ProjMask, n_blocks * LIDAR_PROJ_WORDS);
    DeviceVector<int32_t> block_counts;
    block_counts.resize(PoolSlot::ProjBlockCount, n_blocks);

    LidarProjCfg cfg = make_proj_cfg(viewmat, focal, size, antialiased, active_rows);
    lidar_project_mask_kernel<<<(uint32_t)n_blocks, LIDAR_PROJ_BLOCK>>>(
        uint32_t(num_splats), means.data_ptr(), quats.data_ptr(),
        scales.data_ptr(), opacities.data_ptr(), cfg,
        vis_bits.data_ptr(), mask_bits.data_ptr(), block_counts.data_ptr());
    CHECK_DEVICE_ERROR(cudaGetLastError());

    DeviceVector<int32_t> block_scan;
    block_scan.resize(PoolSlot::ProjScan, n_blocks);
    CUB_WRAPPER(cub::DeviceScan::InclusiveSum,
        block_counts.data_ptr(), block_scan.data_ptr(), (int)n_blocks);
    int32_t nnz = 0;
    cudaMemcpy(&nnz, block_scan.data_ptr() + (n_blocks - 1), sizeof(int32_t),
               cudaMemcpyDeviceToHost);
    if (nnz == 0) return 0;

    gaussian_ids.resize(PoolSlot::ProjGaussianIds, nnz);
    aabb.resize(PoolSlot::ProjAabb, nnz, 1);
    depths.resize(PoolSlot::ProjDepths, nnz);
    screen.resize(PoolSlot::LidarScreen, (int64_t)nnz * LIDAR_SCR_STRIDE);

    lidar_project_fwd_kernel<<<(uint32_t)n_blocks, LIDAR_PROJ_BLOCK>>>(
        uint32_t(num_splats), means.data_ptr(), quats.data_ptr(),
        scales.data_ptr(), opacities.data_ptr(), cfg,
        mask_bits.data_ptr(), block_scan.data_ptr(),
        gaussian_ids.data_ptr(), aabb.data_ptr(), depths.data_ptr(),
        screen.data_ptr());
    CHECK_DEVICE_ERROR(cudaGetLastError());
    return nnz;
}

/*[AutoHeaderGeneratorExport]*/
void lidar_raster_forward(LidarRasterParams p) {
    lidar_raster_kernel<false><<<(p.count + 3) / 4, 128>>>(p);
    CHECK_DEVICE_ERROR(cudaGetLastError());
}

/*[AutoHeaderGeneratorExport]*/
void lidar_raster_backward(LidarRasterParams p) {
    lidar_raster_kernel<true><<<(p.count + 3) / 4, 128>>>(p);
    CHECK_DEVICE_ERROR(cudaGetLastError());
}

/*[AutoHeaderGeneratorExport]*/
void lidar_project_backward_compact(
    int64_t num_splats, int32_t nnz, bool antialiased,
    DeviceVector<float3> means, DeviceVector<float4> quats,
    DeviceVector<float3> scales, DeviceVector<float> opacities,
    const std::array<float, 12>& viewmat, float focal, int size,
    DeviceVector<int32_t> gaussian_ids, DeviceVector<float> grad_screen,
    DeviceVector<int32_t> hit_flags,
    DeviceVector<uint32_t>& hit_bits, DeviceVector<int32_t>& hit_block_counts,
    DeviceVector<int32_t>& hit_block_scan, DeviceVector<float>& hit_grads
) {
    if (num_splats <= 0 || nnz <= 0) return;
    const int64_t n_blocks = _CEIL_DIV(num_splats, (int64_t)LIDAR_PROJ_BLOCK);
    hit_bits.resize(PoolSlot::LidarHitBits, n_blocks * LIDAR_PROJ_WORDS);
    hit_block_counts.resize(PoolSlot::LidarHitBlockCounts, n_blocks);
    hit_block_scan.resize(PoolSlot::LidarHitBlockScan, n_blocks);
    hit_grads.resize(PoolSlot::LidarHitGrads, (int64_t)nnz * 11);

    cudaMemsetAsync(hit_bits.data_ptr(), 0,
                    size_t(n_blocks * LIDAR_PROJ_WORDS) * sizeof(uint32_t));
    lidar_mark_hits_kernel<<<_LAUNCH_ARGS_1D(nnz, 256)>>>(
        nnz, gaussian_ids.data_ptr(), hit_flags.data_ptr(), hit_bits.data_ptr());
    lidar_count_hit_blocks_kernel<<<_LAUNCH_ARGS_1D(n_blocks, 256)>>>(
        uint32_t(n_blocks), hit_bits.data_ptr(), hit_block_counts.data_ptr());
    CUB_WRAPPER(cub::DeviceScan::InclusiveSum,
        hit_block_counts.data_ptr(), hit_block_scan.data_ptr(), (int)n_blocks);

    std::array<uint32_t, 32> empty_rows{};
    LidarProjCfg cfg = make_proj_cfg(viewmat, focal, size, antialiased, empty_rows);
    lidar_proj_bwd_compact_kernel<<<_LAUNCH_ARGS_1D(nnz, 256)>>>(
        nnz, means.data_ptr(), quats.data_ptr(), scales.data_ptr(),
        opacities.data_ptr(), cfg, gaussian_ids.data_ptr(),
        grad_screen.data_ptr(), hit_flags.data_ptr(), hit_bits.data_ptr(),
        hit_block_scan.data_ptr(), hit_grads.data_ptr());
    CHECK_DEVICE_ERROR(cudaGetLastError());
}
