#include "backend/vulkan/kernels/KernelCommon.h"
#include "kernels/raster/LidarRaster.cuh"

namespace {

struct LidarProjParams {
    uint64_t means, quats, scales, opacities;
    uint64_t vis_bits, mask_bits, block_counts, block_scan;
    uint64_t gaussian_ids, out_aabb, out_depths, out_screen;
    float vm0[4], vm1[4], vm2[4];
    uint32_t active_rows[32];
    float focal;
    uint32_t size, antialiased, N, wgs_per_row, _pad0;
};
static_assert(sizeof(LidarProjParams) == 12 * 8 + 12 * 4 + 32 * 4 + 6 * 4,
              "params layout must match lidar_project.slang");

struct LidarMarkHitsParams {
    uint64_t gaussian_ids, hit_flags, hit_bits;
    uint32_t nnz, wgs_per_row;
};
static_assert(sizeof(LidarMarkHitsParams) == 3 * 8 + 2 * 4,
              "params layout must match lidar_project.slang");

struct LidarCountHitBlocksParams {
    uint64_t hit_bits, hit_block_counts;
    uint32_t n_blocks, wgs_per_row;
};
static_assert(sizeof(LidarCountHitBlocksParams) == 2 * 8 + 2 * 4,
              "params layout must match lidar_project.slang");

struct LidarBwdCompactParams {
    uint64_t means, quats, scales, opacities;
    uint64_t gaussian_ids, grad_screen, hit_flags, hit_bits, hit_block_scan, hit_grads;
    float vm0[4], vm1[4], vm2[4];
    float focal;
    uint32_t size, antialiased, nnz, wgs_per_row, _pad0;
};
static_assert(sizeof(LidarBwdCompactParams) == 10 * 8 + 12 * 4 + 6 * 4,
              "params layout must match lidar_project.slang");

void fill_viewmat(const std::array<float, 12>& vm, float* vm0, float* vm1, float* vm2) {
    for (int i = 0; i < 4; ++i) {
        vm0[i] = vm[(size_t)i];
        vm1[i] = vm[(size_t)(4 + i)];
        vm2[i] = vm[(size_t)(8 + i)];
    }
}

}  // namespace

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
    DeviceVector<int32_t> block_scan;
    block_scan.resize(PoolSlot::ProjScan, n_blocks);

    LidarProjParams p{};
    p.means = (uint64_t)means.data_ptr();
    p.quats = (uint64_t)quats.data_ptr();
    p.scales = (uint64_t)scales.data_ptr();
    p.opacities = (uint64_t)opacities.data_ptr();
    p.vis_bits = (uint64_t)vis_bits.data_ptr();
    p.mask_bits = (uint64_t)mask_bits.data_ptr();
    p.block_counts = (uint64_t)block_counts.data_ptr();
    p.block_scan = (uint64_t)block_scan.data_ptr();
    p.gaussian_ids = vkk::null_fallback();
    p.out_aabb = vkk::null_fallback();
    p.out_depths = vkk::null_fallback();
    p.out_screen = vkk::null_fallback();
    fill_viewmat(viewmat, p.vm0, p.vm1, p.vm2);
    for (int i = 0; i < 32; ++i) p.active_rows[i] = active_rows[(size_t)i];
    p.focal = focal;
    p.size = (uint32_t)size;
    p.antialiased = antialiased ? 1u : 0u;
    p.N = (uint32_t)num_splats;
    vkk::dispatch_ring_flat("lidar_project.lidar_project_mask", {}, num_splats,
                            LIDAR_PROJ_BLOCK, &p, sizeof(p), &p.wgs_per_row);

    backend::inclusive_sum<int32_t>(block_counts.data_ptr(), block_scan.data_ptr(), n_blocks);
    int32_t nnz = 0;
    backend::memcpy_sync(&nnz, block_scan.data_ptr() + (n_blocks - 1),
                         sizeof(int32_t), backend::MemcpyKind::DeviceToHost);
    if (nnz == 0) return 0;

    gaussian_ids.resize(PoolSlot::ProjGaussianIds, nnz);
    aabb.resize(PoolSlot::ProjAabb, nnz, 1);
    depths.resize(PoolSlot::ProjDepths, nnz);
    screen.resize(PoolSlot::LidarScreen, (int64_t)nnz * LIDAR_SCR_STRIDE);

    p.gaussian_ids = (uint64_t)gaussian_ids.data_ptr();
    p.out_aabb = (uint64_t)aabb.data_ptr();
    p.out_depths = (uint64_t)depths.data_ptr();
    p.out_screen = (uint64_t)screen.data_ptr();
    vkk::dispatch_ring_flat("lidar_project.lidar_project_fwd", {}, num_splats,
                            LIDAR_PROJ_BLOCK, &p, sizeof(p), &p.wgs_per_row);
    return nnz;
}

void lidar_raster_forward(LidarRasterParams p) {
    vkk::dispatch_budgeted("lidar_raster.lidar_raster_fwd", {}, p.count, 1, 1,
                           &p, sizeof(p), p.intersections);
}

void lidar_raster_backward(LidarRasterParams p) {
    vkk::dispatch_budgeted("lidar_raster.lidar_raster_bwd", {}, p.count, 1, 1,
                           &p, sizeof(p), p.intersections);
}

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

    backend::memset_async(hit_bits.data_ptr(), 0,
                          size_t(n_blocks * LIDAR_PROJ_WORDS) * sizeof(uint32_t),
                          backend::kDefaultStream);

    LidarMarkHitsParams mp{};
    mp.gaussian_ids = (uint64_t)gaussian_ids.data_ptr();
    mp.hit_flags = (uint64_t)hit_flags.data_ptr();
    mp.hit_bits = (uint64_t)hit_bits.data_ptr();
    mp.nnz = (uint32_t)nnz;
    vkk::dispatch_flat("lidar_project.lidar_mark_hits", {}, nnz, 256,
                       &mp, sizeof(mp), &mp.wgs_per_row);

    LidarCountHitBlocksParams cp{};
    cp.hit_bits = (uint64_t)hit_bits.data_ptr();
    cp.hit_block_counts = (uint64_t)hit_block_counts.data_ptr();
    cp.n_blocks = (uint32_t)n_blocks;
    vkk::dispatch_flat("lidar_project.lidar_count_hit_blocks", {}, n_blocks, 256,
                       &cp, sizeof(cp), &cp.wgs_per_row);

    backend::inclusive_sum<int32_t>(hit_block_counts.data_ptr(),
                                    hit_block_scan.data_ptr(), n_blocks);

    LidarBwdCompactParams bp{};
    bp.means = (uint64_t)means.data_ptr();
    bp.quats = (uint64_t)quats.data_ptr();
    bp.scales = (uint64_t)scales.data_ptr();
    bp.opacities = (uint64_t)opacities.data_ptr();
    bp.gaussian_ids = (uint64_t)gaussian_ids.data_ptr();
    bp.grad_screen = (uint64_t)grad_screen.data_ptr();
    bp.hit_flags = (uint64_t)hit_flags.data_ptr();
    bp.hit_bits = (uint64_t)hit_bits.data_ptr();
    bp.hit_block_scan = (uint64_t)hit_block_scan.data_ptr();
    bp.hit_grads = (uint64_t)hit_grads.data_ptr();
    fill_viewmat(viewmat, bp.vm0, bp.vm1, bp.vm2);
    bp.focal = focal;
    bp.size = (uint32_t)size;
    bp.antialiased = antialiased ? 1u : 0u;
    bp.nnz = (uint32_t)nnz;
    vkk::dispatch_ring_flat("lidar_project.lidar_proj_bwd_compact", {}, nnz, 256,
                            &bp, sizeof(bp), &bp.wgs_per_row);
}
