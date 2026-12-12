// Grid values and optimizer states share 256-cell blocks. TV reads adjacent
// blocks in place and can observe either side of a neighbor's update.

#include "kernels/bilagrid/BilagridConfig.cuh"
#include "kernels/bilagrid/BilagridReader.cuh"
#include "core/Tensor.h"
#include <cuda_runtime.h>
#include <cooperative_groups.h>
#include <cooperative_groups/reduce.h>

namespace cg = cooperative_groups;

#ifndef WARP_SIZE
#define WARP_SIZE 32
#endif


template<typename T>
__device__ __forceinline__ T bg_warp_bounds(cg::thread_block_tile<WARP_SIZE> warp, T mm) {
    mm.x = cg::reduce(warp, mm.x, cg::less<float>());
    mm.y = cg::reduce(warp, mm.y, cg::greater<float>());
    if constexpr (sizeof(T) == sizeof(float4)) {
        mm.z = cg::reduce(warp, mm.z, cg::less<float>());
        mm.w = cg::reduce(warp, mm.w, cg::greater<float>());
    }
    return mm;
}

template<int BLOCK_SIZE, typename T>
__device__ __forceinline__ T bg_block_bounds(T mm) {
    constexpr int warps = BLOCK_SIZE / WARP_SIZE;
    static_assert(warps <= WARP_SIZE && BLOCK_SIZE % WARP_SIZE == 0);
    auto warp = cg::tiled_partition<WARP_SIZE>(cg::this_thread_block());
    __shared__ T partial[warps];
    mm = bg_warp_bounds(warp, mm);
    if (warp.thread_rank() == 0) partial[threadIdx.x / WARP_SIZE] = mm;
    __syncthreads();
    return bg_warp_bounds(warp, partial[warp.thread_rank() % warps]);
}


// One-shot encode of a fully-populated fp32 grid into the 16-bit packed
// buffer + per-256-cell float2 bounds. Used during init (identity-init writes
// fp32; encode runs once; fp32 buffer is then freed). Each CUDA block handles
// 256 contiguous cells = exactly one codec block.
template<int BLOCK_SIZE>
__global__ void bilagrid_encode_q16_kernel(
    const float* __restrict__ grids,            // [total_cells]
    uint16_t*    __restrict__ grids_q16,        // [total_cells]
    float2*      __restrict__ value_bounds,     // [n_blocks]
    int64_t total_cells
) {
    const int64_t idx = (int64_t)blockIdx.x * BLOCK_SIZE + (int64_t)threadIdx.x;
    const bool inside = idx < total_cells;
    float v = inside ? grids[idx] : 0.0f;
    float2 mm = inside ? float2{v, v} : float2{1e30f, -1e30f};
    mm = bg_block_bounds<BLOCK_SIZE>(mm);
    if (inside) bilagrid_encode_q16(grids_q16, idx, v, mm);
    if (threadIdx.x == 0) value_bounds[blockIdx.x] = mm;
}

void bilagrid_encode_q16_launch(
    const float* grids,
    uint16_t* grids_q16,
    float2* value_bounds,
    int64_t total_cells,
    cudaStream_t stream
) {
    constexpr int BLOCK_SIZE = 256;
    int blocks = (int)((total_cells + BLOCK_SIZE - 1) / BLOCK_SIZE);
    if (blocks == 0) return;
    bilagrid_encode_q16_kernel<BLOCK_SIZE>
        <<<blocks, BLOCK_SIZE, 0, stream>>>(
            grids, grids_q16, value_bounds, total_cells);
    CHECK_DEVICE_ERROR(cudaGetLastError());
}

template<int BLOCK_SIZE, int C, bool QUANT, bool VALUE_QUANT>
__device__ __forceinline__ void bg_grad_and_value(
    const float* grids, const uint16_t* grids_q16, const float2* value_bounds,
    const float* image_grad, const int* cam_indices, int N_grids, int C_batch,
    int L, int H, int W, float tv_weight, float grad_scale,
    int64_t& idx, bool& inside, float& v, float& x
) {
    const int64_t total_cells =
        (int64_t)N_grids * (int64_t)C * (int64_t)L * (int64_t)H * (int64_t)W;
    idx = (int64_t)blockIdx.x * BLOCK_SIZE + threadIdx.x;
    inside = idx < total_cells;
    const int64_t spatial = int64_t(L) * H * W;
    const bool channel_group = !VALUE_QUANT && !QUANT && tv_weight > 0 && spatial <= BLOCK_SIZE;
    if (channel_group) {
        idx = (blockIdx.x / C * spatial + threadIdx.x) * C + blockIdx.x % C;
        inside = threadIdx.x < spatial;
    }

    int cam = 0, l = 0, h = 0, w = 0;
    if (inside) {
        if (L == 8 && H == 16 && W == 16 && idx <= UINT32_MAX) {
            const unsigned t = unsigned(idx) / C;
            w = t & 15;
            h = (t >> 4) & 15;
            l = (t >> 8) & 7;
            cam = t >> 11;
        } else {
            int64_t t = idx / C;
            w = int(t % W); t /= W;
            h = int(t % H); t /= H;
            l = int(t % L); t /= L;
            cam = int(t);
        }
    }

    float image_g = 0.0f;
    if (inside) {
        const int64_t per_slot = (int64_t)L * H * W * C;
        const int64_t cell_off = idx - cam * per_slot;
        if (cam_indices == nullptr) {
            if (cam < C_batch)
                image_g = image_grad[(int64_t)cam * per_slot + cell_off];
        } else {
            for (int b = 0; b < C_batch; ++b) {
                if (cam_indices[b] == cam)
                    image_g += image_grad[(int64_t)b * per_slot + cell_off];
            }
        }
    }

    BilagridReader br;
    if constexpr (VALUE_QUANT) br = BilagridReader::from_q16(grids_q16, value_bounds);
    else                       br = BilagridReader(grids);

    x = inside ? br[idx] : 0.0f;
    float tv_g = 0.0f;
    if (inside && tv_weight > 0.0f) {
        const float s  = tv_weight / (6.0f * (float)N_grids);
        const float sx = s / (float)(L * H * (W - 1));
        const float sy = s / (float)(L * (H - 1) * W);
        const float sz = s / (float)((L - 1) * H * W);

        const int64_t sx_step = (int64_t)C;
        const int64_t sy_step = (int64_t)W * C;
        const int64_t sz_step = (int64_t)H * W * C;

        if (w > 0)     tv_g += (x - br[idx - sx_step]) * sx;
        if (w < W - 1) tv_g += (x - br[idx + sx_step]) * sx;
        if (h > 0)     tv_g += (x - br[idx - sy_step]) * sy;
        if (h < H - 1) tv_g += (x - br[idx + sy_step]) * sy;
        if (l > 0)     tv_g += (x - br[idx - sz_step]) * sz;
        if (l < L - 1) tv_g += (x - br[idx + sz_step]) * sz;
    }

    v = image_g * grad_scale + tv_g;
    if (!isfinite(v)) v = 0.0f;
    if (channel_group) __syncthreads();
}

static int bg_optim_blocks(int N, int C, int L, int H, int W, int block_size,
                           bool quantize, bool value_quantize, float tv_weight) {
    const int64_t spatial = int64_t(L) * H * W;
    if (!quantize && !value_quantize && tv_weight > 0 && spatial > 0 && spatial <= block_size)
        return N * C;
    return int((spatial * N * C + block_size - 1) / block_size);
}

template<int BLOCK_SIZE, int C, bool QUANT, int QUANT_BITS, bool VALUE_QUANT>
__global__ void fused_bilagrid_tv_adam_kernel(
    float* __restrict__ grids,                  // [N_grids, L, H, W, C] -- null when VALUE_QUANT
    uint16_t* __restrict__ grids_q16,           // [total_cells]      when VALUE_QUANT
    float2*   __restrict__ value_bounds,        // [n_blocks]         when VALUE_QUANT
    // Adam moments. float path or QuantizedAdamState path (mutually exclusive).
    float*   __restrict__ g1_f,                 // when !QUANT
    float*   __restrict__ g2_f,                 // when !QUANT
    uint8_t* __restrict__ packed,               // when QUANT (AoS packed cells)
    float4*  __restrict__ quant_bounds,         // [n_blocks], when QUANT
    // Sparse image gradient. ni is the batch slot; the *camera* the gradient
    // belongs to is cam_indices[ni].
    const float* __restrict__ image_grad,       // [C_batch, L, H, W, C]
    const int*   __restrict__ cam_indices,      // [C_batch]
    int N_grids, int C_batch,
    int L, int H, int W,
    float lr,
    float tv_weight,
    float grad_scale,
    int32_t adam_step
) {
    static constexpr float eps   = 1e-15f;
    static constexpr float beta1 = 0.9f;
    static constexpr float beta2 = 0.999f;

    int64_t idx;
    bool inside;
    float v, x;
    bg_grad_and_value<BLOCK_SIZE, C, QUANT, VALUE_QUANT>(
        grids, grids_q16, value_bounds, image_grad, cam_indices, N_grids, C_batch,
        L, H, W, tv_weight, grad_scale, idx, inside, v, x);

    const float step_f   = (float)adam_step;
    const float inv_bc1  = 1.0f / (1.0f - powf(beta1, step_f));
    const float inv_bc2  = 1.0f / (1.0f - powf(beta2, step_f));

    float g1, g2;

    using QState = QuantizedAdamState<QUANT_BITS, BLOCK_SIZE>;
    [[maybe_unused]] float4 mm;
    if constexpr (QUANT) {
        // Joint (u, sqrt(g2)) AoS quantization via QuantizedAdamState codec.
        mm = quant_bounds[blockIdx.x];
        if (inside) {
            float2 g1g2 = QState::decode_g1g2(packed, idx, mm);
            g1 = g1g2.x;
            g2 = g1g2.y;
        } else {
            g1 = 0.0f;
            g2 = 0.0f;
        }
    } else {
        g1 = inside ? g1_f[idx] : 0.0f;
        g2 = inside ? g2_f[idx] : 0.0f;
    }

    g1 = beta1 * g1 + (1.0f - beta1) * v;
    g2 = beta2 * g2 + (1.0f - beta2) * v * v;

    x -= lr * inv_bc1 * g1 / (sqrtf(g2 * inv_bc2) + eps);
    // Value writeback. fp32: direct store. VALUE_QUANT: block-reduce min/max
    // -> new bound, encode new value against new bound, write bound (thread 0).
    if constexpr (VALUE_QUANT) {
        float2 vmm = inside ? float2{x, x} : float2{1e30f, -1e30f};
        vmm = bg_block_bounds<BLOCK_SIZE>(vmm);
        if (inside) bilagrid_encode_q16(grids_q16, idx, x, vmm);
        if (threadIdx.x == 0) value_bounds[blockIdx.x] = vmm;
    } else {
        if (inside) grids[idx] = x;
    }

    // ---- Writeback (Adam moments) ----------------------------------------
    if constexpr (QUANT) {
        // Re-encode in the (u, sqrt(g2)) basis via QuantizedAdamState codec.
        float2 us = QState::g1g2_to_us(g1, g2);
        float u_new       = us.x;
        float sqrt_g2_new = us.y;

        // Block-reduce {u, sqrt(g2)} min/max for the new per-block bounds.
        cg::thread_block block = cg::this_thread_block();
        cg::thread_block_tile<WARP_SIZE> warp = cg::tiled_partition<WARP_SIZE>(block);
        mm = inside
            ? float4{u_new, u_new, sqrt_g2_new, sqrt_g2_new}
            : float4{1e30f, -1e30f, 1e30f, -1e30f};
        mm.x = cg::reduce(warp, mm.x, cg::less<float>());
        mm.y = cg::reduce(warp, mm.y, cg::greater<float>());
        mm.z = cg::reduce(warp, mm.z, cg::less<float>());
        mm.w = cg::reduce(warp, mm.w, cg::greater<float>());
        __shared__ float4 shared_reduce[BLOCK_SIZE / WARP_SIZE];
        if (threadIdx.x % WARP_SIZE == 0)
            shared_reduce[threadIdx.x / WARP_SIZE] = mm;
        __syncthreads();
        mm = (threadIdx.x < BLOCK_SIZE / WARP_SIZE)
            ? shared_reduce[threadIdx.x]
            : float4{1e30f, -1e30f, 1e30f, -1e30f};
        mm.x = cg::reduce(warp, mm.x, cg::less<float>());
        mm.y = cg::reduce(warp, mm.y, cg::greater<float>());
        mm.z = cg::reduce(warp, mm.z, cg::less<float>());
        mm.w = cg::reduce(warp, mm.w, cg::greater<float>());
        __syncthreads();
        if (threadIdx.x < BLOCK_SIZE / WARP_SIZE)
            shared_reduce[threadIdx.x] = mm;
        __syncthreads();
        mm = shared_reduce[threadIdx.x / WARP_SIZE];

        if (inside) {
            QState::encode_us(packed, idx, u_new, sqrt_g2_new, mm);
        }
        if (threadIdx.x == 0) quant_bounds[blockIdx.x] = mm;
    } else {
        if (inside) {
            g1_f[idx] = g1;
            g2_f[idx] = g2;
        }
    }
}


// Host-side dispatcher: picks the right template instantiation by channel
// count, quantize flag, and bit depth, computes the launch grid, and calls
// the kernel. `quant_bits` is ignored when `quantize` is false; otherwise it
// must be 4 or 8.
void fused_bilagrid_tv_adam(
    float*    grids,                           // null when value_quantize
    uint16_t* grids_q16,                       // when value_quantize
    float2*   value_bounds,                    // when value_quantize
    float*    g1_f,    float*   g2_f,          // null when quantize
    uint8_t*  packed,                          // null when !quantize (AoS packed)
    float4*   quant_bounds,                    // null when !quantize
    const float* image_grad,
    const int*   cam_indices,
    int N_grids, int C_batch, int C,
    int L, int H, int W,
    float lr,
    float tv_weight,
    float grad_scale,
    int32_t adam_step,
    bool quantize,
    int  quant_bits,                           // 4 or 8 -- only used when quantize=true
    bool value_quantize,                       // when true: read/write 16-bit packed grid + bounds
    cudaStream_t stream
) {
    constexpr int BLOCK_SIZE = 256;
    const int blocks = bg_optim_blocks(N_grids, C, L, H, W, BLOCK_SIZE, quantize, value_quantize, tv_weight);
    if (blocks == 0) return;

    #define LAUNCH(CC, QQ, BB, VQ) \
        fused_bilagrid_tv_adam_kernel<BLOCK_SIZE, CC, QQ, BB, VQ> \
            <<<blocks, BLOCK_SIZE, 0, stream>>>( \
                grids, grids_q16, value_bounds, \
                g1_f, g2_f, packed, quant_bounds, \
                image_grad, cam_indices, \
                N_grids, C_batch, L, H, W, \
                lr, tv_weight, grad_scale, adam_step)
    #define LAUNCH_C(CC, QQ, BB, VQ) \
        do { switch (CC) { \
            case 12: LAUNCH(12, QQ, BB, VQ); break; \
            case 9:  LAUNCH(9,  QQ, BB, VQ); break; \
            case 3:  LAUNCH(3,  QQ, BB, VQ); break; \
            case 2:  LAUNCH(2,  QQ, BB, VQ); break; \
        } } while (0)

    // Adam-state quant: 32 -> QUANT=false; 4 -> QUANT=true, BITS=4; else BITS=8.
    // Value quant: 32 -> VALUE_QUANT=false; else VALUE_QUANT=true.
    const int qq = quantize ? (quant_bits == 4 ? 4 : 8) : 0;
    if (!value_quantize) {
        if (qq == 0)      LAUNCH_C(C, false, 8, false);
        else if (qq == 4) LAUNCH_C(C, true,  4, false);
        else              LAUNCH_C(C, true,  8, false);
    } else {
        if (qq == 0)      LAUNCH_C(C, false, 8, true);
        else if (qq == 4) LAUNCH_C(C, true,  4, true);
        else              LAUNCH_C(C, true,  8, true);
    }
    #undef LAUNCH
    #undef LAUNCH_C
    CHECK_DEVICE_ERROR(cudaGetLastError());
}


template<int BLOCK_SIZE, int C, bool QUANT, int QUANT_BITS, bool VALUE_QUANT>
__global__ void fused_bilagrid_tv_adagrad_kernel(
    float* __restrict__ grids,                  // null when VALUE_QUANT
    uint16_t* __restrict__ grids_q16,           // when VALUE_QUANT
    float2*   __restrict__ value_bounds,        // when VALUE_QUANT
    float*   __restrict__ accum_f,              // when !QUANT
    uint8_t* __restrict__ packed,               // when QUANT
    float2*  __restrict__ quant_bounds,         // [n_blocks], when QUANT
    const float* __restrict__ image_grad,       // [C_batch, L, H, W, C]
    const int*   __restrict__ cam_indices,      // [C_batch]
    int N_grids, int C_batch,
    int L, int H, int W,
    float lr,
    float tv_weight,
    float grad_scale
) {
    static constexpr float eps = 1e-15f;

    int64_t idx;
    bool inside;
    float v, x;
    bg_grad_and_value<BLOCK_SIZE, C, QUANT, VALUE_QUANT>(
        grids, grids_q16, value_bounds, image_grad, cam_indices, N_grids, C_batch,
        L, H, W, tv_weight, grad_scale, idx, inside, v, x);

    float accum;

    using QTL = QuantizedTensorLog<QUANT_BITS, BLOCK_SIZE>;
    [[maybe_unused]] float2 mm;
    if constexpr (QUANT) {
        mm = quant_bounds[blockIdx.x];
        accum = inside ? QTL::decode_v(packed, idx, mm) : 0.0f;
    } else {
        accum = inside ? accum_f[idx] : 0.0f;
    }

    accum += v * v;
    x -= lr * v / (sqrtf(accum) + eps);
    float log_v = QUANT && inside ? QTL::forward_v(accum) : 0.0f;
    [[maybe_unused]] float2 vmm = inside ? float2{x, x} : float2{1e30f, -1e30f};
    [[maybe_unused]] float2 lm = inside ? float2{log_v, log_v} : float2{1e30f, -1e30f};
    if constexpr (VALUE_QUANT && QUANT) {
        float4 bounds = bg_block_bounds<BLOCK_SIZE>(float4{vmm.x, vmm.y, lm.x, lm.y});
        vmm = {bounds.x, bounds.y};
        mm = {bounds.z, bounds.w};
    } else if constexpr (VALUE_QUANT) {
        vmm = bg_block_bounds<BLOCK_SIZE>(vmm);
    } else if constexpr (QUANT) {
        mm = bg_block_bounds<BLOCK_SIZE>(lm);
    }
    if constexpr (VALUE_QUANT) {
        if (inside) bilagrid_encode_q16(grids_q16, idx, x, vmm);
        if (threadIdx.x == 0) value_bounds[blockIdx.x] = vmm;
    } else if (inside) {
        grids[idx] = x;
    }

    if constexpr (QUANT) {
        // Adjacent 4-bit codes share a byte, so the two writes must be ordered.
        if constexpr (QUANT_BITS == 4) {
            if (inside && ((threadIdx.x & 1) == 0))
                QTL::encode_log(packed, idx, log_v, mm);
            __syncthreads();
            if (inside && ((threadIdx.x & 1) == 1))
                QTL::encode_log(packed, idx, log_v, mm);
        } else {
            if (inside) QTL::encode_log(packed, idx, log_v, mm);
        }
        if (threadIdx.x == 0) quant_bounds[blockIdx.x] = mm;
    } else {
        if (inside) accum_f[idx] = accum;
    }
}


void fused_bilagrid_tv_adagrad(
    float*    grids,                           // null when value_quantize
    uint16_t* grids_q16,                       // when value_quantize
    float2*   value_bounds,                    // when value_quantize
    float*    accum_f,                         // null when quantize
    uint8_t*  packed,                          // null when !quantize
    float2*   quant_bounds,                    // null when !quantize
    const float* image_grad,
    const int*   cam_indices,
    int N_grids, int C_batch, int C,
    int L, int H, int W,
    float lr,
    float tv_weight,
    float grad_scale,
    bool quantize,
    int  quant_bits,                           // 4 or 8 -- only used when quantize=true
    bool value_quantize,
    cudaStream_t stream
) {
    constexpr int BLOCK_SIZE = 256;
    const int blocks = bg_optim_blocks(N_grids, C, L, H, W, BLOCK_SIZE, quantize, value_quantize, tv_weight);
    if (blocks == 0) return;

    #define LAUNCH(CC, QQ, BB, VQ) \
        fused_bilagrid_tv_adagrad_kernel<BLOCK_SIZE, CC, QQ, BB, VQ> \
            <<<blocks, BLOCK_SIZE, 0, stream>>>( \
                grids, grids_q16, value_bounds, \
                accum_f, packed, quant_bounds, \
                image_grad, cam_indices, \
                N_grids, C_batch, L, H, W, \
                lr, tv_weight, grad_scale)
    #define LAUNCH_C(CC, QQ, BB, VQ) \
        do { switch (CC) { \
            case 12: LAUNCH(12, QQ, BB, VQ); break; \
            case 9:  LAUNCH(9,  QQ, BB, VQ); break; \
            case 3:  LAUNCH(3,  QQ, BB, VQ); break; \
            case 2:  LAUNCH(2,  QQ, BB, VQ); break; \
        } } while (0)

    const int qq = quantize ? (quant_bits == 4 ? 4 : 8) : 0;
    if (!value_quantize) {
        if (qq == 0)      LAUNCH_C(C, false, 8, false);
        else if (qq == 4) LAUNCH_C(C, true,  4, false);
        else              LAUNCH_C(C, true,  8, false);
    } else {
        if (qq == 0)      LAUNCH_C(C, false, 8, true);
        else if (qq == 4) LAUNCH_C(C, true,  4, true);
        else              LAUNCH_C(C, true,  8, true);
    }
    #undef LAUNCH
    #undef LAUNCH_C
    CHECK_DEVICE_ERROR(cudaGetLastError());
}
