#include "shaders/lidar_raster_params.h"

// A wave tests a batch of splats in parallel, then composites hits in depth order.
#ifdef __CUDACC__
__device__ __forceinline__
#else
[ForceInline]
#endif
void lidar_ray(LidarRasterParams p, int pix, int lane, int width, bool backward) {
    int x = pix & 255, y = pix >> 8;
    int tile = (y >> 3) * 32 + (x >> 3);
    int begin = p.offsets[tile];
    int end = tile == 1023 ? p.intersections : p.offsets[tile + 1];
    float T = 1.0f, depth = 0.0f, vd = 0.0f, vt = 0.0f;
    int last = -1;
    if (backward) {
        end = p.last[pix] + 1;
        vd = p.grad_depth[pix];
        vt = p.grad_T[pix];
        if (end <= begin || (vd == 0.0f && vt == 0.0f)) return;
        T = p.transmittance[pix];
        float inv = 1.0f / max(1.0f - T, 1e-10f);
        vt += p.depth[pix] * vd * inv;
        vd *= inv;
    }
    for (int offset = 0; offset < end - begin; offset += width) {
        int idx = backward ? end - 1 - offset - lane : begin + offset + lane;
        int sid = 0;
        float dx = 0, dy = 0, a = 0, b = 0, c = 0, z = 0, vis = 0, raw = 0, alpha = 0;
        if (offset + lane < end - begin) {
            sid = p.ids[idx];
            float* s = p.screen + sid * LIDAR_SCR_STRIDE;
            dx = s[LIDAR_SCR_XY] - (float(x) + 0.5f);
            dy = s[LIDAR_SCR_XY + 1] - (float(y) + 0.5f);
            a = s[LIDAR_SCR_CONIC];
            b = s[LIDAR_SCR_CONIC + 1];
            c = s[LIDAR_SCR_CONIC + 2];
            float sigma = 0.5f * (a * dx * dx + c * dy * dy) + b * dx * dy;
            vis = lidar_exp(-sigma);
            raw = s[LIDAR_SCR_OPAC] * vis;
            alpha = sigma < 0.0f ? 0.0f : min(0.999f, raw);
            z = s[LIDAR_SCR_DEPTH];
        }
        uint32_t hits = lidar_ballot(alpha > 1.0f / 255.0f);
        float va = 0, w = 0;
        bool done = false;
        while (hits != 0) {
            int src = lidar_first(hits);
            hits &= hits - 1;
            float opacity = lidar_read(alpha, src);
            float d = lidar_read(z, src);
            if (backward) {
                T *= 1.0f / (1.0f - opacity);
                float g = d * vd;
                if (lane == src) {
                    va = T * g - vt * T;
                    w = opacity * T;
                }
                vt = opacity * g + vt * (1.0f - opacity);
            } else {
                float next_T = T * (1.0f - opacity);
                if (!(next_T > 1e-4f)) {
                    done = true;
                    break;
                }
                depth += d * (opacity * T);
                T = next_T;
                last = begin + offset + src;
            }
        }
        if (backward && w > 0.0f) {
            lidar_mark(p.hit_flags + sid, 1);
            float* v = p.grad_screen + sid * LIDAR_SCR_STRIDE;
            lidar_add(v + LIDAR_SCR_DEPTH, vd * w);
            if (raw <= 0.999f) {
                float vs = -raw * va;
                lidar_add(v + LIDAR_SCR_XY, vs * (a * dx + b * dy));
                lidar_add(v + LIDAR_SCR_XY + 1, vs * (b * dx + c * dy));
                lidar_add(v + LIDAR_SCR_CONIC, 0.5f * vs * dx * dx);
                lidar_add(v + LIDAR_SCR_CONIC + 1, vs * dx * dy);
                lidar_add(v + LIDAR_SCR_CONIC + 2, 0.5f * vs * dy * dy);
                lidar_add(v + LIDAR_SCR_OPAC, vis * va);
            }
        }
        if (done) break;
    }
    if (!backward && lane == 0) {
        p.depth[pix] = depth * (1.0f / max(1.0f - T, 1e-10f));
        p.transmittance[pix] = T;
        p.last[pix] = last;
    }
}
