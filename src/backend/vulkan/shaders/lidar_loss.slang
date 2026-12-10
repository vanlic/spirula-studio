#include "atomic_float.slang"
#include "shaders/lidar_loss.slang"

struct Params {
    float* samples;
    Ptr<float, Access.Read> depth;
    Ptr<float, Access.Read> T;
    float* grad_depth;
    float* grad_T;
    float* loss;
    uint count;
    int size;
    float focal;
    float frame_weight;
    uint groups_per_row;
};
[[vk::push_constant]] Params p;

[shader("compute")]
[numthreads(128, 1, 1)]
void lidar_loss(uint3 group : SV_GroupID, uint lane : SV_GroupThreadID) {
    uint i = (group.y * p.groups_per_row + group.x) * 128 + lane;
    float value = 0.0f;
    if (i < p.count) {
        uint j = 3 * i;
        float3 sample = float3(p.samples[j], p.samples[j + 1], p.samples[j + 2]);
        int4 pixels;
        float4 v_depth, v_T;
        value = lidar_point_loss(sample, p.size, p.focal, p.frame_weight, p.depth, p.T,
                                 pixels, v_depth, v_T);
        [ForceUnroll]
        for (int corner = 0; corner < 4; ++corner) {
            int pixel = pixels[corner];
            if (v_depth[corner] != 0.0f) atomic_add_f32(&p.grad_depth[pixel], v_depth[corner]);
            if (v_T[corner] != 0.0f) atomic_add_f32(&p.grad_T[pixel], v_T[corner]);
        }
    }
    float sum = WaveActiveSum(value);
    if (WaveIsFirstLane() && sum != 0.0f) atomic_add_f32(p.loss, sum);
}
