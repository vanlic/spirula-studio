[CudaDeviceExport]
float lidar_point_loss(float3 sample, int size, float focal, float frame_weight,
                       Ptr<float, Access.Read> depth, Ptr<float, Access.Read> transmittance,
                       out int4 pixels, out float4 v_depth, out float4 v_T) {
    float x = clamp(sample.x - 0.5f, 0.0f, float(size - 1));
    float y = clamp(sample.y - 0.5f, 0.0f, float(size - 1));
    int x0 = int(x), y0 = int(y);
    int x1 = min(x0 + 1, size - 1), y1 = min(y0 + 1, size - 1);
    float dx = x - x0, dy = y - y0;
    pixels = int4(y0 * size + x0, y0 * size + x1, y1 * size + x0, y1 * size + x1);
    float4 mix = float4((1 - dx) * (1 - dy), dx * (1 - dy), (1 - dx) * dy, dx * dy);
    float4 ray, alpha, axial;
    bool4 cumulative;
    float prediction = 0.0f;
    [ForceUnroll]
    for (int j = 0; j < 4; ++j) {
        int i = pixels[j];
        float px = (float(i % size) + 0.5f - size * 0.5f) / focal;
        float py = (float(i / size) + 0.5f - size * 0.5f) / focal;
        axial[j] = 1.0f / sqrt(1.0f + px * px + py * py);
        ray[j] = depth[i];
        float T = transmittance[i];
        cumulative[j] = T >= 0.01f;
        alpha[j] = T < 0.01f ? 1.0f : 1.0f - T;
        prediction += mix[j] * alpha[j] * axial[j] * ray[j];
    }
    float err = prediction - sample.z;
    float weight = frame_weight / (1.0f - 0.4f * sample.z + 0.1f * sample.z * sample.z);
    float residual = 10.0f * abs(err);
    float grad = weight * (float(err > 0.0f) - float(err < 0.0f)) / (1.0f + residual);
    [ForceUnroll]
    for (int j = 0; j < 4; ++j) {
        float derivative = grad * mix[j] * axial[j];
        v_depth[j] = derivative * (cumulative[j] ? 1.0f - transmittance[pixels[j]] : 1.0f);
        v_T[j] = cumulative[j] ? -derivative * ray[j] : 0.0f;
    }
    // Recover log1p's accuracy when 1 + residual rounds close to 1.
    float u = 1.0f + residual;
    float log_residual = u == 1.0f ? residual : log(u) * (residual / (u - 1.0f));
    return 0.1f * weight * log_residual;
}
