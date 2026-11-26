[CudaDeviceExport]
float photo_transmittance_sign(float center, float neighbor) {
    return float(center > neighbor) - float(center < neighbor);
}

[CudaDeviceExport]
float2 photo_geometry_gradient(
    float expected_depth, float median_depth, float transmittance,
    float depth_weight, float binary_weight, float smooth_weight, float neighbor_sign_sum
) {
    float v_depth = 0.0f;
    float v_transmittance = binary_weight * (0.5f - transmittance)
                         + smooth_weight * neighbor_sign_sum;
    if (depth_weight != 0.0f && median_depth > 0.0f && transmittance < 0.1f) {
        float opacity = 1.0f - transmittance;
        float residual = opacity * (expected_depth - median_depth);
        float v_accumulated = depth_weight * (1.0f - 10.0f * transmittance)
                            * clamp(10.0f * residual, -1.0f, 1.0f);
        // Undo the rasterizer's depth normalization VJP. Median is a fixed target.
        v_depth = opacity * v_accumulated;
        v_transmittance -= expected_depth * v_accumulated;
    }
    return float2(v_depth, v_transmittance);
}
