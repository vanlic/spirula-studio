#pragma once

#include "config/TrainConfig.h"
#include "core/ColorBasis.h"
#include "data/JsonWrite.h"

#include <cmath>

namespace app {

struct AerialTraining {
    static constexpr int max_steps = 10000000;
    static constexpr int max_splats = 12000000;

    int steps = 0;
    int sh_degree = 3;
    int total_cap = 0;
    float depth = 0.0f, binary = 0.0f, smooth = 0.0f;
};

inline AerialTraining aerial_training_defaults(bool geometry = true) {
    AerialTraining result;
    if (geometry) {
        TrainConfig config;
        train_apply_preset(config, "photo-geometry");
        result.depth = config.depth_median_huber_weight;
        result.binary = config.transmittance_binary_weight;
        result.smooth = config.transmittance_smooth_weight;
    }
    return result;
}

inline AerialTraining read_aerial_training(const JsonValue& settings) {
    const auto* legacy_geometry = settings.find("photo_geometry");
    auto result = aerial_training_defaults(!legacy_geometry || legacy_geometry->as_bool());
    auto integer = [&](const char* key, int initial, int maximum) {
        const double value = settings.get_double(key, initial);
        if (!(value >= 0 && value <= maximum) || value != std::floor(value))
            throw std::runtime_error(std::string("invalid aerial setting: ") + key);
        return int(value);
    };
    auto weight = [&](const char* key, float initial) {
        const double value = settings.get_double(key, initial);
        const float result = float(value);
        if (!(value >= 0) || !std::isfinite(result))
            throw std::runtime_error(std::string("invalid aerial setting: ") + key);
        return result;
    };
    result.steps = integer("steps", result.steps, AerialTraining::max_steps);
    result.sh_degree = integer("sh_degree", result.sh_degree, ColorBasis::kMaxShDegree);
    result.total_cap = integer("total_cap", result.total_cap, AerialTraining::max_splats);
    result.depth = weight("depth_median_huber_weight", result.depth);
    result.binary = weight("transmittance_binary_weight", result.binary);
    result.smooth = weight("transmittance_smooth_weight", result.smooth);
    return result;
}

inline std::vector<std::string> aerial_training_args(const AerialTraining& options) {
    return {"--steps", std::to_string(options.steps),
            "--sh-degree", std::to_string(options.sh_degree),
            "--total-cap-max", std::to_string(options.total_cap),
            "--depth-median-huber-weight", json_number(options.depth),
            "--transmittance-binary-weight", json_number(options.binary),
            "--transmittance-smooth-weight", json_number(options.smooth)};
}

}  // namespace app
