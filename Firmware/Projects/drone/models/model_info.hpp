#pragma once

#include <array>
#include <cstddef>

#include "../math/vecmath.hpp"

namespace khaos {
/// Maximum number of parameters of a model
constexpr size_t MAX_PARAMS = 3;

/// Parameter values of a model, in the same order as `ModelInfo::params`.
/// Elements after `ModelInfo::num_params` are unused.
using ParamValues = std::array<float, MAX_PARAMS>;

struct ParamInfo {
    const char *name;
    /// Allowed limits. Use ../sweep to find them: outside of these the model may diverge.
    float min, max;
    float initial;
};

/// Position and size of an attractor: `(state - center) / half_range` is within
/// [-1, 1] on the x and y axes. The z axis is not verified by ../sweep.
struct Normalization {
    math::vec3f center;
    /// Shared by all axes, to keep the proportions of the attractor
    float half_range;
};

/// Everything the program needs to know about a digital model.
/// The models are listed in model_list.hpp.
struct ModelInfo {
    const char *name;

    size_t num_params;
    std::array<ParamInfo, MAX_PARAMS> params;

    /// Starting point
    math::vec3f x0;

    /// Model time that passes in one second of output. It sets the pace of the
    /// output CVs: at the same speed, some models are much faster than others.
    float speed = 1.0f;

    /// Time derivative of the state
    math::vec3f (*gradient)(math::vec3f state, const ParamValues &p);

    /// The size of an attractor depends on its parameters, so this is a function
    Normalization (*normalization)(const ParamValues &p);
};

/// Values of all the parameters when the program starts
constexpr ParamValues initial_params(const ModelInfo &model) {
    ParamValues values{};
    for (size_t i = 0; i < model.num_params; i++) {
        values[i] = model.params[i].initial;
    }
    return values;
}
} // namespace khaos
