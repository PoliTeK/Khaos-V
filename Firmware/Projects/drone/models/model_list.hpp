#pragma once

// The digital models.
//
// To add a model:
// 1. write its gradient and normalization functions here;
// 2. add an entry to MODELS;
// 3. run `make check` in ../sweep to verify its limits.

#include <iterator>

#include "model_info.hpp"

namespace khaos {
/* --- Rossler ------------------------------------------------------------- */

inline math::vec3f rossler_gradient(math::vec3f s, const ParamValues &p) {
    const float a = p[0], b = p[1], c = p[2];
    const float x = s.x(), y = s.y(), z = s.z();
    return {
        -y - z,
        x + a * y,
        b + z * (x - c),
    };
}

inline Normalization rossler_normalization(const ParamValues &p) {
    const float a = p[0], c = p[2];
    // Fitted to the peaks measured with ../sweep, plus a 5% margin
    return {{0.0f, 0.0f, 0.0f}, 1.05f * ((1.25f + 4.5f * a) * c + 3.0f)};
}

/* --- Halvorsen ----------------------------------------------------------- */

inline math::vec3f halvorsen_gradient(math::vec3f s, const ParamValues &p) {
    const float a = p[0];
    const float x = s.x(), y = s.y(), z = s.z();
    return {
        -a * x - 4 * (y + z) - y * y,
        -a * y - 4 * (z + x) - z * z,
        -a * z - 4 * (x + y) - x * x,
    };
}

inline Normalization halvorsen_normalization(const ParamValues &) {
    return {{-3.5f, -3.5f, -3.5f}, 10.5f};
}

/* --- Sprott -------------------------------------------------------------- */

inline math::vec3f sprott_gradient(math::vec3f s, const ParamValues &p) {
    const float a = p[0], b = p[1];
    const float x = s.x(), y = s.y(), z = s.z();
    return {
        y + a * x * y + x * z,
        1 - b * x * x + y * z,
        x - x * x - y * y,
    };
}

inline Normalization sprott_normalization(const ParamValues &) {
    // The peak is usually below 2.8, with rare spikes up to about 4.2
    return {{0.0f, 0.0f, 0.0f}, 4.5f};
}

/* --- List ---------------------------------------------------------------- */

/// A model is identified by its position in this array.
inline constexpr ModelInfo MODELS[] = {
    {
        .name = "Rossler",
        .num_params = 3,
        .params = {{{"a", 0.02f, 0.35f, 0.2f}, // name, min, max, initial
                    {"b", 0.05f, 1.00f, 0.2f},
                    {"c", 3.00f, 15.0f, 5.7f}}},
        .x0 = {1.0f, 1.0f, 1.0f},
        .speed = 3.0f,
        .gradient = rossler_gradient,
        .normalization = rossler_normalization,
    },
    {
        .name = "Halvorsen",
        .num_params = 1,
        .params = {{{"a", 1.40f, 2.60f, 1.89f}}},
        // Not (1, 1, 1): with x = y = z the model decays to zero
        .x0 = {1.0f, 0.0f, 0.0f},
        .speed = 1.5f, // at 3 it loops about 4 times faster than the others
        .gradient = halvorsen_gradient,
        .normalization = halvorsen_normalization,
    },
    {
        .name = "Sprott",
        .num_params = 2,
        .params = {{{"a", 0.0f, 4.0f, 2.07f}, {"b", 0.0f, 4.0f, 1.79f}}},
        .x0 = {1.0f, 1.0f, 1.0f},
        .speed = 3.0f,
        .gradient = sprott_gradient,
        .normalization = sprott_normalization,
    },
};

constexpr size_t NUM_MODELS = std::size(MODELS);
} // namespace khaos
