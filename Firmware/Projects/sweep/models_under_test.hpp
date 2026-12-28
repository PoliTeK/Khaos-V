#pragma once

// The models to sweep, with the limits being tested.
//
// To add a model: write its struct here and add it to main() in sweep.cpp.
//
// NOTE: once drone has its `MODELS` array (step 2 of drone/REFACTOR.md),
// this file should be replaced by it, so that the limits are written once.

#include <array>
#include <cstddef>

#include "../drone/math/models.hpp"
#include "../drone/math/vecmath.hpp"

constexpr size_t MAX_PARAMS = 3;
using ParamValues = std::array<float, MAX_PARAMS>;

struct ParamRange {
    const char *name;
    float explore_min, explore_max; // swept by `sweep map`
    float min, max;                 // allowed limits, verified by `sweep check`
    float initial;
};

/// Maps the attractor to [-1, 1]: (state - center) / half_range
struct Normalization {
    float center;
    float half_range;
};

struct RosslerTest {
    static constexpr const char *NAME = "Rossler";
    static constexpr std::array<ParamRange, 3> PARAMS{{
        {"a", 0.02f, 0.45f, 0.02f, 0.35f, 0.2f},
        {"b", 0.05f, 1.00f, 0.05f, 1.00f, 0.2f},
        {"c", 1.00f, 15.0f, 3.00f, 15.0f, 5.7f},
    }};
    static constexpr math::vec3f X0{1.0f, 1.0f, 1.0f};

    static math::Rossler make(const ParamValues &p) {
        math::Rossler m;
        m.a = p[0];
        m.b = p[1];
        m.c = p[2];
        return m;
    }

    static Normalization normalization(const ParamValues &p) {
        return {0.0f, 1.05f * ((1.25f + 4.5f * p[0]) * p[2] + 3.0f)};
    }
};

struct HalvorsenTest {
    static constexpr const char *NAME = "Halvorsen";
    static constexpr std::array<ParamRange, 1> PARAMS{{
        {"a", 1.00f, 2.60f, 1.40f, 2.60f, 1.89f},
    }};
    // Not (1, 1, 1): with x = y = z the model decays to zero.
    static constexpr math::vec3f X0{1.0f, 0.0f, 0.0f};

    static math::Halvorsen make(const ParamValues &p) {
        math::Halvorsen m;
        m.a = p[0];
        return m;
    }

    static Normalization normalization(const ParamValues &) { return {-3.5f, 10.5f}; }
};

struct SprottTest {
    static constexpr const char *NAME = "Sprott";
    static constexpr std::array<ParamRange, 2> PARAMS{{
        {"a", 0.0f, 4.0f, 0.0f, 4.0f, 2.07f},
        {"b", 0.0f, 4.0f, 0.0f, 4.0f, 1.79f},
    }};
    static constexpr math::vec3f X0{1.0f, 1.0f, 1.0f};

    static math::Sprott make(const ParamValues &p) {
        math::Sprott m;
        m.a = p[0];
        m.b = p[1];
        return m;
    }

    // The peak is usually below 2.8, with rare spikes up to about 4.2
    static Normalization normalization(const ParamValues &) { return {0.0f, 4.5f}; }
};
