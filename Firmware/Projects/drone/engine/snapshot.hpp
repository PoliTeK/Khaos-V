#pragma once

#include <cstdint>

#include "../models/model_list.hpp"

namespace khaos {
/// Everything the DAC callback needs from the main loop.
/// Always published as a whole, through a TriBuf.
struct EngineSnapshot {
    /// Position in MODELS
    uint8_t model = 0;

    /// Final values: base set by the user + CVs
    ParamValues params = initial_params(MODELS[0]);

    /// Multiplies ModelInfo::speed
    float speed = 1.0f;
};
} // namespace khaos
