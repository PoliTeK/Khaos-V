#pragma once

#include <cstddef>

#include "../math/vecmath.hpp"
#include "../models/model_info.hpp"

namespace khaos {
/// Runs a digital model, producing one state per output sample.
class Oscillator {
  public:
    /// Must be called before any other function.
    /// @param model Must outlive the oscillator
    /// @param sample_rate Output samples per second
    /// @param speed Model time that passes in one second of output
    void init(const ModelInfo &model, float sample_rate, float speed);

    void set_params(const ParamValues &params);

    /// Goes back to the starting point, keeping the parameters.
    void reset();

    /// Advances the model by one output sample.
    math::vec3f step();

    /// True if the state is not usable any more; call reset() to recover.
    [[nodiscard]] bool has_diverged() const;

  private:
    const ModelInfo *model_ = nullptr;
    ParamValues params_{};
    math::vec3f state_{};

    /// Each output sample takes `substeps_` integration steps of `dt_`
    size_t substeps_ = 1;
    float dt_ = 0.0f;
};
} // namespace khaos
