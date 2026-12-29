#include "oscillator.hpp"

#include <algorithm>
#include <cmath>

using namespace khaos;
using math::vec3f;

/// Maximum integration step: beyond this the result is not accurate
constexpr float MAX_DT = 0.01f;

/// No attractor gets anywhere near this value
constexpr float MAX_STATE = 1000.0f;

/// Runge-Kutta 4 integration step
static vec3f rk4(const ModelInfo &model, vec3f x, const ParamValues &p, float dt) {
    const vec3f k1 = model.gradient(x, p);
    const vec3f k2 = model.gradient(x + dt * k1 / 2.0f, p);
    const vec3f k3 = model.gradient(x + dt * k2 / 2.0f, p);
    const vec3f k4 = model.gradient(x + dt * k3, p);

    return x + dt * (k1 + 2.0f * k2 + 2.0f * k3 + k4) / 6.0f;
}

void Oscillator::init(const ModelInfo &model, float sample_rate) {
    model_ = &model;
    params_ = initial_params(model);
    sample_rate_ = sample_rate;

    set_speed(1.0f);
    reset();
}

void Oscillator::set_params(const ParamValues &params) { params_ = params; }

void Oscillator::set_speed(float multiplier) {
    const float sample_dt = model_->speed * multiplier / sample_rate_;
    substeps_ = std::max<size_t>(1, std::ceil(sample_dt / MAX_DT));
    dt_ = sample_dt / static_cast<float>(substeps_);
}

void Oscillator::reset() { state_ = model_->x0; }

vec3f Oscillator::step() {
    for (size_t i = 0; i < substeps_; i++) {
        state_ = rk4(*model_, state_, params_, dt_);
    }
    return state_;
}

bool Oscillator::has_diverged() const {
    for (size_t i = 0; i < state_.size(); i++) {
        // Written this way so that NaN counts as diverged too
        if (!(std::fabs(state_[i]) < MAX_STATE)) {
            return true;
        }
    }
    return false;
}
