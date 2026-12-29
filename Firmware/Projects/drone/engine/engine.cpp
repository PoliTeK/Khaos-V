#include "engine.hpp"

#include <algorithm>

#include "../math/remap.hpp"

using namespace khaos;
using math::vec2f;
using math::vec3f;

/// One output sample out of this many goes to the graph
constexpr uint32_t SAMPLE_DECIMATION = OUTPUT_SAMPLE_RATE / GRAPH_SAMPLE_RATE;

static_assert((SAMPLE_DECIMATION & (SAMPLE_DECIMATION - 1)) == 0,
    "must be a power of 2");

/// Time the normalization takes to cover about 2/3 of a change.
/// Without this, turning a knob would cause steps in the output CVs.
constexpr float SMOOTHING_TIME = 0.05f; // seconds
constexpr float SMOOTHING = 1.0f / (SMOOTHING_TIME * static_cast<float>(OUTPUT_SAMPLE_RATE));

bool Engine::init() {
    writer_ = snapshots_.get_writer();
    reader_ = snapshots_.get_reader();
    if (!writer_ || !reader_) {
        return false;
    }

    for (size_t i = 0; i < NUM_MODELS; i++) {
        oscillators_[i].init(MODELS[i], static_cast<float>(OUTPUT_SAMPLE_RATE));
        normalizations_[i] = MODELS[i].normalization(initial_params(MODELS[i]));
    }
    return true;
}

void Engine::publish(const EngineSnapshot &snapshot) { writer_.publish(snapshot); }

void Engine::process(uint16_t **out, size_t size) {
    // Take the newest snapshot, if the main loop published one
    reader_.try_swap();
    const EngineSnapshot &snapshot = reader_.data();
    const ModelInfo &model = MODELS[snapshot.model];

    if (snapshot.model != current_model_) {
        current_model_ = snapshot.model;
        trace_length_.store(0, std::memory_order_release);
    }

    Oscillator &oscillator = oscillators_[snapshot.model];
    oscillator.set_params(snapshot.params);
    oscillator.set_speed(snapshot.speed);

    Normalization &norm = normalizations_[snapshot.model];
    const Normalization target = model.normalization(snapshot.params);

    for (size_t i = 0; i < size; i++) {
        vec3f state = oscillator.step();

        // The limits of the parameters avoid this, but changing them
        // while the model runs can still throw it off its attractor
        if (oscillator.has_diverged()) {
            oscillator.reset();
            state = model.x0;
            reset_count_.fetch_add(1, std::memory_order_relaxed);
            trace_length_.store(0, std::memory_order_release);
        }

        norm.center = norm.center + (target.center - norm.center) * SMOOTHING;
        norm.half_range += (target.half_range - norm.half_range) * SMOOTHING;

        // TODO: allow user to read .z()
        const vec3f normalized = (state - norm.center) / norm.half_range;
        const float x = std::clamp(normalized.x(), -1.0f, 1.0f);
        const float y = std::clamp(normalized.y(), -1.0f, 1.0f);

        out[0][i] = map_to_dac(x);
        out[1][i] = map_to_dac(y);

        if (sample_num_++ % SAMPLE_DECIMATION == 0) {
            samples_.push(vec2f{x, y});
            trace_length_.fetch_add(1, std::memory_order_release);
        }
    }
}
