#include "patch.hpp"

#include <algorithm>

namespace khaos {
/// Change for each encoder tick, as a fraction of the parameter range
constexpr float DIGITAL_STEP = 1.0f / 20.0f;
constexpr float ANALOG_STEP = 1.0f / 32.0f;

/// Depth of the CV modulation, as a fraction of the parameter range.
/// A full-scale CV shifts the parameter by CV_DEPTH * (max - min).
constexpr float CV_DEPTH = 0.5f;

/// Moves a parameter by a fraction of its range, within its limits
static void shift_param(ParamValues &values, uint8_t param, const ModelInfo &model, float amount) {
    if (param >= model.num_params) {
        return; // NO_PARAM
    }
    const ParamInfo &info = model.params[param];
    values[param] =
        std::clamp(values[param] + amount * (info.max - info.min), info.min, info.max);
}

static void shift_wiper(float &wiper, float amount) {
    wiper = std::clamp(wiper + amount, 0.0f, 1.0f);
}

PatchState::PatchState() {
    for (size_t i = 0; i < NUM_MODELS; i++) {
        digital[i].base = initial_params(MODELS[i]);
        digital[i].p1 = 0;
        digital[i].p2 = MODELS[i].num_params > 1 ? 1 : NO_PARAM;
    }
}

void turn_knob(PatchState &patch, Knob knob, int ticks) {
    const float amount = static_cast<float>(ticks);

    if (patch.model_type == ModelType::Digital) {
        DigitalPatch &digital = patch.digital[patch.digital_model];
        const uint8_t param = knob == Knob::P1 ? digital.p1 : digital.p2;
        shift_param(digital.base, param, MODELS[patch.digital_model], amount * DIGITAL_STEP);
    } else {
        AnalogPatch &analog =
            patch.model_type == ModelType::Analog1 ? patch.analog1 : patch.analog2;
        shift_wiper(knob == Knob::P1 ? analog.a : analog.b, amount * ANALOG_STEP);
    }
}

bool assign_param(PatchState &patch, Knob knob, uint8_t param) {
    if (param >= MODELS[patch.digital_model].num_params) {
        return false;
    }

    DigitalPatch &digital = patch.digital[patch.digital_model];

    if (knob == Knob::P1) {
        if (param == digital.p2) {
            digital.p2 = digital.p1;
        }
        digital.p1 = param;
        return true;
    }

    if (param == digital.p1) {
        return false;
    }
    digital.p2 = param;
    return true;
}

EngineSnapshot PatchState::make_snapshot(const CvValues &cv) const {
    const DigitalPatch &digital_patch = digital[digital_model];

    EngineSnapshot snapshot;
    snapshot.model = digital_model;
    snapshot.params = digital_patch.base;

    if (model_type == ModelType::Digital) {
        const ModelInfo &model = MODELS[digital_model];
        shift_param(snapshot.params, digital_patch.p1, model, cv.cv1 * CV_DEPTH);
        shift_param(snapshot.params, digital_patch.p2, model, cv.cv2 * CV_DEPTH);
    }

    return snapshot;
}

AnalogPatch PatchState::make_analog_values(ModelType type, const CvValues &cv) const {
    AnalogPatch values = type == ModelType::Analog1 ? analog1 : analog2;

    if (model_type == type) {
        shift_wiper(values.a, cv.cv1 * CV_DEPTH);
        shift_wiper(values.b, cv.cv2 * CV_DEPTH);
    }

    return values;
}
} // namespace khaos
