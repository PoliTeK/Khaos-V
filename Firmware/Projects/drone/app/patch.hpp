#pragma once

#include <array>
#include <cstdint>

#include "../engine/snapshot.hpp"
#include "../khaos_defs.hpp"
#include "../models/model_list.hpp"

// The state set by the user, and the rules to change it.
// Only the main loop can use this: the DAC callback receives an EngineSnapshot.

namespace khaos {
/// Which model receives the inputs from P1, P2 and the CVs
enum class ModelType : uint8_t {
    Analog1 = 0, // A1
    Analog2,     // A2
    Digital,     // D
    NUM_MODEL_TYPES
};

/// Parameter encoders. CV1 and CV2 act on the same parameters as P1 and P2.
enum class Knob : uint8_t { P1, P2 };

/// Marks a knob that does not control any parameter
constexpr uint8_t NO_PARAM = 0xFF;

/// Settings of a digital model. Each model keeps its own.
struct DigitalPatch {
    /// Values set by the user, without the CVs
    ParamValues base{};

    /// Parameters controlled by each knob: positions in ModelInfo::params, or NO_PARAM
    uint8_t p1 = 0, p2 = NO_PARAM;

    /// Multiplies ModelInfo::speed
    param_t speed{0.25f, 4.0f, 1.0f, mapping_log, "x", 2};
};

/// Settings of an analog model: wiper positions in [0, 1], without the CVs
struct AnalogPatch {
    float a = 0.5f, b = 0.5f;
};

/// Normalized control voltages, in [0, 1]
struct CvValues {
    float cv1 = 0.0f, cv2 = 0.0f;
};

/// Brightness of the display when the program starts, in %
constexpr float DEFAULT_BACKLIGHT = 70.0f;

struct PatchState {
    ModelType model_type = ModelType::Digital;

    AnalogPatch analog1, analog2;

    /// Position in MODELS
    uint8_t digital_model = 0;
    std::array<DigitalPatch, NUM_MODELS> digital;

    /// Brightness of the display, in %. It never reaches 0, or the user could not see
    /// the menu to turn it up again.
    param_t backlight{5.0f, 100.0f, DEFAULT_BACKLIGHT, mapping_log, "%", 0};

    /// Every model starts with its initial parameters
    PatchState();

    /// Moves through A1, A2 and D, stopping at both ends.
    void switch_type(int ticks);

    /// Changes the parameter controlled by a knob, within its limits.
    void turn_knob(Knob knob, int ticks);

    /// Chooses which parameter of the current digital model is controlled by a knob.
    /// The two knobs never control the same parameter: if P1 takes the one of P2, they are swapped.
    /// Returns false, without changing anything, if P2 tries to take the one of P1.
    bool assign_param(Knob knob, uint8_t param);

    /// Final parameters of the current digital model
    EngineSnapshot make_snapshot(const CvValues &cv) const;

    /// Final wiper positions of an analog model, in [0, 1].
    /// @param type Analog1 or Analog2
    AnalogPatch make_analog_values(ModelType type, const CvValues &cv) const;
};

} // namespace khaos
