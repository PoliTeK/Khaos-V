#include <daisy_seed.h>
#include "inputs.hpp"
#include "io.hpp"

using namespace khaos::io;
using namespace daisy;


InputHandles::InputHandles(UiEventQueue& queue)
    : event_queue_(queue) {}

void InputHandles::init_peripherals() {
    std::array<AdcChannelConfig, AdcChannels::ADC_NUM_CHANNELS> adc_config;

    // Setup Control Voltages
    adc_config[AdcChannels::ADC_CV0].InitSingle(pins::CV1);
    adc_config[AdcChannels::ADC_CV1].InitSingle(pins::CV2);
    adc.Init(adc_config.data(), adc_config.size());
    adc.Start();

    // Encoders
    const auto init_encoder = [this](EncoderId id, const pins::EncoderPins &p) {
        encoders[id].Init(p.a, p.b, p.button);
    };
    init_encoder(Parameter1, pins::ENCODER_PARAMETER1);
    init_encoder(Parameter2, pins::ENCODER_PARAMETER2);
    init_encoder(ModelSelection, pins::ENCODER_MODEL_SELECTION);
    init_encoder(DisplayScale, pins::ENCODER_DISPLAY_SCALE);
}

RawInputData InputHandles::read_inputs() {
    RawInputData data;

    /* Encoders */
    for (size_t i = 0; i < encoders.size(); i++) {
        encoders[i].Debounce();

        // if 16 bits are not enough, there are problems worse than overflow...
        auto inc = static_cast<int8_t>(encoders[i].Increment());
        data.encoder_increments[i] += inc;

        if (inc != 0) {
            // Notify the UI
            event_queue_.AddEncoderTurned(ENCODER_IDS[i], inc, ROTARY_ENCODER_RANGE_TICKS);
        }

        // Gather switch data
        data.switch_states[i] = encoders[i].Pressed();

        if (encoders[i].RisingEdge()) {
            event_queue_.AddEncoderActivityChanged(ENCODER_IDS[i], true);
        }

        if (encoders[i].FallingEdge()) {
            event_queue_.AddEncoderActivityChanged(ENCODER_IDS[i], false);
        }
    }

    /* Control Voltages */
    data.cvs[0] = adc.Get(ADC_CV0);
    data.cvs[1] = adc.Get(ADC_CV1);

    return data;
}
