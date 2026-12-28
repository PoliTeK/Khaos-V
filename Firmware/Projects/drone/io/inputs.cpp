#include <daisy_seed.h>
#include "inputs.hpp"

using namespace khaos::io;
using namespace daisy;


InputHandles::InputHandles(UiEventQueue& queue)
    : event_queue_(queue) {}

void InputHandles::init_peripherals() {
    std::array<AdcChannelConfig, AdcChannels::ADC_NUM_CHANNELS> adc_config;

    // Setup Control Voltages
    adc_config[AdcChannels::ADC_CV0].InitSingle(seed::A0);
    adc_config[AdcChannels::ADC_CV1].InitSingle(seed::A1);
    adc.Init(adc_config.data(), adc_config.size());
    adc.Start();

    // Encoders
    encoders[Parameter1].Init(seed::D17, seed::D18, seed::D24);
    encoders[Parameter2].Init(seed::D19, seed::D20, seed::D25);
    encoders[ModelSelection].Init(seed::D2, seed::D3, seed::D26);
    encoders[DigitalScale].Init(seed::D13, seed::D14, seed::D27);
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
            // Update cumulative increments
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
