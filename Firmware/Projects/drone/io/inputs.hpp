#pragma once

#include <array>

#include <daisy.h>

namespace khaos::io {
    /// @brief Sets how many 'ticks' cover the full range.
    /// Controls the resolution for encoder-controlled parameters.
    /// Does not necessarily match the number of ticks per full turn.
    constexpr uint16_t ROTARY_ENCODER_RANGE_TICKS = 32;

    enum InputId : std::uint8_t {
        // TODO: rename encoder ids for clarity
        Parameter1,
        Parameter2,
        ModelSelection,
        DigitalScale,
        NUM_ENCODERS
    };

    constexpr inline std::array<std::uint16_t, NUM_ENCODERS> ENCODER_IDS {
        Parameter1, Parameter2,
        ModelSelection, DigitalScale
    };
    
    /**
     *  @brief Bundle of input data coming from external hardware.
     */
    struct RawInputData {
        /// Ticks since the previous read (not cumulative)
        std::array<int8_t, NUM_ENCODERS> encoder_increments{0};

        std::array<bool, NUM_ENCODERS> switch_states{false};

        /// Control Voltages
        std::array<uint16_t, 2> cvs{0};
    };

    /**
     * Contains all hardware handles related to inputs.
     */
    struct InputHandles {
    private:
        daisy::UiEventQueue& event_queue_;

    public:
        daisy::AdcHandle adc;
        std::array<daisy::Encoder, NUM_ENCODERS> encoders;

        enum AdcChannels { ADC_CV0 = 0, ADC_CV1, ADC_NUM_CHANNELS };

        /// Initializes the struct without initializing the peripherals.
        InputHandles(daisy::UiEventQueue&);

        /// @brief Initialize ADC channels and GPIOs.
        void init_peripherals();

        /// Reads inputs and pushes events to the event queue.
        RawInputData read_inputs();
    };

}
