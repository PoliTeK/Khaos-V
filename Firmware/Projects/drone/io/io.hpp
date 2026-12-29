#pragma once

#include <array>

#include <daisy_seed.h>

// All the connections between the Daisy Seed and the rest of the circuit.
// Change them here: the other files only use these names.
//
// D0-D30 are the digital names of the pins and A0-A11 the analog ones.
// Some pins have both: for example, D15 and A0 are the same pin.

namespace khaos::pins {
    using daisy::Pin;
    namespace seed = daisy::seed;

    /* --- Rotary encoders with push button (x4) --- */

    struct EncoderPins {
        Pin a, b;
        Pin button;
    };

    constexpr EncoderPins ENCODER_MODEL_SELECTION{seed::D2, seed::D3, seed::D26}; // MS
    constexpr EncoderPins ENCODER_DISPLAY_SCALE{seed::D13, seed::D14, seed::D27}; // DS
    constexpr EncoderPins ENCODER_PARAMETER1{seed::D17, seed::D18, seed::D24};    // P1
    constexpr EncoderPins ENCODER_PARAMETER2{seed::D19, seed::D20, seed::D25};    // P2

    /* --- Input jacks for the control voltages (x2) --- */
    // They must be analog pins (A0-A11)

    constexpr Pin CV1 = seed::A0; // D15
    constexpr Pin CV2 = seed::A1; // D16

    /* --- Digital potentiometers of the analog models (I2C) --- */
    // The pins must belong to the peripheral

    constexpr auto DIGIPOT_I2C = daisy::I2CHandle::Config::Peripheral::I2C_1;
    constexpr Pin DIGIPOT_SCL = seed::D11;
    constexpr Pin DIGIPOT_SDA = seed::D12;

    /* --- ST7789 display (SPI) --- */
    // Clock and data must belong to the peripheral. The others can be any pin

    constexpr auto DISPLAY_SPI = daisy::SpiHandle::Config::Peripheral::SPI_1;
    constexpr Pin DISPLAY_SCLK = seed::D8;
    constexpr Pin DISPLAY_MOSI = seed::D10;
    constexpr Pin DISPLAY_CS = seed::D7;
    constexpr Pin DISPLAY_DC = seed::D28; // data/command
    // TODO: choose the right one. This is also the first LED: using that LED would
    // reset the display
    constexpr Pin DISPLAY_RESET = seed::D4;

    /* --- LEDs (x3) --- */

    constexpr std::array<Pin, 3> LEDS{seed::D4, seed::D5, seed::D6};

    /* --- Not connected --- */
    // D0, D1, D9, D21 (A6), D29, D30
}
