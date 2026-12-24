#pragma once
#include <daisy_seed.h>
#include "st7789/st7789_display.h"
#include "st7789/st7789_panel.h"

namespace khaos::display {
    /// Bits per pixel
    constexpr size_t BPP = 4;
    constexpr st7789::Rotation ROTATION = st7789::Rotation::R180;

    using DisplayDriver = st7789::ST7789Display<BPP>;

    // Display Dimensions
    constexpr uint16_t WIDTH  = 240;
    constexpr uint16_t HEIGHT = 240;

    // TODO: move to menu.hpp
    constexpr uint8_t ROW_H = 24; // menu row: font height+margin
    constexpr uint8_t TEXT_X = 8; // left text margin

    // SPI pin configuration
    constexpr daisy::Pin SPI_SCLK = daisy::seed::D8;
    constexpr daisy::Pin SPI_MOSI = daisy::seed::D10;
    constexpr daisy::Pin SPI_NSS  = daisy::seed::D7;

    // Other pins required by the display
    constexpr daisy::Pin DC_PIN = daisy::seed::D28;
    constexpr daisy::Pin RESET_PIN = daisy::seed::D4; //TODO: choose the right one
}
