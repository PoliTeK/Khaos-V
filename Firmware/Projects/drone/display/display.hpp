#pragma once
#include <daisy_seed.h> 
#include "st7789/st7789_ui.h"

namespace khaos::display {
    constexpr int DISPLAY_BPP = 4;
    using DisplayDriver = st7789::ST7789Display<DISPLAY_BPP>;
    
    // Display Dimensions
    constexpr uint16_t DISP_W = 240;
    constexpr uint16_t DISP_H = 240;
    constexpr uint8_t ROW_H = 24; // menu row: font height+margin
    constexpr uint8_t TEXT_X = 8; // left text margin

    // SPI pin configuration
    constexpr daisy::Pin SCLK_PIN = daisy::seed::D8;
    constexpr daisy::Pin MOSI_PIN = daisy::seed::D10;
    constexpr daisy::Pin NSS_PIN  = daisy::seed::D7;

    // Other pins required by the display
    constexpr daisy::Pin DC_PIN = daisy::seed::D28;
    constexpr daisy::Pin RESET_PIN = daisy::seed::D2;

    daisy::UiCanvasDescriptor init(DisplayDriver &display);
}
