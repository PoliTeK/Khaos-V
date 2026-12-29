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
}
