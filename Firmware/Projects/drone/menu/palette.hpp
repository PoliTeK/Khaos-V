#pragma once
#include "../io/display/display.hpp"
#include "st7789/color565.h"
#include "st7789/palette.h"

#include <array>

namespace khaos::palette {
    using namespace st7789;
    using Palette = Palette<display::BPP>;

    constexpr std::array<Color565, 16> COLORS{
        colors::BLACK,
        colors::WHITE,

        // TODO: Replace with other colors
        Color565::FromRgb(0x18, 0x18, 0x18), // dark grey
        colors::WHITE,
        colors::WHITE,
        colors::WHITE,
        colors::WHITE,
        colors::WHITE,
        colors::WHITE,
        colors::WHITE,
        colors::WHITE,
        colors::WHITE,
        colors::WHITE,
        colors::WHITE,
        colors::WHITE,
        colors::WHITE,
    };

    constexpr Palette get_palette() {
        Palette p;
        p.Set(COLORS.data(), COLORS.size());
        return p;
    }

    // Must match the colors chosen in `COLORS`
    constexpr ColorIndex BLACK = 0;
    constexpr ColorIndex TEXT = 1; // white
    constexpr ColorIndex BACKGROUND = 2; // dark grey
    /*
    constexpr ColorIndex BLACK = 0;
    constexpr ColorIndex BLACK = 0;
    constexpr ColorIndex BLACK = 0;
    constexpr ColorIndex BLACK = 0;
    constexpr ColorIndex BLACK = 0;
    constexpr ColorIndex BLACK = 0;
    constexpr ColorIndex BLACK = 0;
    constexpr ColorIndex BLACK = 0;
    */
}
