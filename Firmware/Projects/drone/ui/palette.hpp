#pragma once
#include "../io/display/display.hpp"
#include "st7789/color565.h"
#include "st7789/palette.h"

namespace khaos::palette {
    using namespace st7789;
    using Palette = Palette<display::BPP>;

    // Named after their use, so that a color can change without touching
    // the drawing code.
    // There is room for 16 colors.
    constexpr ColorIndex BACKGROUND = 0; // must be 0: the UI clears the screen with it
    constexpr ColorIndex TEXT = 1;
    constexpr ColorIndex GRAPH = 2;
    constexpr ColorIndex SELECTION = 3; // rectangle around the selected item
    constexpr ColorIndex WARNING = 4;

    // TODO: choose the final colors
    constexpr Palette get_palette() {
        Palette p;
        p.SetEntry(BACKGROUND, Color565::FromRgb(0x18, 0x18, 0x18)); // dark grey
        p.SetEntry(TEXT, colors::WHITE);
        p.SetEntry(GRAPH, colors::CYAN);
        p.SetEntry(SELECTION, colors::WHITE);
        p.SetEntry(WARNING, Color565::FromRgb(0xFF, 0x8C, 0x00)); // orange
        return p;
    }
}
