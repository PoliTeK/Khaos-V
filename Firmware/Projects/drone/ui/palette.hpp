#pragma once
#include "../io/display/display.hpp"
#include "st7789/color565.h"
#include "st7789/palette.h"

namespace khaos::palette {
    using namespace st7789;
    using ColorIndex = ColorIndex<display::BPP>;
    using Palette = Palette<display::BPP>;

    // Named after their use, so that a color can change without touching
    // the drawing code.
    // There is room for 16 colors.
    constexpr ColorIndex BACKGROUND{0}; // must be 0: the UI clears the screen with it
    constexpr ColorIndex TEXT{1};
    constexpr ColorIndex SELECTION{2}; // rectangle around the selected item
    constexpr ColorIndex WARNING{3};

    // Shades of the logo, from the darkest (LOGO) to the brightest (LOGO + LOGO_SHADES - 1).
    // It has 2 bits per pixel: the fourth and darkest color is BACKGROUND
    constexpr ColorIndex LOGO{4};
    constexpr size_t LOGO_SHADES = 3;

    // Shades of the graph trace, from the oldest part (GRAPH) to the newest
    // (GRAPH + GRAPH_SHADES - 1)
    constexpr ColorIndex GRAPH{7};
    constexpr size_t GRAPH_SHADES = 8;

    // TODO: choose the final colors
    constexpr Palette get_palette() {
        Palette p;
        p.SetEntry(BACKGROUND, Color565::FromRgb(0x18, 0x18, 0x18)); // dark grey
        p.SetEntry(TEXT, colors::WHITE);
        p.SetEntry(SELECTION, colors::WHITE);
        p.SetEntry(WARNING, Color565::FromRgb(0xFF, 0x8C, 0x00)); // orange

        // Even steps from the background to white
        p.SetGradient(LOGO, LOGO + LOGO_SHADES - 1,
                      0x65, 0x65, 0x65,
                      0xFF, 0xFF, 0xFF);

        // The oldest shade must stay brighter than the background
        p.SetGradient(GRAPH, GRAPH + GRAPH_SHADES - 1,
                      0x18, 0x48, 0x48,  // dark cyan
                      0x00, 0xFF, 0xFF); // cyan
        return p;
    }
}
