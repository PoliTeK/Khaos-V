#pragma once
#include <cstddef>
#include <cstdint>
#include "st7789/color565.h"

namespace st7789
{
/** What drawing calls take instead of a colour: a position in the palette. */
using ColorIndex = uint8_t;

/** Indices of the 16 colours every palette starts with. They are valid at
 *  both 8 and 4 bits per pixel. If you overwrite one of these entries, the
 *  name keeps pointing at the same index, whatever colour is now there. */
namespace pal
{
    constexpr ColorIndex BLACK      = 0;
    constexpr ColorIndex WHITE      = 1;
    constexpr ColorIndex RED        = 2;
    constexpr ColorIndex GREEN      = 3;
    constexpr ColorIndex BLUE       = 4;
    constexpr ColorIndex YELLOW     = 5;
    constexpr ColorIndex CYAN       = 6;
    constexpr ColorIndex MAGENTA    = 7;
    constexpr ColorIndex ORANGE     = 8;
    constexpr ColorIndex PURPLE     = 9;
    constexpr ColorIndex DARK_RED   = 10;
    constexpr ColorIndex DARK_GREEN = 11;
    constexpr ColorIndex DARK_BLUE  = 12;
    constexpr ColorIndex DARK_GREY  = 13;
    constexpr ColorIndex GREY       = 14;
    constexpr ColorIndex LIGHT_GREY = 15;
} // namespace pal

/** Colour table that turns the indices stored in a canvas into RGB565.
 *
 *  @tparam Bpp Bits per pixel of the canvas it is used with: 8 gives 256
 *              entries, 4 gives 16.
 *
 *  Entries 0 to 15 start as the named colours in `pal`. At 8 bpp, entries
 *  16 to 255 start black and are free for the application. */
template <int Bpp>
class Palette
{
    static_assert(Bpp == 4 || Bpp == 8, "Bpp must be 4 or 8");

  public:
    static constexpr size_t SIZE = size_t(1) << Bpp;

    constexpr Palette() : entries_{} { Reset(); }

    /// Restores the default colours
    /// The default palette only contains 16 colours regardless of `Bpp`.
    /// If `Bpp` == 8, the other colors have to be set separately.
    constexpr void Reset()
    {
        for(size_t i = 0; i < SIZE; i++)
            entries_[i] = colors::BLACK;
        entries_[pal::WHITE]      = colors::WHITE;
        entries_[pal::RED]        = colors::RED;
        entries_[pal::GREEN]      = colors::GREEN;
        entries_[pal::BLUE]       = colors::BLUE;
        entries_[pal::YELLOW]     = colors::YELLOW;
        entries_[pal::CYAN]       = colors::CYAN;
        entries_[pal::MAGENTA]    = colors::MAGENTA;
        entries_[pal::ORANGE]     = Color565::FromRgb(255, 140, 0);
        entries_[pal::PURPLE]     = Color565::FromRgb(130, 60, 220);
        entries_[pal::DARK_RED]   = Color565::FromRgb(110, 0, 0);
        entries_[pal::DARK_GREEN] = Color565::FromRgb(0, 90, 0);
        entries_[pal::DARK_BLUE]  = Color565::FromRgb(0, 0, 110);
        entries_[pal::DARK_GREY]  = Color565::FromRgb(64, 64, 64);
        entries_[pal::GREY]       = colors::GREY;
        entries_[pal::LIGHT_GREY] = Color565::FromRgb(192, 192, 192);
    }

    /** Changes one entry. Ignored if i is past the end of the palette. */
    constexpr void SetEntry(size_t i, Color565 c)
    {
        if(i < SIZE)
            entries_[i] = c;
    }

    /** Copies n colours into the palette from entry `first` on. Colours that
     *  would fall past the end are ignored. */
    constexpr void Set(const Color565* colors, size_t n, size_t first = 0)
    {
        for(size_t i = 0; i < n && first + i < SIZE; i++)
            entries_[first + i] = colors[i];
    }

    /** Fills entries first to last (inclusive) with a gradient, for example
     *  to shade a waveform by intensity. */
    constexpr void SetGradient(size_t  first,
                               size_t  last,
                               uint8_t r0,
                               uint8_t g0,
                               uint8_t b0,
                               uint8_t r1,
                               uint8_t g1,
                               uint8_t b1)
    {
        const int span = last > first ? int(last - first) : 1;
        for(size_t i = first; i <= last && i < SIZE; i++)
        {
            const int t = int(i - first);
            SetEntry(i,
                     Color565::FromRgb(uint8_t(r0 + (r1 - r0) * t / span),
                                       uint8_t(g0 + (g1 - g0) * t / span),
                                       uint8_t(b0 + (b1 - b0) * t / span)));
        }
    }

    /** Reads one entry; black if i is past the end of the palette. */
    constexpr Color565 Get(size_t i) const
    {
        return i < SIZE ? entries_[i] : colors::BLACK;
    }

    /** All SIZE entries, for the pixel expander. */
    constexpr const Color565* Data() const { return entries_; }

    private:
    Color565 entries_[SIZE];
};

} // namespace st7789
