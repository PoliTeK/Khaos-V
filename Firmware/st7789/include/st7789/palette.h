#pragma once
#include <cstddef>
#include <cstdint>
#include "st7789/color565.h"

namespace st7789
{
/** What drawing calls take instead of a colour: a position in the palette.
 *
 *  Numbers don't convert by themselves, and neither do indices of different
 *  depths, so an index made for one depth can't be used at another by mistake:
 *
 *      constexpr ColorIndex<4> TRACE{4};
 *      canvas4.Fill(TRACE);     // canvas4 is an IndexedCanvas<4>
 *      canvas4.Fill(TRACE + 1); // the next entry
 *      canvas2.Fill(TRACE);     // does not compile
 *
 *  The type only knows the depth. If you use two palettes of the same depth,
 *  it can't tell their indices apart.
 *
 *  @tparam Bpp Bits per pixel of the canvas and palette it belongs to. */
template <int Bpp>
class ColorIndex
{
    static_assert(Bpp == 1 || Bpp == 2 || Bpp == 4 || Bpp == 8,
                  "Bpp must be 1, 2, 4 or 8");

  public:
    /** Only the low Bpp bits of i are kept: choosing a number that fits is up
     *  to you. */
    constexpr explicit ColorIndex(int i) : value_(uint8_t(i & ((1 << Bpp) - 1)))
    {
    }

    constexpr uint8_t Value() const { return value_; }

    constexpr ColorIndex operator+(int n) const { return ColorIndex(value_ + n); }
    constexpr ColorIndex operator-(int n) const { return ColorIndex(value_ - n); }

    constexpr bool operator==(ColorIndex other) const { return value_ == other.value_; }
    constexpr bool operator!=(ColorIndex other) const { return value_ != other.value_; }

  private:
    uint8_t value_;
};

// Names for the colours a palette starts with. The number is the bits per
// pixel: use pal4 with an IndexedCanvas<4> or an ST7789Display<4>, and so on.
// A name that is in more than one of them has the same index and the same
// colour in all of them.
//
// If you overwrite an entry of the palette, its name keeps pointing at the same
// index, whatever colour is now there.

namespace pal1
{
    constexpr ColorIndex<1> BLACK{0};
    constexpr ColorIndex<1> WHITE{1};
} // namespace pal1

namespace pal2
{
    constexpr ColorIndex<2> BLACK{pal1::BLACK.Value()};
    constexpr ColorIndex<2> WHITE{pal1::WHITE.Value()};
    constexpr ColorIndex<2> RED{2};
    constexpr ColorIndex<2> GREEN{3};
} // namespace pal2

namespace pal4
{
    constexpr ColorIndex<4> BLACK{pal2::BLACK.Value()};
    constexpr ColorIndex<4> WHITE{pal2::WHITE.Value()};
    constexpr ColorIndex<4> RED{pal2::RED.Value()};
    constexpr ColorIndex<4> GREEN{pal2::GREEN.Value()};
    constexpr ColorIndex<4> BLUE{4};
    constexpr ColorIndex<4> YELLOW{5};
    constexpr ColorIndex<4> CYAN{6};
    constexpr ColorIndex<4> MAGENTA{7};
    constexpr ColorIndex<4> ORANGE{8};
    constexpr ColorIndex<4> PURPLE{9};
    constexpr ColorIndex<4> DARK_RED{10};
    constexpr ColorIndex<4> DARK_GREEN{11};
    constexpr ColorIndex<4> DARK_BLUE{12};
    constexpr ColorIndex<4> DARK_GREY{13};
    constexpr ColorIndex<4> GREY{14};
    constexpr ColorIndex<4> LIGHT_GREY{15};
} // namespace pal4

/** The first 16 of 256 entries. The others have no names. */
namespace pal8
{
    constexpr ColorIndex<8> BLACK{pal4::BLACK.Value()};
    constexpr ColorIndex<8> WHITE{pal4::WHITE.Value()};
    constexpr ColorIndex<8> RED{pal4::RED.Value()};
    constexpr ColorIndex<8> GREEN{pal4::GREEN.Value()};
    constexpr ColorIndex<8> BLUE{pal4::BLUE.Value()};
    constexpr ColorIndex<8> YELLOW{pal4::YELLOW.Value()};
    constexpr ColorIndex<8> CYAN{pal4::CYAN.Value()};
    constexpr ColorIndex<8> MAGENTA{pal4::MAGENTA.Value()};
    constexpr ColorIndex<8> ORANGE{pal4::ORANGE.Value()};
    constexpr ColorIndex<8> PURPLE{pal4::PURPLE.Value()};
    constexpr ColorIndex<8> DARK_RED{pal4::DARK_RED.Value()};
    constexpr ColorIndex<8> DARK_GREEN{pal4::DARK_GREEN.Value()};
    constexpr ColorIndex<8> DARK_BLUE{pal4::DARK_BLUE.Value()};
    constexpr ColorIndex<8> DARK_GREY{pal4::DARK_GREY.Value()};
    constexpr ColorIndex<8> GREY{pal4::GREY.Value()};
    constexpr ColorIndex<8> LIGHT_GREY{pal4::LIGHT_GREY.Value()};
} // namespace pal8

/** Colour table that turns the indices stored in a canvas into RGB565.
 *
 *  @tparam Bpp Bits per pixel of the canvas it is used with: 8 gives 256
 *              entries, 4 gives 16, 2 gives 4 and 1 gives 2.
 *
 *  The entries start as the colours named in `pal1`, `pal2`, `pal4` or `pal8`.
 *  At 8 bpp, entries 16 to 255 start black and are free for the application. */
template <int Bpp>
class Palette
{
    static_assert(Bpp == 1 || Bpp == 2 || Bpp == 4 || Bpp == 8,
                  "Bpp must be 1, 2, 4 or 8");

  public:
    static constexpr size_t SIZE = size_t(1) << Bpp;

    constexpr Palette() : entries_{} { Reset(); }

    /// Restores the default colours.
    /// There are 16 of them; with fewer entries, only the first ones are used.
    /// If `Bpp` == 8, the other entries become black and have to be set separately.
    constexpr void Reset()
    {
        // In the order of the names in pal4.
        const Color565 defaults[16] = {
            colors::BLACK,
            colors::WHITE,
            colors::RED,
            colors::GREEN,
            colors::BLUE,
            colors::YELLOW,
            colors::CYAN,
            colors::MAGENTA,
            Color565::FromRgb(255, 140, 0),   // ORANGE
            Color565::FromRgb(130, 60, 220),  // PURPLE
            Color565::FromRgb(110, 0, 0),     // DARK_RED
            Color565::FromRgb(0, 90, 0),      // DARK_GREEN
            Color565::FromRgb(0, 0, 110),     // DARK_BLUE
            Color565::FromRgb(64, 64, 64),    // DARK_GREY
            colors::GREY,
            Color565::FromRgb(192, 192, 192), // LIGHT_GREY
        };
        for(size_t i = 0; i < SIZE; i++)
            entries_[i] = i < 16 ? defaults[i] : colors::BLACK;
    }

    /** Changes one entry. */
    constexpr void SetEntry(ColorIndex<Bpp> i, Color565 c) { entries_[i.Value()] = c; }

    /** Copies n colours into the palette from entry `first` on. Colours that
     *  would fall past the end are ignored. */
    constexpr void Set(const Color565* colors,
                       size_t          n,
                       ColorIndex<Bpp> first = ColorIndex<Bpp>(0))
    {
        for(size_t i = 0; i < n && first.Value() + i < SIZE; i++)
            entries_[first.Value() + i] = colors[i];
    }

    /** Fills entries first to last (inclusive) with a gradient, for example
     *  to shade a waveform by intensity. */
    constexpr void SetGradient(ColorIndex<Bpp> first,
                               ColorIndex<Bpp> last,
                               uint8_t         r0,
                               uint8_t         g0,
                               uint8_t         b0,
                               uint8_t         r1,
                               uint8_t         g1,
                               uint8_t         b1)
    {
        const int span = last.Value() > first.Value() ? last.Value() - first.Value() : 1;
        for(int i = first.Value(); i <= last.Value(); i++)
        {
            const int t = i - first.Value();
            entries_[i] = Color565::FromRgb(uint8_t(r0 + (r1 - r0) * t / span),
                                            uint8_t(g0 + (g1 - g0) * t / span),
                                            uint8_t(b0 + (b1 - b0) * t / span));
        }
    }

    /** Reads one entry. */
    constexpr Color565 Get(ColorIndex<Bpp> i) const { return entries_[i.Value()]; }

    /** All SIZE entries, for the pixel expander. */
    constexpr const Color565* Data() const { return entries_; }

    private:
    Color565 entries_[SIZE];
};

} // namespace st7789
