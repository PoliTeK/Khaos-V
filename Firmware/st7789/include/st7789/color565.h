#pragma once
#include <cstdint>

namespace st7789
{
/** 16-bit RGB565 colour, stored byte-swapped so it can be copied to the
 *  panel as-is (the ST7789 expects big-endian pixels, the STM32 is
 *  little-endian). All conversions are constexpr: zero runtime cost. */
struct Color565
{
    uint16_t wire; /**< Value in memory order, ready for SPI. */

    /** From a native RGB565 value (R in bits 15..11). */
    static constexpr Color565 FromRaw(uint16_t rgb565)
    {
        return Color565{static_cast<uint16_t>((rgb565 >> 8) | (rgb565 << 8))};
    }

    /** From 8-bit-per-channel RGB; low bits are truncated. */
    static constexpr Color565 FromRgb(uint8_t r, uint8_t g, uint8_t b)
    {
        return FromRaw(static_cast<uint16_t>(((r & 0xF8) << 8)
                                             | ((g & 0xFC) << 3) | (b >> 3)));
    }

    /** Back to native RGB565. */
    constexpr uint16_t Raw() const
    {
        return static_cast<uint16_t>((wire >> 8) | (wire << 8));
    }

    constexpr bool operator==(Color565 o) const { return wire == o.wire; }
    constexpr bool operator!=(Color565 o) const { return wire != o.wire; }
};

namespace colors
{
    constexpr Color565 BLACK   = Color565::FromRgb(0, 0, 0);
    constexpr Color565 WHITE   = Color565::FromRgb(255, 255, 255);
    constexpr Color565 RED     = Color565::FromRgb(255, 0, 0);
    constexpr Color565 GREEN   = Color565::FromRgb(0, 255, 0);
    constexpr Color565 BLUE    = Color565::FromRgb(0, 0, 255);
    constexpr Color565 YELLOW  = Color565::FromRgb(255, 255, 0);
    constexpr Color565 CYAN    = Color565::FromRgb(0, 255, 255);
    constexpr Color565 MAGENTA = Color565::FromRgb(255, 0, 255);
    constexpr Color565 GREY    = Color565::FromRgb(128, 128, 128);
} // namespace colors

static_assert(colors::RED.Raw() == 0xF800, "RGB565 packing");
static_assert(colors::RED.wire == 0x00F8, "byte swap");

} // namespace st7789
