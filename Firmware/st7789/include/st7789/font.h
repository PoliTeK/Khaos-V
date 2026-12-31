#pragma once
#include <cstdint>
#include "util/oled_fonts.h"

namespace st7789
{
/** The pixels of one character. */
struct Glyph
{
    const uint16_t* rows;    /**< One value per row; bit 15 is the left pixel. */
    uint8_t         width;   /**< Pixels used in each row, 16 at most. */
    uint8_t         height;  /**< Number of rows. */
    uint8_t         advance; /**< Distance to the start of the next character. */
};

/** A font, as taken by the text calls of IndexedCanvas.
 *
 *  You rarely need to name this type. libDaisy's fonts convert to it, so
 *  they can be passed directly:
 *
 *      canvas.DrawString(4, 4, "LORENZ", Font_7x10, pal8::WHITE);
 *
 *  libDaisy provides Font_6x8, Font_7x10, Font_11x18 and Font_16x26 (width x
 *  height in pixels). Newer versions add Font_4x6, Font_4x8, Font_5x8 and
 *  Font_6x7.
 *
 *  They contain the ASCII characters from space to '~'. Anything else,
 *  including accented letters and line breaks, is shown as '?'. An accented
 *  letter in a UTF-8 source file is two bytes long, so it shows as "??".
 *
 *  Text drawing only uses GetGlyph() and Height(), so another font format
 *  can be added here later without changing the canvas or its callers. */
class Font
{
  public:
    /** Wraps a libDaisy font. Implicit on purpose, see above. */
    Font(const FontDef& def)
    : data_(def.data), width_(def.FontWidth), height_(def.FontHeight)
    {
    }

    Glyph GetGlyph(char ch) const
    {
        const uint8_t code  = static_cast<uint8_t>(ch);
        const uint8_t shown = (code < FIRST || code > LAST) ? '?' : code;
        return {data_ + (shown - FIRST) * height_, width_, height_, width_};
    }

    /** Height of a line of text in pixels. */
    uint8_t Height() const { return height_; }

  private:
    static constexpr uint8_t FIRST = 32;  // space
    static constexpr uint8_t LAST  = 126; // '~'

    const uint16_t* data_;
    uint8_t         width_;
    uint8_t         height_;
};

} // namespace st7789
