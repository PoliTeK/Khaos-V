#pragma once
#include <cstdint>

namespace st7789
{
/** An image for IndexedCanvas::DrawBitmap(). It only points to the pixels, so
 *  it is cheap to copy, and the pixels can stay in flash:
 *
 *      static const uint8_t   LOGO_DATA[] = {0x3C, 0x42, ...};
 *      static const Bitmap<1> LOGO        = {LOGO_DATA, 120, 120};
 *
 *  Pixels are small numbers, not colours. DrawBitmap() takes a list that says
 *  which palette index each number is drawn with, so the same image can be
 *  drawn in different colours. The depth of the image does not have to match
 *  the depth of the canvas.
 *
 *  Data layout: rows from top to bottom, pixels from left to right, with the
 *  leftmost pixel in the highest bits of a byte. Every row starts on a new
 *  byte, so a row takes (width * Bpp + 7) / 8 bytes.
 *
 *  @tparam Bpp Bits per pixel: 1 (2 colours), 2 (4 colours) or 4 (16
 *              colours). */
template <int Bpp>
struct Bitmap
{
    static_assert(Bpp == 1 || Bpp == 2 || Bpp == 4, "Bpp must be 1, 2 or 4");

    const uint8_t* data;
    int16_t        width;  /**< In pixels. */
    int16_t        height; /**< In pixels. */
};

} // namespace st7789
