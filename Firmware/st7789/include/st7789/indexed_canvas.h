#pragma once
#include <cstddef>
#include <cstdint>
#include "hid/disp/graphics_common.h" // daisy::Rectangle, daisy::Alignment
#include "st7789/bitmap.h"
#include "st7789/font.h"
#include "st7789/geometry.h"
#include "st7789/palette.h"

namespace st7789
{
/** Bytes per row of a canvas. Below 8 bpp several pixels share a byte, with
 *  the leftmost one in the highest bits. The width is rounded up so that every
 *  row starts on a new byte. */
constexpr size_t CanvasStride(int bpp, int width)
{
    return (size_t(width) * size_t(bpp) + 7) / 8;
}

/** Bytes needed for a whole canvas. Use it to size the buffer:
 *
 *      uint8_t buffer[st7789::CanvasBytes(8, 240, 240)];
 */
constexpr size_t CanvasBytes(int bpp, int width, int height)
{
    return CanvasStride(bpp, width) * size_t(height);
}

/** Draws into a memory buffer of palette indices. It never touches the
 *  display or any hardware.
 *
 *  - The buffer belongs to the caller; the canvas allocates nothing.
 *  - Every call clips to the canvas, so any coordinates are safe.
 *  - Before Attach() the canvas is 0 x 0 and drawing does nothing.
 *  - Below 8 bpp the rows have the same layout as in a Bitmap of that depth, so
 *    the buffer can be drawn on another canvas with DrawBitmap().
 *
 *  @tparam Bpp Bits per pixel: 8 (256 colours), 4 (16), 2 (4) or 1 (2). Fewer
 *              bits take less memory but are slightly slower to draw. */
template <int Bpp>
class IndexedCanvas
{
    static_assert(Bpp == 1 || Bpp == 2 || Bpp == 4 || Bpp == 8,
                  "Bpp must be 1, 2, 4 or 8");

  public:
    /** Sets the buffer to draw into.
     *  @param buffer At least CanvasBytes(Bpp, width, height) bytes. Its
     *                contents are left as they are; call Fill() to clear it. */
    void Attach(uint8_t* buffer, int16_t width, int16_t height);

    /** Fills the whole canvas. */
    void Fill(ColorIndex<Bpp> c);

    /** Draws one pixel. */
    void DrawPixel(int16_t x, int16_t y, ColorIndex<Bpp> c);

    /** Reads one pixel; index 0 if (x, y) is outside the canvas. */
    ColorIndex<Bpp> GetPixel(int16_t x, int16_t y) const;

    /** Draws w pixels to the right from (x, y). Nothing if w <= 0. */
    void DrawHLine(int16_t x, int16_t y, int16_t w, ColorIndex<Bpp> c);

    /** Draws h pixels down from (x, y). Nothing if h <= 0. */
    void DrawVLine(int16_t x, int16_t y, int16_t h, ColorIndex<Bpp> c);

    /** Draws a 1 px line; both end points are included. */
    void DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, ColorIndex<Bpp> c);

    /** Joins n points with lines, for example a waveform trace. A single
     *  point draws one pixel. The shape is not closed. */
    void DrawPolyline(const Point* points, size_t n, ColorIndex<Bpp> c);

    /** Draws a 1 px outline. (x, y) is the top-left corner, and the outline
     *  lies inside the w x h area. Nothing if w or h <= 0. */
    void DrawRect(int16_t x, int16_t y, int16_t w, int16_t h, ColorIndex<Bpp> c);

    /** Fills a w x h area. (x, y) is the top-left corner. Nothing if w or
     *  h <= 0. */
    void FillRect(int16_t x, int16_t y, int16_t w, int16_t h, ColorIndex<Bpp> c);

    /** Draws an image. (x, y) is its top-left corner. Nothing if it has no
     *  data, or if its width or height is <= 0.
     *
     *      canvas.DrawBitmap(x, y, LOGO, {pal4::BLACK, pal4::ORANGE});
     *
     *  @param indices     The palette index for each pixel value: 2, 4 or 16
     *                     of them, for an image with 1, 2 or 4 bits per
     *                     pixel. They are indices of this canvas, so they have
     *                     its depth, not the image's.
     *  @param transparent Pixel value (not palette index) to leave out, so
     *                     that the background shows through. -1 for none. */
    template <int BmpBpp>
    void DrawBitmap(int16_t               x,
                    int16_t               y,
                    const Bitmap<BmpBpp>& bmp,
                    const ColorIndex<Bpp> (&indices)[1 << BmpBpp],
                    int transparent = -1)
    {
        DrawBitmapData(
            x, y, bmp.data, bmp.width, bmp.height, BmpBpp, indices, transparent);
    }

    /** Draws the 1 bits of an image in one colour and leaves out the 0 bits. */
    void DrawBitmap(int16_t x, int16_t y, const Bitmap<1>& bmp, ColorIndex<Bpp> fg)
    {
        DrawBitmap(x, y, bmp, {ColorIndex<Bpp>(0), fg}, 0);
    }

    // Text. Positions are the top-left corner of the first character. The
    // versions without a background colour leave the pixels between the
    // strokes as they are; the versions with one fill them, so new text can
    // replace old text of the same length without clearing it first.

    /** Draws one character.
     *  @return Its width in pixels, to add to x for the next one. */
    int16_t DrawChar(int16_t x, int16_t y, char ch, const Font& font, ColorIndex<Bpp> fg);
    int16_t DrawChar(int16_t         x,
                     int16_t         y,
                     char            ch,
                     const Font&     font,
                     ColorIndex<Bpp> fg,
                     ColorIndex<Bpp> bg);

    /** Draws a line of text. It does not wrap: what passes the edge of the
     *  canvas is cut off.
     *  @return The width of the whole text in pixels, cut off or not. */
    int16_t DrawString(int16_t         x,
                       int16_t         y,
                       const char*     str,
                       const Font&     font,
                       ColorIndex<Bpp> fg);
    int16_t DrawString(int16_t         x,
                       int16_t         y,
                       const char*     str,
                       const Font&     font,
                       ColorIndex<Bpp> fg,
                       ColorIndex<Bpp> bg);

    /** Draws a line of text positioned in a rectangle, for example centred
     *  in a button. Same positions as libDaisy's WriteStringAligned(). Text
     *  larger than the rectangle is not cut off at its edges. With a
     *  background colour, only the area behind the text is filled, not the
     *  whole rectangle.
     *  @return The area the text covers. */
    daisy::Rectangle DrawStringAligned(const char*             str,
                                       const Font&             font,
                                       const daisy::Rectangle& rect,
                                       daisy::Alignment        alignment,
                                       ColorIndex<Bpp>         fg);
    daisy::Rectangle DrawStringAligned(const char*             str,
                                       const Font&             font,
                                       const daisy::Rectangle& rect,
                                       daisy::Alignment        alignment,
                                       ColorIndex<Bpp>         fg,
                                       ColorIndex<Bpp>         bg);

    /** Width in pixels that a text would take, for layout. Its height is
     *  font.Height(). */
    static int16_t StringWidth(const char* str, const Font& font);

    int16_t Width() const { return width_; }
    int16_t Height() const { return height_; }

    /** First byte of row y. y must be inside the canvas. */
    const uint8_t* Row(int16_t y) const { return buffer_ + size_t(y) * stride_; }

  private:
    // No clipping: callers have already checked the coordinates.
    void PutPixel(int32_t x, int32_t y, ColorIndex<Bpp> c);
    void FillSpan(int32_t x0, int32_t x1, int32_t y, ColorIndex<Bpp> c); // [x0, x1)

    // Clips [x0, x1) x [y0, y1) and fills it.
    void FillArea(int32_t x0, int32_t y0, int32_t x1, int32_t y1, ColorIndex<Bpp> c);

    // One loop for all bitmap depths. `indices` has 1 << bpp entries.
    void DrawBitmapData(int32_t                x,
                        int32_t                y,
                        const uint8_t*         data,
                        int32_t                w,
                        int32_t                h,
                        int                    bpp,
                        const ColorIndex<Bpp>* indices,
                        int                    transparent);

    // bg is only used if opaque.
    void DrawGlyph(int32_t         x,
                   int32_t         y,
                   const Glyph&    glyph,
                   ColorIndex<Bpp> fg,
                   ColorIndex<Bpp> bg,
                   bool            opaque);
    int16_t DrawText(int16_t         x,
                     int16_t         y,
                     const char*     str,
                     const Font&     font,
                     ColorIndex<Bpp> fg,
                     ColorIndex<Bpp> bg,
                     bool            opaque);

    uint8_t* buffer_ = nullptr;
    size_t   stride_ = 0;
    int16_t  width_  = 0;
    int16_t  height_ = 0;
};

// Compiled once, in indexed_canvas.cpp.
extern template class IndexedCanvas<8>;
extern template class IndexedCanvas<4>;
extern template class IndexedCanvas<2>;
extern template class IndexedCanvas<1>;

} // namespace st7789
