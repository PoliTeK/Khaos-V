#pragma once
#include <cstddef>
#include <cstdint>
#include "st7789/geometry.h"
#include "st7789/palette.h"

namespace st7789
{
/** Bytes per row of a canvas. At 4 bpp two pixels share a byte, and an odd
 *  width is rounded up so that every row starts on a new byte. */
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
 *  - At 4 bpp only the low 4 bits of a ColorIndex are used.
 *
 *  @tparam Bpp Bits per pixel: 8 (256 colours) or 4 (16 colours, half the
 *              memory, slightly slower to draw). */
template <int Bpp>
class IndexedCanvas
{
    static_assert(Bpp == 4 || Bpp == 8, "Bpp must be 4 or 8");

  public:
    /** Sets the buffer to draw into.
     *  @param buffer At least CanvasBytes(Bpp, width, height) bytes. Its
     *                contents are left as they are; call Fill() to clear it. */
    void Attach(uint8_t* buffer, int16_t width, int16_t height);

    /** Fills the whole canvas. */
    void Fill(ColorIndex c);

    /** Draws one pixel. */
    void DrawPixel(int16_t x, int16_t y, ColorIndex c);

    /** Reads one pixel; 0 if (x, y) is outside the canvas. */
    ColorIndex GetPixel(int16_t x, int16_t y) const;

    /** Draws w pixels to the right from (x, y). Nothing if w <= 0. */
    void DrawHLine(int16_t x, int16_t y, int16_t w, ColorIndex c);

    /** Draws h pixels down from (x, y). Nothing if h <= 0. */
    void DrawVLine(int16_t x, int16_t y, int16_t h, ColorIndex c);

    /** Draws a 1 px line; both end points are included. */
    void DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, ColorIndex c);

    /** Joins n points with lines, for example a waveform trace. A single
     *  point draws one pixel. The shape is not closed. */
    void DrawPolyline(const Point* points, size_t n, ColorIndex c);

    /** Draws a 1 px outline. (x, y) is the top-left corner, and the outline
     *  lies inside the w x h area. Nothing if w or h <= 0. */
    void DrawRect(int16_t x, int16_t y, int16_t w, int16_t h, ColorIndex c);

    /** Fills a w x h area. (x, y) is the top-left corner. Nothing if w or
     *  h <= 0. */
    void FillRect(int16_t x, int16_t y, int16_t w, int16_t h, ColorIndex c);

    int16_t Width() const { return width_; }
    int16_t Height() const { return height_; }

    /** First byte of row y. y must be inside the canvas. */
    const uint8_t* Row(int16_t y) const { return buffer_ + size_t(y) * stride_; }

  private:
    // No clipping: callers have already checked the coordinates.
    void PutPixel(int32_t x, int32_t y, ColorIndex c);
    void FillSpan(int32_t x0, int32_t x1, int32_t y, ColorIndex c); // [x0, x1)

    // Clips [x0, x1) x [y0, y1) and fills it.
    void FillArea(int32_t x0, int32_t y0, int32_t x1, int32_t y1, ColorIndex c);

    uint8_t* buffer_ = nullptr;
    size_t   stride_ = 0;
    int16_t  width_  = 0;
    int16_t  height_ = 0;
};

// Compiled once, in indexed_canvas.cpp.
extern template class IndexedCanvas<8>;
extern template class IndexedCanvas<4>;

} // namespace st7789
