#include "st7789/indexed_canvas.h"
#include <cstring>

namespace st7789
{
template <int Bpp>
void IndexedCanvas<Bpp>::Attach(uint8_t* buffer, int16_t width, int16_t height)
{
    const bool ok = buffer != nullptr && width > 0 && height > 0;
    buffer_       = ok ? buffer : nullptr;
    width_        = ok ? width : 0;
    height_       = ok ? height : 0;
    stride_       = CanvasStride(Bpp, width_);
}

template <int Bpp>
inline void IndexedCanvas<Bpp>::PutPixel(int32_t x, int32_t y, ColorIndex c)
{
    uint8_t* row = buffer_ + size_t(y) * stride_;
    if(Bpp == 8)
    {
        row[x] = c;
    }
    else
    {
        // The left pixel of each pair is in the high nibble.
        uint8_t& b = row[x >> 1];
        b = (x & 1) ? uint8_t((b & 0xF0) | (c & 0x0F))
                    : uint8_t((b & 0x0F) | (c << 4));
    }
}

template <int Bpp>
void IndexedCanvas<Bpp>::FillSpan(int32_t x0, int32_t x1, int32_t y, ColorIndex c)
{
    uint8_t* row = buffer_ + size_t(y) * stride_;
    if(Bpp == 8)
    {
        std::memset(row + x0, c, size_t(x1 - x0));
    }
    else
    {
        // Odd pixels at either end, whole bytes in between.
        if(x0 & 1)
            PutPixel(x0++, y, c);
        if(x0 < x1 && (x1 & 1))
            PutPixel(--x1, y, c);
        if(x0 < x1)
            std::memset(row + (x0 >> 1), (c & 0x0F) * 0x11, size_t(x1 - x0) >> 1);
    }
}

template <int Bpp>
void IndexedCanvas<Bpp>::FillArea(
    int32_t x0, int32_t y0, int32_t x1, int32_t y1, ColorIndex c)
{
    if(x0 < 0)
        x0 = 0;
    if(y0 < 0)
        y0 = 0;
    if(x1 > width_)
        x1 = width_;
    if(y1 > height_)
        y1 = height_;
    if(x0 >= x1)
        return;
    for(int32_t y = y0; y < y1; y++)
        FillSpan(x0, x1, y, c);
}

template <int Bpp>
void IndexedCanvas<Bpp>::Fill(ColorIndex c)
{
    FillArea(0, 0, width_, height_, c);
}

template <int Bpp>
void IndexedCanvas<Bpp>::DrawPixel(int16_t x, int16_t y, ColorIndex c)
{
    if(x >= 0 && y >= 0 && x < width_ && y < height_)
        PutPixel(x, y, c);
}

template <int Bpp>
ColorIndex IndexedCanvas<Bpp>::GetPixel(int16_t x, int16_t y) const
{
    if(x < 0 || y < 0 || x >= width_ || y >= height_)
        return 0;
    if(Bpp == 8)
        return Row(y)[x];
    else
        return (x & 1) ? Row(y)[x >> 1] & 0x0F : Row(y)[x >> 1] >> 4;
}

template <int Bpp>
void IndexedCanvas<Bpp>::DrawHLine(int16_t x, int16_t y, int16_t w, ColorIndex c)
{
    FillArea(x, y, int32_t(x) + w, int32_t(y) + 1, c);
}

template <int Bpp>
void IndexedCanvas<Bpp>::DrawVLine(int16_t x, int16_t y, int16_t h, ColorIndex c)
{
    FillArea(x, y, int32_t(x) + 1, int32_t(y) + h, c);
}

template <int Bpp>
void IndexedCanvas<Bpp>::FillRect(
    int16_t x, int16_t y, int16_t w, int16_t h, ColorIndex c)
{
    FillArea(x, y, int32_t(x) + w, int32_t(y) + h, c);
}

template <int Bpp>
void IndexedCanvas<Bpp>::DrawRect(
    int16_t x, int16_t y, int16_t w, int16_t h, ColorIndex c)
{
    if(w <= 0 || h <= 0)
        return;
    const int32_t x1 = int32_t(x) + w; // exclusive
    const int32_t y1 = int32_t(y) + h;
    FillArea(x, y, x1, int32_t(y) + 1, c);
    FillArea(x, y1 - 1, x1, y1, c);
    FillArea(x, y, int32_t(x) + 1, y1, c);
    FillArea(x1 - 1, y, x1, y1, c);
}

template <int Bpp>
void IndexedCanvas<Bpp>::DrawLine(
    int16_t x0, int16_t y0, int16_t x1, int16_t y1, ColorIndex c)
{
    int32_t       x = x0, y = y0;
    const int32_t dx = x1 > x0 ? int32_t(x1) - x0 : int32_t(x0) - x1;
    const int32_t dy = y1 > y0 ? int32_t(y1) - y0 : int32_t(y0) - y1;
    const int32_t sx = x1 > x0 ? 1 : -1;
    const int32_t sy = y1 > y0 ? 1 : -1;

    // Entirely past one edge: nothing to draw.
    if((x0 < 0 && x1 < 0) || (y0 < 0 && y1 < 0)
       || (x0 >= width_ && x1 >= width_) || (y0 >= height_ && y1 >= height_))
        return;

    // Horizontal and vertical lines are plain fills.
    if(dy == 0)
    {
        FillArea(x0 < x1 ? x0 : x1, y0, (x0 < x1 ? x1 : x0) + 1, y0 + 1, c);
        return;
    }
    if(dx == 0)
    {
        FillArea(x0, y0 < y1 ? y0 : y1, x0 + 1, (y0 < y1 ? y1 : y0) + 1, c);
        return;
    }

    // Bresenham, testing each pixel. Clipping the end points instead would
    // change the slope slightly and make lines jump at the screen edges.
    int32_t err = dx - dy;
    while(true)
    {
        if(x >= 0 && y >= 0 && x < width_ && y < height_)
            PutPixel(x, y, c);
        if(x == x1 && y == y1)
            break;
        const int32_t e2 = 2 * err;
        if(e2 > -dy)
        {
            err -= dy;
            x += sx;
        }
        if(e2 < dx)
        {
            err += dx;
            y += sy;
        }
    }
}

template <int Bpp>
void IndexedCanvas<Bpp>::DrawPolyline(const Point* points, size_t n, ColorIndex c)
{
    if(points == nullptr || n == 0)
        return;
    if(n == 1)
        DrawPixel(points[0].x, points[0].y, c);
    for(size_t i = 1; i < n; i++)
        DrawLine(points[i - 1].x, points[i - 1].y, points[i].x, points[i].y, c);
}

template <int Bpp>
void IndexedCanvas<Bpp>::DrawBitmapData(int32_t           x,
                                        int32_t           y,
                                        const uint8_t*    data,
                                        int32_t           w,
                                        int32_t           h,
                                        int               bpp,
                                        const ColorIndex* indices,
                                        int               transparent)
{
    if(data == nullptr || w <= 0 || h <= 0)
        return;

    // The part of the image that is on the canvas; empty if it is outside.
    const int32_t col0 = x < 0 ? -x : 0;
    const int32_t row0 = y < 0 ? -y : 0;
    const int32_t col1 = x + w > width_ ? width_ - x : w;
    const int32_t row1 = y + h > height_ ? height_ - y : h;

    const size_t stride = CanvasStride(bpp, w); // same row layout as a canvas
    const int    mask   = (1 << bpp) - 1;
    for(int32_t row = row0; row < row1; row++)
    {
        const uint8_t* src = data + size_t(row) * stride;
        for(int32_t col = col0; col < col1; col++)
        {
            const int32_t bit   = col * bpp; // from the left end of the row
            const int     value = (src[bit >> 3] >> (8 - bpp - (bit & 7))) & mask;
            if(value != transparent)
                PutPixel(x + col, y + row, indices[value]);
        }
    }
}

template <int Bpp>
void IndexedCanvas<Bpp>::DrawGlyph(int32_t      x,
                                   int32_t      y,
                                   const Glyph& glyph,
                                   ColorIndex   fg,
                                   ColorIndex   bg,
                                   bool         opaque)
{
    // The part of the glyph that is on the canvas; empty if it is outside.
    const int32_t col0 = x < 0 ? -x : 0;
    const int32_t row0 = y < 0 ? -y : 0;
    const int32_t col1 = x + glyph.width > width_ ? width_ - x : glyph.width;
    const int32_t row1 = y + glyph.height > height_ ? height_ - y : glyph.height;

    for(int32_t row = row0; row < row1; row++)
    {
        const uint32_t bits = glyph.rows[row];
        for(int32_t col = col0; col < col1; col++)
        {
            if(bits & (0x8000u >> col))
                PutPixel(x + col, y + row, fg);
            else if(opaque)
                PutPixel(x + col, y + row, bg);
        }
    }
}

template <int Bpp>
int16_t IndexedCanvas<Bpp>::DrawText(int16_t     x,
                                     int16_t     y,
                                     const char* str,
                                     const Font& font,
                                     ColorIndex  fg,
                                     ColorIndex  bg,
                                     bool        opaque)
{
    if(str == nullptr)
        return 0;
    int32_t pos = x;
    for(const char* s = str; *s != '\0' && pos < width_; s++)
    {
        const Glyph glyph = font.GetGlyph(*s);
        DrawGlyph(pos, y, glyph, fg, bg, opaque);
        pos += glyph.advance;
    }
    return StringWidth(str, font);
}

template <int Bpp>
int16_t IndexedCanvas<Bpp>::StringWidth(const char* str, const Font& font)
{
    int32_t width = 0;
    if(str != nullptr)
        while(*str != '\0' && width < INT16_MAX)
            width += font.GetGlyph(*str++).advance;
    return int16_t(width < INT16_MAX ? width : INT16_MAX);
}

template <int Bpp>
int16_t IndexedCanvas<Bpp>::DrawChar(
    int16_t x, int16_t y, char ch, const Font& font, ColorIndex fg)
{
    const Glyph glyph = font.GetGlyph(ch);
    DrawGlyph(x, y, glyph, fg, 0, false);
    return glyph.advance;
}

template <int Bpp>
int16_t IndexedCanvas<Bpp>::DrawChar(
    int16_t x, int16_t y, char ch, const Font& font, ColorIndex fg, ColorIndex bg)
{
    const Glyph glyph = font.GetGlyph(ch);
    DrawGlyph(x, y, glyph, fg, bg, true);
    return glyph.advance;
}

template <int Bpp>
int16_t IndexedCanvas<Bpp>::DrawString(
    int16_t x, int16_t y, const char* str, const Font& font, ColorIndex fg)
{
    return DrawText(x, y, str, font, fg, 0, false);
}

template <int Bpp>
int16_t IndexedCanvas<Bpp>::DrawString(int16_t     x,
                                       int16_t     y,
                                       const char* str,
                                       const Font& font,
                                       ColorIndex  fg,
                                       ColorIndex  bg)
{
    return DrawText(x, y, str, font, fg, bg, true);
}

template <int Bpp>
daisy::Rectangle
IndexedCanvas<Bpp>::DrawStringAligned(const char*             str,
                                      const Font&             font,
                                      const daisy::Rectangle& rect,
                                      daisy::Alignment        alignment,
                                      ColorIndex              fg)
{
    const daisy::Rectangle area
        = daisy::Rectangle(StringWidth(str, font), font.Height())
              .AlignedWithin(rect, alignment);
    DrawText(area.GetX(), area.GetY(), str, font, fg, 0, false);
    return area;
}

template <int Bpp>
daisy::Rectangle
IndexedCanvas<Bpp>::DrawStringAligned(const char*             str,
                                      const Font&             font,
                                      const daisy::Rectangle& rect,
                                      daisy::Alignment        alignment,
                                      ColorIndex              fg,
                                      ColorIndex              bg)
{
    const daisy::Rectangle area
        = daisy::Rectangle(StringWidth(str, font), font.Height())
              .AlignedWithin(rect, alignment);
    DrawText(area.GetX(), area.GetY(), str, font, fg, bg, true);
    return area;
}

template class IndexedCanvas<8>;
template class IndexedCanvas<4>;

} // namespace st7789
