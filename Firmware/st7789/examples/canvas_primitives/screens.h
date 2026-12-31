#pragma once
#include "st7789/indexed_canvas.h"
#include "test_bitmaps.h"

// The test screens. They only use the canvas, so they also show how each
// drawing call is used. Drawn for 240x240 but any size works.

/** The named colours at any depth, so that the screens can be drawn at all of
 *  them. If there is no room for a colour, dark ones become black and the others
 *  any colour but black, so that all shapes stay visible. With a single depth,
 *  just write pal4::WHITE or pal8::WHITE. */
template <int Bpp>
constexpr st7789::ColorIndex<Bpp> At(st7789::ColorIndex<4> c)
{
    using namespace st7789;
    const int  size = 1 << Bpp;
    const bool dark = c == pal4::DARK_RED || c == pal4::DARK_GREEN
                      || c == pal4::DARK_BLUE || c == pal4::DARK_GREY;
    return ColorIndex<Bpp>(c.Value() < size ? c.Value()
                           : dark           ? 0
                                            : 1 + c.Value() % (size - 1));
}

/** Lines from the centre in all directions. Expect an evenly spread star
 *  with every tip touching the grey frame, and no gaps in the lines. */
template <int Bpp>
void DrawLinesScreen(st7789::IndexedCanvas<Bpp>& c)
{
    using namespace st7789;
    const int16_t w = c.Width(), h = c.Height();
    const int16_t cx = w / 2, cy = h / 2;
    c.Fill(At<Bpp>(pal4::BLACK));
    for(int16_t x = 0; x < w; x += 20)
    {
        c.DrawLine(cx, cy, x, 0, At<Bpp>(pal4::CYAN));
        c.DrawLine(cx, cy, w - 1 - x, h - 1, At<Bpp>(pal4::ORANGE));
    }
    for(int16_t y = 0; y < h; y += 20)
    {
        c.DrawLine(cx, cy, w - 1, y, At<Bpp>(pal4::GREEN));
        c.DrawLine(cx, cy, 0, h - 1 - y, At<Bpp>(pal4::MAGENTA));
    }
    c.DrawRect(0, 0, w, h, At<Bpp>(pal4::LIGHT_GREY));
}

/** Shapes hanging over every edge and corner. Expect each one to be cut off
 *  cleanly, with nothing reappearing on the opposite side. */
template <int Bpp>
void DrawClippingScreen(st7789::IndexedCanvas<Bpp>& c)
{
    using namespace st7789;
    const int16_t w = c.Width(), h = c.Height();
    const int16_t cx = w / 2, cy = h / 2;
    c.Fill(At<Bpp>(pal4::DARK_BLUE));

    // Filled squares over the corners.
    c.FillRect(-30, -30, 60, 60, At<Bpp>(pal4::RED));
    c.FillRect(w - 30, -30, 60, 60, At<Bpp>(pal4::GREEN));
    c.FillRect(-30, h - 30, 60, 60, At<Bpp>(pal4::BLUE));
    c.FillRect(w - 30, h - 30, 60, 60, At<Bpp>(pal4::WHITE));

    // Outlines over the edges: three visible sides each.
    c.DrawRect(cx - 25, -25, 50, 50, At<Bpp>(pal4::YELLOW));
    c.DrawRect(cx - 25, h - 25, 50, 50, At<Bpp>(pal4::YELLOW));
    c.DrawRect(-25, cy - 25, 50, 50, At<Bpp>(pal4::YELLOW));
    c.DrawRect(w - 25, cy - 25, 50, 50, At<Bpp>(pal4::YELLOW));

    // Lines that start and end off-screen: a full X.
    c.DrawLine(-100, -100, w + 99, h + 99, At<Bpp>(pal4::CYAN));
    c.DrawLine(w + 99, -100, -100, h + 99, At<Bpp>(pal4::CYAN));

    // Odd positions and widths, where 4 bpp and less have to split bytes.
    for(int16_t i = 0; i < 8; i++)
        c.FillRect(cx - 20 + i, cy + 40 + i * 3, 1 + i * 5, 2, At<Bpp>(pal4::ORANGE));
}

/** Every palette entry as one cell: 16x16 cells at 8 bpp, 4x4 at 4 bpp,
 *  2x2 at 2 bpp and 2x1 at 1 bpp. The first 16 are the named colours, in the order of palette.h. */
template <int Bpp>
void DrawPaletteScreen(st7789::IndexedCanvas<Bpp>& c)
{
    using namespace st7789;
    const int columns = 1 << ((Bpp + 1) / 2);
    const int rows    = 1 << (Bpp / 2);
    c.Fill(At<Bpp>(pal4::BLACK));
    for(int i = 0; i < columns * rows; i++)
    {
        const int16_t x0 = c.Width() * (i % columns) / columns;
        const int16_t x1 = c.Width() * (i % columns + 1) / columns;
        const int16_t y0 = c.Height() * (i / columns) / rows;
        const int16_t y1 = c.Height() * (i / columns + 1) / rows;
        c.FillRect(x0, y0, x1 - x0 - 1, y1 - y0 - 1, ColorIndex<Bpp>(i));
    }
}

/** A waveform drawn with DrawPolyline over a grid, like a scope view. */
template <int Bpp>
void DrawWaveScreen(st7789::IndexedCanvas<Bpp>& c)
{
    using namespace st7789;
    constexpr size_t N = 61;
    static Point     trace[N];
    const int32_t    w = c.Width(), h = c.Height();

    c.Fill(At<Bpp>(pal4::BLACK));
    for(int32_t i = 1; i < 8; i++)
    {
        c.DrawVLine(w * i / 8, 0, h, At<Bpp>(pal4::DARK_GREY));
        c.DrawHLine(0, h * i / 8, w, At<Bpp>(pal4::DARK_GREY));
    }
    // Three periods of a parabolic sine approximation, no maths library.
    for(size_t i = 0; i < N; i++)
    {
        const int32_t p    = int32_t(i % 20) - 10; // -10..9
        const int32_t absp = p < 0 ? -p : p;
        const int32_t s    = p * (10 - absp); // -25..25
        trace[i] = {int16_t((w - 1) * int32_t(i) / int32_t(N - 1)),
                    int16_t(h / 2 - s * h * 3 / 200)};
    }
    c.DrawPolyline(trace, N, At<Bpp>(pal4::GREEN));
    c.DrawRect(0, 0, w, h, At<Bpp>(pal4::GREY));
}

/** Images at 1, 2 and 4 bits per pixel over a striped background. Expect:
 *  - top: the same butterfly see-through, on a black square, and with smooth
 *    edges on a black square
 *  - middle: 16 colour bars, then the same with a gap instead of the red bar
 *    (the dark blue bar matches the background, so it looks like a gap in both)
 *  - corners: a butterfly cut off at each corner of the screen */
template <int Bpp>
void DrawBitmapScreen(st7789::IndexedCanvas<Bpp>& c)
{
    using namespace st7789;
    const int16_t w = c.Width(), h = c.Height();
    const int16_t cx = w / 2, cy = h / 2;
    const int16_t s = BUTTERFLY_1BPP.width;
    c.Fill(At<Bpp>(pal4::DARK_BLUE));
    for(int16_t y = 0; y < h; y += 8)
        c.DrawHLine(0, y, w, At<Bpp>(pal4::DARK_GREY));

    // Same image at 1 bpp twice, then at 2 bpp with grey edge pixels.
    c.DrawBitmap(cx - s / 2 - s - 10, 45, BUTTERFLY_1BPP, At<Bpp>(pal4::ORANGE));
    c.DrawBitmap(cx - s / 2, 45, BUTTERFLY_1BPP, {At<Bpp>(pal4::BLACK), At<Bpp>(pal4::WHITE)});
    c.DrawBitmap(cx + s / 2 + 10,
                 45,
                 BUTTERFLY_2BPP,
                 {At<Bpp>(pal4::BLACK), At<Bpp>(pal4::DARK_GREY), At<Bpp>(pal4::LIGHT_GREY), At<Bpp>(pal4::WHITE)});

    // Pixel values 0 to 15, here drawn with the palette index of the same number.
    using C = ColorIndex<4>;
    const ColorIndex<Bpp> same[16]
        = {At<Bpp>(C(0)),  At<Bpp>(C(1)),  At<Bpp>(C(2)),  At<Bpp>(C(3)),
           At<Bpp>(C(4)),  At<Bpp>(C(5)),  At<Bpp>(C(6)),  At<Bpp>(C(7)),
           At<Bpp>(C(8)),  At<Bpp>(C(9)),  At<Bpp>(C(10)), At<Bpp>(C(11)),
           At<Bpp>(C(12)), At<Bpp>(C(13)), At<Bpp>(C(14)), At<Bpp>(C(15))};
    const int16_t bars_x = cx - BARS_4BPP.width / 2;
    c.DrawBitmap(bars_x, cy, BARS_4BPP, same);
    c.DrawBitmap(bars_x, cy + 20, BARS_4BPP, same, 2);

    // Half of each image is off-screen in both directions.
    c.DrawBitmap(-s / 2, -s / 2, BUTTERFLY_1BPP, At<Bpp>(pal4::RED));
    c.DrawBitmap(w - s / 2, -s / 2, BUTTERFLY_1BPP, At<Bpp>(pal4::GREEN));
    c.DrawBitmap(-s / 2, h - s / 2, BUTTERFLY_1BPP, At<Bpp>(pal4::CYAN));
    c.DrawBitmap(w - s / 2, h - s / 2, BUTTERFLY_1BPP, At<Bpp>(pal4::WHITE));
}
