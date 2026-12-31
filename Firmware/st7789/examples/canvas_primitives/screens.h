#pragma once
#include "st7789/indexed_canvas.h"
#include "test_bitmaps.h"

// The test screens. They only use the canvas, so they also show how each
// drawing call is used. Drawn for 240x240 but any size works.

/** Lines from the centre in all directions. Expect an evenly spread star
 *  with every tip touching the grey frame, and no gaps in the lines. */
template <int Bpp>
void DrawLinesScreen(st7789::IndexedCanvas<Bpp>& c)
{
    using namespace st7789;
    const int16_t w = c.Width(), h = c.Height();
    const int16_t cx = w / 2, cy = h / 2;
    c.Fill(pal::BLACK);
    for(int16_t x = 0; x < w; x += 20)
    {
        c.DrawLine(cx, cy, x, 0, pal::CYAN);
        c.DrawLine(cx, cy, w - 1 - x, h - 1, pal::ORANGE);
    }
    for(int16_t y = 0; y < h; y += 20)
    {
        c.DrawLine(cx, cy, w - 1, y, pal::GREEN);
        c.DrawLine(cx, cy, 0, h - 1 - y, pal::MAGENTA);
    }
    c.DrawRect(0, 0, w, h, pal::LIGHT_GREY);
}

/** Shapes hanging over every edge and corner. Expect each one to be cut off
 *  cleanly, with nothing reappearing on the opposite side. */
template <int Bpp>
void DrawClippingScreen(st7789::IndexedCanvas<Bpp>& c)
{
    using namespace st7789;
    const int16_t w = c.Width(), h = c.Height();
    const int16_t cx = w / 2, cy = h / 2;
    c.Fill(pal::DARK_BLUE);

    // Filled squares over the corners.
    c.FillRect(-30, -30, 60, 60, pal::RED);
    c.FillRect(w - 30, -30, 60, 60, pal::GREEN);
    c.FillRect(-30, h - 30, 60, 60, pal::BLUE);
    c.FillRect(w - 30, h - 30, 60, 60, pal::WHITE);

    // Outlines over the edges: three visible sides each.
    c.DrawRect(cx - 25, -25, 50, 50, pal::YELLOW);
    c.DrawRect(cx - 25, h - 25, 50, 50, pal::YELLOW);
    c.DrawRect(-25, cy - 25, 50, 50, pal::YELLOW);
    c.DrawRect(w - 25, cy - 25, 50, 50, pal::YELLOW);

    // Lines that start and end off-screen: a full X.
    c.DrawLine(-100, -100, w + 99, h + 99, pal::CYAN);
    c.DrawLine(w + 99, -100, -100, h + 99, pal::CYAN);

    // Odd positions and widths, where 4 bpp has to split bytes.
    for(int16_t i = 0; i < 8; i++)
        c.FillRect(cx - 20 + i, cy + 40 + i * 3, 1 + i * 5, 2, pal::ORANGE);
}

/** Every palette entry as one cell: 16x16 cells at 8 bpp, 4x4 at 4 bpp.
 *  The first 16 are the named colours, in the order of palette.h. */
template <int Bpp>
void DrawPaletteScreen(st7789::IndexedCanvas<Bpp>& c)
{
    using namespace st7789;
    const int n = Bpp == 8 ? 16 : 4;
    c.Fill(pal::BLACK);
    for(int i = 0; i < n * n; i++)
    {
        const int16_t x0 = c.Width() * (i % n) / n;
        const int16_t x1 = c.Width() * (i % n + 1) / n;
        const int16_t y0 = c.Height() * (i / n) / n;
        const int16_t y1 = c.Height() * (i / n + 1) / n;
        c.FillRect(x0, y0, x1 - x0 - 1, y1 - y0 - 1, ColorIndex(i));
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

    c.Fill(pal::BLACK);
    for(int32_t i = 1; i < 8; i++)
    {
        c.DrawVLine(w * i / 8, 0, h, pal::DARK_GREY);
        c.DrawHLine(0, h * i / 8, w, pal::DARK_GREY);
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
    c.DrawPolyline(trace, N, pal::GREEN);
    c.DrawRect(0, 0, w, h, pal::GREY);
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
    c.Fill(pal::DARK_BLUE);
    for(int16_t y = 0; y < h; y += 8)
        c.DrawHLine(0, y, w, pal::DARK_GREY);

    // Same image at 1 bpp twice, then at 2 bpp with grey edge pixels.
    c.DrawBitmap(cx - s / 2 - s - 10, 45, BUTTERFLY_1BPP, pal::ORANGE);
    c.DrawBitmap(cx - s / 2, 45, BUTTERFLY_1BPP, {pal::BLACK, pal::WHITE});
    c.DrawBitmap(cx + s / 2 + 10,
                 45,
                 BUTTERFLY_2BPP,
                 {pal::BLACK, pal::DARK_GREY, pal::LIGHT_GREY, pal::WHITE});

    // Pixel values 0 to 15, here drawn with the palette index of the same number.
    static const ColorIndex SAME[16]
        = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    const int16_t bars_x = cx - BARS_4BPP.width / 2;
    c.DrawBitmap(bars_x, cy, BARS_4BPP, SAME);
    c.DrawBitmap(bars_x, cy + 20, BARS_4BPP, SAME, pal::RED);

    // Half of each image is off-screen in both directions.
    c.DrawBitmap(-s / 2, -s / 2, BUTTERFLY_1BPP, pal::RED);
    c.DrawBitmap(w - s / 2, -s / 2, BUTTERFLY_1BPP, pal::GREEN);
    c.DrawBitmap(-s / 2, h - s / 2, BUTTERFLY_1BPP, pal::CYAN);
    c.DrawBitmap(w - s / 2, h - s / 2, BUTTERFLY_1BPP, pal::WHITE);
}
