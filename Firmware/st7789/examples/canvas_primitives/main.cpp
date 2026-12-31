// Milestone 2: palette and canvas primitives on the Daisy Seed.
//
// Shows five screens at 8 bpp, then the same five at 4 bpp, 3 s each:
// lines, clipping, palette, waveform, bitmaps. screens.h says what to expect.
// All but the palette screen must look identical at both depths.
//
// Between rounds a stress test draws thousands of random, partly off-screen
// shapes and checks that no byte outside the buffer was changed. The result
// and all timings are printed over USB serial.
#include "daisy_seed.h"
#include "screens.h"
#include "st7789/indexed_canvas.h"
#include "st7789/palette.h"
#include "st7789/palette_expander.h"
#include "st7789/st7789_panel.h"
#include "st7789/st7789_transport.h"

using namespace daisy;
using namespace st7789;

constexpr int16_t  WIDTH  = 240;
constexpr int16_t  HEIGHT = 240;
constexpr size_t   GUARD  = 64; // bytes checked on each side of the canvas
constexpr uint8_t  GUARD_VALUE = 0xA5;
constexpr int16_t  CHUNK_ROWS  = 8;

DaisySeed             hw;
ExclusiveSpiTransport transport;
ST7789Panel           panel;

IndexedCanvas<8> canvas8;
IndexedCanvas<4> canvas4;
Palette<8>       palette8;
Palette<4>       palette4;

// Sized for 8 bpp; the 4 bpp canvas uses the first half of the same memory.
static uint8_t  buffer[GUARD + CanvasBytes(8, WIDTH, HEIGHT) + GUARD];
static Color565 chunk[CHUNK_ROWS * WIDTH];

/** Sends a canvas to the panel and waits until it is done. Applications use
 *  ST7789Display instead, which does this in the background; this example
 *  only tests the canvas. */
template <int Bpp>
static void Show(const IndexedCanvas<Bpp>& canvas, const Palette<Bpp>& palette)
{
    uint32_t       expand_us = 0;
    const uint32_t start     = System::GetUs();
    panel.SetWindow(0, 0, canvas.Width() - 1, canvas.Height() - 1);
    for(int16_t y = 0; y < canvas.Height(); y += CHUNK_ROWS)
    {
        const int16_t left = canvas.Height() - y;
        const int16_t rows = left < CHUNK_ROWS ? left : CHUNK_ROWS;

        const uint32_t t0 = System::GetUs();
        ExpandRows(canvas, palette, y, rows, chunk);
        expand_us += System::GetUs() - t0;

        transport.WriteData(reinterpret_cast<const uint8_t*>(chunk),
                            size_t(rows) * canvas.Width() * sizeof(Color565));
    }
    const uint32_t total_us = System::GetUs() - start;
    hw.PrintLine("  show: %lu us, of which palette lookup %lu us",
                 (unsigned long)total_us,
                 (unsigned long)expand_us);
}

template <int Bpp, typename DrawFn>
static void RunScreen(const char*          name,
                      IndexedCanvas<Bpp>&  canvas,
                      const Palette<Bpp>&  palette,
                      DrawFn               draw)
{
    const uint32_t t0 = System::GetUs();
    draw(canvas);
    const uint32_t dt = System::GetUs() - t0;
    hw.PrintLine("%d bpp %s: draw %lu us", Bpp, name, (unsigned long)dt);
    Show(canvas, palette);
    System::Delay(3000);
}

static uint32_t rng_state = 1;

/** Random number from lo to hi, inclusive. */
static int16_t Rand(int32_t lo, int32_t hi)
{
    rng_state = rng_state * 1664525u + 1013904223u;
    return int16_t(lo + int32_t((rng_state >> 8) % uint32_t(hi - lo + 1)));
}

/** Returns true if the bytes around the canvas are untouched. */
template <int Bpp>
static bool StressTest(IndexedCanvas<Bpp>& canvas)
{
    const size_t end = GUARD + CanvasBytes(Bpp, WIDTH, HEIGHT);
    for(size_t i = 0; i < GUARD; i++)
        buffer[i] = buffer[end + i] = GUARD_VALUE;

    canvas.Fill(pal::BLACK);
    for(int i = 0; i < 5000; i++)
    {
        const int16_t    x = Rand(-300, 540), y = Rand(-300, 540);
        const int16_t    a = Rand(-300, 540), b = Rand(-300, 540);
        const ColorIndex c = ColorIndex(Rand(1, 15));
        switch(i % 7)
        {
            case 0: canvas.DrawPixel(x, y, c); break;
            case 1: canvas.DrawLine(x, y, a, b, c); break;
            case 2: canvas.DrawRect(x, y, a, b, c); break;
            case 3: canvas.FillRect(x, y, a / 8, b / 8, c); break;
            case 4: canvas.DrawHLine(x, y, a, c); break;
            case 5: canvas.DrawVLine(x, y, b, c); break;
            case 6: canvas.DrawBitmap(x, y, BUTTERFLY_1BPP, c); break;
        }
    }

    for(size_t i = 0; i < GUARD; i++)
        if(buffer[i] != GUARD_VALUE || buffer[end + i] != GUARD_VALUE)
            return false;
    return true;
}

template <int Bpp>
static void RunAll(IndexedCanvas<Bpp>& canvas, const Palette<Bpp>& palette)
{
    canvas.Attach(buffer + GUARD, WIDTH, HEIGHT);

    const uint32_t t0 = System::GetUs();
    canvas.Fill(pal::BLACK);
    const uint32_t dt = System::GetUs() - t0;
    hw.PrintLine("%d bpp full-screen fill: %lu us", Bpp, (unsigned long)dt);

    RunScreen("lines", canvas, palette, DrawLinesScreen<Bpp>);
    RunScreen("clipping", canvas, palette, DrawClippingScreen<Bpp>);
    RunScreen("palette", canvas, palette, DrawPaletteScreen<Bpp>);
    RunScreen("waveform", canvas, palette, DrawWaveScreen<Bpp>);
    RunScreen("bitmaps", canvas, palette, DrawBitmapScreen<Bpp>);

    const bool ok = StressTest(canvas);
    hw.PrintLine("%d bpp stress test: %s", Bpp, ok ? "PASS" : "FAIL");
    Show(canvas, palette);
    System::Delay(1000);
}

int main(void)
{
    hw.Init();
    hw.StartLog(false); // set true to wait for a serial monitor

    ExclusiveSpiTransport::Config cfg; // SPI1: D7 CS, D8 SCK, D10 MOSI
    cfg.dc    = seed::D28;             // Khaos-V wiring
    cfg.reset = seed::D2;
    if(transport.Init(cfg) != ExclusiveSpiTransport::Result::OK)
    {
        hw.PrintLine("transport init failed");
        while(1)
        {
            hw.SetLed(true);
            System::Delay(100);
            hw.SetLed(false);
            System::Delay(100);
        }
    }
    panel.Init(transport, ST7789Panel::Config::Square240());

    // Use the 240 free entries of the 8 bpp palette for three gradients.
    palette8.SetGradient(16, 95, 0, 0, 0, 0, 255, 120);
    palette8.SetGradient(96, 175, 0, 0, 60, 255, 80, 0);
    palette8.SetGradient(176, 255, 0, 0, 0, 255, 255, 255);

    while(1)
    {
        RunAll(canvas8, palette8);
        RunAll(canvas4, palette4);
        hw.PrintLine("spi errors: %lu", (unsigned long)transport.ErrorCount());
    }
}
