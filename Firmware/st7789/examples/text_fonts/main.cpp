// Milestone 3: text on the Daisy Seed.
//
// Shows, in a loop:
//   1. Every character of each libDaisy font, 2 s each (8 bpp).
//   2. Alignment, background and clipping, then a sample menu page, 4 s
//      each, first at 8 bpp and then at 4 bpp. Both depths must look the
//      same.
// screens.h says what to expect. Drawing times go to USB serial.

// Newer libDaisy versions add four smaller fonts (4x6, 4x8, 5x8 and 6x7).
// The version in Khaos-V (January 2024) does not have them. Set this to 1 to
// show them too, if yours does.
#define SHOW_SMALL_FONTS 0

#include "daisy_seed.h"
#include "screens.h"
#include "st7789/indexed_canvas.h"
#include "st7789/palette.h"
#include "st7789/palette_expander.h"
#include "st7789/st7789_panel.h"
#include "st7789/st7789_transport.h"

using namespace daisy;
using namespace st7789;

constexpr int16_t WIDTH      = 240;
constexpr int16_t HEIGHT     = 240;
constexpr int16_t CHUNK_ROWS = 8;

DaisySeed             hw;
ExclusiveSpiTransport transport;
ST7789Panel           panel;

IndexedCanvas<8> canvas8;
IndexedCanvas<4> canvas4;
Palette<8>       palette8;
Palette<4>       palette4;

static uint8_t  buffer8[CanvasBytes(8, WIDTH, HEIGHT)];
static uint8_t  buffer4[CanvasBytes(4, WIDTH, HEIGHT)];
static Color565 chunk[CHUNK_ROWS * WIDTH];

/** Sends a canvas to the panel and waits until it is done. Milestone 4
 *  replaces this with a DMA transfer in the background. */
template <int Bpp>
static void Show(const IndexedCanvas<Bpp>& canvas, const Palette<Bpp>& palette)
{
    panel.SetWindow(0, 0, canvas.Width() - 1, canvas.Height() - 1);
    for(int16_t y = 0; y < canvas.Height(); y += CHUNK_ROWS)
    {
        const int16_t left = canvas.Height() - y;
        const int16_t rows = left < CHUNK_ROWS ? left : CHUNK_ROWS;
        ExpandRows(canvas, palette, y, rows, chunk);
        transport.WriteData(reinterpret_cast<const uint8_t*>(chunk),
                            size_t(rows) * canvas.Width() * sizeof(Color565));
    }
}

static void ShowFont(const Font& font, const char* name)
{
    const uint32_t t0 = System::GetUs();
    DrawGlyphSheet(canvas8, font, name);
    const uint32_t dt = System::GetUs() - t0;
    hw.PrintLine("%s, all characters: draw %lu us", name, (unsigned long)dt);
    Show(canvas8, palette8);
    System::Delay(2000);
}

template <int Bpp>
static void ShowScreens(IndexedCanvas<Bpp>& canvas, const Palette<Bpp>& palette)
{
    uint32_t t0 = System::GetUs();
    DrawAlignmentScreen(canvas);
    uint32_t dt = System::GetUs() - t0;
    hw.PrintLine("%d bpp alignment: draw %lu us", Bpp, (unsigned long)dt);
    Show(canvas, palette);
    System::Delay(4000);

    t0 = System::GetUs();
    DrawPageScreen(canvas);
    dt = System::GetUs() - t0;
    hw.PrintLine("%d bpp menu page: draw %lu us", Bpp, (unsigned long)dt);
    Show(canvas, palette);
    System::Delay(4000);
}

int main()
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

    auto config = ST7789Panel::Config::Square240();
    config.rotation = Rotation::R180;

    panel.Init(transport, config);

    canvas8.Attach(buffer8, WIDTH, HEIGHT);
    canvas4.Attach(buffer4, WIDTH, HEIGHT);

    while(1)
    {
#if SHOW_SMALL_FONTS
        ShowFont(Font_4x6, "Font_4x6");
        ShowFont(Font_4x8, "Font_4x8");
        ShowFont(Font_5x8, "Font_5x8");
        ShowFont(Font_6x7, "Font_6x7");
#endif
        ShowFont(Font_6x8, "Font_6x8");
        ShowFont(Font_7x10, "Font_7x10");
        ShowFont(Font_11x18, "Font_11x18");
        ShowFont(Font_16x26, "Font_16x26");

        ShowScreens(canvas8, palette8);
        ShowScreens(canvas4, palette4);
        hw.PrintLine("spi errors: %lu", (unsigned long)transport.ErrorCount());
    }
}
