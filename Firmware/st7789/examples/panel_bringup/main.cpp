// Milestone 1: ST7789 panel bring-up on the Daisy Seed.
//
// What you should see, in a loop:
//   1. Full-screen red, green, blue, white, black (checks colour order,
//      inversion and byte order). Fill times are printed over USB serial.
//   2. For each rotation 0, 90, 180, 270 (2.5 s each):
//      - a 1 px yellow border on all four edges (checks GRAM offsets:
//        every edge must be visible, with no noise strip on any side)
//      - corner squares: red top-left, green top-right,
//        blue bottom-left, white bottom-right
//      - a magenta bar under the top edge pointing at "up"
//      - a number of cyan bars equal to the rotation index + 1
#include "daisy_seed.h"
#include "st7789/st7789_panel.h"
#include "st7789/st7789_transport.h"

using namespace daisy;
using namespace st7789;

DaisySeed             hw;
ExclusiveSpiTransport transport;
ST7789Panel           panel;

static void TimedFill(Color565 c, const char* name)
{
    const uint32_t t0 = System::GetUs();
    panel.FillBlocking(c);
    const uint32_t dt = System::GetUs() - t0;
    hw.PrintLine("fill %-7s %6lu us", name, static_cast<unsigned long>(dt));
    System::Delay(500);
}

static void DrawOrientationTest(Rotation r)
{
    panel.SetRotation(r);
    const int16_t w = panel.Width();
    const int16_t h = panel.Height();
    const int16_t s = 24; // corner square size

    panel.FillBlocking(colors::Black);

    // 1 px border: tests that the window offsets are right.
    panel.FillRectBlocking(0, 0, w, 1, colors::Yellow);
    panel.FillRectBlocking(0, h - 1, w, 1, colors::Yellow);
    panel.FillRectBlocking(0, 0, 1, h, colors::Yellow);
    panel.FillRectBlocking(w - 1, 0, 1, h, colors::Yellow);

    // Corners.
    panel.FillRectBlocking(2, 2, s, s, colors::Red);
    panel.FillRectBlocking(w - s - 2, 2, s, s, colors::Green);
    panel.FillRectBlocking(2, h - s - 2, s, s, colors::Blue);
    panel.FillRectBlocking(w - s - 2, h - s - 2, s, s, colors::White);

    // "Up" marker.
    panel.FillRectBlocking(w / 2 - 30, 6, 60, 8, colors::Magenta);

    // Rotation index as bars.
    const int n = static_cast<int>(r) + 1;
    for(int i = 0; i < n; i++)
        panel.FillRectBlocking(w / 2 - 40 + i * 22, h / 2 - 20, 14, 40,
                               colors::Cyan);

    // Clipping check: this rect starts off-screen and must not wrap.
    panel.FillRectBlocking(-10, h / 2 + 40, 30, 10, colors::Grey);

    hw.PrintLine("rotation %d: %u x %u", static_cast<int>(r) * 90,
                 panel.Width(), panel.Height());
}

int main(void)
{
    hw.Init();
    hw.StartLog(false); // set true to wait for a serial monitor
    System::Delay(200);
    hw.PrintLine("ST7789 bring-up");

    ExclusiveSpiTransport::Config tcfg; // SPI1: D7 CS, D8 SCK, D10 MOSI
    tcfg.dc    = seed::D28;            // Khaos-V wiring
    tcfg.reset = seed::D2;
    if(transport.Init(tcfg) != ExclusiveSpiTransport::Result::OK)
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

    // Adafruit 4313: 1.3 inch, 240x240.
    panel.Init(transport, ST7789Panel::Config::Square240());

    bool led = false;
    while(1)
    {
        panel.SetRotation(Rotation::R0);
        TimedFill(colors::Red, "red");
        TimedFill(colors::Green, "green");
        TimedFill(colors::Blue, "blue");
        TimedFill(colors::White, "white");
        TimedFill(colors::Black, "black");

        for(int r = 0; r < 4; r++)
        {
            DrawOrientationTest(static_cast<Rotation>(r));
            hw.SetLed(led = !led);
            System::Delay(2500);
        }
        hw.PrintLine("spi errors: %lu",
                     static_cast<unsigned long>(transport.ErrorCount()));
    }
}
