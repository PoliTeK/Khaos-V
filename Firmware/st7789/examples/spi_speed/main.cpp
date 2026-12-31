// Milestone 6: shows which SPI speeds your display and wiring can handle.
//
// Runs NORMAL, FAST and FASTEST in a loop, 8 s each. The screen shows the speed,
// the clock and the frame rate over a test picture:
//
//   - a checkerboard of single pixels, which must look like even grey
//   - 1 px yellow border, complete on all four sides
//   - a smooth colour strip
//   - a white bar moving over all of it
//
// If a speed is too fast you see wrong colours, noise, a shifted picture or a
// black screen. The driver cannot detect this, because the display never answers.
// Then use the next slower speed.
//
// Expected at 240x240 with the default 400 MHz processor clock:
//
//   NORMAL   12.5 MHz  13 fps
//   FAST     20.0 MHz  about 21 fps
//   FASTEST  40.0 MHz  about 42 fps
//
// USB serial shows the same numbers and the longest display interrupt.
#include <cstdio>
#include "daisy_seed.h"
#include "st7789/st7789_display.h"

using namespace daisy;
using namespace st7789;

constexpr int16_t  WIDTH         = 240;
constexpr int16_t  HEIGHT        = 240;
constexpr uint32_t TEST_MS       = 8000;
constexpr int      STRIP_ENTRIES = 60;
constexpr int      STRIP_FIRST   = 16; // first palette entry of the strip

DaisySeed             hw;
ExclusiveSpiTransport transport;
ST7789Display<8>      display;

static uint8_t frames[FrameBufferSize(8, WIDTH, HEIGHT)];
static Color565 DMA_BUFFER_MEM_SECTION chunks[ChunkBufferSize(WIDTH, HEIGHT)];

static void DrawFrame(const char* name, const char* info, uint32_t frame)
{
    display.Fill(pal8::BLACK);

    for(int16_t y = 80; y < 160; y++)
        for(int16_t x = 20 + y % 2; x < 220; x += 2)
            display.DrawPixel(x, y, pal8::WHITE);

    for(int i = 0; i < STRIP_ENTRIES; i++)
        display.FillRect(i * 4, 180, 4, 40, ColorIndex<8>(STRIP_FIRST + i));

    display.FillRect(int16_t(frame * 2 % (WIDTH + 8)) - 8, 72, 8, 156, pal8::WHITE);

    display.DrawString(10, 10, name, Font_16x26, pal8::YELLOW);
    display.DrawString(10, 42, info, Font_11x18, pal8::CYAN);
    display.DrawRect(0, 0, WIDTH, HEIGHT, pal8::YELLOW);
}

/** Blinks the LED forever. */
static void Fail(const char* message)
{
    hw.PrintLine("%s", message);
    while(1)
    {
        hw.SetLed(true);
        System::Delay(100);
        hw.SetLed(false);
        System::Delay(100);
    }
}

static void RunTest(const char* name, SpiSpeed speed)
{
    ExclusiveSpiTransport::Config bus; // SPI1: D7 CS, D8 SCK, D10 MOSI
    bus.dc    = seed::D28;             // Khaos-V wiring
    bus.reset = seed::D2;
    bus.speed = speed;
    if(transport.Init(bus) != ExclusiveSpiTransport::Result::OK)
        Fail("transport init failed");

    ST7789Display<8>::Config cfg;
    cfg.panel  = ST7789Panel::Config::Square240(); // Adafruit 4313
    cfg.frames = frames;
    cfg.chunks = chunks;
    if(display.Init(transport, cfg) != ST7789Display<8>::Result::OK)
        Fail("display init failed");

    for(int i = 0; i < STRIP_ENTRIES; i++)
    {
        const int level = i * 255 / (STRIP_ENTRIES - 1);
        display.GetPalette().SetEntry(ColorIndex<8>(STRIP_FIRST + i),
                                      Color565::FromRgb(level, 80, 255 - level));
    }

    const unsigned long mhz10 = (transport.ClockHz() + 50000) / 100000;
    unsigned long       fps10 = 0;
    char                info[32];

    const uint32_t start = System::GetNow();
    uint32_t       frame = 0;
    while(System::GetNow() - start < TEST_MS)
    {
        if(display.IsBusy())
            continue;
        const uint32_t elapsed = System::GetNow() - start;
        if(elapsed > 500)
            fps10 = display.SentFrames() * 10000 / elapsed;
        snprintf(info, sizeof(info), "%lu.%lu MHz %lu.%lu fps",
                 mhz10 / 10, mhz10 % 10, fps10 / 10, fps10 % 10);
        DrawFrame(name, info, frame++);
        display.Flush();
    }
    display.WaitUntilIdle();

    const unsigned long int10 = uint32_t(transport.LongestInterruptUs() * 10.0f);
    hw.PrintLine("%s: %s, interrupt %lu.%lu us, spi errors %lu",
                 name, info, int10 / 10, int10 % 10,
                 (unsigned long)transport.ErrorCount());
}

int main(void)
{
    hw.Init(); // hw.Init(true) runs the processor at 480 MHz: FAST 24, FASTEST 48 MHz
    hw.StartLog(false); // set true to wait for a serial monitor

    while(1)
    {
        RunTest("NORMAL", SpiSpeed::NORMAL);
        RunTest("FAST", SpiSpeed::FAST);
        RunTest("FASTEST", SpiSpeed::FASTEST);
    }
}
