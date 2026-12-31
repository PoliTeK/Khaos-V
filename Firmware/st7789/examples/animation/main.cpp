// Milestone 4: animation sent in the background while audio is running.
//
// A quiet 220 Hz tone plays on both outputs. Listen to it: it must stay clean
// the whole time. Three tests run in a loop, 6 s each, named on screen:
//
//   1. IDLE        The picture stands still. This is the baseline for audio.
//   2. FULL SPEED  A new frame as soon as the last one has been sent. Expect
//                  about 13 fps and no dropped frames.
//   3. 30 ms TIMER Flush() every 30 ms, faster than the panel can follow.
//                  Expect about 11 fps, and roughly two in three dropped.
//
// While it moves, the white bar must stay straight and in one piece. The strip at
// the bottom scrolls by changing the palette only.
//
// The numbers go to USB serial after each test, and tests 2 and 3 also show
// their frame rate on screen. "audio" is the processor time used by the audio
// callback, which should hardly differ between tests. "late" is the longest
// delay of an audio callback, "interrupt" the longest display interrupt.
#include <cmath>
#include <cstdio>
#include "daisy_seed.h"
#include "st7789/st7789_display.h"

using namespace daisy;
using namespace st7789;

constexpr int16_t  WIDTH         = 240;
constexpr int16_t  HEIGHT        = 240;
constexpr uint32_t TEST_MS       = 6000;
constexpr float    TONE_HZ       = 220.0f;
constexpr float    TONE_LEVEL    = 0.05f; // 0 for silence
constexpr int      STRIP_ENTRIES = 48;
constexpr int      STRIP_FIRST   = 16; // first palette entry of the strip

DaisySeed             hw;
ExclusiveSpiTransport transport;
ST7789Display<8>      display;

static uint8_t frames[FrameBufferSize(8, WIDTH, HEIGHT)];
static Color565 DMA_BUFFER_MEM_SECTION chunks[ChunkBufferSize(WIDTH, HEIGHT)];

static float             phase = 0.0f;
static uint32_t          ticks_per_block;
static volatile uint32_t last_start = 0;
static volatile uint32_t late_ticks = 0;
static volatile uint32_t busy_ticks = 0;
static volatile uint32_t blocks     = 0;

/** Sine approximation, p from 0 to 1. */
static float Sine(float p)
{
    const float x = 2.0f * p - 1.0f;
    return -4.0f * x * (1.0f - fabsf(x));
}

static void AudioCallback(AudioHandle::InputBuffer,
                          AudioHandle::OutputBuffer out,
                          size_t                    size)
{
    const uint32_t start = System::GetTick();
    if(blocks > 0)
    {
        const uint32_t gap = start - last_start;
        if(gap > ticks_per_block && gap - ticks_per_block > late_ticks)
            late_ticks = gap - ticks_per_block;
    }
    last_start = start;

    const float step = TONE_HZ / hw.AudioSampleRate();
    for(size_t i = 0; i < size; i++)
    {
        out[0][i] = out[1][i] = Sine(phase) * TONE_LEVEL;
        phase += step;
        if(phase >= 1.0f)
            phase -= 1.0f;
    }
    busy_ticks = busy_ticks + (System::GetTick() - start);
    blocks     = blocks + 1;
}

/** Scrolls the bottom strip without redrawing it: only colours move. */
static void ScrollPalette(uint32_t frame)
{
    for(int i = 0; i < STRIP_ENTRIES; i++)
    {
        const int pos  = (i + frame) % STRIP_ENTRIES;
        const int up   = pos * 2 < STRIP_ENTRIES ? pos * 2 : (STRIP_ENTRIES - pos) * 2;
        const int glow = up * 255 / STRIP_ENTRIES;
        display.GetPalette().SetEntry(ColorIndex<8>(STRIP_FIRST + i),
                                      Color565::FromRgb(glow, glow / 3, 255 - glow));
    }
}

static void DrawFrame(const char* test, const char* info, uint32_t frame)
{
    constexpr size_t POINTS = 61;
    static Point     trace[POINTS];

    display.Fill(pal8::BLACK);

    for(size_t i = 0; i < POINTS; i++)
    {
        float p = float(i) / 30.0f + float(frame) * 0.02f;
        p -= float(int(p));
        trace[i] = {int16_t(i * 4), int16_t(120.0f + 50.0f * Sine(p))};
    }
    display.DrawPolyline(trace, POINTS, pal8::GREEN);

    display.FillRect(int16_t(frame * 4 % (WIDTH + 12)) - 12, 50, 12, 160, pal8::WHITE);

    for(int i = 0; i < STRIP_ENTRIES; i++)
        display.FillRect(i * WIDTH / STRIP_ENTRIES,
                         210,
                         WIDTH / STRIP_ENTRIES,
                         30,
                         ColorIndex<8>(STRIP_FIRST + i));

    display.DrawString(6, 6, test, Font_11x18, pal8::YELLOW, pal8::BLACK);
    display.DrawString(6, 28, info, Font_11x18, pal8::CYAN, pal8::BLACK);
}

/** @param period_ms Time between Flush() calls; 0 for as fast as possible. */
static void RunTest(const char* name, bool animate, uint32_t period_ms)
{
    static uint32_t frame = 0;
    char            info[24] = "";

    DrawFrame(name, info, frame);
    if(!display.FlushBlocking())
        hw.PrintLine("frame could not be sent");

    const uint32_t sent    = display.SentFrames();
    const uint32_t dropped = display.DroppedFrames();
    transport.ResetLongestInterrupt();
    {
        ScopedIrqBlocker block;
        late_ticks = busy_ticks = blocks = 0;
    }

    const uint32_t start = System::GetNow();
    uint32_t       next  = start;
    while(System::GetNow() - start < TEST_MS)
    {
        if(!animate)
            continue;
        if(period_ms == 0 ? display.IsBusy() : int32_t(System::GetNow() - next) < 0)
            continue;
        next += period_ms;

        const uint32_t elapsed = System::GetNow() - start;
        if(elapsed > 500)
        {
            const uint32_t fps10 = (display.SentFrames() - sent) * 10000 / elapsed;
            snprintf(info, sizeof(info), "%lu.%lu fps", (unsigned long)(fps10 / 10), (unsigned long)(fps10 % 10));
        }
        frame++;
        ScrollPalette(frame);
        DrawFrame(name, info, frame);
        display.Flush();
    }

    // Copy the numbers before printing, which causes interrupts of its own.
    const uint32_t elapsed   = System::GetNow() - start;
    const uint32_t us_ticks  = System::GetTickFreq() / 1000000;
    const uint32_t late_us   = late_ticks / us_ticks;
    const uint32_t load_100  = uint32_t(uint64_t(busy_ticks) * 10000 / blocks / ticks_per_block);
    const uint32_t int_10    = uint32_t(transport.LongestInterruptUs() * 10.0f);
    const uint32_t fps10     = (display.SentFrames() - sent) * 10000 / elapsed;
    const uint32_t n_dropped = display.DroppedFrames() - dropped;

    hw.PrintLine("%s: %lu.%lu fps, %lu dropped",
                 name,
                 (unsigned long)(fps10 / 10),
                 (unsigned long)(fps10 % 10),
                 (unsigned long)n_dropped);
    hw.PrintLine("  audio %lu.%02lu %%, late %lu us, interrupt %lu.%lu us",
                 (unsigned long)(load_100 / 100),
                 (unsigned long)(load_100 % 100),
                 (unsigned long)late_us,
                 (unsigned long)(int_10 / 10),
                 (unsigned long)(int_10 % 10));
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

int main(void)
{
    hw.Init();
    hw.StartLog(false); // set true to wait for a serial monitor

    ExclusiveSpiTransport::Config bus; // SPI1: D7 CS, D8 SCK, D10 MOSI
    bus.dc    = seed::D28;             // Khaos-V wiring
    bus.reset = seed::D2;
    if(transport.Init(bus) != ExclusiveSpiTransport::Result::OK)
        Fail("transport init failed");

    ST7789Display<8>::Config cfg;
    cfg.panel  = ST7789Panel::Config::Square240(); // Adafruit 4313
    cfg.frames = frames;
    cfg.chunks = chunks;
    if(display.Init(transport, cfg) != ST7789Display<8>::Result::OK)
        Fail("display init failed");

    ScrollPalette(0);
    ticks_per_block = uint32_t(float(System::GetTickFreq()) * float(hw.AudioBlockSize())
                               / hw.AudioSampleRate());
    hw.StartAudio(AudioCallback);

    while(1)
    {
        RunTest("1. IDLE", false, 0);
        RunTest("2. FULL SPEED", true, 0);
        RunTest("3. 30 ms TIMER", true, 30);
        hw.PrintLine("failed frames: %lu, spi errors: %lu",
                     (unsigned long)display.FailedFrames(),
                     (unsigned long)transport.ErrorCount());
    }
}
