# st7789: ST7789 TFT driver for the Daisy Seed (libDaisy)

Status: milestone 5 of 6. Drawing, text and background frames are confirmed on an
Adafruit 4313; the libDaisy UI support is new. Milestone 6 is optional extras
(see the plan doc).

## Quick start

```cpp
#include "daisy_seed.h"
#include "st7789/st7789_display.h"
using namespace daisy;
using namespace st7789;

DaisySeed             hw;
ExclusiveSpiTransport transport;
ST7789Display<8>      display; // 8 bits per pixel: 256 colours

static uint8_t frames[FrameBufferSize(8, 240, 240)];
static Color565 DMA_BUFFER_MEM_SECTION chunks[ChunkBufferSize(240, 240)];

int main(void)
{
    hw.Init();

    ExclusiveSpiTransport::Config bus; // SPI1: D7 CS, D8 SCK, D10 MOSI
    bus.dc    = seed::D28;
    bus.reset = seed::D2;
    transport.Init(bus);

    ST7789Display<8>::Config cfg;
    cfg.panel  = ST7789Panel::Config::Square240();
    cfg.frames = frames;
    cfg.chunks = chunks;
    display.Init(transport, cfg);

    while(1)
    {
        if(display.IsBusy())
            continue; // the last frame is still being sent
        display.Fill(pal::BLACK);
        display.DrawString(4, 4, "LORENZ", Font_16x26, pal::WHITE);
        display.Flush();
    }
}
```

Both `Init` calls return a result you can check. Memory at 240x240:

| | 8 bpp | 4 bpp |
| --- | --- | --- |
| `frames` (any RAM, SDRAM included) | 115,200 bytes | 57,600 bytes |
| `chunks` (DMA memory) | 7,680 bytes | 7,680 bytes |

### Rules for frames

- **Redraw everything each time**, starting with `Fill()`. There are two frame
  buffers that swap on `Flush()`, so afterwards the canvas holds an older frame.
- `Flush()` never waits. If the last frame is still being sent it returns false
  and counts a dropped frame. Your drawing is kept.
- A 240x240 frame takes about 74 ms, so about 13 per second at most.
- Palette changes show from the next `Flush()` on, on the whole screen at once.
- Draw and flush from the main loop only, not from the audio callback.

### Effect on audio and other SPI devices

- While a frame is being sent, a short interrupt runs about every 2.5 ms to
  prepare the next 8 rows. The audio callback has to wait if it is due at that
  moment. `transport.LongestInterruptUs()` tells you for how long at most.
  Measured on a Daisy Seed at 240x240, 8 bpp: 32 us.
- libDaisy uses one DMA channel for all SPI ports. If another port also uses DMA,
  its transfer waits until the current frame is finished, up to about 74 ms, and
  starting a second one meanwhile blocks. Blocking (non-DMA) transfers on other
  ports are not affected.

## What is here

| File | Purpose |
| --- | --- |
| `include/st7789/color565.h` | `Color565` (pre-swapped RGB565), named colours |
| `include/st7789/st7789_transport.h`, `src/st7789_transport.cpp` | `Transport` interface + `ExclusiveSpiTransport` (owns one SPI port, DC, RESET) |
| `include/st7789/st7789_panel.h`, `src/st7789_panel.cpp` | `ST7789Panel`: reset, init sequence, rotation and GRAM offsets, address window, blocking fills. Used by the display |
| `include/st7789/st7789_display.h`, `src/st7789_display.cpp` | `ST7789Display<Bpp>`: the class applications use. Canvas + palette + two frame buffers + `Flush()` |
| `include/st7789/st7789_ui.h` | Connects the display to libDaisy's `UI` class. Only include it if you use `UI` |
| `include/st7789/palette.h` | `Palette<Bpp>`, named indices in `pal::` |
| `include/st7789/indexed_canvas.h`, `src/indexed_canvas.cpp` | `IndexedCanvas<Bpp>`: pixel, lines, polyline, rectangles, text, all clipped |
| `include/st7789/font.h` | `Font`: lets the canvas use libDaisy's fonts |
| `include/st7789/palette_expander.h`, `src/palette_expander.cpp` | `ExpandRows()`: canvas rows to RGB565 for the panel |
| `include/st7789/geometry.h` | `Point` |
| `st7789.mk` | Makefile fragment: adds sources and include path |
| `examples/panel_bringup/` | Test program: colour fills with timing, offset/rotation test screens |
| `examples/canvas_primitives/` | Test program: drawing screens at 8 and 4 bpp, stress test, timings |
| `examples/text_fonts/` | Test program: every character of each font, alignment, sample menu page |
| `examples/animation/` | Test program: moving picture with audio running, frame rate and audio timing |
| `examples/ui_canvas/` | Test program: a graph page and a menu on top of it, with libDaisy's `UI` |

## Use in a libDaisy project

```make
CPP_SOURCES = main.cpp
include path/to/st7789/st7789.mk      # after CPP_SOURCES, before the core Makefile
SYSTEM_FILES_DIR = $(LIBDAISY_DIR)/core
include $(SYSTEM_FILES_DIR)/Makefile
```

## Drawing

You draw palette indices; the palette decides which colour each index has.
`ST7789Display` has all the drawing calls below. They come from `IndexedCanvas`,
which also works by itself on any memory buffer.

```cpp
display.Fill(pal::BLACK);
display.DrawRect(10, 10, 100, 50, pal::WHITE);
display.DrawLine(0, 0, 239, 239, pal::CYAN);

display.GetPalette().SetEntry(16, Color565::FromRgb(255, 90, 30)); // your own colour
display.FillRect(20, 20, 30, 30, 16);
```

- `pal::RED` is an index, for drawing. `colors::RED` is an actual colour, for
  filling palette entries. Mixing them up does not compile.
- Coordinates can be anything; drawing is cut off at the canvas edges.
- `ST7789Display<4>` uses half the frame memory and has 16 colours.

## Text

Pass any libDaisy font directly:

```cpp
display.DrawString(4, 4, "LORENZ", Font_7x10, pal::WHITE);            // see-through
display.DrawString(4, 20, "28.00", Font_11x18, pal::WHITE, pal::BLACK); // with background

// Centred in a rectangle: x, y, width, height
display.DrawStringAligned("OK", Font_16x26, daisy::Rectangle(20, 180, 200, 40),
                         daisy::Alignment::centered, pal::GREEN);

// Two colours on one line: DrawString returns the width of the text
int16_t x = 4;
x += display.DrawString(x, 60, "Rho ", Font_11x18, pal::GREY);
display.DrawString(x, 60, "28.00", Font_11x18, pal::WHITE);
```

- Without a background colour the text is see-through; with one, it covers
  what is behind it.
- Available everywhere: `Font_6x8`, `Font_7x10`, `Font_11x18`, `Font_16x26`.
  Newer libDaisy versions add `Font_4x6`, `Font_4x8`, `Font_5x8`, `Font_6x7`.
- The fonts only have plain ASCII. Accented letters and line breaks show as `?`.
- Text does not wrap, and `DrawStringAligned` does not cut it to the rectangle.

Coming from `WriteString` on a libDaisy display: there is no cursor, so pass
the position instead of calling `SetCursor`, and a colour instead of `true`.

## Use with libDaisy's UI

```cpp
#include "st7789/st7789_ui.h"

class GraphPage : public daisy::UiPage
{
    void Draw(const daisy::UiCanvasDescriptor& canvas) override
    {
        auto& display = DisplayFrom<8>(canvas);
        display.DrawString(4, 4, "LORENZ", Font_7x10, pal::WHITE);
    }
};

// After display.Init():
ui.Init(events, controls, {MakeUiCanvas(display)});
```

- `UI` clears the canvas before your pages draw and flushes it afterwards. Don't
  call `Flush()` in a page.
- Call `ui.Process()` from the main loop as often as you can. It redraws every
  80 ms. To change that: `MakeUiCanvas(display, 0, 100)`, where 0 is the canvas
  id. For 240x240, don't go below 76 ms: some frames would be dropped and the
  screen would update less often.
- `DisplayFrom<8>` must have the same number as `ST7789Display<8>`.
- To show a menu on top of another page, return false from its `IsOpaque()`.
- Menus: derive from `daisy::AbstractMenu` and write `Draw()`, as in
  `examples/ui_canvas/`. `daisy::FullScreenItemMenu` does not work, because it
  only draws on one-bit displays.
- `screenSaverTimeOut` has no effect. `UI::Init()` resets it to 0 because of a
  bug in libDaisy, whatever the display.

## Build and flash an example

The example Makefiles assume the folder sits at `Firmware/st7789/` in Khaos-V
(next to `libDaisy/` and `DaisySP/`). Otherwise pass the paths:

```sh
cd examples/ui_canvas       # or any other example
make                       # or: make LIBDAISY_DIR=... DAISYSP_DIR=...
make program-dfu           # or: make program (ST-Link)
```

Wiring (Khaos-V): SPI1 SCK = D8, MOSI = D10, CS = D7, DC = D28, RESET = D2.
The driver does not control the backlight. On the Adafruit 4313 you can leave
Lite unconnected: the board pulls it high, so the backlight is on. If you connect
it to a fixed voltage, use 3 to 5 V.

## What to check: panel_bringup

1. Red, green, blue, white, black full-screen fills, in that order.
   USB serial prints each fill time; expect about 74 ms at 12.5 MHz.
2. Four test screens, one per rotation (0, 90, 180, 270), each with:
   a 1 px yellow border visible on all four edges, red/green/blue/white
   corner squares at top-left/top-right/bottom-left/bottom-right, a
   magenta bar at the top edge, and 1 to 4 cyan bars for the rotation index.

| Symptom | Likely fix |
| --- | --- |
| Nothing on screen | Check wiring and power; try `polarity = LOW, phase = ONE_EDGE` (SPI mode 0) |
| Colours inverted (black shows white) | `cfg.invert = false` |
| Red and blue swapped | `cfg.bgr = true` |
| Border missing on one edge, noise strip on the opposite one | GRAM offsets: adjust `row_start` / `row_start2` / `col_start` / `col_start2` |
| Corner colours mirrored | MADCTL table in `SetRotation`; report which rotation |

## What to check: canvas_primitives

![Expected screens](examples/canvas_primitives/expected.png)

Expected screens, left to right: lines, clipping, waveform, palette at 8 bpp,
palette at 4 bpp. The program shows lines, clipping, palette and waveform at
8 bpp, then the same at 4 bpp. All but the palette screen must look the same at
both depths. A screen of random shapes ends each round, and USB serial must
report `stress test: PASS` for both depths.

## What to check: text_fonts

![Expected screens](examples/text_fonts/expected.png)

Expected screens, left to right: characters of `Font_7x10`, characters of
`Font_16x26`, alignment, sample menu page. The program shows a character sheet
for each font, then the last two screens at 8 bpp and again at 4 bpp, which
must look the same.

## What to check: animation

![Sample frame](examples/animation/expected.png)

A quiet 220 Hz tone plays on both outputs while three tests run in a loop, 6 s
each. The tone must stay clean and the white bar in one piece.

| Test | Expect |
| --- | --- |
| 1. IDLE | Still picture. Baseline for the audio numbers |
| 2. FULL SPEED | About 13 fps, 0 dropped |
| 3. 30 ms TIMER | About 11 fps, roughly two in three frames dropped |

After each test, USB serial shows the frame rate, the processor time of the
audio callback, how late it was at worst, and the longest display interrupt.

If the screen stays black or shows noise, check that `chunks` is declared with
`DMA_BUFFER_MEM_SECTION`. If the tone clicks, lower `CHUNK_ROWS` in
`st7789_display.h`, for example to 4, which roughly halves the interrupt time.

## What to check: ui_canvas

![Sample frame](examples/ui_canvas/expected.png)

No buttons are needed: the program plays its own input in a loop of 16 s. A
moving graph fills the screen; a menu opens on top of it while the graph keeps
moving. Speed, colour and grid change one after the other, and the menu closes.
USB serial must report 0 dropped frames after each round.

## License

MIT.
