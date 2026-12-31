# st7789: ST7789 TFT driver for the Daisy Seed (libDaisy)

Status: all milestones are written. Drawing, text, background frames and the
libDaisy UI support are confirmed on an Adafruit 4313. The faster SPI speeds, the
one-bit adapter and the backlight control are new and not yet tried on hardware.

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
        display.Fill(pal8::BLACK);
        display.DrawString(4, 4, "LORENZ", Font_16x26, pal8::WHITE);
        display.Flush();
    }
}
```

Both `Init` calls return a result you can check. Memory at 240x240:

| | 8 bpp | 4 bpp | 2 bpp | 1 bpp |
| --- | --- | --- | --- | --- |
| Colours | 256 | 16 | 4 | 2 |
| `frames` (any RAM, SDRAM included) | 115,200 bytes | 57,600 bytes | 28,800 bytes | 14,400 bytes |
| `chunks` (DMA memory) | 7,680 bytes | 7,680 bytes | 7,680 bytes | 7,680 bytes |

### Rules for frames

- **Redraw everything each time**, starting with `Fill()`. There are two frame
  buffers that swap on `Flush()`, so afterwards the canvas holds an older frame.
- `Flush()` never waits. If the last frame is still being sent it returns false
  and counts a dropped frame. Your drawing is kept.
- A 240x240 frame takes about 74 ms, so about 13 per second at most. For more,
  see [SPI speed](#spi-speed).
- Palette changes show from the next `Flush()` on, on the whole screen at once.
- Draw and flush from the main loop only, not from the audio callback.

### Effect on audio and other SPI devices

- While a frame is being sent, a short interrupt runs about every 2.5 ms
  (0.8 ms at `FASTEST`) to prepare the next 8 rows. The audio callback has to wait if it is due at that
  moment. `transport.LongestInterruptUs()` tells you for how long at most.
  Measured on a Daisy Seed at 240x240, 8 bpp: 32 us.
- libDaisy uses one DMA channel for all SPI ports. If another port also uses DMA,
  its transfer waits until the current frame is finished, up to about 74 ms
  at `NORMAL` speed, and
  starting a second one meanwhile blocks. Blocking (non-DMA) transfers on other
  ports are not affected.

## SPI speed

```cpp
bus.speed = SpiSpeed::FAST; // before transport.Init(bus)
```

| Speed | Clock | 240x240 frame | Frames per second |
| --- | --- | --- | --- |
| `SLOW` | 6.25 MHz | 147 ms | 7 |
| `NORMAL` (default) | 12.5 MHz | 74 ms | 13 |
| `FAST` | 20 MHz | 46 ms | 21 |
| `FASTEST` | 40 MHz | 23 ms | 42 |

With `hw.Init(true)`, which runs the processor at 480 MHz, `FAST` is 24 MHz and
`FASTEST` is 48 MHz. `transport.ClockHz()` returns the actual clock.

- Run `examples/spi_speed` first. Whether `FAST` and `FASTEST` work depends on the
  display board and the wiring: keep wires short. The driver can't detect a speed
  that is too high.
- **`FAST` and `FASTEST` also speed up the other SPI ports.** SPI1, SPI2 and SPI3
  share one source clock, which becomes 6.4 times faster (7.7 times at 480 MHz).
  If another device uses one of these ports, give it a `baud_prescaler` 8 times
  as large. SPI6 is not affected.

## What is here

| File | Purpose |
| --- | --- |
| `include/st7789/color565.h` | `Color565` (pre-swapped RGB565), named colours |
| `include/st7789/st7789_transport.h`, `src/st7789_transport.cpp` | `Transport` interface + `ExclusiveSpiTransport` (owns one SPI port, DC, RESET) |
| `include/st7789/st7789_panel.h`, `src/st7789_panel.cpp` | `ST7789Panel`: reset, init sequence, rotation and GRAM offsets, address window, blocking fills. Used by the display |
| `include/st7789/st7789_display.h`, `src/st7789_display.cpp` | `ST7789Display<Bpp>`: the class applications use. Canvas + palette + two frame buffers + `Flush()` |
| `include/st7789/st7789_onebit.h` | `OneBitAdapter<Bpp>`: lets code for libDaisy's black-and-white displays draw on this one |
| `include/st7789/st7789_backlight.h`, `src/st7789_backlight.cpp` | `Backlight`: optional PWM dimming |
| `src/spi_clock.h`, `src/spi_clock.cpp` | Internal: SPI source clock and pin speed |
| `include/st7789/st7789_ui.h` | Connects the display to libDaisy's `UI` class. Only include it if you use `UI` |
| `include/st7789/palette.h` | `ColorIndex<Bpp>`, `Palette<Bpp>`, named indices in `pal1::`, `pal2::`, `pal4::` and `pal8::` |
| `include/st7789/indexed_canvas.h`, `src/indexed_canvas.cpp` | `IndexedCanvas<Bpp>`: pixel, lines, polyline, rectangles, images, text, all clipped |
| `include/st7789/bitmap.h` | `Bitmap<Bpp>`: an image at 1, 2 or 4 bits per pixel |
| `include/st7789/font.h` | `Font`: lets the canvas use libDaisy's fonts |
| `include/st7789/palette_expander.h`, `src/palette_expander.cpp` | `ExpandRows()`: canvas rows to RGB565 for the panel |
| `include/st7789/geometry.h` | `Point` |
| `st7789.mk` | Makefile fragment: adds sources and include path |
| `tools/png_to_bitmap.py` | Converts a single-colour PNG to a header with a `Bitmap` |
| `examples/panel_bringup/` | Test program: colour fills with timing, offset/rotation test screens |
| `examples/canvas_primitives/` | Test program: drawing screens at 8, 4, 2 and 1 bpp, stress test, timings |
| `examples/text_fonts/` | Test program: every character of each font, alignment, sample menu page |
| `examples/animation/` | Test program: moving picture with audio running, frame rate and audio timing |
| `examples/ui_canvas/` | Test program: a graph page and a menu on top of it, with libDaisy's `UI` |
| `examples/spi_speed/` | Test program: shows which SPI speeds work with your display |
| `examples/one_bit_menu/` | Test program: libDaisy's `FullScreenItemMenu` through `OneBitAdapter`, dimming the backlight |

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
display.Fill(pal8::BLACK);
display.DrawRect(10, 10, 100, 50, pal8::WHITE);
display.DrawLine(0, 0, 239, 239, pal8::CYAN);

constexpr ColorIndex<8> TRACE{16}; // your own colour
display.GetPalette().SetEntry(TRACE, Color565::FromRgb(255, 90, 30));
display.FillRect(20, 20, 30, 30, TRACE);
```

- `pal8::RED` is an index, for drawing. `colors::RED` is an actual colour, for
  filling palette entries. Mixing them up does not compile.
- Coordinates can be anything; drawing is cut off at the canvas edges.
- `ST7789Display<Bpp>` works with 8, 4, 2 or 1 bits per pixel. Fewer bits take less
  frame memory; the frame rate is the same.

### Colour indices

An index belongs to one depth, and the compiler checks that it is used there:

```cpp
constexpr ColorIndex<4> TRACE{4}; // for an ST7789Display<4>

display4.Fill(TRACE + 1);         // the next entry
display4.Fill(pal2::RED);         // does not compile: use pal4::RED
display4.Fill(3);                 // does not compile: use ColorIndex<4>{3}
```

These are the colours a palette starts with:

| Names | Colours |
| --- | --- |
| `pal1::` | `BLACK`, `WHITE` |
| `pal2::` | the ones above, `RED`, `GREEN` |
| `pal4::`, `pal8::` | the ones above, `BLUE`, `YELLOW`, `CYAN`, `MAGENTA`, `ORANGE`, `PURPLE`, `DARK_RED`, `DARK_GREEN`, `DARK_BLUE`, `DARK_GREY`, `GREY`, `LIGHT_GREY` |

- The same name has the same index and the same colour everywhere.
- `ColorIndex<Bpp>{n}` keeps only the low bits of `n`, so choose a number that fits.
- The compiler can't tell apart the indices of two palettes with the same depth.

## Images

```cpp
static const uint8_t   LOGO_DATA[] = {0x3C, 0x42 /* ... */};
static const Bitmap<1> LOGO        = {LOGO_DATA, 120, 120}; // width, height

display.DrawBitmap(60, 20, LOGO, pal8::ORANGE);               // see-through
display.DrawBitmap(60, 20, LOGO, {pal8::BLACK, pal8::ORANGE}); // 0 bits, 1 bits
```

The pixels of a `Bitmap<Bpp>` are small numbers. The list in `DrawBitmap` says
which palette index each one is drawn with. The depth of the image does not have
to match the display's, but the indices do.

| Type | Colours | 120x120 takes |
| --- | --- | --- |
| `Bitmap<1>` | 2 | 1,800 bytes |
| `Bitmap<2>` | 4, for example one colour with smooth edges | 3,600 bytes |
| `Bitmap<4>` | 16 | 7,200 bytes |

```cpp
// 2 bits per pixel: four indices. Pixels with the value 0 are left out.
display.DrawBitmap(60, 20, SMOOTH_LOGO,
                   {pal8::BLACK, pal8::DARK_GREY, pal8::LIGHT_GREY, pal8::WHITE}, 0);
```

- The last argument is a pixel value, not a palette index. Without it, every
  pixel is drawn.
- Give all 2, 4 or 16 indices. With fewer, the code does not compile, except that a
  single index with a `Bitmap<1>` draws it see-through.
- Declare the data `static const`, so that it stays in flash.
- To centre an image: `(display.Width() - LOGO.width) / 2`.
- Rows start on a new byte, with the leftmost pixel in the highest bits.

### Converting a PNG

`tools/png_to_bitmap.py` makes the header from a single-colour PNG, such as a logo.
It needs Python 3 and Pillow (`pip install pillow`).

```sh
python3 tools/png_to_bitmap.py logo.png --name LOGO --bpp 2 --width 120 -o logo.hpp
```

- The pixel value 0 is the background and the highest one is the logo. At 2 and 4
  bits per pixel, the values between them smooth the edges.
- The values come from the opacity if the PNG has transparent parts, otherwise from
  the brightness. For a dark logo on a light background, add `--invert`.
- `--width` resizes the image and keeps its proportions.
- `--preview out.png` shows the result, 4 times larger.

## Text

Pass any libDaisy font directly:

```cpp
display.DrawString(4, 4, "LORENZ", Font_7x10, pal8::WHITE);            // see-through
display.DrawString(4, 20, "28.00", Font_11x18, pal8::WHITE, pal8::BLACK); // with background

// Centred in a rectangle: x, y, width, height
display.DrawStringAligned("OK", Font_16x26, daisy::Rectangle(20, 180, 200, 40),
                         daisy::Alignment::centered, pal8::GREEN);

// Two colours on one line: DrawString returns the width of the text
int16_t x = 4;
x += display.DrawString(x, 60, "Rho ", Font_11x18, pal8::GREY);
display.DrawString(x, 60, "28.00", Font_11x18, pal8::WHITE);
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
        display.DrawString(4, 4, "LORENZ", Font_7x10, pal8::WHITE);
    }
};

// After display.Init():
ui.Init(events, controls, {MakeUiCanvas(display)});
```

- `UI` clears the canvas before your pages draw and flushes it afterwards. Don't
  call `Flush()` in a page.
- Call `ui.Process()` from the main loop as often as you can. It redraws every
  80 ms. To change that: `MakeUiCanvas(display, 0, 100)`, where 0 is the canvas
  id. At 240x240 use 80 for `NORMAL`, 50 for `FAST` and 30 for `FASTEST`. If the
  time is shorter than a frame takes, frames are dropped and the screen updates
  less often.
- `DisplayFrom<8>` must have the same number as `ST7789Display<8>`.
- To show a menu on top of another page, return false from its `IsOpaque()`.
- Menus: derive from `daisy::AbstractMenu` and write `Draw()`, as in
  `examples/ui_canvas/`. To use `daisy::FullScreenItemMenu`, see the next section.
- `screenSaverTimeOut` has no effect. `UI::Init()` resets it to 0 because of a
  bug in libDaisy, whatever the display.

## Black-and-white code: OneBitAdapter

libDaisy code written for OLED displays draws on a `OneBitGraphicsDisplay`.
`OneBitAdapter` is one, and passes everything on to the colour display in two
colours of your choice:

```cpp
#include "st7789/st7789_onebit.h"

OneBitAdapter<8> one_bit(display, pal8::ORANGE, pal8::BLACK);

one_bit.Fill(false);
one_bit.SetCursor(4, 4);
one_bit.WriteString("LORENZ", Font_7x10, true);
one_bit.Update();
```

With `UI`, pass the adapter instead of the display. libDaisy's own menus then
work next to your colour pages, which still use `DisplayFrom<8>(canvas)`:

```cpp
ui.Init(events, controls, {MakeUiCanvas(one_bit)}, 0); // 0: canvas id for the menus
```

- `Update()` sends in the background, but first waits for the previous frame.
- `FullScreenItemMenu` is designed for small screens. On 240x240 it works, but its
  text is small and leaves a lot of empty space.

## Backlight

Optional, and separate from the display classes:

```cpp
#include "st7789/st7789_backlight.h"

Backlight         backlight;
Backlight::Config light;
light.pin = seed::D30;
backlight.Init(light);

backlight.Set(0.5f); // 0 is off, 1 is fully on
```

- Pins that work: D3, D4, D11, D12, D16, D18, D19, D28, D29, D30. For any other pin
  `Init` returns `ERR_PIN`.
- It uses hardware timers that libDaisy leaves free (TIM8 and TIM12 to TIM17).
- Pins on the same timer share one frequency: D3 with D4, D16 with D28, D29 with
  D30.
- On Adafruit boards, connect the pin to Lite. Without a connection the backlight
  is always on. If you connect Lite to a fixed voltage, use 3 to 5 V.

## Build and flash an example

The example Makefiles assume the folder sits at `Firmware/st7789/` in Khaos-V
(next to `libDaisy/` and `DaisySP/`). Otherwise pass the paths:

```sh
cd examples/spi_speed       # or any other example
make                       # or: make LIBDAISY_DIR=... DAISYSP_DIR=...
make program-dfu           # or: make program (ST-Link)
```

Wiring (Khaos-V): SPI1 SCK = D8, MOSI = D10, CS = D7, DC = D28, RESET = D2.
Backlight (Lite) can stay unconnected.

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
palette at 4 bpp, bitmaps. The program shows lines, clipping, palette, waveform
and bitmaps at 8 bpp, then the same at 4, 2 and 1 bpp. All but the palette screen
must look the same at 8 and 4 bpp. At 2 and 1 bpp the shapes are the same, but
dark colours become black and the others change. A screen of random shapes ends
each round, and USB serial must report `stress test: PASS` for all four depths.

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

## What to check: spi_speed

![Sample frame](examples/spi_speed/expected.png)

`NORMAL`, `FAST` and `FASTEST` run for 8 s each. At every speed the picture must be
as clean as at `NORMAL`: even grey checkerboard, smooth colour strip, complete
yellow border. The first speed that shows noise, wrong colours, a shifted picture
or nothing at all is too fast.

## What to check: one_bit_menu

![Expected screens](examples/one_bit_menu/expected.png)

No buttons are needed: the program plays its own input in a loop of 14 s. A colour
page is followed by libDaisy's menu, which dims the backlight to 10 % and back if
Lite is connected to D30, and then swaps the two colours. USB serial must report
0 dropped frames after each round.

## License

MIT.
