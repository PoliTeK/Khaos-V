# st7789: ST7789 TFT driver for the Daisy Seed (libDaisy)

Status: milestone 2 of 6, palette and drawing canvas. Sending to the panel is
still blocking; text, the DMA flush and the libDaisy UI adapters come in later
milestones (see the plan doc).

## What is here

| File | Purpose |
| --- | --- |
| `include/st7789/color565.h` | `Color565` (pre-swapped RGB565), named colours |
| `include/st7789/st7789_transport.h`, `src/st7789_transport.cpp` | `Transport` interface + `ExclusiveSpiTransport` (owns one SPI port, DC, RESET) |
| `include/st7789/st7789_panel.h`, `src/st7789_panel.cpp` | `ST7789Panel`: reset, init sequence, rotation and GRAM offsets, address window, blocking fills |
| `include/st7789/palette.h` | `Palette<Bpp>`, named indices in `pal::` |
| `include/st7789/indexed_canvas.h`, `src/indexed_canvas.cpp` | `IndexedCanvas<Bpp>`: pixel, lines, polyline, rectangles, all clipped |
| `include/st7789/palette_expander.h`, `src/palette_expander.cpp` | `ExpandRows()`: canvas rows to RGB565 for the panel |
| `include/st7789/geometry.h` | `Point` |
| `st7789.mk` | Makefile fragment: adds sources and include path |
| `examples/panel_bringup/` | Test program: colour fills with timing, offset/rotation test screens |
| `examples/canvas_primitives/` | Test program: drawing screens at 8 and 4 bpp, stress test, timings |

## Use in a libDaisy project

```make
CPP_SOURCES = main.cpp
include path/to/st7789/st7789.mk      # after CPP_SOURCES, before the core Makefile
SYSTEM_FILES_DIR = $(LIBDAISY_DIR)/core
include $(SYSTEM_FILES_DIR)/Makefile
```

## Drawing

You draw palette indices into a canvas, which is a plain memory buffer. The
palette decides which colour each index has.

```cpp
#include "st7789/indexed_canvas.h"
#include "st7789/palette.h"
using namespace st7789;

static uint8_t   buffer[CanvasBytes(8, 240, 240)]; // 57,600 bytes
IndexedCanvas<8> canvas;
Palette<8>       palette;

canvas.Attach(buffer, 240, 240);
canvas.Fill(pal::BLACK);
canvas.DrawRect(10, 10, 100, 50, pal::WHITE);
canvas.DrawLine(0, 0, 239, 239, pal::CYAN);

palette.SetEntry(16, Color565::FromRgb(255, 90, 30)); // your own colour
canvas.FillRect(20, 20, 30, 30, 16);
```

- `pal::RED` is an index, for drawing. `colors::RED` is an actual colour, for
  filling palette entries. Mixing them up does not compile.
- Coordinates can be anything; drawing is cut off at the canvas edges.
- `IndexedCanvas<4>` with `Palette<4>` uses half the memory and has 16 colours.

To show a canvas, see `Show()` in `examples/canvas_primitives/main.cpp`.

## Build and flash an example

The example Makefiles assume the folder sits at `Firmware/st7789/` in Khaos-V
(next to `libDaisy/` and `DaisySP/`). Otherwise pass the paths:

```sh
cd examples/canvas_primitives   # or examples/panel_bringup
make                       # or: make LIBDAISY_DIR=... DAISYSP_DIR=...
make program-dfu           # or: make program (ST-Link)
```

Wiring (Khaos-V): SPI1 SCK = D8, MOSI = D10, CS = D7, DC = D28, RESET = D2.
Backlight (Lite) is left unconnected for now; the Adafruit 4313
keeps it on by default.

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

## License

MIT.
