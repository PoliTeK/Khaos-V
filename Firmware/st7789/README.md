# st7789: ST7789 TFT driver for the Daisy Seed (libDaisy)

Status: milestone 1 of 6, panel bring-up. Blocking writes only; the
indexed framebuffer, DMA flush, text and the libDaisy UI adapters come in
later milestones (see the plan doc).

## What is here

| File | Purpose |
| --- | --- |
| `include/st7789/color565.h` | `Color565` (pre-swapped RGB565), named colours |
| `include/st7789/st7789_transport.h`, `src/st7789_transport.cpp` | `Transport` interface + `ExclusiveSpiTransport` (owns one SPI port, DC, RESET) |
| `include/st7789/st7789_panel.h`, `src/st7789_panel.cpp` | `ST7789Panel`: reset, init sequence, rotation and GRAM offsets, address window, blocking fills |
| `st7789.mk` | Makefile fragment: adds sources and include path |
| `examples/panel_bringup/` | Test program: colour fills with timing, offset/rotation test screens |

## Use in a libDaisy project

```make
CPP_SOURCES = main.cpp
include path/to/st7789/st7789.mk      # after CPP_SOURCES, before the core Makefile
SYSTEM_FILES_DIR = $(LIBDAISY_DIR)/core
include $(SYSTEM_FILES_DIR)/Makefile
```

## Build and flash the bring-up example

The example Makefile assumes the folder sits at `Firmware/st7789/` in Khaos-V
(next to `libDaisy/` and `DaisySP/`). Otherwise pass the paths:

```sh
cd examples/panel_bringup
make                       # or: make LIBDAISY_DIR=... DAISYSP_DIR=...
make program-dfu           # or: make program (ST-Link)
```

Wiring (Khaos-V): SPI1 SCK = D8, MOSI = D10, CS = D7, DC = D28, RESET = D2.
Backlight (Lite) is left unconnected in milestone 1; the Adafruit 4313
keeps it on by default.

## What to check on the panel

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

## License

MIT.
