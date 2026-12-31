# drone

Firmware of the Khaos-V module, for the Daisy Seed.
It runs chaotic models and outputs their coordinates as control voltages,
while showing them on a 240x240 display.

The user interface is described in [ui/MENU.md](ui/MENU.md).

## Build instructions

```sh
    make                 # debug build: waits for a PC to open the serial port
    make release
    make VERBOSE=1       # also print the commands
    make flash-usage     # flash taken by each source file, from the largest
```

## Structure

| Folder | Contents |
|---|---|
| `main.cpp` | Initialization and main loop |
| `app/` | State set by the user (`PatchState`), timers |
| `engine/` | Runs the models and fills the DAC buffer |
| `models/` | The digital models |
| `ui/` | Pages, drawing, palette |
| `io/` | Encoders, CV inputs, DAC, digipots, display setup |
| `math/` | Vectors, range conversions, models not in use yet |
| `sync/` | Data exchange between interrupts and main loop |
| `scripts/` | Scripts that run on the PC |
| `logo/` | Source image of the logo |

The main loop reads the inputs, updates `PatchState` and publishes an
`EngineSnapshot` with the final parameters.
The DAC callback, which runs in an interrupt, takes the newest snapshot
and computes the next output samples.
The main loop and the DAC callback only share the `Engine` object.

## Changing the logo

The logo is in `logo/politek.png`. The firmware uses `ui/logo.hpp`, which is generated
from it with a script of the display driver.
After changing the image, run from this directory:

```sh
    pip install pillow    # only the first time
    python3 ../../st7789/tools/png_to_bitmap.py logo/politek.png \
        --bpp 2 --width 200 --invert -o ui/logo.hpp
```

- `--invert` is needed because the image is black on white.
- Keep `--bpp 2`: `LogoPage::Draw()` and the palette use 4 colors for the logo.
- Add `--preview preview.png` to see the result without flashing the module.

## Adding a digital model

Everything is in [models/model_list.hpp](models/model_list.hpp).
To add a digital model:

1. Write the gradient function (the time derivative of the state).
   The parameters arrive in the same order as in the entry of step 3.
2. Write the normalization function: the center of the attractor and its half range,
   so that `(state - center) / half_range` stays within [-1, 1] on x and y.
   It receives the parameters, because the size usually depends on them.
3. Add an entry to `MODELS`: name, parameters (name, min, max, initial value),
   starting point, speed and the two functions. A model has at most `MAX_PARAMS` parameters.
4. Run `make map` in `../sweep` to find where the model diverges and choose the limits,
   then `make check` to verify them, together with the normalization.

