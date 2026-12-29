/* Khaos-V */
/* PoliTeK 2026*/

// Initialization and main loop. See README.md for an overview.

#include <limits>

#include <daisy_seed.h>

#include "io/digipot/digipot.hpp"
#include "khaos_defs.hpp"

#include "io/inputs.hpp"
#include "io/io.hpp"
#include "io/outputs.hpp"

#include "app/patch.hpp"
#include "app/timers.hpp"
#include "engine/engine.hpp"

#include "ui/menu.hpp"

using namespace daisy;
using namespace khaos;

/* --- Configuration ------------------------------------------------------- */
constexpr const char *LOG_LABEL = "[Khaos-V]";
constexpr const char *LOG_ERROR = "ERROR";
constexpr const char *LOG_OK    = "SUCCESS";

/* --- Definitions --------------------------------------------------------- */

/// Converts the raw ADC readings to the range [0, 1]
CvValues normalize_cvs(const io::RawInputData& in);

/// Sends the parameters of the analog models to the digipots.
/// NOTE: this function is blocking!
/// If the digipots are not connected, every write waits for the I2C timeout.
void write_outputs(io::OutputHandles& output, const CvValues& cv);

/* --- Global variables ---------------------------------------------------- */

/// State set by the user. Owner: main loop
static PatchState patch;

/// Runs the digital models. Shared by the main loop and output_dma_callback
static Engine engine;

// One LED for each model type, in the same order
static_assert(pins::LEDS.size() == static_cast<size_t>(ModelType::NUM_MODEL_TYPES));

/* --- Main code ----------------------------------------------------------- */

int main() {
    DaisySeed hw;
    hw.Init();

    daisy::UI ui_handle;
    daisy::UiEventQueue ui_event_queue;
    io::InputHandles input{ui_event_queue};
    io::OutputHandles output;
    bool use_digipots;

#ifdef DEBUG
    hw.StartLog(true);
#else
    hw.StartLog(false);
#endif

    hw.PrintLine("%s Starting initialization...", LOG_LABEL);

    // This must be done before the DAC callback can run
    hw.PrintLine("%s Engine initialization: ", LOG_LABEL);
    if (engine.init()) {
        hw.PrintLine("%s", LOG_OK);
    } else {
        hw.PrintLine("%s", LOG_ERROR);
        goto halt; // no peripheral to stop yet
    }

    input.init_peripherals();
    init_timers();

    hw.Print("%s I/O peripherals initialization: ", LOG_LABEL);
    switch (output.init_peripherals()) {
        case io::OutputHandles::Result::OK:
            hw.PrintLine(LOG_OK);
            break;
        case io::OutputHandles::Result::ERR_DIGIPOT_I2C:
            hw.PrintLine("%s (I2C init)", LOG_ERROR);
            goto bad_init;
        case io::OutputHandles::Result::ERR_DISPLAY_SPI_INIT:
            hw.PrintLine("%s (SPI init)", LOG_ERROR);
            goto bad_init;
        case io::OutputHandles::Result::ERR_DISPLAY_NO_DC_PIN:
            hw.PrintLine("%s (display: no DC pin)", LOG_ERROR);
            goto bad_init;
        case io::OutputHandles::Result::ERR_DISPLAY_NO_BUFFER:
            hw.PrintLine("%s (display: no buffer)", LOG_ERROR);
            goto bad_init;
        case io::OutputHandles::Result::ERR_DISPLAY_CHUNKS_NOT_FOR_DMA:
            hw.PrintLine("%s (display: invalid chunks for DMA)", LOG_ERROR);
            goto bad_init;
        case io::OutputHandles::Result::ERR_DISPLAY_BACKLIGHT_PIN:
            hw.PrintLine("%s (display: no PWM on the backlight pin)", LOG_ERROR);
            goto bad_init;
    }

    use_digipots = output.check_digipots();
    hw.Print("%s Check digipots: ", LOG_LABEL);
    if (use_digipots) {
        hw.PrintLine("%s", LOG_OK);
    } else {
        // Not fatal: the digital model works without them.
        // The graph page shows a notice.
        hw.PrintLine("%s", LOG_ERROR);
        hw.PrintLine("... Skipping digipot transactions");
    }

    // this can't fail the first time it's called
    hw.PrintLine("%s UI initialization: ", LOG_LABEL);
    if (khaos::init_ui(ui_handle, ui_event_queue,
         patch, engine, output.display, use_digipots)) {
        hw.PrintLine("%s", LOG_OK);
    } else {
        hw.PrintLine("%s", LOG_ERROR);
        goto bad_init;
    }

    // Tasks:
    // - read input
    // - propagate parameters to chaotic oscillators
    // - output digital oscillator
    // - manage display

    hw.PrintLine("%s System initialization: %s", LOG_LABEL, LOG_OK);

    while (true) {
        // Process input data if new data is available
        if (take_input_tick()) {
            // Encoder events go to the UI, which updates the patch
            const CvValues cv = normalize_cvs(input.read_inputs());

            engine.publish(patch.make_snapshot(cv));
            output.select_led(static_cast<size_t>(patch.model_type));
            output.backlight.Set(patch.backlight.Get() / 100.0f);

            if (use_digipots) {
                write_outputs(output, cv);
            }
        }

        // Update UI and refresh display
        if (take_display_tick()) {
            ui_handle.Process();
        }
    }

bad_init:
    output.dac.Stop();
    stop_timers();

halt:
    hw.SetLed(true);
    hw.PrintLine("%s System initialization: %s", LOG_LABEL, LOG_ERROR);

    hw.PrintLine("%s System shut down", LOG_LABEL);
    hw.DeInit();

    while (true) {
        __WFE(); // low powah
    }
}

/* --- Input processing (main-loop context only) --------------------------- */

CvValues normalize_cvs(const io::RawInputData& in) {
    constexpr float MAX = std::numeric_limits<uint16_t>::max();
    return {in.cvs[0] / MAX, in.cvs[1] / MAX};
}

void write_outputs(io::OutputHandles& output, const CvValues& cv) {
    const AnalogPatch analog1 = patch.make_analog_values(ModelType::Analog1, cv);
    const AnalogPatch analog2 = patch.make_analog_values(ModelType::Analog2, cv);

    // Digipot writes (blocking I2C is fine here: main context, cached)
    output.write_digipot_cached(digipot::Wiper::Wiper0, analog1.a);
    output.write_digipot_cached(digipot::Wiper::Wiper1, analog1.b);
    output.write_digipot_cached(digipot::Wiper::Wiper2, analog2.a);
    output.write_digipot_cached(digipot::Wiper::Wiper3, analog2.b);
}


/* --- Callbacks ----------------------------------------------------------- */

void khaos::output_dma_callback(uint16_t **out, size_t size) {
    engine.process(out, size);
}
