/* Khaos-V */
/* PoliTeK 2026*/

// This file contains code specialized for the final revision of the project layout.
// To prototype new code, use prototype/prototype.cpp

#include <array>
#include <atomic>
#include <limits>

#include <daisy_seed.h>
#include <dev/oled_ssd130x.h>

#include "io/digipot/digipot.hpp"
#include "khaos_defs.hpp"

#include "io/inputs.hpp"
#include "io/outputs.hpp"

#include "app/patch.hpp"
#include "engine/oscillator.hpp"
#include "engine/snapshot.hpp"
#include "models/model_list.hpp"

#include "math/remap.hpp"
#include "math/vecmath.hpp"

#include "menu/menu.hpp"

#include "sync/TriBuf.hpp"

using namespace daisy;
using namespace khaos;

/* --- Configuration ------------------------------------------------------- */
constexpr const char *LOG_LABEL = "[Khaos-V]";
constexpr const char *LOG_ERROR = "ERROR";
constexpr const char *LOG_OK    = "SUCCESS";

/// Output scale of each model, in the same order as MODELS.
/// TODO: replace with ModelInfo::normalization (the output is saturated with these)
constexpr std::array<float, NUM_MODELS> OUTPUT_SCALE{300.0f, 150.0f, 400.0f};

/* --- Definitions --------------------------------------------------------- */

/// @brief Initializes timers
void init_timers();

void input_timer_callback(void *data);
void display_refresh_callback(void *data);

/// Converts the raw ADC readings to the range [0, 1]
CvValues normalize_cvs(const io::RawInputData& in);

/// Sends the parameters of the analog models to the digipots.
/// NOTE: this function is blocking!
/// If the digipots are not connected, every write waits for the I2C timeout.
void write_outputs(io::OutputHandles& output, const CvValues& cv);

/* --- Global variables ---------------------------------------------------- */

/// TIM3: 16-bit timer
static TimerHandle input_timer;
/// TIM4: 16-bit timer
static TimerHandle display_timer;

/// State set by the user. Owner: main loop
static PatchState patch;

/// One for each model, so that each keeps its state while another one is selected.
/// Owner: output_dma_callback (DAC callback)
static std::array<Oscillator, NUM_MODELS> oscillators;

/// Triple buffer used to hand parameter snapshots
/// from the main loop to the DAC DMA callback
static TriBuf<EngineSnapshot> snapshot_sync;
static TriBuf<EngineSnapshot>::Writer snapshot_writer; // owner: main loop
static TriBuf<EngineSnapshot>::Reader snapshot_reader; // owner: output_dma_callback (DAC callback)

static sample_ring_t sample_ring;

static std::atomic_bool display_pending_refresh{false};
static std::atomic_bool input_pending_refresh{false};

/* --- Main code ----------------------------------------------------------- */

int main() {
    DaisySeed hw;
    hw.Init();

    daisy::UI ui_handle;
    daisy::UiEventQueue ui_event_queue;
    io::InputHandles input{ui_event_queue};
    io::OutputHandles output;

#ifdef DEBUG
    hw.StartLog(true);
#else
    hw.StartLog(false);
#endif

    hw.PrintLine("%s Starting initialization...", LOG_LABEL);

    // get_writer() and get_reader() must be called BEFORE any callback can run
    // so that at most one "process" owns each handle
    snapshot_writer = snapshot_sync.get_writer();
    snapshot_reader = snapshot_sync.get_reader();

    if(!snapshot_writer || !snapshot_reader){
        hw.PrintLine("%s Failed to acquire TriBuf handles", LOG_ERROR);
        goto halt; // no peripheral to stop yet
    }

    hw.PrintLine("%s Acquired snapshot handles", LOG_LABEL);

    // This must be done before the DAC callback can run
    for (size_t i = 0; i < NUM_MODELS; i++) {
        oscillators[i].init(MODELS[i], static_cast<float>(OUTPUT_SAMPLE_RATE), MODEL_SPEED);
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
    }

    // TODO: re-enable when the digipots are connected
    // hw.Print("%s Check digipots: ", LOG_LABEL);
    // if (i2c_check_addr(i2c_handle, khaos::io::I2C_DIGIPOT_ADDRESS) == I2CHandle::Result::OK) {
    //     hw.PrintLine("%s", LOG_OK);
    // } else {
    //     hw.PrintLine("%s", LOG_ERROR);
    //     goto bad_init;
    // }

    // this can't fail the first time it's called
    hw.PrintLine("%s UI initialization: ", LOG_LABEL);
    if (khaos::init_ui(ui_handle, ui_event_queue,
         patch, sample_ring, output.display)) {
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
        if (input_pending_refresh.exchange(false, std::memory_order_acquire)) {
            // Encoder events go to the UI, which updates the patch
            const CvValues cv = normalize_cvs(input.read_inputs());

            snapshot_writer.publish(patch.make_snapshot(cv));

            // TODO: re-enable when the digipots are connected
            // write_outputs(output, cv);
        }

        // Update UI and refresh display
        if (display_pending_refresh.exchange(false, std::memory_order_acquire)) {
            ui_handle.Process();
        }
    }

bad_init:
    output.dac.Stop();
    display_timer.DeInit();
    input_timer.DeInit();

halt:
    hw.SetLed(true);
    hw.PrintLine("%s System initialization: %s", LOG_LABEL, LOG_ERROR);

    hw.PrintLine("%s System shut down", LOG_LABEL);
    hw.DeInit();

    while (true) {
        __WFE(); // low powah
    }
}

// TODO: split
/**
 *  The DAC uses the TIM6 timer, which doesn't clash with the other timers we use.
 */
void init_timers() {
    TimerHandle::Config config;

    /*
        Calculations:
        - 16 bit timer => counts up to 2^16 - 1 = 65'536
        - Timer base frequency: 200 MHz
          this would overflow multiple times in one second
        - With 3999 prescaler, the frequency becomes 200 MHz / (1 + 3999) = 50 kHz
          So, in one second, the counter goes up by 50'000, safely below the overflow limit
        - INPUT_SAMPLE_RATE might be about 50 Hz (we will tune it)
          With this value, the period becomes 50 kHz / 50 Hz = 10'000 counts
        - DISPLAY_REFRESH_RATE might be 30 Hz or even lower, but still greater than 1
          Because of this, the display timer won't overflow either.

        The timer will reset the counter after this value.
    */

    constexpr uint32_t PRESCALER = 3999;

    /* Input management timer */
    config.dir = TimerHandle::Config::CounterDir::UP;
    config.enable_irq = true; // needed for user callback
    config.periph = TimerHandle::Config::Peripheral::TIM_3;
    input_timer.Init(config);
    input_timer.SetCallback(input_timer_callback);
    input_timer.SetPrescaler(PRESCALER);
    input_timer.SetPeriod(input_timer.GetFreq() / INPUT_SAMPLE_RATE);
    input_timer.Start();

    /* Display refresh timer */
    config.dir = TimerHandle::Config::CounterDir::UP;
    config.enable_irq = true; // needed for user callback
    config.periph = TimerHandle::Config::Peripheral::TIM_4;
    display_timer.Init(config);
    display_timer.SetCallback(display_refresh_callback);
    display_timer.SetPrescaler(PRESCALER); // avoids overflow since the timer is 16-bit
    display_timer.SetPeriod(display_timer.GetFreq() / DISPLAY_REFRESH_RATE);
    display_timer.Start();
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

void input_timer_callback(void *data) {
    input_pending_refresh.store(true, std::memory_order_release);
}

void display_refresh_callback(void *data) {
    display_pending_refresh.store(true, std::memory_order_release);
}

void khaos::output_dma_callback(uint16_t **out, size_t size) {
    constexpr size_t UI_SAMPLES_PER_SECOND = 32;
    constexpr size_t SAMPLE_DECIMATION = OUTPUT_SAMPLE_RATE / UI_SAMPLES_PER_SECOND;

    static uint32_t sample_num = 0;

    // Consume the newest parameter snapshot if the writer published one
    const bool got_new_data = snapshot_reader.try_swap();
    const EngineSnapshot& snap = snapshot_reader.data();

    Oscillator& oscillator = oscillators[snap.model];
    const float scale = OUTPUT_SCALE[snap.model];

    if (got_new_data) {
        oscillator.set_params(snap.params);
    }

    // Generate output samples
    for (size_t i = 0; i < size; i++) {
        const math::vec3f state = oscillator.step();

        // TODO: allow user to read .z()
        // TODO: remap parameters to both CV and display resulutions
        float x, y;
        x = state.x() * scale;
        y = state.y() * scale;

        out[0][i] = static_cast<uint16_t>(map_to_dac(x));
        out[1][i] = static_cast<uint16_t>(map_to_dac(y));

        if (sample_num++ % SAMPLE_DECIMATION == 0) {
            math::vec2f sample {x, y};
            sample_ring.push(sample);
        }
    }
}

