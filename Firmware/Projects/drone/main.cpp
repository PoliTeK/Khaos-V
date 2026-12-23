/* Khaos-V */
/* PoliTeK 2026*/

// This file contains code specialized for the final revision of the project layout.
// To prototype new code, use prototype/prototype.cpp

#include <algorithm>
#include <array>
#include <atomic>
#include <limits>

#include <daisy_seed.h>
#include <dev/oled_ssd130x.h>

#include "io/digipot/digipot.hpp"
#include "khaos_defs.hpp"

#include "display/display.hpp"

#include "io/i2c_utils.hpp"
#include "io/inputs.hpp"
#include "io/outputs.hpp"

#include "math/vecmath.hpp"

// Chaotic models
#include "math/chaos_osc.hpp"
#include "math/models.hpp"

#include "menu/menu.hpp"

#include "sync/TriBuf.hpp"

#include "param_ranges.hpp"

using namespace daisy;
using namespace khaos;

/* --- Configuration ---------------------------------------------------------------------------- */
constexpr const char *LOG_LABEL = "[Khaos-V]";
constexpr const char *LOG_ERROR = "ERROR";
constexpr const char *LOG_OK    = "SUCCESS";

constexpr uint32_t INPUT_SAMPLE_RATE = 20; // per second

/// Number of samples stored in the output buffer.
constexpr size_t OUTPUT_BUFFER_SIZE = 64;
/// DAC output target sample rate.
constexpr uint32_t OUTPUT_SAMPLE_RATE = 100; // per second

// NOTE: the audio callback is called roughly OUTPUT_SAMPLE_RATE/OUTBUT_BUFFER_SIZE times per second,
// meaning that if this value is too small there will be a noticeable latency from inputs to outputs.
/* --- Definitions ------------------------------------------------------------------------------ */

/**
 * Contains all hardware handles related to outputs.
 */
struct KhaosOutput {
    DacHandle dac;
    std::array<GPIO, 3> leds;

    /// @brief Initialize DAC channels
    void init_peripherals();
};

/// @brief Initializes timers
void init_timers();

void input_timer_callback(void *data);
void output_dma_callback(uint16_t **out, size_t size);
void display_refresh_callback(void *data);

void process_inputs(const io::RawInputData& in);

// NOTE: this function is blocking!
// If the digipots are not connected, this will stall forever
void write_outputs(I2CHandle &i2c_handle);

static inline uint16_t remap_to_u12(float v, float scale);

/* --- Global variables ------------------------------------------------------------------------- */

/// TIM3: 16-bit timer
TimerHandle input_timer;
/// TIM4: 16-bit timer
TimerHandle display_timer;

daisy::UI ui_handle;
daisy::UiEventQueue ui_event_queue;

static io::InputHandles input{ui_event_queue};
static KhaosOutput output;

/// Triple buffer used to hand parameter snapshots
/// from the main loop to the DAC DMA callback
static TriBuf<ModelData> model_data_sync;
static TriBuf<ModelData>::Writer model_data_writer; // owner: main loop
static TriBuf<ModelData>::Reader model_data_reader; // owner: output_dma_callback (DAC callback)

static sample_ring_t sample_ring;

static std::atomic_bool display_pending_refresh{false};

/* --- Main code -------------------------------------------------------------------------------- */

int main() {
    DaisySeed hw;
    display::DisplayDriver display;

    // I2C handle for the digipots
    daisy::I2CHandle i2c_handle;

    hw.Init();

#ifdef DEBUG
    hw.StartLog(true);
#else
    hw.StartLog(false);
#endif

    hw.PrintLine("%s Starting initialization...", LOG_LABEL);

    // get_writer() and get_reader() must be called BEFORE any callback can run
    // so that at most one "process" owns each handle
    model_data_writer = model_data_sync.get_writer();
    model_data_reader = model_data_sync.get_reader();

    if(!model_data_writer || !model_data_reader){
        hw.PrintLine("%s Failed to acquire TriBuf handles", LOG_ERROR);
        goto bad_init;
    }

    hw.PrintLine("%s Acquired model data handles", LOG_LABEL);

    input.init_peripherals();
    output.init_peripherals();
    init_timers();

    hw.PrintLine("%s I/O peripherals initialization: %s", LOG_LABEL, LOG_OK);

    // TODO: re-enable when the digipots are connected
    // hw.Print("%s Init I2C Port 1: ", LOG_LABEL);
    // if (io::init_i2c(i2c_handle) == daisy::I2CHandle::Result::OK) {
    //     hw.PrintLine("%s", LOG_OK);
    // } else {
    //     hw.PrintLine("%s", LOG_ERROR);
    //     goto bad_init;
    // }

    // hw.Print("%s Check digipots: ", LOG_LABEL);
    // if (i2c_check_addr(i2c_handle, khaos::io::I2C_DIGIPOT_ADDRESS) == I2CHandle::Result::OK) {
    //     hw.PrintLine("%s", LOG_OK);
    // } else {
    //     hw.PrintLine("%s", LOG_ERROR);
    //     goto bad_init;
    // }

    // there is no way to check if this fails
    hw.PrintLine("%s Display initialization...", LOG_LABEL);
    if(!display::init(display)){
        hw.PrintLine("%s", LOG_ERROR);
        goto bad_init;
    }
    display::init(display);

    // this can't fail the first time it's called
    hw.PrintLine("%s UI initialization: ", LOG_LABEL);
    if (khaos::init_ui(ui_handle, ui_event_queue,
         model_data_writer.data(), sample_ring)) {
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
        if (input.pending_refresh.exchange(false, std::memory_order_acquire)) {
            process_inputs(input.read_inputs());

            // TODO: re-enable when the digipots are connected
            // write_outputs(i2c_handle);

            model_data_writer.swap();
        }

        // Update UI and refresh display
        if (display_pending_refresh.exchange(false, std::memory_order_acquire)) {
            ui_handle.Process();
            
            //hw.PrintLine("Refresh! :3");
        }
    }

bad_init:
    hw.SetLed(true);
    hw.PrintLine("%s System initialization: %s", LOG_LABEL, LOG_ERROR);

    output.dac.Stop();
    display_timer.DeInit();
    input_timer.DeInit();

    hw.PrintLine("%s System shut down", LOG_LABEL);
    hw.DeInit();

    while (true) {
        __WFE(); // low powah
    }
}

/**
 *  Inits all the output peripherals.
 *  The DAC uses the TIM6 timer, which doesn't clash with the other timers we use.
 */
void KhaosOutput::init_peripherals() {
    static std::array<std::array<uint16_t, OUTPUT_BUFFER_SIZE>, 2> output_buf;

    // DAC configuration
    DacHandle::Config dac_config;
    dac_config.chn = DacHandle::Channel::BOTH;
    // TODO: set correct driver strength
    dac_config.buff_state = DacHandle::BufferState::DISABLED; /* driver strength */
    dac_config.bitdepth = DacHandle::BitDepth::BITS_12;
    dac_config.mode = DacHandle::Mode::DMA;
    dac_config.target_samplerate = OUTPUT_SAMPLE_RATE;
    dac.Init(dac_config);
    dac.Start(output_buf[0].data(), output_buf[1].data(), output_buf[0].size(),
              output_dma_callback);

    // LED configuration
    GPIO::Config led_config;
    led_config.mode = GPIO::Mode::OUTPUT;

    led_config.pin = seed::D4;
    leds[0].Init(led_config);

    led_config.pin = seed::D5;
    leds[1].Init(led_config);

    led_config.pin = seed::D6;
    leds[2].Init(led_config);
}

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

/* --- Input processing (main-loop context only) ------------------------------------------------ */

/**
 *  Transforms raw input data (encoder deltas + CVs) into model parameters.
 * 
 *  - Encoders 0/1 set the USER BASE of the active model parameters;
 *  - CVs 0/1 add a modulation on top of the base (base + CV contribution);
 *  - The resulting EFFECTIVE values are published through the TriBuf snapshot
 *    and consumed by the DAC callback or by the digipots via I2C.
 * 
 *  Called ONLY from the main-loop context (input timer -> pending_refresh).
 */
void process_inputs(const io::RawInputData& in) {
    // Last applied encoder values to derive per-frame deltas of the cumulative increments
    static std::array<int32_t, 4> last_inc = {0,0,0,0};

    if (!model_data_writer) {
        return;
    }

    auto& model_data = model_data_writer.data();

    constexpr auto ENC_P1 = static_cast<size_t>(io::InputId::Parameter1);
    constexpr auto ENC_P2 = static_cast<size_t>(io::InputId::Parameter2);

    /* ---- 1. Encoder deltas (raw ticks + fractional turns)---- */
    int32_t ticks_p1 = in.encoder_increments[ENC_P1]- last_inc[ENC_P1];
    int32_t ticks_p2 = in.encoder_increments[ENC_P2]- last_inc[ENC_P2];

    last_inc[ENC_P1] = in.encoder_increments[ENC_P1];
    last_inc[ENC_P2] = in.encoder_increments[ENC_P2];

    // Fractional turns, for the analog wipers [0,1]
    float da = static_cast<float>(ticks_p1)/io::ROTARY_ENCODER_RANGE_TICKS;
    float db = static_cast<float>(ticks_p2)/io::ROTARY_ENCODER_RANGE_TICKS;

    /* ---- 2. Normalized CVs [0, 1] ---- */
    float cv0 = static_cast<float>(in.cvs[ENC_P1]) / std::numeric_limits<uint16_t>::max();
    float cv1 = static_cast<float>(in.cvs[ENC_P2]) / std::numeric_limits<uint16_t>::max();
    model_data.cv[ENC_P1] = cv0;
    model_data.cv[ENC_P2] = cv1;

    /* ---- 3. Build the snapshot with EFFECTIVE values (base + CV) ---- */
    // TODO: get these from the UI
    // model_data.selected_model_type = previous_data.selected_model_type;
    // model_data.selected_digital_model = previous_data.selected_digital_model;

    switch (model_data.selected_model_type) {
        case ModelType::Analog1: {
            auto& p = model_data.analog1; // p IS model_data.analog1
            
            // Base: modified only by the encoder
            p.base_a = std::clamp(p.base_a + da, 0.0f, 1.0f);
            p.base_b = std::clamp(p.base_b + db, 0.0f, 1.0f);

            // Effective value = encoder base + CV contribution, clamped
            p.user_a = std::clamp(p.base_a + CV_DEPTH * cv0, 0.0f, 1.0f);
            p.user_b = std::clamp(p.user_b + CV_DEPTH * cv1, 0.0f, 1.0f);

            break;
        }
        case ModelType::Analog2: {
            auto& p = model_data.analog2;

            // Base: modified only by the encoder
            p.base_a = std::clamp(p.base_a + da, 0.0f, 1.0f);
            p.base_b = std::clamp(p.base_b + db, 0.0f, 1.0f);

            // Effective value = encoder base + CV contribution, clamped
            p.user_a = std::clamp(p.base_a + CV_DEPTH * cv0, 0.0f, 1.0f);
            p.user_b = std::clamp(p.user_b + CV_DEPTH * cv1, 0.0f, 1.0f);
            
            break;
        }
        case ModelType::Digital:{
            // The encoder base lives inside the param_t (MappedFloatValue):
            // Step() applies the delta AND clamps to the range by itself.
            // p1/p2 remap encoder -> parameter as chosen in the ParametersMenu
            
            switch (model_data.selected_digital_model) {
                case DigitalModelId::Rossler: {
                    auto& p = model_data.rossler;

                    p.eff_a = std::clamp(
                        p.user_a.Get() + CV_DEPTH * cv0 * (ROSSLER_A_MAX - ROSSLER_A_MIN),
                        ROSSLER_A_MIN, ROSSLER_A_MAX
                    );
                    p.eff_b = std::clamp(
                        p.user_b.Get() + CV_DEPTH * cv1 * (ROSSLER_B_MAX - ROSSLER_B_MIN),
                        ROSSLER_B_MIN, ROSSLER_B_MAX
                    );
                    p.eff_c = std::clamp(
                        p.user_c.Get(), ROSSLER_C_MIN, ROSSLER_C_MAX
                    );
                    // .Get() because a MappedFloatValue not a float itself
                    break;
                }

                case DigitalModelId::Halvorsen: {
                    auto& p = model_data.halvorsen;
                    
                    p.eff_a = std::clamp(
                        p.user_a.Get() + CV_DEPTH * cv0 * (HALVORSEN_A_MAX - HALVORSEN_A_MIN),
                         HALVORSEN_A_MIN, HALVORSEN_A_MAX
                    );

                    break;
                }

                // TODO: add possibility to change parameter C
                case DigitalModelId::Sprott: {
                    auto& p = model_data.sprott;
                    
                    p.eff_a = std::clamp(
                        p.user_a.Get() + CV_DEPTH * cv0 * (SPROTT_A_MAX - SPROTT_A_MIN),
                        SPROTT_A_MIN, SPROTT_A_MAX
                    );
                    p.eff_b = std::clamp(
                        p.user_b.Get() + CV_DEPTH * cv1 * (SPROTT_B_MAX - SPROTT_B_MIN),
                        SPROTT_B_MIN, SPROTT_B_MAX
                    );

                    break;
                }
                default: break;
            }
            break;
        }
        default: break;
    }
}

void write_outputs(I2CHandle& i2c_handle) {
    auto& model_data = model_data_writer.data();

    // Digipot writes (blocking I2C is fine here: main context, 20 Hz, cached)
    io::write_digipot_cached(i2c_handle, digipot::Wiper::Wiper0, model_data.analog1.user_a);
    io::write_digipot_cached(i2c_handle, digipot::Wiper::Wiper1, model_data.analog1.user_b);
    io::write_digipot_cached(i2c_handle, digipot::Wiper::Wiper2, model_data.analog2.user_a);
    io::write_digipot_cached(i2c_handle, digipot::Wiper::Wiper3, model_data.analog2.user_b);
}


/* --- Callbacks -------------------------------------------------------------------------------- */

void input_timer_callback(void *data) {
    input.pending_refresh.store(true, std::memory_order_release);
}

/**
* Maps a centered float (roughly within +-1 after scaling) onto the
* 12-bit unsigned DAC range, centered at half scale and clamped.
*/
static inline uint16_t remap_to_u12(float v, float scale) {
    float n = v * scale * 0.5f + 2048.0f;
    return static_cast<uint16_t>(std::clamp(n, 0.0f, 4095.0f));
}

void output_dma_callback(uint16_t **out, size_t size) {
    constexpr size_t UI_SAMPLES_PER_SECOND = 10;
    constexpr size_t SAMPLE_DECIMATION = OUTPUT_SAMPLE_RATE / UI_SAMPLES_PER_SECOND;

    static uint32_t sample_num = 0;

    static ChaosOsc<math::Rossler> rossler(
        math::Rossler{}, math::vec3f{1.0f, 1.0f, 1.0f},
        static_cast<float>(OUTPUT_SAMPLE_RATE), 1.0f);

    static ChaosOsc<math::Halvorsen> halvorsen(
        math::Halvorsen{}, math::vec3f{1.0f, 1.0f, 1.0f},
        static_cast<float>(OUTPUT_SAMPLE_RATE), 1.0f);

    static ChaosOsc<math::Sprott> sprott(
        math::Sprott{}, math::vec3f{1.0f, 1.0f, 1.0f},
        static_cast<float>(OUTPUT_SAMPLE_RATE), 1.0f);
    
    static float cur_scale = ROSSLER_SCALE;

    // Consume the newest parameter snapshot if the writer published one
    bool got_new_data = model_data_reader.try_swap();
    const ModelData& snap = model_data_reader.data();

    if (got_new_data) {        
        switch (snap.selected_digital_model) {
            case DigitalModelId::Rossler: {
                rossler.get_model().a = snap.rossler.user_a;
                rossler.get_model().b = snap.rossler.user_b;
                rossler.get_model().c = snap.rossler.user_c;
                cur_scale = ROSSLER_SCALE;
                break;
            }
            case DigitalModelId::Halvorsen:{
                halvorsen.get_model().a = snap.halvorsen.user_a;
                cur_scale = HALVORSEN_SCALE;
                break;
            }
            case DigitalModelId::Sprott:{
                sprott.get_model().a = snap.sprott.user_a;
                sprott.get_model().b = snap.sprott.user_b;
                cur_scale = SPROTT_SCALE;
                break;
            }
            default: break;
        }
    }

    // Generate output samples
    for (size_t i = 0; i < size; i++) {
        math::vec3f state;

        switch (snap.selected_digital_model) {
            case DigitalModelId::Rossler: {
                state = rossler.step(); 
                break;
            }
            case DigitalModelId::Halvorsen: {
                state = halvorsen.step(); 
                break;
            }
            case DigitalModelId::Sprott: {
                state = sprott.step(); 
                break;
            }
            default: {
                state = math::vec3f{}; 
                break;
            }
        }

        // TODO: allow user to read .z()
        // TODO: remap parameters to both CV and display resulutions
        uint16_t x, y;
        x = remap_to_u12(state.x(), cur_scale);
        y = remap_to_u12(state.y(), cur_scale);

        out[0][i] = x;
        out[1][i] = y;

        if (sample_num++ % SAMPLE_DECIMATION == 0) {
            sample_ring.push({ x >> 4, y >> 4 });
        }
    }
}

void display_refresh_callback(void *data) {
    display_pending_refresh.store(true, std::memory_order_release);
}

