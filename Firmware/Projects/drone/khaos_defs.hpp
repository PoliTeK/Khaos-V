#pragma once
#include <array>

#include <daisy.h>

#include "math/vecmath.hpp"
#include "param_ranges.hpp"
#include "sync/OverwriteRing.hpp"

namespace khaos {
    constexpr size_t GRAPH_SAMPLE_COUNT = 16;
    constexpr size_t SAMPLE_RING_SIZE = GRAPH_SAMPLE_COUNT * 2;
    
    /// Refresh rate of the screen.
    constexpr uint32_t DISPLAY_REFRESH_RATE = 15; // per second
    
    constexpr uint32_t INPUT_SAMPLE_RATE = 200; // per second

    /// Number of samples stored in the output buffer.
    constexpr size_t OUTPUT_BUFFER_SIZE = 64;
    /// DAC output target sample rate.

    constexpr uint32_t OUTPUT_SAMPLE_RATE = 2000; // per second

    // NOTE: the audio callback is called roughly OUTPUT_SAMPLE_RATE/OUTBUT_BUFFER_SIZE times per second,
    // meaning that if this value is too small there will be a noticeable latency from inputs to outputs.


    enum class DigitalModelId : uint8_t {
        Rossler = 0,
        Halvorsen,
        Sprott,
        NUM_DIGITAL_MODELS
    };

    enum class ModelType : uint8_t {
        Analog1 = 0, // A1
        Analog2, // A2
        Digital, // D
        NUM_MODEL_TYPES
    };

    using param_t = daisy::MappedFloatValue;
    constexpr param_t::Mapping linear = param_t::Mapping::lin;

    using sample_t = math::vec<2, uint8_t>;
    using sample_ring_t = OverwriteRing<sample_t, SAMPLE_RING_SIZE>;

    /// Shared data between UI and sample calculation
    /// Parameter values set by the user + normalized input CVs
    struct ModelData {
        ModelType selected_model_type = ModelType::Digital;

        // Indexes of the parameters in the order decided by the structs below:
        uint8_t p1 = 0, p2 = 1;

        /**
         *  The digital model that is currenly being executed.
         */
        DigitalModelId selected_digital_model = DigitalModelId::Rossler;

        struct {
            math::vec3f x0;
            param_t user_a{ROSSLER_A_MIN, ROSSLER_A_MAX, 0.2,
                linear, "", 2, true};
            param_t user_b{ROSSLER_B_MIN, ROSSLER_B_MAX, 0.2,
                linear, "", 2, true};
            param_t user_c{ROSSLER_C_MIN, ROSSLER_C_MAX, 5.7,
                linear, "", 2, true};
            float eff_a, eff_b, eff_c; // base+CV read from DAC callback
        } rossler;

        struct {
            math::vec3f x0;
            param_t user_a{HALVORSEN_A_MIN, HALVORSEN_A_MAX, 1.89, linear, "", 2, true};
            float eff_a;
        } halvorsen;
        
        struct {
            math::vec3f x0;
            param_t user_a{SPROTT_A_MIN, SPROTT_A_MAX, 2.07,
                linear, "", 2, true};
            param_t user_b{SPROTT_B_MIN, SPROTT_B_MAX, 1.79,
                linear, "", 2,  true};
            float eff_a, eff_b;
        } sprott;
        
        // Normalized wiper values in range [0, 1]
        struct analog_t {
            float base_a = 0.5f; // default wiper position, [0,1] modified ONLY by encoder/menu
            float base_b = 0.5f;
            float user_a = 0.5f; // effective value = base + CV (computed every tick)
            float user_b = 0.5f;
        } analog1, analog2;

        // TODO: normalized cv values [0, 1]
        std::array<float, 2> cv;

        // TODO: implement reset()
        void reset();
            // reset to default values or to a preset
    };

    struct ScrollWindow {
        uint8_t first; // first item index
        uint8_t sel_row; // selected row
        uint8_t visible; // number of visible rows
    };

    constexpr ScrollWindow scroll_window(uint8_t idx, size_t n) {
        const uint8_t count = static_cast<uint8_t>(n);
        const uint8_t visible = count < 3 ? count : 3;

        uint8_t centered = visible > 0 ? static_cast<uint8_t>(idx-(visible-1)) : 0;
        if (idx < visible-1 || visible == 0) {
            centered = 0;
        }
        const uint8_t max_first = static_cast<uint8_t>(count-visible);
        const uint8_t first = centered > max_first ? max_first : centered;

        return{first, static_cast<uint8_t>(idx-first), visible};
    }

    void output_dma_callback(uint16_t **out, size_t size);
}
