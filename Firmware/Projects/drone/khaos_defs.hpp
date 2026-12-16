#pragma once
#include <array>

#include <daisy.h>

#include "math/vecmath.hpp"
#include "param_ranges.hpp"
#include "sync/OverwriteRing.hpp"

namespace khaos {
    constexpr size_t GRAPH_SAMPLE_COUNT = 16;
    constexpr size_t SAMPLE_RING_SIZE = GRAPH_SAMPLE_COUNT * 2;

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

    using sample_ring_t = OverwriteRing<math::vec<2, uint8_t>, SAMPLE_RING_SIZE>;

    /// Shared data between UI and sample calculation
    /// Parameter values set by the user + normalized input CVs
    struct ModelData {
        ModelType selected_model_type;

        // Indexes of the parameters in the order decided by the structs below:
        uint8_t p1, p2;

        /**
         *  The digital model that is currenly being executed.
         */
        DigitalModelId selected_digital_model;

        struct {
            math::vec3f x0;
            param_t user_a{ROSSLER_A_MIN, ROSSLER_A_MAX, 0.2,
                linear, "", 2, true};
            param_t user_b{ROSSLER_B_MIN, ROSSLER_B_MAX, 0.2,
                linear, "", 2, true};
            param_t user_c{ROSSLER_C_MIN, ROSSLER_C_MAX, 5.7,
                linear, "", 2, true};
        } rossler;

        struct {
            math::vec3f x0;
            param_t user_a{HALVORSEN_A_MIN, HALVORSEN_A_MAX, 1.89, linear, "", 2, true};
        } halvorsen;
        
        struct {
            math::vec3f x0;
            param_t user_a{SPROTT_A_MIN, SPROTT_A_MAX, 2.07,
                linear, "", 2, true};
            param_t user_b{SPROTT_B_MIN, SPROTT_B_MAX, 1.79,
                linear, "", 2,  true};
        } sprott;
        
        // Normalized wiper values in range [0, 1]
        struct analog_t {
            float user_a = 0.5f; // default wiper position, [0,1]
            float user_b = 0.5f;
        } analog1, analog2;

        // TODO: normalized cv values [0, 1]
        std::array<float, 2> cv;

        // TODO: implement
        void reset();
            // reset to default values or to a preset
        // void update_params();
    };

}
