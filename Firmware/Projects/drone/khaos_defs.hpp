#pragma once
#include <array>

#include <daisy.h>

#include "math/vecmath.hpp"
#include "sync/OverwriteRing.hpp"

namespace khaos {
    /// Length of the graph trace: 4 seconds, at GRAPH_SAMPLE_RATE
    constexpr size_t GRAPH_SAMPLE_COUNT = 256;
    constexpr uint32_t GRAPH_SAMPLE_RATE = 64; // per second

    // Since the sample ring is read safely by disabling interrupts temporarily,
    // it does not need to be able to hold any more samples than what is
    // required by the graph.
    constexpr size_t SAMPLE_RING_SIZE = GRAPH_SAMPLE_COUNT;
    
    /// Refresh rate of the screen.
    /// Sending a frame takes about 75 ms, so more than 13 would drop frames.
    constexpr uint32_t DISPLAY_REFRESH_RATE = 12; // per second
    
    constexpr uint32_t INPUT_SAMPLE_RATE = 200; // per second

    /// Number of samples stored in the output buffer.
    constexpr size_t OUTPUT_BUFFER_SIZE = 64;

    /// DAC output target sample rate.
    constexpr uint32_t OUTPUT_SAMPLE_RATE = 2048; // per second

    /// Speed of the digital models: model time that passes in one second.
    constexpr float MODEL_SPEED = 3.0f;

    // NOTE: the audio callback is called roughly OUTPUT_SAMPLE_RATE/OUTBUT_BUFFER_SIZE times per second,
    // meaning that if this value is too small there will be a noticeable latency from inputs to outputs.
    void output_dma_callback(uint16_t **out, size_t size);

    using param_t = daisy::MappedFloatValue;
    constexpr param_t::Mapping mapping_log = param_t::Mapping::log;

    using sample_ring_t = OverwriteRing<math::vec2f, SAMPLE_RING_SIZE>;
}
