#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "../khaos_defs.hpp"
#include "../models/model_list.hpp"
#include "../sync/TriBuf.hpp"
#include "oscillator.hpp"
#include "snapshot.hpp"

namespace khaos {
/// Runs the digital models and produces the output samples.
/// It is the only object shared by the main loop and the DAC callback:
/// each function says who can call it.
class Engine {
  public:
    /// Must be called once, before the DAC starts.
    /// Returns false if it was already called.
    [[nodiscard]] bool init();

    /// Main loop: sets the model and the parameters to use from the next buffer on.
    void publish(const EngineSnapshot &snapshot);

    /// DAC callback: fills `size` samples of each output channel.
    void process(uint16_t **out, size_t size);

    /// Main loop: latest output samples, for the graph. Both axes are in [-1, 1].
    const sample_ring_t &samples() const { return samples_; }

    /// Main loop: how many of the latest samples belong to the same trajectory.
    /// It starts again from 0 when the model changes or is restarted.
    uint32_t trace_length() const { return trace_length_.load(std::memory_order_acquire); }

    /// Main loop: how many times a model diverged and was restarted.
    uint32_t reset_count() const { return reset_count_.load(std::memory_order_relaxed); }

  private:
    // --- Shared ---
    /// Hands the snapshots from the main loop to the DAC callback
    TriBuf<EngineSnapshot> snapshots_;
    sample_ring_t samples_;
    std::atomic<uint32_t> trace_length_{0};
    std::atomic<uint32_t> reset_count_{0};

    // --- Main loop ---
    TriBuf<EngineSnapshot>::Writer writer_;

    // --- DAC callback ---
    TriBuf<EngineSnapshot>::Reader reader_;

    /// One for each model, so that each keeps its state while another one is selected.
    std::array<Oscillator, NUM_MODELS> oscillators_;

    /// Normalization in use for each model: follows the exact one gradually
    std::array<Normalization, NUM_MODELS> normalizations_{};

    uint8_t current_model_ = 0;
    uint32_t sample_num_ = 0;
};
} // namespace khaos
