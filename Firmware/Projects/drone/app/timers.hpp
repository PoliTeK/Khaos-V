#pragma once

// Timers that set the pace of the main loop.
// Their callbacks only raise a flag: the work is done in the main loop.

namespace khaos {
/// Starts the input and display timers.
/// Uses TIM3 and TIM4. The DAC uses TIM6, so they don't clash.
void init_timers();

void stop_timers();

/// True once every 1/INPUT_SAMPLE_RATE seconds: time to read the inputs.
bool take_input_tick();

/// True once every 1/DISPLAY_REFRESH_RATE seconds: time to draw a frame.
bool take_display_tick();
} // namespace khaos
