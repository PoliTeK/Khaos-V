#include "timers.hpp"

#include <atomic>

#include <daisy_seed.h>

#include "../khaos_defs.hpp"

using namespace daisy;

/*
    Calculations:
    - 16 bit timer => counts up to 2^16 - 1 = 65'535
    - Timer base frequency: 200 MHz
      this would overflow multiple times in one second
    - With 3999 prescaler, the frequency becomes 200 MHz / (1 + 3999) = 50 kHz
      So, in one second, the counter goes up by 50'000, safely below the overflow limit
    - The timer resets the counter after `period` counts: 50 kHz / rate.
      This fits in 16 bits for any rate of at least 1 Hz.
*/
constexpr uint32_t PRESCALER = 3999;

/// TIM3: 16-bit timer
static TimerHandle input_timer;
/// TIM4: 16-bit timer
static TimerHandle display_timer;

static std::atomic_bool input_tick{false};
static std::atomic_bool display_tick{false};

static void input_timer_callback(void *) { input_tick.store(true, std::memory_order_release); }

static void display_timer_callback(void *) { display_tick.store(true, std::memory_order_release); }

static void start_timer(TimerHandle &timer, TimerHandle::Config::Peripheral peripheral,
                        TimerHandle::PeriodElapsedCallback callback, uint32_t rate) {
    TimerHandle::Config config;
    config.dir = TimerHandle::Config::CounterDir::UP;
    config.enable_irq = true; // needed for user callback
    config.periph = peripheral;

    timer.Init(config);
    timer.SetCallback(callback);
    timer.SetPrescaler(PRESCALER);
    timer.SetPeriod(timer.GetFreq() / rate);
    timer.Start();
}

void khaos::init_timers() {
    using Peripheral = TimerHandle::Config::Peripheral;
    start_timer(input_timer, Peripheral::TIM_3, input_timer_callback, INPUT_SAMPLE_RATE);
    start_timer(display_timer, Peripheral::TIM_4, display_timer_callback, DISPLAY_REFRESH_RATE);
}

void khaos::stop_timers() {
    display_timer.DeInit();
    input_timer.DeInit();
}

bool khaos::take_input_tick() { return input_tick.exchange(false, std::memory_order_acquire); }

bool khaos::take_display_tick() { return display_tick.exchange(false, std::memory_order_acquire); }
