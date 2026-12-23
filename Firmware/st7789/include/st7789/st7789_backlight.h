#pragma once
#include <cstdint>
#include "daisy_core.h"

namespace st7789
{
/** Dims the backlight of a display with PWM. Independent of the display
 *  classes: use it only if the backlight pin is connected to the Seed.
 *
 *      Backlight backlight;
 *
 *      Backlight::Config cfg;
 *      cfg.pin = daisy::seed::D30;
 *      backlight.Init(cfg);
 *      backlight.Set(0.5f);
 *
 *  A hardware timer makes the signal, so it takes no processor time.
 *
 *  Pins it can use, and the timer each one takes:
 *
 *  | Pin | Timer |   | Pin | Timer |
 *  | --- | ----- |   | --- | ----- |
 *  | D3  | TIM8  |   | D18 | TIM14 |
 *  | D4  | TIM8  |   | D19 | TIM13 |
 *  | D11 | TIM16 |   | D28 | TIM15 |
 *  | D12 | TIM17 |   | D29 | TIM12 |
 *  | D16 | TIM15 |   | D30 | TIM12 |
 *
 *  libDaisy uses none of these timers, so its TimerHandle, PWMHandle and DAC
 *  keep working.
 *
 *  Connect the pin to a backlight control input, such as Lite on Adafruit
 *  boards. A bare backlight LED needs a transistor: it takes more current than
 *  a pin can supply. */
class Backlight
{
  public:
    struct Config
    {
        daisy::Pin pin; /**< required, see the table above */

        /** Brightness after Init(), from 0 to 1. */
        float level = 1.0f;

        /** The default is above the range of hearing. */
        uint32_t frequency_hz = 25000;

        /** False if the backlight is on when the pin is low. */
        bool active_high = true;
    };

    enum class Result
    {
        OK,
        ERR_PIN,       /**< This pin is not in the table above. */
        ERR_FREQUENCY, /**< Outside 20 Hz to 1 MHz. */
    };

    /** Call it after DaisySeed::Init(). */
    Result Init(const Config& cfg);

    /** Sets the brightness, from 0 (off) to 1 (fully on). It is the share of
     *  time the light is on; to the eye, 0.5 looks brighter than half. */
    void Set(float level);

    /** The brightness last set. */
    float Get() const { return level_; }

  private:
    volatile uint32_t* compare_ = nullptr; // timer register: ticks on
    uint32_t           period_  = 0;       // ticks per PWM cycle
    float              level_   = 0.0f;
};

} // namespace st7789
