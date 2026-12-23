#include "st7789/st7789_backlight.h"
#include "stm32h7xx_hal.h"
#include "sys/system.h"

using namespace daisy;

namespace st7789
{
namespace
{
    struct PwmPin
    {
        Pin          pin;
        TIM_TypeDef* timer;
        uint8_t      channel; // 1 to 4
        uint8_t      alternate;
    };

    /** Finds the timer for a pin and starts the timer's clock. */
    bool FindPwmPin(Pin pin, PwmPin& out)
    {
        const PwmPin pins[] = {
            {Pin(PORTC, 9), TIM8, 4, GPIO_AF3_TIM8},    // D3
            {Pin(PORTC, 8), TIM8, 3, GPIO_AF3_TIM8},    // D4
            {Pin(PORTB, 8), TIM16, 1, GPIO_AF1_TIM16},  // D11
            {Pin(PORTB, 9), TIM17, 1, GPIO_AF1_TIM17},  // D12
            {Pin(PORTA, 3), TIM15, 2, GPIO_AF4_TIM15},  // D16
            {Pin(PORTA, 7), TIM14, 1, GPIO_AF9_TIM14},  // D18
            {Pin(PORTA, 6), TIM13, 1, GPIO_AF9_TIM13},  // D19
            {Pin(PORTA, 2), TIM15, 1, GPIO_AF4_TIM15},  // D28
            {Pin(PORTB, 14), TIM12, 1, GPIO_AF2_TIM12}, // D29
            {Pin(PORTB, 15), TIM12, 2, GPIO_AF2_TIM12}, // D30
        };
        for(const PwmPin& p : pins)
        {
            if(p.pin != pin)
                continue;
            out = p;
            if(p.timer == TIM8)
                __HAL_RCC_TIM8_CLK_ENABLE();
            else if(p.timer == TIM12)
                __HAL_RCC_TIM12_CLK_ENABLE();
            else if(p.timer == TIM13)
                __HAL_RCC_TIM13_CLK_ENABLE();
            else if(p.timer == TIM14)
                __HAL_RCC_TIM14_CLK_ENABLE();
            else if(p.timer == TIM15)
                __HAL_RCC_TIM15_CLK_ENABLE();
            else if(p.timer == TIM16)
                __HAL_RCC_TIM16_CLK_ENABLE();
            else
                __HAL_RCC_TIM17_CLK_ENABLE();
            return true;
        }
        return false;
    }
} // namespace

Backlight::Result Backlight::Init(const Config& cfg)
{
    if(cfg.frequency_hz < 20 || cfg.frequency_hz > 1000000)
        return Result::ERR_FREQUENCY;
    PwmPin pwm = {};
    if(!FindPwmPin(cfg.pin, pwm))
        return Result::ERR_PIN;
    TIM_TypeDef* const timer = pwm.timer;

    // libDaisy runs all these timers at twice the peripheral clock. Divide it
    // so that one PWM cycle fits in the 16-bit counter.
    const uint32_t cycle     = System::GetPClk1Freq() * 2 / cfg.frequency_hz;
    const uint32_t prescaler = cycle / 65536 + 1;
    period_                  = cycle / prescaler;
    timer->PSC               = prescaler - 1;
    timer->ARR               = period_ - 1;

    // Each channel has a byte in CCMR1 or CCMR2 and four bits in CCER.
    // PWM mode 1: on while the counter is below the compare register.
    const uint32_t     index = pwm.channel - 1;
    volatile uint32_t& mode  = index < 2 ? timer->CCMR1 : timer->CCMR2;
    const uint32_t     shift = (index % 2) * 8;
    mode = (mode & ~(0xFFu << shift))
           | ((TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1PE) << shift);

    const uint32_t enable   = TIM_CCER_CC1E << (index * 4);
    const uint32_t inverted = TIM_CCER_CC1P << (index * 4);
    timer->CCER = (timer->CCER & ~(enable | inverted)) | enable
                  | (cfg.active_high ? 0 : inverted);

    compare_ = &timer->CCR1 + index;
    Set(cfg.level);

    if(IS_TIM_BREAK_INSTANCE(timer)) // these have an extra output switch
        timer->BDTR |= TIM_BDTR_MOE;
    timer->EGR = TIM_EGR_UG; // load the settings above
    timer->CR1 |= TIM_CR1_CEN;

    // Connect the pin last, so that it starts at the right level.
    RCC->AHB4ENR |= 1u << uint32_t(cfg.pin.port);
    (void)RCC->AHB4ENR; // wait until the clock is on
    GPIO_InitTypeDef gpio = {};
    gpio.Pin              = 1u << cfg.pin.pin;
    gpio.Mode             = GPIO_MODE_AF_PP;
    gpio.Pull             = GPIO_NOPULL;
    gpio.Speed            = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate        = pwm.alternate;
    HAL_GPIO_Init(reinterpret_cast<GPIO_TypeDef*>(GPIOA_BASE + 0x400 * uint32_t(cfg.pin.port)),
                  &gpio);
    return Result::OK;
}

void Backlight::Set(float level)
{
    // Written so that NaN becomes 0.
    level_ = level > 0.0f ? (level < 1.0f ? level : 1.0f) : 0.0f;
    if(compare_ != nullptr)
        *compare_ = uint32_t(level_ * float(period_) + 0.5f);
}

} // namespace st7789
