#include "spi_clock.h"
#include "stm32h7xx_hal.h"

namespace st7789
{
uint32_t SelectSpiSourceClock(bool fast)
{
    // Both clocks are always running: PLL2 also drives the SDRAM, and PLL1 the
    // processor. So this only moves a switch and changes neither of them.
    if(fast)
        __HAL_RCC_SPI123_CONFIG(RCC_SPI123CLKSOURCE_PLL);
    else
        __HAL_RCC_SPI123_CONFIG(RCC_SPI123CLKSOURCE_PLL2);
    return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI123);
}

void SetPinSpeed(daisy::Pin pin, PinSpeed speed)
{
    uint32_t bits = GPIO_SPEED_FREQ_LOW;
    if(speed == PinSpeed::MEDIUM)
        bits = GPIO_SPEED_FREQ_MEDIUM;
    else if(speed == PinSpeed::HIGH)
        bits = GPIO_SPEED_FREQ_HIGH;

    // The GPIO ports are 0x400 bytes apart, in the order of daisy::GPIOPort.
    auto* port = reinterpret_cast<GPIO_TypeDef*>(GPIOA_BASE + 0x400 * uint32_t(pin.port));
    MODIFY_REG(port->OSPEEDR, 3u << (pin.pin * 2), bits << (pin.pin * 2));
}

} // namespace st7789
