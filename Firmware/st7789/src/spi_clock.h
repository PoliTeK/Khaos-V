#pragma once
// Internal: STM32H7 settings that libDaisy does not offer.
#include <cstdint>
#include "daisy_core.h"

namespace st7789
{
/** Chooses the clock that SPI1, SPI2 and SPI3 share, before their dividers.
 *  @param fast False: PLL2, 25 MHz, as libDaisy sets it up. True: PLL1, 160 MHz,
 *              or 192 MHz with boost.
 *  @return Its frequency in Hz. */
uint32_t SelectSpiSourceClock(bool fast);

/** How fast an output switches. Faster causes more interference. */
enum class PinSpeed
{
    LOW,
    MEDIUM,
    HIGH,
};
void SetPinSpeed(daisy::Pin pin, PinSpeed speed);

} // namespace st7789
