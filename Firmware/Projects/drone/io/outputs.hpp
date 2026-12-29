#pragma once

#include <daisy_seed.h>
#include "digipot/digipot.hpp"
#include "display/display.hpp"
#include "io.hpp"
#include "st7789/st7789_backlight.h"
#include "st7789/st7789_transport.h"

#include <array>

namespace khaos::io {
    using I2CResult = daisy::I2CHandle::Result;

    /**
     *  @brief Device address for the I2C protocol.
     *
     *  The device uses internal addresses for each wiper, which are sent
     *  separately during communication and unrelated to this one.
     */
    constexpr uint8_t I2C_DIGIPOT_ADDRESS = 0b0101100;

    constexpr uint32_t I2C_TIMEOUT_MS = 10;

    //

    /**
     *  Contains all hardware handles related to outputs.
     */
    struct OutputHandles {
        daisy::I2CHandle i2c;
        daisy::DacHandle dac;
        std::array<daisy::GPIO, pins::LEDS.size()> leds;

        display::DisplayDriver display;
        st7789::ExclusiveSpiTransport display_spi_transport;
        st7789::Backlight backlight;

        enum class Result : uint8_t {
            OK,
            ERR_DIGIPOT_I2C,
            ERR_DISPLAY_SPI_INIT,
            ERR_DISPLAY_NO_DC_PIN,
            ERR_DISPLAY_NO_BUFFER,
            ERR_DISPLAY_CHUNKS_NOT_FOR_DMA,
            ERR_DISPLAY_BACKLIGHT_PIN
        };

        /// Initializes output peripherals:
        /// - DACs (with callback) for output CVs
        /// - LEDs
        /// - I2C for digipots
        /// - Display + SPI + backlight
        Result init_peripherals();

        /// Checks whether the digipots are reachable by
        /// issuing a transaction to their address.
        bool check_digipots();

        /// Turns on one LED and turns off the others.
        void select_led(size_t index);

        /**
         *  Writes to a digipot wiper only when the value actually changed,
         *  to avoid hammering the I2C bus at every input tick.
         */
        I2CResult write_digipot_cached(digipot::Wiper, float normalized);
    };

    // 

    inline I2CResult set_potentiometer(daisy::I2CHandle& i2c, digipot::Wiper wiper, uint16_t value) {
        return digipot::set_value(i2c, I2C_DIGIPOT_ADDRESS, wiper, value, I2C_TIMEOUT_MS);
    }
}
