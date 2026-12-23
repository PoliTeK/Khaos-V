#pragma once

#include <daisy_seed.h>
#include "digipot/digipot.hpp"
#include "display/display.hpp"
#include "st7789/st7789_transport.h"
#include "ui/UI.h"

#include <array>

namespace khaos::io {
    using I2CResult = daisy::I2CHandle::Result;

    /// @brief Daisy Seed peripheral used to communicate with the digipots.
    constexpr daisy::I2CHandle::Config::Peripheral I2C_PERIPHERAL
        = daisy::I2CHandle::Config::Peripheral::I2C_1;

    // IMPORTANT: The SCL and SDA pins must match the peripheral!
    constexpr daisy::Pin I2C_SCL = daisy::seed::D11;
    constexpr daisy::Pin I2C_SDA = daisy::seed::D12;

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
        std::array<daisy::GPIO, 3> leds;

        display::DisplayDriver display;
        st7789::ExclusiveSpiTransport display_spi_transport;

        enum class Result : uint8_t {
            OK,
            ERR_DIGIPOT_I2C,
            ERR_DISPLAY_SPI_INIT,
            ERR_DISPLAY_NO_DC_PIN,
            ERR_DISPLAY_NO_BUFFER,
            ERR_DISPLAY_CHUNKS_NOT_FOR_DMA
        };

        /// Initializes output peripherals:
        /// - DACs (with callback) for output CVs
        /// - LEDs
        /// - I2C for digipots
        /// - Display + SPI
        Result init_peripherals();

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
