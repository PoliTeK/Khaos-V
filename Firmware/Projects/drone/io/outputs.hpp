#pragma once

#include <daisy_seed.h>
#include "digipot/digipot.hpp"

#include <array>

namespace khaos::io {
    /// @brief Daisy Seed peripheral used to communicate with the digipots.
    constexpr daisy::I2CHandle::Config::Peripheral I2C_PERIPHERAL
        = daisy::I2CHandle::Config::Peripheral::I2C_1;

    // IMPORTANT: The SCL and SDA pins must match the peripheral!
    constexpr daisy::Pin I2C_SCL = daisy::seed::D11;
    constexpr daisy::Pin I2C_SDA = daisy::seed::D12;

    /**
     *  @brief Device address for the I2C protocol.
     *
     * The device uses internal addresses for each wiper, which are sent
     * separately during communication and unrelated to this one.
     */
    constexpr uint8_t I2C_DIGIPOT_ADDRESS = 0b0101100;

    constexpr uint32_t I2C_TIMEOUT_MS = 10;

    //

    /**
     * Contains all hardware handles related to outputs.
     */
    struct OutputHandles {
        daisy::DacHandle dac;
        std::array<daisy::GPIO, 3> leds;

        /// @brief Initialize DAC channels
        void init_peripherals();
    };

    // 

    daisy::I2CHandle::Result init_i2c(daisy::I2CHandle &i2c);

    inline daisy::I2CHandle::Result set_potentiometer(daisy::I2CHandle& i2c, digipot::Wiper wiper, uint16_t value) {
        return digipot::set_value(i2c, I2C_DIGIPOT_ADDRESS, wiper, value, I2C_TIMEOUT_MS);
    }

    /**
    * Writes to a digipot wiper only when the value actually changed,
    * to avoid hammering the I2C bus at every input tick.
    */
    void write_digipot_cached(daisy::I2CHandle, digipot::Wiper, float normalized);
}
