#pragma once

#include <cstdint>
#include <daisy.h>

// 8-bit rheostat
// The 'A' terminal is unavailable for this device, which only provides
// terminals 'W' (wiper) and 'B' (zero-scale terminal).
// R_WB = R/N, where N is a natural number from 0x000 to 0x100

namespace digipot {
    /* Digipot: 8-bit rheostat, R_WB = R/N with N in 0x000..0x100 (257 positions) */
    constexpr uint16_t FULL_SCALE = 0x100;
    constexpr size_t NUM_WIPERS = 4;

    /// @brief Wiper selection codes.
    enum class Wiper : std::uint8_t {
        Wiper0 = 0x0,
        Wiper1 = 0x1,
        Wiper2 = 0x6,
        Wiper3 = 0x7
    };

    /// @brief Position of a wiper in an array of NUM_WIPERS elements.
    /// The selection codes are not contiguous, so they can't be used as indices.
    constexpr size_t get_wiper_index(Wiper wiper) {
        switch (wiper) {
            case Wiper::Wiper0: return 0;
            case Wiper::Wiper1: return 1;
            case Wiper::Wiper2: return 2;
            case Wiper::Wiper3: return 3;
        }
        return 0;
    }

    // Terminal control registers (TCONx, x=0,1)
    enum class TCON : std::uint8_t {
        TCON0 = 0x4,
        TCON1 = 0xA,
        // ConnectB = 0,
        // ConnectWiper = 1,
        // Shutdown = 4,
    };

    /// @brief Sets the potentiometer value using I2C communication.
    /// @param i2c Daisy I2C handle.
    /// @param address Potentiometer address.
    /// @param wiper Selected wiper.
    /// @param value Value to set the potentiometer to (0-256, 9 bits total).
    /// @param timeout_ms Communication timeout period in milliseconds.
    /// @return Returns the result of the I2C transmission.
    daisy::I2CHandle::Result set_value(daisy::I2CHandle &i2c, uint16_t address, Wiper wiper, uint16_t value, uint32_t timeout_ms);
}
