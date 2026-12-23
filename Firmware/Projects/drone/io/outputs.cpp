#include "outputs.hpp"
#include "../khaos_defs.hpp"
#include "digipot/digipot.hpp"

#include <array>

using namespace daisy;
using namespace khaos;
using namespace khaos::io;

I2CHandle::Result init_i2c(I2CHandle &i2c) {
    I2CHandle::Config i2c_config;

    // choose which Daisy peripheral to use
    i2c_config.periph = I2C_PERIPHERAL;
    i2c_config.speed = I2CHandle::Config::Speed::I2C_100KHZ;
    i2c_config.mode = I2CHandle::Config::Mode::I2C_MASTER;

    // configure the I2C pins
    i2c_config.pin_config.scl = I2C_SCL;
    i2c_config.pin_config.sda = I2C_SDA;

    return i2c.Init(i2c_config);
}

void write_digipot_cached(I2CHandle i2c_handle, digipot::Wiper wiper, float normalized) {
    static std::array<uint16_t, digipot::NUM_WIPERS> cache{
        0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF
    };

    size_t idx;

    switch (wiper) {
        case digipot::Wiper::Wiper0: idx = 0; break;
        case digipot::Wiper::Wiper1: idx = 1; break;
        case digipot::Wiper::Wiper2: idx = 2; break;
        case digipot::Wiper::Wiper3: idx = 3; break;
        default: return;
    }

    // [0, 1] -> 0..256 (inclusive) with rounding

    float scaled = std::clamp(normalized, 0.0f, 1.0f) * static_cast<float>(digipot::FULL_SCALE);
    uint16_t code = std::lround(scaled);

    if (cache[idx] != code) {
        if(io::set_potentiometer(i2c_handle, wiper, code) == I2CHandle::Result::OK) {
            cache[idx] = code;
        }
        // on error retry at the next tick, value was not confirmed
    }
}

void OutputHandles::init_peripherals() {
    static std::array<std::array<uint16_t, OUTPUT_BUFFER_SIZE>, 2> output_buf;

    // DAC configuration
    DacHandle::Config dac_config;
    dac_config.chn = DacHandle::Channel::BOTH;
    // TODO: set correct driver strength
    dac_config.buff_state = DacHandle::BufferState::DISABLED; /* driver strength */
    dac_config.bitdepth = DacHandle::BitDepth::BITS_12;
    dac_config.mode = DacHandle::Mode::DMA;
    dac_config.target_samplerate = OUTPUT_SAMPLE_RATE;
    dac.Init(dac_config);
    dac.Start(output_buf[0].data(), output_buf[1].data(), output_buf[0].size(),
              output_dma_callback);

    // LED configuration
    GPIO::Config led_config;
    led_config.mode = GPIO::Mode::OUTPUT;

    led_config.pin = seed::D4;
    leds[0].Init(led_config);

    led_config.pin = seed::D5;
    leds[1].Init(led_config);

    led_config.pin = seed::D6;
    leds[2].Init(led_config);
}

