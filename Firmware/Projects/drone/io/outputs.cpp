#include "outputs.hpp"

#include "../khaos_defs.hpp"
#include "digipot/digipot.hpp"
#include "display/display.hpp"
#include "i2c_utils.hpp"
#include "st7789/color565.h"
#include "st7789/st7789_display.h"
#include "st7789/st7789_panel.h"
#include "st7789/st7789_transport.h"

#include <array>

using namespace daisy;
using namespace khaos;
using namespace khaos::io;
using namespace st7789;

static std::array<uint8_t, FrameBufferSize(display::BPP, display::WIDTH, display::HEIGHT)> frames;
static std::array<Color565, ChunkBufferSize(display::WIDTH, display::HEIGHT)> DMA_BUFFER_MEM_SECTION chunks;

I2CResult OutputHandles::write_digipot_cached(digipot::Wiper wiper, float normalized) {
    static std::array<uint16_t, digipot::NUM_WIPERS> cache{0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF};

    size_t idx = digipot::get_wiper_index(wiper);

    // [0, 1] -> 0..256 (inclusive) with rounding

    float scaled = std::clamp(normalized, 0.0f, 1.0f) * static_cast<float>(digipot::FULL_SCALE);
    uint16_t code = std::lround(scaled);

    if (cache[idx] == code)
        return I2CResult::OK;

    auto result = io::set_potentiometer(i2c, wiper, code);
    if (result == I2CHandle::Result::OK) {
        cache[idx] = code;
    }

    return result;
}

void OutputHandles::select_led(size_t index) {
    for (size_t i = 0; i < leds.size(); i++) {
        leds[i].Write(i == index);
    }
}

bool OutputHandles::check_digipots() {
    auto result = i2c_check_addr(i2c, io::I2C_DIGIPOT_ADDRESS);
    return result == I2CResult::OK;
}

OutputHandles::Result OutputHandles::init_peripherals() {
    // Read by the DMA, so it must be in non-cached memory
    static std::array<std::array<uint16_t, OUTPUT_BUFFER_SIZE>, 2> DMA_BUFFER_MEM_SECTION output_buf;

    // This memory section is not zeroed at startup
    for (auto& channel : output_buf) {
        channel.fill(0);
    }

    // --- DAC configuration ---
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

    // --- LED configuration ---
    GPIO::Config led_config;
    led_config.mode = GPIO::Mode::OUTPUT;

    for (size_t i = 0; i < leds.size(); i++) {
        led_config.pin = pins::LEDS[i];
        leds[i].Init(led_config);
    }

    // --- Digipot configuration ---
    I2CHandle::Config i2c_config;
    i2c_config.periph = pins::DIGIPOT_I2C;
    i2c_config.speed = I2CHandle::Config::Speed::I2C_100KHZ;
    i2c_config.mode = I2CHandle::Config::Mode::I2C_MASTER;
    i2c_config.pin_config.scl = pins::DIGIPOT_SCL;
    i2c_config.pin_config.sda = pins::DIGIPOT_SDA;
    
    if (i2c.Init(i2c_config) != I2CResult::OK) {
        return OutputHandles::Result::ERR_DIGIPOT_I2C;
    }

    // --- Display configuration ---
    st7789::ExclusiveSpiTransport::Config bus_config {
        .periph = pins::DISPLAY_SPI,
        .sclk   = pins::DISPLAY_SCLK,
        .mosi   = pins::DISPLAY_MOSI,
        .cs     = pins::DISPLAY_CS,
        .dc     = pins::DISPLAY_DC,
        .reset  = pins::DISPLAY_RESET
    };

    using SPIResult = st7789::ExclusiveSpiTransport::Result;
    SPIResult spi_result = display_spi_transport.Init(bus_config);

    if (spi_result == SPIResult::ERR_SPI_INIT) {
        return Result::ERR_DISPLAY_SPI_INIT;
    } else if (spi_result == SPIResult::ERR_NO_DC_PIN) {
        return Result::ERR_DISPLAY_NO_DC_PIN;
    }

    using DisplayConfig = st7789::ST7789Display<display::BPP>::Config;
    using PanelConfig = st7789::ST7789Panel::Config;

    PanelConfig panel_cfg = PanelConfig::Square240();
    panel_cfg.rotation = st7789::Rotation::R180;

    DisplayConfig display_cfg = {
        .panel = panel_cfg,
        .frames = frames.data(),
        .chunks = chunks.data(),
    };

    using DisplayResult = display::DisplayDriver::Result;
    auto display_result = display.Init(display_spi_transport, display_cfg);

    if (display_result == DisplayResult::ERR_NO_BUFFER) {
        return Result::ERR_DISPLAY_NO_BUFFER;
    } else if (display_result == DisplayResult::ERR_CHUNKS_NOT_FOR_DMA) {
        return Result::ERR_DISPLAY_CHUNKS_NOT_FOR_DMA;
    }

    // The main loop sets the brightness chosen by the user
    st7789::Backlight::Config backlight_cfg;
    backlight_cfg.pin = pins::DISPLAY_BACKLIGHT;

    if (backlight.Init(backlight_cfg) != st7789::Backlight::Result::OK) {
        return Result::ERR_DISPLAY_BACKLIGHT_PIN;
    }

    return OutputHandles::Result::OK;
}
