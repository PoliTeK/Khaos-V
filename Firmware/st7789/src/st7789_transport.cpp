#include "st7789/st7789_transport.h"
#include "sys/dma.h"
#include "sys/system.h"
#include "util/scopedirqblocker.h"

using namespace daisy;

namespace st7789
{
ExclusiveSpiTransport::Result
ExclusiveSpiTransport::Init(const Config& cfg)
{
    if(!cfg.dc.IsValid())
        return Result::ERR_NO_DC_PIN;

    dc_.Init(cfg.dc, GPIO::Mode::OUTPUT, GPIO::Pull::NOPULL,
             GPIO::Speed::VERY_HIGH);
    dc_.Write(true);

    has_reset_ = cfg.reset.IsValid();
    if(has_reset_)
    {
        reset_.Init(cfg.reset, GPIO::Mode::OUTPUT);
        reset_.Write(true);
    }

    SpiHandle::Config spi_cfg;
    spi_cfg.periph           = cfg.periph;
    spi_cfg.mode             = SpiHandle::Config::Mode::MASTER;
    spi_cfg.direction        = SpiHandle::Config::Direction::TWO_LINES_TX_ONLY;
    spi_cfg.datasize         = 8;
    spi_cfg.clock_polarity   = cfg.polarity;
    spi_cfg.clock_phase      = cfg.phase;
    spi_cfg.baud_prescaler   = cfg.prescaler;
    spi_cfg.pin_config.sclk  = cfg.sclk;
    spi_cfg.pin_config.mosi  = cfg.mosi;
    spi_cfg.pin_config.miso  = Pin(); // unused
    spi_cfg.pin_config.nss   = cfg.cs;
    spi_cfg.nss              = cfg.cs.IsValid()
                                   ? SpiHandle::Config::NSS::HARD_OUTPUT
                                   : SpiHandle::Config::NSS::SOFT;

    if(spi_.Init(spi_cfg) != SpiHandle::Result::OK)
        return Result::ERR_SPI_INIT;

    errors_        = 0;
    longest_ticks_ = 0;
    return Result::OK;
}

void ExclusiveSpiTransport::HardwareReset()
{
    if(!has_reset_)
        return;
    reset_.Write(true);
    System::Delay(5);
    reset_.Write(false);
    System::Delay(5); // datasheet: >= 10 us low
    reset_.Write(true);
    System::Delay(120); // datasheet: up to 120 ms before SLPOUT
}

void ExclusiveSpiTransport::WriteCommand(uint8_t cmd)
{
    dc_.Write(false);
    if(spi_.BlockingTransmit(&cmd, 1) != SpiHandle::Result::OK)
        errors_ = errors_ + 1;
    dc_.Write(true);
}

void ExclusiveSpiTransport::WriteData(const uint8_t* data, size_t len)
{
    // HAL transfer counts are 16 bit: split long writes.
    constexpr size_t kMaxChunk = 65535;
    dc_.Write(true);
    while(len > 0)
    {
        const size_t n = len > kMaxChunk ? kMaxChunk : len;
        // libDaisy takes a non-const pointer but only reads from it.
        if(spi_.BlockingTransmit(const_cast<uint8_t*>(data), n, 1000)
           != SpiHandle::Result::OK)
            errors_ = errors_ + 1;
        data += n;
        len -= n;
    }
}

void ExclusiveSpiTransport::WriteDataDma(const uint8_t* data,
                                         size_t         len,
                                         DoneCallback   done,
                                         void*          context)
{
    uint8_t* bytes = const_cast<uint8_t*>(data); // libDaisy only reads it
    done_          = done;
    done_context_  = context;
    dc_.Write(true);

    // Makes sure the RAM holds what the CPU last wrote, wherever the buffer is.
    dsy_dma_clear_cache_for_buffer(bytes, len);

    // libDaisy checks whether its DMA is free and then queues the transfer if
    // not. An interrupt in between could leave it queued forever.
    ScopedIrqBlocker block;

    // The result is ignored: on failure libDaisy also calls OnDmaEnd.
    spi_.DmaTransmit(bytes, len, nullptr, OnDmaEnd, this);
}

void ExclusiveSpiTransport::OnDmaEnd(void* context, SpiHandle::Result result)
{
    auto*          self  = static_cast<ExclusiveSpiTransport*>(context);
    const uint32_t start = System::GetTick();
    const bool     ok    = result == SpiHandle::Result::OK;
    if(!ok)
        self->errors_ = self->errors_ + 1;

    self->done_(self->done_context_, ok);

    const uint32_t ticks = System::GetTick() - start;
    if(ticks > self->longest_ticks_)
        self->longest_ticks_ = ticks;
}

bool ExclusiveSpiTransport::CanDmaFrom(const void* data) const
{
    const uintptr_t address = reinterpret_cast<uintptr_t>(data);
    return address < 0x20000000 || address >= 0x20020000;
}

float ExclusiveSpiTransport::LongestInterruptUs() const
{
    return float(longest_ticks_) * 1e6f / float(System::GetTickFreq());
}

} // namespace st7789
