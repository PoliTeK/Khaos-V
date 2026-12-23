#pragma once
#include <cstddef>
#include <cstdint>
#include "daisy_core.h"
#include "per/gpio.h"
#include "per/spi.h"

namespace st7789
{
/** Everything the panel needs from the bus. ST7789Panel only talks to this
 *  interface, so a shared-bus transport can be added later without touching
 *  the panel or display code. */
class Transport
{
  public:
    virtual ~Transport() = default;

    /** Pulse the RESET line (no-op if the panel has no RESET pin). */
    virtual void HardwareReset() = 0;

    /** Claim / release the bus around a command + data sequence. Pairs may
     *  be nested, and EndWrite() may come from an interrupt. No-ops for an
     *  exclusive bus. */
    virtual void BeginWrite() {}
    virtual void EndWrite() {}

    /** Send one command byte (DC low). */
    virtual void WriteCommand(uint8_t cmd) = 0;

    /** Send parameter or pixel bytes (DC high). Any length. Returns when
     *  they have been sent. */
    virtual void WriteData(const uint8_t* data, size_t len) = 0;

    /** Called from an interrupt when a background transfer ends.
     *  @param ok False if the data could not be sent. */
    using DoneCallback = void (*)(void* context, bool ok);

    /** Start sending pixel bytes in the background and return right away.
     *  - len is 1 to 65535. data must stay unchanged until `done` is called.
     *  - `done` is called exactly once. If the transfer cannot start, that
     *    happens before this function returns.
     *  - `done` may start the next transfer.
     *  - Nothing else may be sent until `done` is called. */
    virtual void WriteDataDma(const uint8_t* data,
                              size_t         len,
                              DoneCallback   done,
                              void*          context)
        = 0;

    /** Whether WriteDataDma() can read from this address. */
    virtual bool CanDmaFrom(const void* data) const = 0;
};

/** Transport that owns its SPI peripheral: the display is the only device
 *  on the port. Defaults match Khaos-V: SPI1 on D7 (CS), D8 (SCK), D10 (MOSI). */
class ExclusiveSpiTransport : public Transport
{
  public:
    struct Config
    {
        daisy::SpiHandle::Config::Peripheral periph
            = daisy::SpiHandle::Config::Peripheral::SPI_1;

        daisy::Pin sclk = daisy::Pin(daisy::PORTG, 11); /**< Seed D8 */
        daisy::Pin mosi = daisy::Pin(daisy::PORTB, 5);  /**< Seed D10 */
        daisy::Pin cs   = daisy::Pin(daisy::PORTG, 10); /**< Seed D7; Pin() if the panel has no CS */
        daisy::Pin dc;                                  /**< required */
        daisy::Pin reset;                               /**< Pin() if tied high */

        /** SPI kernel clock is 25 MHz with libDaisy defaults, so PS_2 gives
         *  12.5 MHz SCK, the fastest available without changing clocks. */
        daisy::SpiHandle::Config::BaudPrescaler prescaler
            = daisy::SpiHandle::Config::BaudPrescaler::PS_2;

        /** SPI mode 3 (CPOL 1, CPHA 1) works with panels with and without CS. */
        daisy::SpiHandle::Config::ClockPolarity polarity
            = daisy::SpiHandle::Config::ClockPolarity::HIGH;
        daisy::SpiHandle::Config::ClockPhase phase
            = daisy::SpiHandle::Config::ClockPhase::TWO_EDGE;
    };

    enum class Result
    {
        OK,
        ERR_SPI_INIT,
        ERR_NO_DC_PIN,
    };

    Result Init(const Config& cfg);

    void HardwareReset() override;
    void WriteCommand(uint8_t cmd) override;
    void WriteData(const uint8_t* data, size_t len) override;
    void WriteDataDma(const uint8_t* data,
                      size_t         len,
                      DoneCallback   done,
                      void*          context) override;

    /** False for DTCM RAM, which the DMA controller cannot reach. */
    bool CanDmaFrom(const void* data) const override;

    /** Longest time spent in one `done` callback since the last reset, in
     *  microseconds. Other interrupts, audio included, wait during it. */
    float LongestInterruptUs() const;
    void  ResetLongestInterrupt() { longest_ticks_ = 0; }

    /** Count of SPI transfers that returned an error since Init. */
    uint32_t ErrorCount() const { return errors_; }

  private:
    static void OnDmaEnd(void* context, daisy::SpiHandle::Result result);

    daisy::SpiHandle spi_;
    daisy::GPIO      dc_;
    daisy::GPIO      reset_;
    bool             has_reset_ = false;
    volatile uint32_t errors_        = 0;
    volatile uint32_t longest_ticks_ = 0;
    DoneCallback      done_          = nullptr;
    void*             done_context_  = nullptr;
};

} // namespace st7789
