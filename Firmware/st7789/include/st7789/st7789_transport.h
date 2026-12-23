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

/** Speed of the SPI clock. The actual frequency depends on the processor
 *  clock; ExclusiveSpiTransport::ClockHz() returns it.
 *
 *  |         | 400 MHz (default) | 480 MHz (boost) | 240x240 frame  |
 *  | ------- | ----------------- | --------------- | -------------- |
 *  | SLOW    | 6.25 MHz          | 6.25 MHz        | 147 ms         |
 *  | NORMAL  | 12.5 MHz          | 12.5 MHz        | 74 ms          |
 *  | FAST    | 20 MHz            | 24 MHz          | 46 ms, 38 ms   |
 *  | FASTEST | 40 MHz            | 48 MHz          | 23 ms, 19 ms   |
 *
 *  FAST and FASTEST need short wires. Check them with the spi_speed example.
 *
 *  They also switch SPI1, SPI2 and SPI3 together to a clock that is 6.4 times
 *  faster (7.7 with boost). If your project has devices on another of these
 *  ports, they speed up as well: give them a larger baud_prescaler. */
enum class SpiSpeed
{
    SLOW,
    NORMAL,
    FAST,
    FASTEST,
};

/** Transport that owns its SPI peripheral: the display is the only device
 *  on the port. Defaults match Khaos-V: SPI1 on D7 (CS), D8 (SCK), D10 (MOSI). */
class ExclusiveSpiTransport : public Transport
{
  public:
    struct Config
    {
        /** SPI_1, SPI_2 or SPI_3. */
        daisy::SpiHandle::Config::Peripheral periph
            = daisy::SpiHandle::Config::Peripheral::SPI_1;

        daisy::Pin sclk = daisy::Pin(daisy::PORTG, 11); /**< Seed D8 */
        daisy::Pin mosi = daisy::Pin(daisy::PORTB, 5);  /**< Seed D10 */
        daisy::Pin cs   = daisy::Pin(daisy::PORTG, 10); /**< Seed D7; Pin() if the panel has no CS */

        /// Data/Command pin of the display
        daisy::Pin dc;                                  /**< required */
        daisy::Pin reset;                               /**< Pin() if tied high */

        SpiSpeed speed = SpiSpeed::NORMAL;

        /** SPI mode 3 (CPOL 1, CPHA 1) works with panels with and without CS. */
        daisy::SpiHandle::Config::ClockPolarity polarity
            = daisy::SpiHandle::Config::ClockPolarity::HIGH;
        daisy::SpiHandle::Config::ClockPhase phase
            = daisy::SpiHandle::Config::ClockPhase::TWO_EDGE;
    };

    enum class Result : uint8_t
    {
        OK,
        ERR_SPI_INIT,
        ERR_NO_DC_PIN,
    };

    /** Call it after DaisySeed::Init(), which sets up the clocks. It can be
     *  called again to change the speed while no frame is being sent; then
     *  call ST7789Display::Init() again too. */
    Result Init(const Config& cfg);

    /** The SPI clock in Hz. */
    uint32_t ClockHz() const { return clock_hz_; }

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

    daisy::SpiHandle  spi_;
    daisy::GPIO       dc_;
    daisy::GPIO       reset_;
    bool              has_reset_     = false;
    uint32_t          clock_hz_      = 0;
    volatile uint32_t errors_        = 0;
    volatile uint32_t longest_ticks_ = 0;
    DoneCallback      done_          = nullptr;
    void*             done_context_  = nullptr;
};

} // namespace st7789
