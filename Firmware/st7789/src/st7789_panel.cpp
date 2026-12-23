#include "st7789/st7789_panel.h"
#include "sys/system.h"

using daisy::System;

namespace st7789
{
namespace
{
    // ST7789 command set (datasheet section 9)
    constexpr uint8_t kSWRESET = 0x01;
    constexpr uint8_t kSLPIN   = 0x10;
    constexpr uint8_t kSLPOUT  = 0x11;
    constexpr uint8_t kNORON   = 0x13;
    constexpr uint8_t kINVOFF  = 0x20;
    constexpr uint8_t kINVON   = 0x21;
    constexpr uint8_t kDISPOFF = 0x28;
    constexpr uint8_t kDISPON  = 0x29;
    constexpr uint8_t kCASET   = 0x2A;
    constexpr uint8_t kRASET   = 0x2B;
    constexpr uint8_t kRAMWR   = 0x2C;
    constexpr uint8_t kMADCTL  = 0x36;
    constexpr uint8_t kCOLMOD  = 0x3A;

    // MADCTL bits
    constexpr uint8_t kMY  = 0x80;
    constexpr uint8_t kMX  = 0x40;
    constexpr uint8_t kMV  = 0x20;
    constexpr uint8_t kBGR = 0x08;
} // namespace

void ST7789Panel::Command(uint8_t cmd, const uint8_t* args, size_t n)
{
    transport_->BeginWrite();
    transport_->WriteCommand(cmd);
    if(n > 0)
        transport_->WriteData(args, n);
    transport_->EndWrite();
}

void ST7789Panel::Init(Transport& transport, const Config& cfg)
{
    transport_ = &transport;
    cfg_       = cfg;

    transport_->HardwareReset();

    Command(kSWRESET);
    System::Delay(150);
    Command(kSLPOUT);
    System::Delay(120); // SLPOUT needs 120 ms before SLPIN, 5 ms before others

    const uint8_t colmod = 0x55; // 16 bit/pixel, 65k colours
    Command(kCOLMOD, &colmod, 1);
    System::Delay(10);

    SetRotation(cfg.rotation);
    SetInversion(cfg.invert);

    Command(kNORON);
    System::Delay(10);

    // Clear GRAM before turning the panel on, so no noise is shown.
    FillBlocking(colors::BLACK);

    DisplayOn(true);
    System::Delay(10);
}

void ST7789Panel::SetRotation(Rotation r)
{
    rotation_       = r;
    uint8_t madctl  = 0;
    switch(r)
    {
        case Rotation::R0:
            madctl   = kMX | kMY;
            x_start_ = cfg_.col_start;
            y_start_ = cfg_.row_start;
            width_   = cfg_.width;
            height_  = cfg_.height;
            break;
        case Rotation::R90:
            madctl   = kMY | kMV;
            x_start_ = cfg_.row_start;
            y_start_ = cfg_.col_start2;
            width_   = cfg_.height;
            height_  = cfg_.width;
            break;
        case Rotation::R180:
            madctl   = 0;
            x_start_ = cfg_.col_start2;
            y_start_ = cfg_.row_start2;
            width_   = cfg_.width;
            height_  = cfg_.height;
            break;
        case Rotation::R270:
            madctl   = kMX | kMV;
            x_start_ = cfg_.row_start2;
            y_start_ = cfg_.col_start;
            width_   = cfg_.height;
            height_  = cfg_.width;
            break;
    }
    if(cfg_.bgr)
        madctl |= kBGR;
    Command(kMADCTL, &madctl, 1);
}

void ST7789Panel::SetInversion(bool on)
{
    Command(on ? kINVON : kINVOFF);
}

void ST7789Panel::DisplayOn(bool on)
{
    Command(on ? kDISPON : kDISPOFF);
}

void ST7789Panel::Sleep(bool on)
{
    Command(on ? kSLPIN : kSLPOUT);
    System::Delay(on ? 5 : 120);
}

void ST7789Panel::SetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    x0 += x_start_;
    x1 += x_start_;
    y0 += y_start_;
    y1 += y_start_;
    const uint8_t caset[4] = {static_cast<uint8_t>(x0 >> 8),
                              static_cast<uint8_t>(x0),
                              static_cast<uint8_t>(x1 >> 8),
                              static_cast<uint8_t>(x1)};
    const uint8_t raset[4] = {static_cast<uint8_t>(y0 >> 8),
                              static_cast<uint8_t>(y0),
                              static_cast<uint8_t>(y1 >> 8),
                              static_cast<uint8_t>(y1)};
    transport_->BeginWrite();
    transport_->WriteCommand(kCASET);
    transport_->WriteData(caset, 4);
    transport_->WriteCommand(kRASET);
    transport_->WriteData(raset, 4);
    transport_->WriteCommand(kRAMWR);
    transport_->EndWrite();
}

void ST7789Panel::FillRectBlocking(
    int16_t x, int16_t y, int16_t w, int16_t h, Color565 c)
{
    // Clip to the logical screen. 32-bit so extreme inputs cannot wrap.
    const int32_t x0 = x < 0 ? 0 : x;
    const int32_t y0 = y < 0 ? 0 : y;
    int32_t       x1 = static_cast<int32_t>(x) + w; // exclusive
    int32_t       y1 = static_cast<int32_t>(y) + h;
    if(x1 > width_)
        x1 = width_;
    if(y1 > height_)
        y1 = height_;
    if(x0 >= x1 || y0 >= y1)
        return;

    for(size_t i = 0; i < kLineBufferPixels; i++)
        line_[i] = c.wire;

    SetWindow(x0, y0, x1 - 1, y1 - 1);

    transport_->BeginWrite();
    size_t remaining = static_cast<size_t>(x1 - x0) * static_cast<size_t>(y1 - y0);
    while(remaining > 0)
    {
        const size_t n
            = remaining > kLineBufferPixels ? kLineBufferPixels : remaining;
        transport_->WriteData(reinterpret_cast<const uint8_t*>(line_), n * 2);
        remaining -= n;
    }
    transport_->EndWrite();
}

} // namespace st7789
