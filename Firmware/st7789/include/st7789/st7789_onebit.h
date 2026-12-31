#pragma once
#include "hid/disp/display.h"
#include "st7789/st7789_display.h"

namespace st7789
{
/** Makes the display usable by code written for libDaisy's black-and-white
 *  displays (daisy::OneBitGraphicsDisplay), such as FullScreenItemMenu.
 *
 *      OneBitAdapter<8> one_bit(display);             // white on black
 *      one_bit.SetColors(pal8::ORANGE, pal8::BLACK);  // or your own colours
 *
 *      one_bit.Fill(false);
 *      one_bit.SetCursor(4, 4);
 *      one_bit.WriteString("LORENZ", Font_7x10, true);
 *      one_bit.Update();
 *
 *  All functions of OneBitGraphicsDisplay work as on an OLED display. You can
 *  mix them with the colour functions of the display itself: both draw on the
 *  same canvas.
 *
 *  As with ST7789Display::Flush(), redraw everything after Update().
 *
 *  @tparam Bpp The same as in the display's type. */
template <int Bpp>
class OneBitAdapter : public daisy::OneBitGraphicsDisplayImpl<OneBitAdapter<Bpp>>
{
  public:
    /** @param display Must outlive the adapter. It may be initialised later. */
    explicit OneBitAdapter(ST7789Display<Bpp>& display,
                           ColorIndex<Bpp>     on  = ColorIndex<Bpp>(pal1::WHITE.Value()),
                           ColorIndex<Bpp>     off = ColorIndex<Bpp>(pal1::BLACK.Value()))
    : display_(display), on_(on), off_(off)
    {
        this->currentX_ = 0;
        this->currentY_ = 0;
    }

    /** Colours for what is drawn from now on. */
    void SetColors(ColorIndex<Bpp> on, ColorIndex<Bpp> off)
    {
        on_  = on;
        off_ = off;
    }

    /** The colour display behind this one. */
    ST7789Display<Bpp>& Display() const { return display_; }

    uint16_t Width() const override { return display_.Width(); }
    uint16_t Height() const override { return display_.Height(); }

    void Fill(bool on) override { display_.Fill(on ? on_ : off_); }

    void DrawPixel(uint_fast8_t x, uint_fast8_t y, bool on) override
    {
        display_.DrawPixel(int16_t(x), int16_t(y), on ? on_ : off_);
    }

    /** Sends the drawing to the panel in the background. If the previous frame
     *  is still being sent, waits for it first, so no Update() is lost. */
    void Update() override
    {
        display_.WaitUntilIdle();
        display_.Flush();
    }

    /** True if the last Update() has finished. Newer libDaisy versions require
     *  this function; older ones don't have it, so it can't say `override`. */
    bool UpdateFinished() { return !display_.IsBusy(); }

  private:
    ST7789Display<Bpp>& display_;
    ColorIndex<Bpp>     on_;
    ColorIndex<Bpp>     off_;
};

} // namespace st7789
