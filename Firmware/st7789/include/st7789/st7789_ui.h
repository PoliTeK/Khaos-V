#pragma once
#include "st7789/st7789_display.h"
#include "ui/UI.h"

// Connects a display to libDaisy's UI class.
//
//     ui.Init(queue, controls, {MakeUiCanvas(display)});
//
// and in each page:
//
//     void Draw(const daisy::UiCanvasDescriptor& canvas) override
//     {
//         auto& display = DisplayFrom<8>(canvas);
//         display.DrawString(4, 4, "LORENZ", Font_7x10, pal::WHITE);
//     }
//
// UI clears the canvas before the pages draw and flushes it afterwards, so
// pages call neither Fill() for the background nor Flush().

namespace st7789
{
/** Clear function for UiCanvasDescriptor: fills the canvas with palette entry
 *  0, which is black unless you change it. */
template <int Bpp>
void UiClear(const daisy::UiCanvasDescriptor& canvas)
{
    static_cast<ST7789Display<Bpp>*>(canvas.handle_)->Fill(0);
}

/** Flush function for UiCanvasDescriptor: sends the canvas in the background. */
template <int Bpp>
void UiFlush(const daisy::UiCanvasDescriptor& canvas)
{
    static_cast<ST7789Display<Bpp>*>(canvas.handle_)->Flush();
}

/** Describes a display to UI::Init().
 *
 *  Setting `screenSaverTimeOut` on the result has no effect: UI::Init() resets
 *  it to 0 because of a bug in libDaisy.
 *
 *  @param display        Already initialised. Must outlive the UI.
 *  @param id             Tells canvases apart if you have more than one.
 *  @param update_rate_ms Time between redraws. 80 suits 240x240 at 12.5 MHz,
 *                        where a frame takes about 75 ms. If it is shorter
 *                        than a frame, some frames are dropped and the screen
 *                        updates less often, not more. */
template <int Bpp>
daisy::UiCanvasDescriptor MakeUiCanvas(ST7789Display<Bpp>& display,
                                       uint8_t             id             = 0,
                                       uint32_t            update_rate_ms = 80)
{
    daisy::UiCanvasDescriptor canvas;
    canvas.id_            = id;
    canvas.handle_        = &display;
    canvas.updateRateMs_  = update_rate_ms;
    canvas.clearFunction_ = UiClear<Bpp>;
    canvas.flushFunction_ = UiFlush<Bpp>;
    return canvas;
}

/** The display behind a canvas, for use in UiPage::Draw(). Bpp must be the
 *  same as in the display's type. */
template <int Bpp>
ST7789Display<Bpp>& DisplayFrom(const daisy::UiCanvasDescriptor& canvas)
{
    return *static_cast<ST7789Display<Bpp>*>(canvas.handle_);
}

} // namespace st7789
