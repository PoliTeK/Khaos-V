#pragma once
#include "st7789/st7789_display.h"
#include "st7789/st7789_onebit.h"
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
//         display.DrawString(4, 4, "LORENZ", Font_7x10, pal8::WHITE);
//     }
//
// UI clears the canvas before the pages draw and flushes it afterwards, so
// pages call neither Fill() for the background nor Flush().
//
// To also use libDaisy pages that draw in black and white, such as
// FullScreenItemMenu, pass a OneBitAdapter instead. The last argument, 0, is
// the id of the canvas for such pages; MakeUiCanvas() uses 0 by default:
//
//     OneBitAdapter<8> one_bit(display);
//     ui.Init(queue, controls, {MakeUiCanvas(one_bit)}, 0);
//
// Your own pages still use DisplayFrom<8>(canvas) to draw in colour.

namespace st7789
{
/** Clear function for UiCanvasDescriptor: fills the canvas with palette entry
 *  0, which is black unless you change it. */
template <int Bpp>
void UiClear(const daisy::UiCanvasDescriptor& canvas)
{
    static_cast<ST7789Display<Bpp>*>(canvas.handle_)->Fill(ColorIndex<Bpp>(0));
}

/** Flush function for UiCanvasDescriptor: sends the canvas in the background. */
template <int Bpp>
void UiFlush(const daisy::UiCanvasDescriptor& canvas)
{
    static_cast<ST7789Display<Bpp>*>(canvas.handle_)->Flush();
}

/** The same two functions for a canvas made from a OneBitAdapter. Clearing uses
 *  the adapter's `off` colour. */
template <int Bpp>
OneBitAdapter<Bpp>& OneBitAdapterFrom(const daisy::UiCanvasDescriptor& canvas)
{
    // libDaisy's pages expect the handle to be a OneBitGraphicsDisplay.
    return *static_cast<OneBitAdapter<Bpp>*>(
        static_cast<daisy::OneBitGraphicsDisplay*>(canvas.handle_));
}

template <int Bpp>
void UiClearOneBit(const daisy::UiCanvasDescriptor& canvas)
{
    OneBitAdapterFrom<Bpp>(canvas).Fill(false);
}

template <int Bpp>
void UiFlushOneBit(const daisy::UiCanvasDescriptor& canvas)
{
    OneBitAdapterFrom<Bpp>(canvas).Display().Flush();
}

/** Describes a display to UI::Init().
 *
 *  Setting `screenSaverTimeOut` on the result has no effect: UI::Init() resets
 *  it to 0 because of a bug in libDaisy.
 *
 *  @param display        Already initialised. Must outlive the UI.
 *  @param id             Tells canvases apart if you have more than one.
 *  @param update_rate_ms Time between redraws. 80 suits 240x240 at
 *                        SpiSpeed::NORMAL, where a frame takes about 75 ms.
 *                        Use 50 for FAST and 30 for FASTEST. If it is shorter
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

/** Describes a OneBitAdapter to UI::Init(), for UIs that also use libDaisy's
 *  black-and-white pages. The parameters are the same as above. */
template <int Bpp>
daisy::UiCanvasDescriptor MakeUiCanvas(OneBitAdapter<Bpp>& adapter,
                                       uint8_t             id             = 0,
                                       uint32_t            update_rate_ms = 80)
{
    daisy::UiCanvasDescriptor canvas;
    canvas.id_            = id;
    canvas.handle_        = static_cast<daisy::OneBitGraphicsDisplay*>(&adapter);
    canvas.updateRateMs_  = update_rate_ms;
    canvas.clearFunction_ = UiClearOneBit<Bpp>;
    canvas.flushFunction_ = UiFlushOneBit<Bpp>;
    return canvas;
}

/** The colour display behind a canvas made with either MakeUiCanvas(), for use
 *  in UiPage::Draw(). Bpp must be the same as in the display's type. */
template <int Bpp>
ST7789Display<Bpp>& DisplayFrom(const daisy::UiCanvasDescriptor& canvas)
{
    if(canvas.flushFunction_ == UiFlushOneBit<Bpp>)
        return OneBitAdapterFrom<Bpp>(canvas).Display();
    return *static_cast<ST7789Display<Bpp>*>(canvas.handle_);
}

} // namespace st7789
