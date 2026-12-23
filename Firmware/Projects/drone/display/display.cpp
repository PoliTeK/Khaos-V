#include "display.hpp"
#include "../khaos_defs.hpp"
#include "../../DaisySeedGFX2/cDisplay.h"
#include "../../DaisySeedGFX2/UserConfig.h"
#include "Vanilla_Extract_20p.h" // font

DECLARE_DISPLAY(g_display);
DECLARE_LAYER(UiLayer, TFT_WIDTH, TFT_HEIGHT);


using namespace daisy;
using namespace khaos::display;

namespace {
    const DadGFX::sColor WHITE {255,255,255,255};
    const DadGFX::sColor BLACK {0,0,0,255};

    DadGFX::cLayer* g_layer = nullptr;
    bool g_inited = false;
    uint16_t g_cx = 0, g_cy = 0;

    DadGFX::cFont& font() {
        static DadGFX::cFont f(&__Vanilla_Extract_20p);
        return f;
    }
    
    daisy::UiCanvasDescriptor g_canvas{};

    void clear_cd(const UiCanvasDescriptor& canvas) {
        auto display = static_cast<DisplayDriver*>(canvas.handle_);
        display->Fill(false);
    }

    void flush_cd(const UiCanvasDescriptor& canvas) {
        auto display = static_cast<DisplayDriver*>(canvas.handle_);
        display->Update();
    }
}

UiCanvasDescriptor& khaos::display::canvas() {
    return g_canvas;
}

bool khaos::display::init(DisplayDriver& display) {
    if (!display.Init()) {
        return false;
    }

    g_canvas.id_ = 0;
    g_canvas.handle_ = &display;
    g_canvas.updateRateMs_ = 1000u / DISPLAY_REFRESH_RATE; // circa 66 ms (15 Hz), da verificare
    g_canvas.clearFunction_ = clear_cd;
    g_canvas.flushFunction_ = flush_cd;
    // UiCanvasDescriptor canvas{0, &display, 30, 0, false, clear_cd, flush_cd};
    // does the same thing as above but it is less explicit/less clear (for me -Lea)

    return true;
}

static DadGFX::sColor col(bool on) {
    return on ? WHITE : BLACK;
}

bool DisplayDriver::Init() {
    if (g_inited) {
        return true;
    }

    INIT_DISPLAY(g_display);
    //g_display.setOrientation(Rotation::Degre_90);
    g_layer = g_display.addLayer(&__LayerUiLayer[0][0], 0, 0, WidthUiLayer, HeightUiLayer, 1);
    if (!g_layer) {
        return false;
    }
    g_layer->setFont(&font());
    g_layer->setTextBackColor(BLACK);
    g_inited = true;

    Fill(false);
    return true;
}

void DisplayDriver::Fill(bool on) {
    g_layer->drawFillRect(0, 0, DISP_W, DISP_H, col(on));
}

void DisplayDriver::Update() {
    g_display.flush(); 
}

void DisplayDriver::DrawLine(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, bool on) {
    g_layer->drawLine(x0, y0, x1, y1, col(on));
}

void DisplayDriver::DrawRect(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, bool on, bool fill) {
    const uint16_t w = (x1 >= x0) ? x1 - x0 + 1 : 0;
    const uint16_t h = (y1 >= y0) ? y1 - y0 + 1 : 0;
    if (fill) g_layer->drawFillRect(x0, y0, w, h, col(on));
    else      g_layer->drawRect(x0, y0, w, h, 1, col(on));
}

void DisplayDriver::SetCursor(uint16_t x, uint16_t y) { 
    g_cx = x; g_cy = y; 
}

void DisplayDriver::WriteString(const char* str, bool on) {
    g_layer->setTextFrontColor(col(on));
    g_layer->setCursor(g_cx, g_cy);
    g_layer->drawText(str);
    g_layer->setCursor(g_cx, g_cy);
}