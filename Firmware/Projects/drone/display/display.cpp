#include "display.hpp"

using namespace daisy;
using namespace khaos::display;
using namespace st7789;

//TODO: MANDATORY to verify ALL + Bpp shared variable
static uint8_t frames[FrameBufferSize(DISPLAY_BPP, DISP_W, DISP_H)];
static Color565 DMA_BUFFER_MEM_SECTION chunks[ChunkBufferSize(DISP_W, DISP_H)];

UiCanvasDescriptor khaos::display::init(DisplayDriver& display) {
    
    static ExclusiveSpiTransport transport;
    ExclusiveSpiTransport::Config transport_cfg;
    DisplayDriver::Config display_cfg;

    // Set up the SPI Pins for SPI1
    transport_cfg.sclk  = SCLK_PIN;
    transport_cfg.mosi  = MOSI_PIN;
    transport_cfg.cs    = NSS_PIN;
    transport_cfg.dc    = DC_PIN;
    transport_cfg.reset = RESET_PIN;

    if (transport.Init(transport_cfg) != ExclusiveSpiTransport::Result::OK) {
        // ERR_NO_DC_PIN / ERR_SPI_INIT
    }
    
    display_cfg.panel  = ST7789Panel::Config::Square240();
    display_cfg.frames = frames;
    display_cfg.chunks = chunks;

    if (display.Init(transport, display_cfg) != DisplayDriver::Result::OK) {
        // ERR_NO_BUFFER / ERR_CHUNKS_NOT_FOR_DMA
    }

    UiCanvasDescriptor canvas = MakeUiCanvas(display);

    return canvas;
}

