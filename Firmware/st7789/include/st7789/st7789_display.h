#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>
#include "st7789/indexed_canvas.h"
#include "st7789/palette.h"
#include "st7789/st7789_panel.h"
#include "st7789/st7789_transport.h"

namespace st7789
{
/** Rows converted to RGB565 and sent at a time. */
constexpr int16_t CHUNK_ROWS = 8;

/** Size of the `frames` array of a display, in bytes: two full canvases. */
constexpr size_t FrameBufferSize(int bpp, int width, int height)
{
    // Below 8 bpp rows are rounded up to whole bytes, so a rotated panel can
    // need a different amount.
    return 2
           * (CanvasBytes(bpp, width, height) > CanvasBytes(bpp, height, width)
                  ? CanvasBytes(bpp, width, height)
                  : CanvasBytes(bpp, height, width));
}

/** Size of the `chunks` array of a display, in pixels. */
constexpr size_t ChunkBufferSize(int width, int height)
{
    return 2 * size_t(CHUNK_ROWS) * size_t(width > height ? width : height);
}

/** The complete display: a canvas to draw on, a palette, and Flush() to send
 *  the drawing to the panel in the background.
 *
 *      static uint8_t frames[FrameBufferSize(8, 240, 240)];
 *      static Color565 DMA_BUFFER_MEM_SECTION chunks[ChunkBufferSize(240, 240)];
 *
 *      ExclusiveSpiTransport transport;
 *      ST7789Display<8>      display;
 *
 *      ST7789Display<8>::Config cfg;
 *      cfg.panel  = ST7789Panel::Config::Square240();
 *      cfg.frames = frames;
 *      cfg.chunks = chunks;
 *      display.Init(transport, cfg); // after transport.Init()
 *
 *      display.Fill(pal8::BLACK);
 *      display.DrawString(4, 4, "LORENZ", Font_7x10, pal8::WHITE);
 *      display.Flush();
 *
 *  There are two frame buffers. You draw into one while the other is being
 *  sent, so the panel never shows a half-drawn frame. Flush() swaps them:
 *  afterwards the canvas holds an OLDER frame, so redraw everything each
 *  time, starting with Fill().
 *
 *  Call all functions from the main loop, not from interrupts or the audio
 *  callback.
 *
 *  @tparam Bpp Bits per pixel: 8 (256 colours), 4 (16), 2 (4) or 1 (2).
 *              Fewer bits take less frame memory; the speed is the same. */
template <int Bpp>
class ST7789Display : public IndexedCanvas<Bpp>
{
  public:
    struct Config
    {
        ST7789Panel::Config panel;

        /** FrameBufferSize(Bpp, width, height) bytes, in any memory. */
        uint8_t* frames = nullptr;

        /** ChunkBufferSize(width, height) pixels, in memory that DMA can
         *  reach. Declare it with DMA_BUFFER_MEM_SECTION. */
        Color565* chunks = nullptr;
    };

    enum class Result
    {
        OK,
        ERR_NO_BUFFER,         /**< frames or chunks is not set. */
        ERR_CHUNKS_NOT_FOR_DMA /**< chunks is in DTCM; see Config::chunks. */
    };

    /** Starts the panel, which shows black. Takes about 0.6 s.
     *  @param transport Already initialised, and used by nothing else. */
    Result Init(Transport& transport, const Config& cfg);

    /** Sends the drawing to the panel in the background and returns before it
     *  is finished.
     *  @return False if the previous frame is still being sent. Then nothing
     *          happens except that the frame counts as dropped; the drawing
     *          is kept and you can call Flush() again later. */
    bool Flush();

    /** Waits for the previous frame, sends this one and waits until it is on
     *  the panel. For start-up screens and debugging.
     *  @return False if it could not be sent. */
    bool FlushBlocking();

    /** True while a frame is being sent. */
    bool IsBusy() const { return busy_.load(std::memory_order_acquire); }

    /** Waits until no frame is being sent.
     *  @return False if that takes over 2 s, which means a hardware fault. */
    bool WaitUntilIdle();

    /** Colours used by the canvas. Changes show from the next Flush() on and
     *  never affect a frame that is already being sent. */
    Palette<Bpp>& GetPalette() { return palette_; }

    /** Rotates the screen. Waits for the current frame, then clears the
     *  canvas, whose width and height may have swapped. */
    void SetRotation(Rotation r);

    /** Turns the picture on or off (not the backlight). Waits for the
     *  current frame. */
    void DisplayOn(bool on);

    /** Frames sent completely since Init(). */
    uint32_t SentFrames() const { return sent_; }

    /** Flush() calls that came too early since Init(). */
    uint32_t DroppedFrames() const { return dropped_; }

    /** Frames given up because of an SPI error since Init(). The next
     *  Flush() starts again from the top of the screen. */
    uint32_t FailedFrames() const { return failed_; }

  private:
    // The display chooses the buffers itself.
    using IndexedCanvas<Bpp>::Attach;

    static void OnChunkSent(void* context, bool ok);
    void        ExpandNextChunk();
    void        SendNextChunk();
    void        EndFrame();
    void        AttachBackBuffer();
    Color565*   Chunk(int16_t index) const;

    Transport*   transport_ = nullptr;
    ST7789Panel  panel_;
    Palette<Bpp> palette_;
    uint8_t*     frames_     = nullptr;
    size_t       frame_size_ = 0;
    Color565*    chunks_     = nullptr;
    uint8_t      back_       = 0; // frame buffer being drawn into, 0 or 1

    // The frame being sent. While busy_ is set, only the interrupt uses these.
    IndexedCanvas<Bpp> front_;
    Palette<Bpp>       front_palette_;
    int16_t            chunk_count_    = 0;
    int16_t            chunks_ready_   = 0; // converted so far
    int16_t            chunks_started_ = 0; // handed to DMA so far

    std::atomic<bool> busy_{false};
    volatile uint32_t sent_    = 0;
    volatile uint32_t failed_  = 0;
    uint32_t          dropped_ = 0;
};

// Compiled once, in st7789_display.cpp.
extern template class ST7789Display<8>;
extern template class ST7789Display<4>;
extern template class ST7789Display<2>;
extern template class ST7789Display<1>;

} // namespace st7789
