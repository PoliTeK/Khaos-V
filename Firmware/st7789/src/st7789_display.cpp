#include "st7789/st7789_display.h"
#include "st7789/palette_expander.h"
#include "sys/system.h"

// How a frame is sent
//
// Flush() converts the first two chunks and starts sending the first. When a
// chunk has been sent, an interrupt calls OnChunkSent(), which starts the one
// that is already converted and then converts another into the buffer that
// just became free. The conversion is always one chunk ahead, so the SPI only
// pauses for the few microseconds it takes to start a transfer.
//
//   buffer 0:  | send 0 |convert 2| send 2 |convert 4| ...
//   buffer 1:            | send 1 |convert 3| send 3 | ...

namespace st7789
{
template <int Bpp>
typename ST7789Display<Bpp>::Result
ST7789Display<Bpp>::Init(Transport& transport, const Config& cfg)
{
    if(cfg.frames == nullptr || cfg.chunks == nullptr)
        return Result::ERR_NO_BUFFER;
    if(!transport.CanDmaFrom(cfg.chunks))
        return Result::ERR_CHUNKS_NOT_FOR_DMA;

    transport_  = &transport;
    frames_     = cfg.frames;
    frame_size_ = FrameBufferSize(Bpp, cfg.panel.width, cfg.panel.height) / 2;
    chunks_     = cfg.chunks;
    back_       = 0;
    sent_       = 0;
    failed_     = 0;
    dropped_    = 0;

    panel_.Init(transport, cfg.panel);
    AttachBackBuffer();
    this->Fill(ColorIndex<Bpp>(0));
    return Result::OK;
}

template <int Bpp>
void ST7789Display<Bpp>::AttachBackBuffer()
{
    this->Attach(frames_ + back_ * frame_size_, panel_.Width(), panel_.Height());
}

template <int Bpp>
bool ST7789Display<Bpp>::Flush()
{
    if(transport_ == nullptr)
        return false;
    if(IsBusy())
    {
        dropped_++;
        return false;
    }

    // The canvas becomes the frame to send; drawing moves to the other buffer.
    front_         = *this;
    front_palette_ = palette_;
    back_ ^= 1;
    AttachBackBuffer();

    chunk_count_    = (front_.Height() + CHUNK_ROWS - 1) / CHUNK_ROWS;
    chunks_ready_   = 0;
    chunks_started_ = 0;
    ExpandNextChunk();
    ExpandNextChunk();

    transport_->BeginWrite();
    panel_.SetWindow(0, 0, front_.Width() - 1, front_.Height() - 1);

    // From here on the interrupt is in charge.
    busy_.store(true, std::memory_order_release);
    SendNextChunk();
    return true;
}

template <int Bpp>
Color565* ST7789Display<Bpp>::Chunk(int16_t index) const
{
    return chunks_ + (index & 1) * size_t(CHUNK_ROWS) * front_.Width();
}

template <int Bpp>
void ST7789Display<Bpp>::ExpandNextChunk()
{
    if(chunks_ready_ == chunk_count_)
        return;
    const int16_t y    = chunks_ready_ * CHUNK_ROWS;
    const int16_t left = front_.Height() - y;
    ExpandRows(front_,
               front_palette_,
               y,
               left < CHUNK_ROWS ? left : CHUNK_ROWS,
               Chunk(chunks_ready_));
    chunks_ready_++;
}

template <int Bpp>
void ST7789Display<Bpp>::SendNextChunk()
{
    const int16_t   index = chunks_started_++;
    const int16_t   left  = front_.Height() - index * CHUNK_ROWS;
    const int16_t   rows  = left < CHUNK_ROWS ? left : CHUNK_ROWS;
    const Color565* data  = Chunk(index);
    transport_->WriteDataDma(reinterpret_cast<const uint8_t*>(data),
                             size_t(rows) * front_.Width() * sizeof(Color565),
                             OnChunkSent,
                             this);
}

// Runs in an interrupt.
template <int Bpp>
void ST7789Display<Bpp>::OnChunkSent(void* context, bool ok)
{
    auto* self = static_cast<ST7789Display*>(context);
    if(!ok)
    {
        self->failed_ = self->failed_ + 1;
        self->EndFrame();
    }
    else if(self->chunks_started_ == self->chunk_count_)
    {
        self->sent_ = self->sent_ + 1;
        self->EndFrame();
    }
    else
    {
        self->SendNextChunk();
        if(self->IsBusy()) // false if the transfer could not start
            self->ExpandNextChunk();
    }
}

template <int Bpp>
void ST7789Display<Bpp>::EndFrame()
{
    transport_->EndWrite();
    busy_.store(false, std::memory_order_release);
}

template <int Bpp>
bool ST7789Display<Bpp>::WaitUntilIdle()
{
    // Far longer than any frame, so that a hardware fault cannot hang the app.
    constexpr uint32_t TIMEOUT_MS = 2000;
    const uint32_t     start      = daisy::System::GetNow();
    while(IsBusy())
        if(daisy::System::GetNow() - start > TIMEOUT_MS)
            return false;
    return true;
}

template <int Bpp>
bool ST7789Display<Bpp>::FlushBlocking()
{
    if(!WaitUntilIdle())
        return false;
    const uint32_t sent_before = sent_;
    return Flush() && WaitUntilIdle() && sent_ != sent_before;
}

template <int Bpp>
void ST7789Display<Bpp>::SetRotation(Rotation r)
{
    if(transport_ == nullptr || !WaitUntilIdle())
        return;
    panel_.SetRotation(r);
    AttachBackBuffer();
    this->Fill(ColorIndex<Bpp>(0));
}

template <int Bpp>
void ST7789Display<Bpp>::DisplayOn(bool on)
{
    if(transport_ != nullptr && WaitUntilIdle())
        panel_.DisplayOn(on);
}

template class ST7789Display<8>;
template class ST7789Display<4>;
template class ST7789Display<2>;
template class ST7789Display<1>;

} // namespace st7789
