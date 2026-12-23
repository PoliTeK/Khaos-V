#pragma once
#include <cstdint>
#include "st7789/color565.h"
#include "st7789/st7789_transport.h"

namespace st7789
{
enum class Rotation : uint8_t
{
    R0   = 0,
    R90  = 1,
    R180 = 2,
    R270 = 3,
};

/** Controller-level ST7789 driver: init sequence, rotation, address window
 *  and blocking fills. Knows nothing about framebuffers. Applications use
 *  ST7789Display, which builds on it. */
class ST7789Panel
{
  public:
    struct Config
    {
        /** Visible panel size at rotation 0. */
        uint16_t width  = 240;
        uint16_t height = 240;

        /** Where the visible area sits in the controller's 240x320 GRAM.
         *  "start" is used at rotations 0/90, "start2" at 180/270 for rows,
         *  and the reverse pairing for columns (same scheme as Adafruit's
         *  ST7789 library). Use the presets below unless your panel differs. */
        uint16_t col_start  = 0;
        uint16_t col_start2 = 0;
        uint16_t row_start  = 80;
        uint16_t row_start2 = 0;

        Rotation rotation = Rotation::R0;

        /** Most IPS ST7789 panels (Adafruit 4313 included) need inversion on
         *  to show correct colours. */
        bool invert = true;

        /** Set if red and blue come out swapped. */
        bool bgr = false;

        /** 240x240 panels whose glass sits at one end of the GRAM, such as
         *  the Adafruit 4313 (1.3 inch) and 3787 (1.54 inch). */
        static constexpr Config Square240()
        {
            Config c;
            c.width = c.height = 240;
            c.col_start = c.col_start2 = 0;
            c.row_start                = 80;
            c.row_start2               = 0;
            return c;
        }

        /** Panels centred in the GRAM, such as 135x240, 170x320, 172x320,
         *  240x280 and 240x320. */
        static constexpr Config Centered(uint16_t w, uint16_t h)
        {
            Config c;
            c.width      = w;
            c.height     = h;
            c.row_start  = c.row_start2 = static_cast<uint16_t>((320 - h) / 2);
            c.col_start  = static_cast<uint16_t>((240 - w + 1) / 2);
            c.col_start2 = static_cast<uint16_t>((240 - w) / 2);
            return c;
        }
    };

    /** Resets and initialises the panel, then clears it to black. */
    void Init(Transport& transport, const Config& cfg);

    void SetRotation(Rotation r);
    void SetInversion(bool on);
    void DisplayOn(bool on);
    void Sleep(bool on);

    /** Logical size for the current rotation. */
    uint16_t Width() const { return width_; }
    uint16_t Height() const { return height_; }
    Rotation GetRotation() const { return rotation_; }

    /** Sets the GRAM window (logical, inclusive coordinates) and issues
     *  RAMWR. Following WriteData calls fill it left to right, top down. */
    void SetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);

    /** Blocking solid fill of a rectangle, clipped to the screen. */
    void FillRectBlocking(int16_t x, int16_t y, int16_t w, int16_t h, Color565 c);

    /** Blocking solid fill of the whole screen. */
    void FillBlocking(Color565 c) { FillRectBlocking(0, 0, width_, height_, c); }

    Transport* GetTransport() { return transport_; }

  private:
    void Command(uint8_t cmd, const uint8_t* args = nullptr, size_t n = 0);

    static constexpr size_t kLineBufferPixels = 320;

    Transport* transport_ = nullptr;
    Config     cfg_;
    Rotation   rotation_ = Rotation::R0;
    uint16_t   width_    = 0;
    uint16_t   height_   = 0;
    uint16_t   x_start_  = 0;
    uint16_t   y_start_  = 0;
    uint16_t   line_[kLineBufferPixels];
};

} // namespace st7789
