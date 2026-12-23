#pragma once
#include <daisy_seed.h>

namespace khaos::display {
    //using DisplayDriver = daisy::OledDisplay<daisy::SSD130x4WireSpi128x64Driver>;
    // Display Dimensions
    constexpr uint16_t DISP_W = 240;
    constexpr uint16_t DISP_H = 240;
    constexpr uint8_t ROW_H = 24; // menu row: font height+margin
    constexpr uint8_t TEXT_X = 8; // left text margin

    class DisplayDriver {
        public:
            bool Init();

            // Interface with daisy::UI
            void Fill(bool on);
            void Update();
            void DrawLine(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, bool on = true);
            void DrawRect(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, bool on = true, bool fill = false);
            void SetCursor(uint16_t x, uint16_t y);
            void WriteString(const char* str, bool on = true);
    };

    daisy::UiCanvasDescriptor& canvas();

    bool init(DisplayDriver& display);
}
