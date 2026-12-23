#include "menu.hpp"

using namespace daisy;
using namespace khaos;

constexpr uint16_t DISP_W = 128; // TODO update to 240
constexpr uint16_t DISP_H = 64; // TODO update to 240


inline uint16_t gx(uint8_t v) {
    return static_cast<uint16_t>((v*(DISP_W-1)+128)>>8); // coord on 8 bits
}
inline uint16_t gy(uint8_t v) {
    const uint16_t p = static_cast<uint16_t>((v*(DISP_H-1)+128)>>8); // coord on 8 bits
    return static_cast<uint16_t>(DISP_H-1-p); // (0,0) is the upper left corner
}

void GraphPage::Draw(const UiCanvasDescriptor &canvas) {
    auto& driver = *static_cast<display::DisplayDriver *>(canvas.handle_);

    std::array<math::vec<2, uint8_t>, GRAPH_SAMPLE_COUNT> points;
    sample_ring->snapshot_locked(points.data(), points.size());

    // TODO: remap to a small window so that there is space left for the text
    for (size_t i = 0; i < points.size() - 1; i++) {
        //driver.DrawLine(points[i].x(), points[i].y(), points[i+1].x(), points[i+1].y(), true);
        driver.DrawLine(gx(points[i].x()), gy(points[i].y()), 
                        gx(points[i+1].x()), gy(points[i+1].y()),
                        true);
    }

    driver.SetCursor(16, 32);
    driver.WriteString("Graph going...", Font_6x8, true);
}

void ModelListMenu::Draw(const UiCanvasDescriptor &canvas) {
    auto driver = static_cast<display::DisplayDriver *>(canvas.handle_);

    const auto win = scroll_window(GetSelectedItemIdx(), menu_items.size());

    // TODO: adapt to 240x240
    constexpr uint8_t FIRST_ROW_Y = 4; // 128x64: rows at y = 4, 14, 24
    for (uint8_t r = 0; r < win.visible; r++) {
        driver->SetCursor(4, FIRST_ROW_Y + r * 10);
        driver->WriteString(menu_items[win.first + r].text, Font_6x8, true);
    }
    // Selection rectangle aligned to the selected row (text is 8 px tall)
    const uint8_t y = FIRST_ROW_Y + win.sel_row * 10;
    driver->DrawRect(1, y - 1, 60, y + 8, true, false);
}

// NOTE: not used yet
void OptionsMenu::Draw(const UiCanvasDescriptor &canvas) {
    auto driver = static_cast<display::DisplayDriver *>(canvas.handle_);

    // TODO: implement drawing
    (void)driver;
}

void ParametersMenu::Draw(UiCanvasDescriptor const &canvas) {
    auto driver = static_cast<display::DisplayDriver *>(canvas.handle_);
    
    // Header in the top-left corner
    driver->SetCursor(4, 4);
    driver->WriteString(isP1 ? "P1" : "P2", Font_6x8, true);

    // Scroll window computed on the ACTIVE item count (1, 2 or 3),
    // not on the array capacity PARAM_ITEM_COUNT.
    const auto win = scroll_window(GetSelectedItemIdx(), active_items);
    constexpr uint8_t FIRST_ROW_Y = 14; // rows at y = 14, 24, 34
    for (uint8_t r = 0; r < win.visible; r++) {
        driver->SetCursor(6, FIRST_ROW_Y + r * 10);
        driver->WriteString(menu_items[win.first + r].text, Font_6x8, true);
    }

    // Selection rectangle aligned to the selected row (was misaligned
    // by 10 px with the old "rect_position * 10 .. +19")
    const uint8_t y = FIRST_ROW_Y + win.sel_row * 10;
    driver->DrawRect(1, y - 1, 60, y + 8, true, false);
}
