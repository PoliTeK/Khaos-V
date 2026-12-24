#include "menu.hpp"
#include "st7789/st7789_ui.h"

using namespace daisy;
using namespace khaos;
using namespace st7789;

//TODO: parametrize COLOR for OptionsMenu instead of "pal::WHITE"
//TODO: choose bigger font

namespace {
    inline uint16_t gx(uint8_t v) {
        return static_cast<uint16_t>((static_cast<uint32_t>(v) * (display::WIDTH - 1) + 128) >> 8); // coord on 8 bits
    }
    inline uint16_t gy(uint8_t v) {
        const uint16_t p = static_cast<uint16_t>((static_cast<uint32_t>(v) * (display::HEIGHT - 1) + 128) >> 8); // coord on 8 bits
        return static_cast<uint16_t>(display::HEIGHT - 1 - p); 
    }
}

void GraphPage::Draw(const UiCanvasDescriptor &canvas) {
    auto& driver = st7789::DisplayFrom<display::BPP>(canvas);

    std::array<math::vec<2, uint8_t>, GRAPH_SAMPLE_COUNT> points; //not static because it's small
    sample_ring->snapshot_locked(points.data(), points.size());

    // TODO: remap to a small window so that there is space left for the text
    for (size_t i = 0; i < points.size() - 1; i++) {
        driver.DrawLine(gx(points[i].x()), gy(points[i].y()), 
                        gx(points[i+1].x()), gy(points[i+1].y()),
                        pal::WHITE);
    }

    driver.DrawString(display::TEXT_X, display::HEIGHT - display::ROW_H,
                    "Graph going...", Font_7x10, pal::WHITE);
}

void ModelListMenu::Draw(const UiCanvasDescriptor &canvas) {
    auto& driver = st7789::DisplayFrom<display::BPP>(canvas);

    const auto win = scroll_window(GetSelectedItemIdx(), menu_items.size());

    //TODO: test/verify these values
    constexpr int16_t RECT_X    = 2;
    constexpr int16_t RECT_W    = display::WIDTH - 5;
    constexpr int16_t RECT_H    = display::ROW_H - 2;  
    constexpr int16_t FIRST_ROW_Y = 8;

    for (uint8_t r = 0; r < win.visible; r++) {
        driver.DrawString(display::TEXT_X, FIRST_ROW_Y + r * display::ROW_H,
                        menu_items[win.first + r].text, Font_7x10, pal::WHITE);
    }
    // Selection rectangle aligned to the selected row
    driver.DrawRect(RECT_X, FIRST_ROW_Y + win.sel_row * display::ROW_H - 2,
                    RECT_W, RECT_H, pal::WHITE);
    }


// NOTE: not used yet
void OptionsMenu::Draw(const UiCanvasDescriptor &canvas) {
    auto& driver = st7789::DisplayFrom<display::BPP>(canvas);

    // TODO: implement drawing
    (void)driver;
}

void ParametersMenu::Draw(UiCanvasDescriptor const &canvas) {
    auto& driver = st7789::DisplayFrom<display::BPP>(canvas);
    
    // Header in the top-left corner
    driver.DrawString(display::TEXT_X, 4, isP1 ? "P1" : "P2", Font_7x10, pal::WHITE);

    //TODO: test/verify these values
    constexpr int16_t RECT_X      = 2;
    constexpr int16_t RECT_W      = display::WIDTH - 5;
    constexpr int16_t RECT_H      = display::ROW_H - 2;
    constexpr int16_t FIRST_ROW_Y = 32;

    // Scroll window computed on the ACTIVE item count (1, 2 or 3),
    // not on the array capacity PARAM_ITEM_COUNT.
    const auto win = scroll_window(GetSelectedItemIdx(), active_items);
    for (uint8_t r = 0; r < win.visible; r++) {
        driver.DrawString(display::TEXT_X, FIRST_ROW_Y + r * display::ROW_H,
            menu_items[win.first + r].text, Font_7x10, pal::WHITE);
    }

    // Selection rectangle aligned to the selected row
    driver.DrawRect(RECT_X, FIRST_ROW_Y + win.sel_row * display::ROW_H - 2,
                    RECT_W, RECT_H, pal::WHITE);
}