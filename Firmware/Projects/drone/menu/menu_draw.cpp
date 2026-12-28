#include "menu.hpp"
#include "../math/remap.hpp"
#include "palette.hpp"
#include "st7789/font.h"
#include "st7789/st7789_ui.h"

#include <util/oled_fonts.h>

using namespace daisy;
using namespace khaos;
using namespace st7789;
using namespace math;

static FontDef font = Font_11x18;
static FontDef font_small = Font_7x10;

constexpr uint16_t ROW_H = 24; // menu row: font height+margin
constexpr uint16_t TEXT_X = 8; // left text margin

// Map normalized coordinates (x, y in [-1, 1]) to screen coordinates
// (x in [0, WIDTH-1] and y [0, HEIGHT-1]), flipping y as well.
inline math::vec<2, int16_t> map_to_screen(vec2f nc, vec2f offset = {}, float scale = 1.0f) {
    math::vec<2, int16_t> result;
    nc = (nc + offset) * scale;

    result.x() = map_to_integer<int16_t>(nc.x(), 0, display::WIDTH - 1);
    result.y() = map_to_integer<int16_t>(nc.y(), display::HEIGHT - 1, 0);

    return result;
}

struct ScrollWindow {
    uint8_t first; // first item index
    uint8_t sel_row; // selected row
    uint8_t visible; // number of visible rows
};

constexpr ScrollWindow scroll_window(uint8_t idx, size_t n, size_t item_count) {
    const uint8_t count = static_cast<uint8_t>(n);
    const uint8_t visible = count < item_count ? count : item_count;

    uint8_t centered = visible > 0 ? static_cast<uint8_t>(idx-(visible-1)) : 0;
    if (idx < visible-1 || visible == 0) {
        centered = 0;
    }
    const uint8_t max_first = static_cast<uint8_t>(count - visible);
    const uint8_t first = centered > max_first ? max_first : centered;

    return{first, static_cast<uint8_t>(idx-first), visible};
}

void GraphPage::Draw(const UiCanvasDescriptor &canvas) {
    constexpr float DEFAULT_SCALING = 1/1024.f;
    auto& driver = DisplayFrom<display::BPP>(canvas);

    std::array<vec2f, GRAPH_SAMPLE_COUNT> points; //not static because it's small
    sample_ring->snapshot_locked(points.data(), points.size());

    // TODO: remap to a small window so that there is space left for the text
    auto scale = display_scale.Get() * DEFAULT_SCALING;
    vec2f offset = {};

    auto point1 = map_to_screen(points[0], offset, scale);

    for (size_t i = 0; i < points.size() - 1; i++) {
        auto point2 = map_to_screen(points[i+1], offset, scale);

        driver.DrawLine(point1.x(), point1.y(), point2.x(), point2.y(),
                        palette::TEXT);

        // prepare for the next cycle
        point1 = point2;
    }

    std::array<char, 16> text_buf;
    FixedCapStrBase<char> text{text_buf.data(), text_buf.size()};
    
    text.Append("DS: ");
    display_scale.AppentToString(text);
    driver.DrawString(TEXT_X, display::HEIGHT - ROW_H, text.Cstr(), font_small, palette::TEXT);

    auto val = select_value(model_data, model_data->p1);
    text.Clear();
    text.Append("P1: ");
    text.AppendFloat(val->Get());
    driver.DrawString(TEXT_X + display::WIDTH/2, display::HEIGHT - 2*ROW_H, text.Cstr(), font_small, palette::TEXT);

    val = select_value(model_data, model_data->p2);
    text.Clear();
    text.Append("P2: ");
    text.AppendFloat(val->Get());
    driver.DrawString(TEXT_X + display::WIDTH/2, display::HEIGHT - ROW_H, text.Cstr(), font_small, palette::TEXT);

    text.Clear();
    switch (model_data->selected_digital_model) {
        case DigitalModelId::Rossler:
            text.Append("Rossler");
            break;
        case DigitalModelId::Halvorsen:
            text.Append("Halvorsen");
            break;
        case DigitalModelId::Sprott:
            text.Append("Sprott");
            break;
        default:
            text.Append("No model");
            break;
    }
    driver.DrawString(TEXT_X + display::WIDTH/2, 2*ROW_H, text.Cstr(), font_small, palette::TEXT);
}

void ModelListMenu::Draw(const UiCanvasDescriptor &canvas) {
    auto& driver = DisplayFrom<display::BPP>(canvas);

    const auto win = scroll_window(GetSelectedItemIdx(), menu_items.size(), ITEM_COUNT);

    //TODO: test/verify these values
    constexpr uint16_t RECT_X    = 2;
    constexpr uint16_t RECT_W    = display::WIDTH - 5;
    constexpr uint16_t RECT_H    = ROW_H - 2;  
    constexpr uint16_t FIRST_ROW_Y = 8;

    for (uint16_t r = 0; r < win.visible; r++) {
        driver.DrawString(TEXT_X, FIRST_ROW_Y + r * ROW_H,
                        menu_items[win.first + r].text, font, palette::TEXT);
    }
    // Selection rectangle aligned to the selected row
    driver.DrawRect(RECT_X, FIRST_ROW_Y + win.sel_row * ROW_H - 2,
                    RECT_W, RECT_H, palette::TEXT);
    }


// NOTE: not used yet
void OptionsMenu::Draw(const UiCanvasDescriptor &canvas) {
    auto& driver = DisplayFrom<display::BPP>(canvas);

    // TODO: implement drawing
    (void)driver;
}

void ParametersMenu::Draw(UiCanvasDescriptor const &canvas) {
    auto& driver = DisplayFrom<display::BPP>(canvas);
    
    // Header in the top-left corner
    driver.DrawString(TEXT_X, 4, isP1 ? "P1" : "P2", font, palette::TEXT);

    //TODO: test/verify these values
    constexpr int16_t RECT_X      = 2;
    constexpr int16_t RECT_W      = display::WIDTH - 5;
    constexpr int16_t RECT_H      = ROW_H - 2;
    constexpr int16_t FIRST_ROW_Y = 32;

    // Scroll window computed on the ACTIVE item count (1, 2 or 3),
    // not on the array capacity PARAM_ITEM_COUNT.
    const auto win = scroll_window(GetSelectedItemIdx(), active_items, ITEM_COUNT);
    for (uint8_t r = 0; r < win.visible; r++) {
        driver.DrawString(TEXT_X, FIRST_ROW_Y + r * ROW_H,
            menu_items[win.first + r].text, font, palette::TEXT);
    }

    // Selection rectangle aligned to the selected row
    driver.DrawRect(RECT_X, FIRST_ROW_Y + win.sel_row * ROW_H - 2,
                    RECT_W, RECT_H, palette::TEXT);
}
