#include "menu.hpp"
#include "../math/remap.hpp"
#include "palette.hpp"
#include "st7789/font.h"
#include "st7789/st7789_ui.h"

#include <util/oled_fonts.h>

#include <algorithm>

using namespace daisy;
using namespace khaos;
using namespace st7789;
using namespace math;

static FontDef font = Font_11x18;
static FontDef font_small = Font_7x10;

constexpr uint16_t ROW_H = 24; // menu row: font height+margin
constexpr uint16_t TEXT_X = 8; // left text margin

constexpr size_t SAMPLES_PER_SHADE = GRAPH_SAMPLE_COUNT / palette::GRAPH_SHADES;
static_assert(GRAPH_SAMPLE_COUNT % palette::GRAPH_SHADES == 0);

/// How long the message about a model reset stays on screen
constexpr uint32_t RESET_MESSAGE_TIME = 2000; // ms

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
    auto& driver = DisplayFrom<display::BPP>(canvas);

    // Samples of the previous model are left out
    const size_t count = std::min<size_t>(engine->trace_length(), GRAPH_SAMPLE_COUNT);

    std::array<vec2f, GRAPH_SAMPLE_COUNT> points; // from the oldest to the newest
    engine->samples().snapshot_locked(points.data(), count);

    // TODO: remap to a small window so that there is space left for the text
    // Samples are already in [-1, 1]: this is only a zoom
    auto scale = display_scale.Get();
    vec2f offset = {};

    // The newest part is drawn last, so that it covers the older ones
    for (size_t i = 0; i + 1 < count; i++) {
        const auto point1 = map_to_screen(points[i], offset, scale);
        const auto point2 = map_to_screen(points[i+1], offset, scale);

        // By age and not by position, so that a new trace starts bright
        const size_t age = (count - 2 - i) / SAMPLES_PER_SHADE;
        const ColorIndex color = palette::GRAPH + palette::GRAPH_SHADES - 1 - age;

        driver.DrawLine(point1.x(), point1.y(), point2.x(), point2.y(), color);
    }

    FixedCapStr<16> text;

    text.Append("DS: ");
    display_scale.AppentToString(text);
    driver.DrawString(TEXT_X, display::HEIGHT - ROW_H, text.Cstr(), font_small, palette::TEXT);

    const ModelInfo &model = MODELS[patch->digital_model];
    const DigitalPatch &digital = patch->digital[patch->digital_model];

    text.Clear();
    text.Append("P1: ");
    text.AppendFloat(digital.base[digital.p1]);
    driver.DrawString(TEXT_X + display::WIDTH/2, display::HEIGHT - 2*ROW_H, text.Cstr(), font_small, palette::TEXT);

    if (digital.p2 != NO_PARAM) {
        text.Clear();
        text.Append("P2: ");
        text.AppendFloat(digital.base[digital.p2]);
        driver.DrawString(TEXT_X + display::WIDTH/2, display::HEIGHT - ROW_H, text.Cstr(), font_small, palette::TEXT);
    }

    driver.DrawString(TEXT_X + display::WIDTH/2, 2*ROW_H, model.name, font_small, palette::TEXT);

    const uint32_t now = System::GetNow();
    const uint32_t resets = engine->reset_count();
    if (resets != seen_resets) {
        seen_resets = resets;
        reset_time = now;
        show_reset = true;
    } else if (now - reset_time >= RESET_MESSAGE_TIME) {
        show_reset = false;
    }

    if (show_reset) {
        driver.DrawString(TEXT_X, 8, "Unstable: model reset", font_small, palette::WARNING);
    }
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
                    RECT_W, RECT_H, palette::SELECTION);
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
    // not on the array capacity ITEM_COUNT.
    const auto win = scroll_window(GetSelectedItemIdx(), active_items, ITEM_COUNT);
    for (uint8_t r = 0; r < win.visible; r++) {
        driver.DrawString(TEXT_X, FIRST_ROW_Y + r * ROW_H,
            menu_items[win.first + r].text, font, palette::TEXT);
    }

    // Selection rectangle aligned to the selected row
    driver.DrawRect(RECT_X, FIRST_ROW_Y + win.sel_row * ROW_H - 2,
                    RECT_W, RECT_H, palette::SELECTION);
}
