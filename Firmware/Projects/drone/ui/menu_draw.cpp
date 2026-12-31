#include "menu.hpp"
#include "../math/remap.hpp"
#include "palette.hpp"
#include "st7789/font.h"
#include "st7789/st7789_ui.h"
#include "logo.hpp"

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

/// How long the notice about the digipots stays on screen, after the logo
constexpr uint32_t DIGIPOT_NOTICE_TIME = 5000; // ms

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

constexpr ScrollWindow scroll_window(uint8_t idx, size_t n, size_t max_rows) {
    const uint8_t count = static_cast<uint8_t>(n);
    const uint8_t visible = count < max_rows ? count : max_rows;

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

    const ModelInfo &model = MODELS[patch->digital_model];
    driver.DrawString(TEXT_X, 8, model.name, font_small, palette::TEXT);

    // TODO: the rest of the text is only for debug. Show each value only when it is
    // useful, for example while turning its knob
    FixedCapStr<16> text;

    text.Append("DS: ");
    display_scale.AppentToString(text);
    driver.DrawString(TEXT_X, display::HEIGHT - ROW_H, text.Cstr(), font_small, palette::TEXT);

    // Values set with P1 and P2, for the model they control now
    const DigitalPatch &digital = patch->digital[patch->digital_model];
    float value1 = digital.base[digital.p1];
    float value2 = digital.p2 != NO_PARAM ? digital.base[digital.p2] : 0.0f;
    bool has_value2 = digital.p2 != NO_PARAM;

    if (patch->model_type != ModelType::Digital) {
        const AnalogPatch &analog =
            patch->model_type == ModelType::Analog1 ? patch->analog1 : patch->analog2;
        value1 = analog.a;
        value2 = analog.b;
        has_value2 = true;
    }

    text.Clear();
    text.Append("P1: ");
    text.AppendFloat(value1);
    driver.DrawString(TEXT_X + display::WIDTH/2, display::HEIGHT - 2*ROW_H, text.Cstr(), font_small, palette::TEXT);

    if (has_value2) {
        text.Clear();
        text.Append("P2: ");
        text.AppendFloat(value2);
        driver.DrawString(TEXT_X + display::WIDTH/2, display::HEIGHT - ROW_H, text.Cstr(), font_small, palette::TEXT);
    }

    const uint32_t now = System::GetNow();
    const uint32_t resets = engine->reset_count();
    if (resets != seen_resets) {
        seen_resets = resets;
        reset_time = now;
        show_reset = true;
    } else if (now - reset_time >= RESET_MESSAGE_TIME) {
        show_reset = false;
    }

    if (now - start_time >= DIGIPOT_NOTICE_TIME) {
        starting = false;
    }

    // Messages, below the name of the model
    int16_t message_y = 8 + ROW_H;

    if (show_reset) {
        driver.DrawString(TEXT_X, message_y, "Unstable: model reset", font_small, palette::WARNING);
        message_y += ROW_H;
    }

    // In A1 and A2 it always stays, because P1 and P2 have no effect
    if (!digipots_found && (starting || patch->model_type != ModelType::Digital)) {
        driver.DrawString(TEXT_X, message_y, "Digipots not found", font_small, palette::WARNING);
    }
}

/// Draws a list of items from `first_y` down, with a rectangle around the selected one.
/// If they don't all fit on the screen, the list scrolls to keep it visible.
/// Items with a value show it on the right.
static void draw_items(display::DisplayDriver &driver, const AbstractMenu::ItemConfig *items,
                       size_t count, uint8_t selected, int16_t first_y) {
    constexpr int16_t RECT_X = 2;
    constexpr int16_t RECT_W = display::WIDTH - 5;
    constexpr int16_t RECT_H = ROW_H - 2;

    const auto win = scroll_window(selected, count, (display::HEIGHT - first_y) / ROW_H);

    for (uint8_t r = 0; r < win.visible; r++) {
        const auto &item = items[win.first + r];
        const int16_t y = first_y + r * ROW_H;
        driver.DrawString(TEXT_X, y, item.text, font, palette::TEXT);

        if (item.type == AbstractMenu::ItemType::valueItem) {
            FixedCapStr<16> value;
            item.asMappedValueItem.valueToModify->AppentToString(value);
            const int16_t width = value.Size() * font.FontWidth;
            driver.DrawString(display::WIDTH - TEXT_X - width, y, value.Cstr(), font,
                              palette::TEXT);
        }
    }
    driver.DrawRect(RECT_X, first_y + win.sel_row * ROW_H - 2, RECT_W, RECT_H,
                    palette::SELECTION);
}

void ModelListMenu::Draw(const UiCanvasDescriptor &canvas) {
    auto& driver = DisplayFrom<display::BPP>(canvas);

    draw_items(driver, menu_items.data(), menu_items.size(), GetSelectedItemIdx(), 8);
}


void OptionsMenu::Draw(const UiCanvasDescriptor &canvas) {
    auto& driver = DisplayFrom<display::BPP>(canvas);

    driver.DrawString(TEXT_X, 4, "Options", font, palette::TEXT);

    draw_items(driver, menu_items.data(), menu_items.size(), GetSelectedItemIdx(), 32);
}

void ParametersMenu::Draw(UiCanvasDescriptor const &canvas) {
    auto& driver = DisplayFrom<display::BPP>(canvas);

    // Header in the top-left corner
    driver.DrawString(TEXT_X, 4, isP1 ? "P1" : "P2", font, palette::TEXT);

    if (!isP1) {
        // This parameter can't be selected here
        const uint8_t taken = patch->digital[patch->digital_model].p1;

        FixedCapStr<24> text;
        text.Append("P1 controls ");
        text.Append(MODELS[patch->digital_model].params[taken].name);
        driver.DrawString(TEXT_X + display::WIDTH/4, 8, text.Cstr(), font_small, palette::TEXT);
    }

    // `active_items` and not the array capacity ITEM_COUNT
    draw_items(driver, menu_items.data(), active_items, GetSelectedItemIdx(), 32);
}


void LogoPage::Draw(const UiCanvasDescriptor &canvas) {
    auto& driver = DisplayFrom<display::BPP>(canvas);

    const int16_t LOGO_X = (display::WIDTH - LOGO.width)/2;
    const int16_t LOGO_Y = display::HEIGHT/3; // 80

    // The logo is 200x85, so it goes from y=80 to y=164
    const int16_t MARGIN_Y = 20;
    const int16_t SUBTITLE_Y = LOGO_Y + LOGO.height + MARGIN_Y;

    driver.DrawBitmap(LOGO_X, LOGO_Y, LOGO, {
        palette::BACKGROUND, palette::LOGO, palette::LOGO + 1, palette::LOGO + 2
    });

    Rectangle subtitle_rect{ LOGO_X, SUBTITLE_Y, LOGO.width, font.FontHeight };

    driver.DrawStringAligned("Khaos-V", font, subtitle_rect, daisy::Alignment::centered, palette::TEXT);

    // Draw help text if the logo page was opened without a timer
    if (duration_ms == 0) {
        const int16_t HELP_Y = display::HEIGHT - 4 - font_small.FontHeight;
        driver.DrawString(4, HELP_Y, "Press anything to quit", font_small, palette::TEXT);
    } else if (System::GetNow() - open_time_ms_ >= duration_ms) {
        // After drawing, otherwise the last frame would be empty
        Close();
    }
}
