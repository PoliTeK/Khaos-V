#include "menu.hpp"
#include "../io/inputs.hpp"
#include "../io/display/display.hpp"
#include "palette.hpp"
#include "st7789/st7789_ui.h"

using namespace daisy;
using namespace khaos;
using namespace st7789;

static UiCanvasDescriptor canvas_descriptor{};

static GraphPage graph_page{nullptr, nullptr};
static LogoPage logo_page;
static ModelListMenu model_list_menu{nullptr};
static ParametersMenu parameters_menu_P1{nullptr, true};
static ParametersMenu parameters_menu_P2{nullptr, false};
static OptionsMenu options_menu{nullptr};

bool khaos::init_ui(UI &ui, UiEventQueue &queue, PatchState &patch,
                    const Engine &engine,
                    display::DisplayDriver& display, bool digipots_found) {
    // ensure this wasn't initialized already
    if (graph_page.patch != nullptr) {
        return false;
    }

    graph_page.patch = &patch;
    graph_page.engine = &engine;
    graph_page.digipots_found = digipots_found;

    model_list_menu.patch = &patch;

    parameters_menu_P1.patch = &patch;
    parameters_menu_P2.patch = &patch;

    options_menu.patch = &patch;

    display.GetPalette() = palette::get_palette();

    // The display timer sets the refresh rate (see DISPLAY_REFRESH_RATE), so the
    // canvas must not add its own minimum time between frames.
    canvas_descriptor = st7789::MakeUiCanvas(display, 0, 0);

    // okBttnId and cancelBttnId are unused because we use the
    // encoder swithces instead of buttons, generating
    // EncoderActivityChanged events, which are not used by
    // AbstractMenu directly.
    UI::SpecialControlIds special_ids{
        // .okBttnId = io::ModelSelection,
        // .cancelBttnId = io::DisplayScale,
        .menuEncoderId = io::ModelSelection,
        .valueEncoderId = io::DisplayScale,
    };

    ui.Init(queue, special_ids, {canvas_descriptor});

    ui.OpenPage(graph_page);
    ui.OpenPage(logo_page);
    return true;
}

GraphPage::GraphPage(PatchState *patch, const Engine *engine)
    : patch(patch)
    , engine(engine)
 {}

GraphPage::MenuState GraphPage::get_menu_state() { return menu_state; }

bool GraphPage::OnMenuEncoderActivityChanged(bool is_currently_active) {
    if (is_currently_active) {
        menu_state = MenuState::ShowingModelList;
        GetParentUI()->OpenPage(model_list_menu);
        return true;
    }
    return false;
}

bool GraphPage::OnMenuEncoderTurned(int16_t turns, uint16_t stepsPerRevolution) {
    patch->switch_type(turns);
    return true;
}

bool GraphPage::OnValueEncoderActivityChanged(bool is_currently_active) {
    if (is_currently_active) {
        menu_state = MenuState::ShowingOptions;
        GetParentUI()->OpenPage(options_menu);
        return true;
    }
    return false;
}

bool GraphPage::OnValueEncoderTurned(int16_t turns, uint16_t steps_per_revolution) {
    display_scale.Step(turns, false);
    return true;
}

void GraphPage::OnFocusGained() {
    menu_state = MenuState::NoMenu;

    // Not in OnShow(): that is called before the logo covers this page.
    // It has no effect once `starting` is false.
    start_time = System::GetNow();
}

ModelListMenu::ModelListMenu(PatchState *patch) : patch(patch) {
    for (size_t i = 0; i < NUM_MODELS; i++) {
        menu_items[i].text = MODELS[i].name;
        menu_items[i].type = daisy::AbstractMenu::ItemType::openUiPageItem;
        menu_items[i].asOpenUiPageItem.pageToOpen = &parameters_menu_P1;
    }

    Init(menu_items.data(), menu_items.size(), Orientation::upDownSelectLeftRightModify, false);
}

void ModelListMenu::OnShow() {
    AbstractMenu::OnShow();
    SelectItem(patch->digital_model);
}

bool ModelListMenu::OnMenuEncoderActivityChanged(bool is_currently_active) {
    if (is_currently_active && patch) {
        patch->model_type = ModelType::Digital;
        patch->digital_model = GetSelectedItemIdx();

        // Call proper item function: AbstractMenu already implements the correct
        // functionality for us, so we manually invoke OnOkayButton
        static_cast<AbstractMenu*>(this)->OnOkayButton(1, false);

        // close AFTER we opened the parameter menu, otherwise
        // the previous call won't see the parent ui
        Close();

        return true;
    }

    // don't propagate events to previous pages
    return true;
}

bool ModelListMenu::OnValueEncoderActivityChanged(bool is_currently_active) {
    if(is_currently_active) {
        Close();
    }
    return true;
}

void param_select(void *context);

ParametersMenu::ParametersMenu(PatchState *patch, bool isP1)
    : patch(patch), isP1(isP1) {}

void param_select(void *context) {
    auto &menu = *static_cast<ParametersMenu*>(context);
    auto &ui = *menu.GetParentUI();
    auto &patch = *menu.GetPatch();

    const Knob knob = menu.IsP1() ? Knob::P1 : Knob::P2;

    if (!patch.assign_param(knob, menu.GetSelectedItemIdx())) {
        // P2 and P1 cannot reference the same model parameter.
        // The page of P2 shows which one is taken.
        return;
    }

    // With only one parameter there is nothing left for P2
    if (menu.IsP1() && MODELS[patch.digital_model].num_params > 1) {
        ui.OpenPage(parameters_menu_P2);
    }

    ui.ClosePage(menu);
}

bool ParametersMenu::IsP1() const {
    return isP1;
}

PatchState *ParametersMenu::GetPatch() {
    return patch;
}

void ParametersMenu::OnShow() {
    const ModelInfo &model = MODELS[patch->digital_model];
    active_items = model.num_params;

    for (size_t i = 0; i < model.num_params; i++) {
        menu_items[i].text = model.params[i].name;
        menu_items[i].type = AbstractMenu::ItemType::callbackFunctionItem;
        menu_items[i].asCallbackFunctionItem.callbackFunction = param_select;
        menu_items[i].asCallbackFunctionItem.context = this;
    }

    Init(menu_items.data(), active_items,
            Orientation::upDownSelectLeftRightModify, true);

    // Start from the parameter in use, so that clicking through keeps it
    const DigitalPatch &digital = patch->digital[patch->digital_model];
    SelectItem(isP1 ? digital.p1 : digital.p2);
}

bool GraphPage::OnEncoderTurned(uint16_t encoderID, int16_t turns, uint16_t stepsPerRevolution) {
    if (encoderID == io::Parameter1) {
        patch->turn_knob(Knob::P1, turns);
        return true;
    } else if (encoderID == io::Parameter2) {
        patch->turn_knob(Knob::P2, turns);
        return true;
    }
    return false;
}

bool ParametersMenu::OnMenuEncoderActivityChanged(bool is_currently_active) {
    if (is_currently_active && patch) {
        static_cast<AbstractMenu*>(this)->OnOkayButton(1, false);
    }
    return true;
}

bool ParametersMenu::OnValueEncoderActivityChanged(bool is_currently_active) {
    if(is_currently_active) {
        Close();
    }
    return true;
}

OptionsMenu::OptionsMenu(PatchState *patch) : patch(patch) {}

void OptionsMenu::OnShow() {
    // Each model has its own
    menu_items[0].text = "Model speed";
    menu_items[0].type = AbstractMenu::ItemType::valueItem;
    menu_items[0].asMappedValueItem.valueToModify = &patch->digital[patch->digital_model].speed;

    menu_items[1].text = "Backlight";
    menu_items[1].type = AbstractMenu::ItemType::valueItem;
    menu_items[1].asMappedValueItem.valueToModify = &patch->backlight;

    menu_items[2].text = "Show credits";
    menu_items[2].type = AbstractMenu::ItemType::openUiPageItem;
    menu_items[2].asOpenUiPageItem.pageToOpen = &logo_page;

    // From here, the logo page stays until a button is pressed
    logo_page.duration_ms = 0;

    // MS selects an option and DS changes its value, so there is no need to "enter" it
    Init(menu_items.data(), menu_items.size(), Orientation::upDownSelectLeftRightModify, false);
}

bool OptionsMenu::OnMenuEncoderActivityChanged(bool is_currently_active) {
    if (is_currently_active) {
        // Opens the selected page. It does nothing on the options with a value
        OnOkayButton(1, false);
    }
    // don't propagate events to previous pages
    return true;
}

bool OptionsMenu::OnValueEncoderActivityChanged(bool is_currently_active) {
    if (is_currently_active) {
        Close();
    }
    return true;
}

void LogoPage::OnShow() { open_time_ms_ = System::GetNow(); }

// OnUserInteraction() can't be used for this: it is also called for the event
// that opened the page, and when a button is released
bool LogoPage::on_button(bool is_pressed) {
    if (is_pressed && duration_ms == 0) {
        Close();
    }
    return true;
}

bool LogoPage::OnMenuEncoderActivityChanged(bool is_currently_active) {
    return on_button(is_currently_active);
}

bool LogoPage::OnValueEncoderActivityChanged(bool is_currently_active) {
    return on_button(is_currently_active);
}

bool LogoPage::OnEncoderActivityChanged(uint16_t encoderID, bool is_currently_active) {
    return on_button(is_currently_active);
}
