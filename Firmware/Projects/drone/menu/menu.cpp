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
static ModelListMenu model_list_menu{nullptr};
static ParametersMenu parameters_menu_P1{nullptr, true};
static ParametersMenu parameters_menu_P2{nullptr, false};

bool khaos::init_ui(UI &ui, UiEventQueue &queue, PatchState &patch,
                    const sample_ring_t &sample_ring, 
                    display::DisplayDriver& display) {
    // ensure this wasn't initialized already
    if (graph_page.patch != nullptr) {
        return false;
    }

    graph_page.patch = &patch;
    graph_page.sample_ring = &sample_ring;

    model_list_menu.patch = &patch;

    parameters_menu_P1.patch = &patch;
    parameters_menu_P2.patch = &patch;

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
        // .cancelBttnId = io::DigitalScale,
        .menuEncoderId = io::ModelSelection,
        .valueEncoderId = io::DigitalScale,
    };

    ui.Init(queue, special_ids, {canvas_descriptor});

    ui.OpenPage(graph_page);
    return true;
}

GraphPage::GraphPage(PatchState *patch, const sample_ring_t *sample_ring)
    : patch(patch)
    , sample_ring(sample_ring)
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
    //TODO: IMPLEMENT model switching (A/D)
    return false;
}

bool GraphPage::OnValueEncoderActivityChanged(bool is_currently_active) {
    //TODO: Implement OptionsMenu
    return false;
}

bool GraphPage::OnValueEncoderTurned(int16_t turns, uint16_t steps_per_revolution) {
    display_scale.Step(turns, false);
    return true;
}

void GraphPage::OnFocusGained() { menu_state = MenuState::NoMenu; }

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
        // P2 and P1 cannot reference the same model parameter
        // TODO: optionally give an info message about this situation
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

OptionsMenu::OptionsMenu() {
    menu_items[0].type = ItemType::valueItem;
    menu_items[0].text = "Prova Opzioni";

    Init(menu_items.data(), menu_items.size(), Orientation::upDownSelectLeftRightModify, false);
}
