#include "menu.hpp"
#include "../io/inputs.hpp"
#include "../io/display/display.hpp"
#include "st7789/st7789_ui.h"

using namespace daisy;
using namespace khaos;
using namespace st7789;

static UiCanvasDescriptor canvas_descriptor{};

static GraphPage graph_page{nullptr, nullptr};
static ModelListMenu model_list_menu{nullptr};
static ParametersMenu parameters_menu_P1{nullptr, true};
static ParametersMenu parameters_menu_P2{nullptr, false};

bool khaos::init_ui(UI &ui, UiEventQueue &queue, ModelData &data,
                    const sample_ring_t &sample_ring, 
                    display::DisplayDriver& display) {
    // ensure this wasn't initialized already
    if (graph_page.model_data != nullptr) {
        return false;
    }

    graph_page.model_data = &data;
    graph_page.sample_ring = &sample_ring;

    model_list_menu.model_data = &data;

    parameters_menu_P1.model_data = &data;
    parameters_menu_P2.model_data = &data;

    canvas_descriptor = st7789::MakeUiCanvas(display);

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

GraphPage::GraphPage(ModelData *data_ref, const sample_ring_t *sample_ring)
    : model_data(data_ref)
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

ModelListMenu::ModelListMenu(ModelData *model_data) : model_data(model_data) {
    // Place your chaotic models here
    menu_items[0].text = "Rossler";
    menu_items[0].type = daisy::AbstractMenu::ItemType::openUiPageItem;
    menu_items[0].asOpenUiPageItem.pageToOpen = &parameters_menu_P1;

    menu_items[1].text = "Halvorsen";
    menu_items[1].type = daisy::AbstractMenu::ItemType::openUiPageItem;
    menu_items[1].asOpenUiPageItem.pageToOpen = &parameters_menu_P1;

    menu_items[2].text = "Sprott";
    menu_items[2].type = daisy::AbstractMenu::ItemType::openUiPageItem;
    menu_items[2].asOpenUiPageItem.pageToOpen = &parameters_menu_P1;

    Init(menu_items.data(), menu_items.size(), Orientation::upDownSelectLeftRightModify, false);
}

bool ModelListMenu::OnMenuEncoderActivityChanged(bool is_currently_active) {
    // TODO: select digital model under cursor

    if (is_currently_active && model_data) {
        auto selected_idx = GetSelectedItemIdx();

        model_data->selected_model_type = ModelType::Digital;

        switch (selected_idx) {
        case 0: {
            model_data->selected_digital_model = DigitalModelId::Rossler;
            break;
        }
        case 1: {
            model_data->selected_digital_model = DigitalModelId::Halvorsen;
            break;
        }
        case 2: {
            model_data->selected_digital_model = DigitalModelId::Sprott;
            break;
        }
        default:
            break;
        }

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

ParametersMenu::ParametersMenu(ModelData *model_data, bool isP1)
    : model_data(model_data), isP1(isP1) {
    // TODO: Define value_items array
}

void param_select(void *context) {
    auto &menu= *static_cast<ParametersMenu*>(context);
    auto &ui = *menu.GetParentUI();

    auto selected = menu.GetSelectedItemIdx();

    if(menu.IsConfirmItem(selected)) {
        if (menu.IsP1()) {
            ui.OpenPage(parameters_menu_P2);
        }
        ui.ClosePage(menu);
        return;
    }

    if (menu.IsP1()) {
        menu.GetModelData()->p1 = selected;
        ui.OpenPage(parameters_menu_P2);
    } else {
        if (menu.GetModelData()->p1 == selected) {
            // TODO: optionally give an info message about this situation
            return;
        }
        menu.GetModelData()->p2 = selected;
    }

    ui.ClosePage(menu);
}

bool ParametersMenu::IsP1() const {
    return isP1;
}

ModelData *ParametersMenu::GetModelData() {
    return model_data;
}

void ParametersMenu::OnShow() {
    // Initialize with the maximum number of parameters
    // Rember that PARAM_ITEM_COUNT (set in param_ranges.hpp)
    // sets the maximum value!

    // TODO: move value_items array inside ModelData
    switch (model_data->selected_digital_model) {
        case DigitalModelId::Rossler: {
            param_count = 3;
            break;
        }
        case DigitalModelId::Halvorsen: {
            param_count = 1;
            break;
        }
        case DigitalModelId::Sprott: {
            param_count = 2;
            break;
        }
        default: {
            param_count = 0;
            break;
        }
    }

    menu_items[0].text = "a";
    menu_items[1].text = "b";
    menu_items[2].text = "c";

    const uint8_t taken = model_data->p1;
    if (taken < param_count) {
        menu_items[taken].text = "-";
    }


    for (auto & menu_item : menu_items) {
        menu_item.type = AbstractMenu::ItemType::callbackFunctionItem;
        menu_item.asCallbackFunctionItem.callbackFunction = param_select;
        menu_item.asCallbackFunctionItem.context = this;
    }

    // "Confirm" button item
    menu_items[param_count].text = "Confirm";
    menu_items[param_count].type = AbstractMenu::ItemType::callbackFunctionItem;
    menu_items[param_count].asCallbackFunctionItem.callbackFunction = param_select;
    menu_items[param_count].asCallbackFunctionItem.context = this;
    
    // Track the active count for Draw() (libDaisy hides num_items_)
    active_items = static_cast<uint8_t>(param_count + 1);
    
    Init(menu_items.data(), active_items,
            Orientation::upDownSelectLeftRightModify, true);

}

param_t *khaos::select_value(ModelData *data, uint8_t index) {
    switch (data->selected_digital_model) {
        case khaos::DigitalModelId::Rossler: {
            switch (index) {
                case 0: return &data->rossler.user_a;
                case 1: return &data->rossler.user_b;
                case 2: return &data->rossler.user_c;
                default: return &data->rossler.user_a;
            }
        }

        case khaos::DigitalModelId::Halvorsen:
            return &data->halvorsen.user_a;

        case khaos::DigitalModelId::Sprott:
            switch (index) {
                case 0: return &data->sprott.user_a;
                case 1: return &data->sprott.user_b;
                default: return &data->sprott.user_a;
            }

        default: return &data->rossler.user_a;
    }
}

bool GraphPage::OnEncoderTurned(uint16_t encoderID, int16_t turns, uint16_t stepsPerRevolution) {
    if (encoderID == io::Parameter1) {
        auto param = select_value(model_data, model_data->p1);
        param->Step(turns, true);
        return true;
    } else if (encoderID == io::Parameter2) {
        auto param = select_value(model_data, model_data->p2);
        param->Step(turns, true);
        return true;
    }
    return false;
}

bool ParametersMenu::IsConfirmItem(int16_t idx) const {
    return idx >= static_cast<int16_t>(param_count);
}

bool ParametersMenu::OnMenuEncoderActivityChanged(bool is_currently_active) {
    if (is_currently_active && model_data) {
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
