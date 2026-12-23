#include "menu.hpp"
#include "../display/display.hpp"
#include "../io/inputs.hpp"

#include <cstring>

using namespace daisy;
using namespace khaos;

// TODO: Initialize with proper display driver
static UiCanvasDescriptor canvas_descriptor{};

static GraphPage graph_page{nullptr, nullptr};
static ModelListMenu model_list_menu{nullptr};
static ParametersMenu parameters_menu_P1{nullptr, true};
static ParametersMenu parameters_menu_P2{nullptr, false};

// clear = Fill(false)
static void clear_canvas(const UiCanvasDescriptor& canvas) {
    static_cast<display::DisplayDriver*>(canvas.handle_)->Fill(false);
}
//  flush = Update()
static void flush_canvas(const UiCanvasDescriptor& canvas) {
    static_cast<display::DisplayDriver*>(canvas.handle_)->Update();
}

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

    canvas_descriptor.id_ = 0;
    canvas_descriptor.handle_ = &display;
    canvas_descriptor.updateRateMs_ = 1000u/DISPLAY_REFRESH_RATE; // circa 66 ms (15 Hz), da verificare
    canvas_descriptor.clearFunction_ = clear_canvas;
    canvas_descriptor.flushFunction_ = flush_canvas;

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

bool GraphPage::OnEncoderActivityChanged(uint16_t encoder_id, bool is_currently_active) {
    return false;
}

void GraphPage::OnFocusGained() { menu_state = MenuState::NoMenu; }

ModelListMenu::ModelListMenu(ModelData *model_data) : model_data(model_data) {
    // TODO: fare attenzione che ITEM_COUNT sia corretto...
    constexpr size_t ITEM_COUNT = 3;
    std::array<daisy::AbstractMenu::ItemConfig, ITEM_COUNT> menu_items;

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

bool ModelListMenu::OnEncoderActivityChanged(uint16_t encoder_id, bool is_currently_active) {
    if (encoder_id == io::ModelSelection) {
        // TODO: select digital model under cursor
        // auto idx = GetSelectedItemIdx();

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
    } else if (encoder_id == io::DigitalScale) {
        if (is_currently_active) {
            Close();
            return true;
        }
    }

    // don't propagate events to previous pages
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

    if (menu.IsP1()) {
        menu.GetModelData()->p1 = selected;
        ui.OpenPage(parameters_menu_P2);
    } else {
        // TODO: optionally give an info message about this situation
        if (menu.GetModelData()->p1 == selected)
            return;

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
    menu_items[0].text = "a";
    menu_items[1].text = "b";
    menu_items[2].text = "c";

    if (isP1) {
        auto p1 = model_data->p1;
        menu_items[p1].text = "-";
    }

    for (auto & menu_item : menu_items) {
        menu_item.type = AbstractMenu::ItemType::callbackFunctionItem;
        menu_item.asCallbackFunctionItem.callbackFunction = param_select;
        menu_item.asCallbackFunctionItem.context = this;
    }

    size_t actual_size;

    // TODO: move value_items array inside ModelData
    switch (model_data->selected_digital_model) {
        case DigitalModelId::Rossler: {
            actual_size = 3;
            break;
        }
        case DigitalModelId::Halvorsen: {
            actual_size = 1;
            break;
        }
        case DigitalModelId::Sprott: {
            actual_size = 2;
            break;
        }
        default: {
            actual_size = 0;
            break;
        }
    }

    Init(menu_items.data(), actual_size,
            Orientation::upDownSelectLeftRightModify, true);

    // Track the active count for Draw() (libDaisy hides num_items_)
    active_items = static_cast<uint8_t>(actual_size);
}

bool ParametersMenu::OnEncoderActivityChanged(uint16_t encoder_id, bool is_currently_active) {
    // TODO: implement back/confirm
    return false;
}

param_t *select_value(ModelData *data, uint8_t index) {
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

bool ParametersMenu::OnEncoderTurned(uint16_t encoderID, int16_t turns, uint16_t stepsPerRevolution) {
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

OptionsMenu::OptionsMenu() {
    menu_items[0].type = ItemType::valueItem;
    menu_items[0].text = "Prova Opzioni";

    Init(menu_items.data(), menu_items.size(), Orientation::upDownSelectLeftRightModify, false);
}
