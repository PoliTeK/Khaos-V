#include "menu.hpp"
#include "../io/inputs.hpp"
#include "../display/display.hpp"

using namespace daisy;
using namespace khaos;

// TODO: Initialize with proper display driver
static UiCanvasDescriptor canvas_descriptor;

static GraphPage graph_page{nullptr, nullptr};
static ModelListMenu model_list_menu{nullptr};
static ParametersMenu parameters_menu_P1{nullptr, true}, parameters_menu_P2{nullptr, false};

// temporarily left
/*
class ParamItem : public AbstractMenu::CustomItem {
    public:
        int max_num = 3;
        int which = 0;
        
        // do nothing; item drawing is handled by the menu
        void Draw(OneBitGraphicsDisplay &display, int, int, Rectangle, bool) override {};
        
        [[nodiscard]] bool CanBeEnteredForEditing() const override { return true; }

        void ModifyValue(int16_t increments, uint16_t steps_per_revolution, bool is_fn_button_pressed) override {
            (void) is_fn_button_pressed;
            (void) steps_per_revolution;
            which += increments;
        }
};

static ParamItem p1, p2;
*/

bool khaos::init_ui(UI &ui, UiEventQueue& queue, ModelData& data) {
    if (graph_page.model_data != nullptr) {
        return false;
    }

    graph_page.model_data = &data;
    graph_page.model_list_menu = &model_list_menu;
    model_list_menu.model_data = &data;
    parameters_menu_P1.model_data = &data;
    parameters_menu_P2.model_data = &data;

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

bool khaos::menu_is_open() {
    return graph_page.get_menu_state() != GraphPage::MenuState::NoMenu;
}

GraphPage::GraphPage(ModelData *data_ref, ModelListMenu *model_list_menu)
    : model_list_menu(model_list_menu)
    , model_data(data_ref)
{}

GraphPage::MenuState GraphPage::get_menu_state() {
    return menu_state;
}

bool GraphPage::OnEncoderActivityChanged(uint16_t encoder_id, bool is_currently_active) {
    if (encoder_id == io::ModelSelection && is_currently_active) {
        GetParentUI()->OpenPage(*this->model_list_menu);
        return true;
    }

    return true;
}

ModelListMenu::ModelListMenu() {
    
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

        if (is_currently_active) {
            if (model_data != nullptr) {
                model_data->selected_model_type = ModelType::Digital;
                switch (GetSelectedItemIdx()) {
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
                    default: break;
                }
            }
            // call proper item function
            ((AbstractMenu*) this)->OnOkayButton(1, false);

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

// 
ParametersMenu::ParametersMenu(ModelData *model_data, bool isP1)
    : model_data(model_data), isP1(isP1)
{
    // TODO: Define value_items array

    /*

    constexpr size_t ITEM_COUNT = 5;
    std::array<AbstractMenu::ItemConfig, ITEM_COUNT> menu_items;
    
    // P1 mapping, P2 mapping: P1 -> A, P2 -> C
    menu_items[0].text = "P1";
    menu_items[0].type = AbstractMenu::ItemType::customItem;
    menu_items[0].asCustomItem.itemObject = &p1;

    menu_items[1].text = "P2";
    menu_items[1].type = AbstractMenu::ItemType::customItem;
    menu_items[1].asCustomItem.itemObject = &p2;
    
    menu_items[ITEM_COUNT-1].text = "Confirm";
    menu_items[ITEM_COUNT-1].type = AbstractMenu::ItemType::closeMenuItem;
    */

}

void ParametersMenu::OnShow(){

    // TODO: move value_items array inside ModelData
    switch(model_data->selected_digital_model){
        case DigitalModelId::Rossler: {
            menu_items[0].text = "a";
            menu_items[0].type = AbstractMenu::ItemType::valueItem;
            menu_items[0].asMappedValueItem.valueToModify = &(model_data->value_items[0]);

            menu_items[1].text = "b";
            menu_items[1].type = AbstractMenu::ItemType::valueItem;
            menu_items[1].asMappedValueItem.valueToModify = &(model_data->value_items[1]);

            menu_items[2].text = "c";
            menu_items[2].type = AbstractMenu::ItemType::valueItem;
            menu_items[2].asMappedValueItem.valueToModify = &(model_data->value_items[2]);

            Init(menu_items.data(), 3, Orientation::upDownSelectLeftRightModify, false);
            break;
        }
        case DigitalModelId::Halvorsen:{
            menu_items[0].text = "a";
            menu_items[0].type = AbstractMenu::ItemType::valueItem;
            menu_items[0].asMappedValueItem.valueToModify = &(model_data->value_items[0]);

            Init(menu_items.data(), 1, Orientation::upDownSelectLeftRightModify, false);
            break;
        }
        case DigitalModelId::Sprott:{
            menu_items[0].text = "a";
            menu_items[0].type = AbstractMenu::ItemType::valueItem;
            menu_items[0].asMappedValueItem.valueToModify = &(model_data->value_items[0]);

            menu_items[1].text = "b";
            menu_items[1].type = AbstractMenu::ItemType::valueItem;
            menu_items[1].asMappedValueItem.valueToModify = &(model_data->value_items[1]);

            Init(menu_items.data(), 2, Orientation::upDownSelectLeftRightModify, false);
            break;
        }
        default:{
            break;
        }
    }


}

bool ParametersMenu::OnEncoderActivityChanged(uint16_t encoder_id, bool is_currently_active) {
    // TODO: implement back/confirm
    // TODO: implement the deletion of the chosen parameter for P1 in P2
    if(encoder_id == io::ModelSelection){
        if(is_currently_active){

            // Assigns the parameter to encoders P1 or P2
            // TODO: true assign of the encoders
            // (For now, it only changes a data structure in model_data)
            switch (GetSelectedItemIdx()){
                case 0:{
                    if(isP1){
                        model_data->p1 = 0;
                    }else{
                        model_data->p2 = 0;
                    }
                    break;
                }
                case 1:{
                    if(isP1){
                        model_data->p1 = 1;
                    }else{
                        model_data->p2 = 1;
                    }
                    break;
                }
                case 2:{
                    if(isP1){
                        model_data->p1 = 2;
                    }else{
                        model_data->p2 = 2;
                    }
                    break;
                }
                case 3:{
                    if(isP1){
                        model_data->p1 = 3;
                    }else{
                        model_data->p2 = 3;
                    }
                    break;
                }
                case 4:{
                    if(isP1){
                        model_data->p1 = 4;
                    }else{
                        model_data->p2 = 4;
                    }
                    break;
                }
                default:
                    break;
            }

            if(isP1){
                GetParentUI()->OpenPage(parameters_menu_P2);
                Close();
            }
            else{
                Close();
            }
        }
    }
    return true;
}

// ----------------------------------------------------------------------
// DRAWING
// ---------------------------------------------------------------------

OptionsMenu::OptionsMenu() {
    menu_items[0].type = ItemType::valueItem;
    menu_items[0].text = "Prova Opzioni";

    Init(menu_items.data(), menu_items.size(), Orientation::upDownSelectLeftRightModify, false);
}


void GraphPage::Draw(const UiCanvasDescriptor& canvas) {
    auto driver = static_cast<display::DisplayDriver*>(canvas.handle_);
    driver->SetCursor(16,32);
    driver->WriteString("Graph going...", Font_6x8, true);
}

void ModelListMenu::Draw(const UiCanvasDescriptor& canvas) {
    auto driver = static_cast<display::DisplayDriver*>(canvas.handle_);
    uint8_t idx, drawn_items[3], rect_position;
    idx = GetSelectedItemIdx();

    // TO DO: 
    // - show three dots at the beginning or at the ending of the list 
    //      if more than three models can be selected
    // - Logic to manage less than three models selection
    if(idx == 0){
        drawn_items[0] = idx;
        drawn_items[1] = idx+1;
        drawn_items[2] = idx+2;
        rect_position = 0;
    }
    else if(idx == menu_items.size()){
        drawn_items[0] = idx-2;
        drawn_items[1] = idx-1;
        drawn_items[2] = idx;
        rect_position = 1;
    }
    else{
        drawn_items[0] = idx-1;
        drawn_items[1] = idx;
        drawn_items[2] = idx+1;
        rect_position = 2;
    }
    // First position of the shown list
    driver->SetCursor(4,4);
    driver->WriteString(menu_items[drawn_items[0]].text, Font_6x8, true);
    // Second position of the shown list
    driver->SetCursor(4,14);
    driver->WriteString(menu_items[drawn_items[1]].text, Font_6x8, true);
    // Third position of the shown list
    driver->SetCursor(4,24);
    driver->WriteString(menu_items[drawn_items[2]].text, Font_6x8, true);
    // Model selection
    driver->DrawRect(1, rect_position*10, 60, rect_position*10+9, true, false);
}

// NOTE: not used yet
void OptionsMenu::Draw(const UiCanvasDescriptor& canvas) {
    auto driver = static_cast<display::DisplayDriver*>(canvas.handle_);

    // TODO: implement drawing
    (void) driver;
}

void ParametersMenu::Draw(UiCanvasDescriptor const& canvas) {
    auto driver = static_cast<display::DisplayDriver*>(canvas.handle_);
    uint8_t idx, drawn_items[3], rect_position;
    idx = GetSelectedItemIdx();

    driver->SetCursor(4,4);
    if(isP1){
        driver->WriteString("P1", Font_6x8, true);
    }else{
        driver->WriteString("P2", Font_6x8, true);
    }
    if(idx == 0){
        drawn_items[0] = idx;
        drawn_items[1] = idx+1;
        drawn_items[2] = idx+2;
        rect_position = 0;
    }
    else if(idx == menu_items.size()){
        drawn_items[0] = idx-2;
        drawn_items[1] = idx-1;
        drawn_items[2] = idx;
        rect_position = 1;
    }
    else{
        drawn_items[0] = idx-1;
        drawn_items[1] = idx;
        drawn_items[2] = idx+1;
        rect_position = 2;
    }
    // First position of the shown list
    driver->SetCursor(6,14);
    driver->WriteString(menu_items[drawn_items[0]].text, Font_6x8, true);
    // Second position of the shown list
    driver->SetCursor(6,24);
    driver->WriteString(menu_items[drawn_items[1]].text, Font_6x8, true);
    // Third position of the shown list
    driver->SetCursor(6,34);
    driver->WriteString(menu_items[drawn_items[2]].text, Font_6x8, true);
    // Model selection
    driver->DrawRect(1, rect_position*10, 60, rect_position*10+19, true, false);
};


