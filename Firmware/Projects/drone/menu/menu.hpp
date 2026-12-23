#pragma once

#include <array>

#include <daisy.h>
#include "../khaos_defs.hpp"
#include "../io/display/display.hpp" 

namespace khaos {
    // constexpr uint32_t MODEL_LIST_POPUP_DURATION_MS = 5000;

    /// Initializes the UI and provides it with a reference to the model parameters.
    bool init_ui(daisy::UI &ui, daisy::UiEventQueue &queue, ModelData& data,
                 const sample_ring_t& sample_ring,
                display::DisplayDriver& display);

    class ModelListMenu : public daisy::AbstractMenu {
        private:
            ModelData *model_data;

            friend decltype(init_ui) init_ui;

        public:
            // Items number in ModelListMenu
            // TODO: fare attenzione che ITEM_COUNT sia corretto...
            static constexpr size_t ITEM_COUNT = 3;

            std::array<daisy::AbstractMenu::ItemConfig, ITEM_COUNT> menu_items;

            /// Default initialization for the model list menu.
            ModelListMenu(ModelData*);

            bool OnMenuEncoderActivityChanged(bool is_currently_active) override;
            bool OnMenuEncoderTurned(int16_t turns, uint16_t steps_per_revolution) override;
            // bool OnEncoderActivityChanged(uint16_t encoder_id, bool is_currently_active) override; implement later cancelbutton
            /// Draws the menu.
            void Draw(const daisy::UiCanvasDescriptor& canvas) override;
    };

    class ParametersMenu : public daisy::AbstractMenu {
        private:
            ModelData *model_data;

            // temporarly left
            ParametersMenu *previous_page, *next_page;

            // true if P1, false if P2
            bool isP1;

            /// Number of menu items actually active in OnShow() (1, 2 or 3),
            /// NOT the array capacity PARAM_ITEM_COUNT. Used by Draw().
            uint8_t active_items = 0;

            friend decltype(init_ui) init_ui;

        public:
            std::array<AbstractMenu::ItemConfig, PARAM_ITEM_COUNT> menu_items;

            ParametersMenu(ModelData *model_data, bool isP1);

            [[nodiscard]] bool IsP1() const;
            ModelData *GetModelData();

            // Sets the parameters dinamically based on the model chosen
            void OnShow() override;

            bool OnEncoderActivityChanged(uint16_t encoder_id, bool is_currently_active) override;

            bool OnEncoderTurned(uint16_t encoder_id, int16_t turns, uint16_t steps_per_revolution) override;

            /// Draws the menu.
            void Draw(const daisy::UiCanvasDescriptor& canvas) override;
    };

    class OptionsMenu : public daisy::AbstractMenu {
        private:
            static constexpr size_t ITEM_COUNT = 1;
            
            std::array<daisy::AbstractMenu::ItemConfig, ITEM_COUNT> menu_items;
        public:
            /// Default initialization for the model list menu.
            OptionsMenu();

            void Draw(const daisy::UiCanvasDescriptor& canvas) override;
    };

    /**
     *  @brief The main screen.
     *
     *  State machine which controls the display.
     *  It manages the waveform graph and the menu interactions, such as
     *  which menu is currently selected, options and model selections.
     *
     *  This screen is the main UI page of the Khaos-V.
     *  It displays the digital chaotic model currently under execution
     *  and relevant data associated with it;
     *  other menus are displayed on top of this page.
     */
    class GraphPage : public daisy::UiPage {
    private:
        /**
         *  Information about both running and suspended models,
         *  shared with other components.
         */
        ModelData *model_data;
        const sample_ring_t *sample_ring;

        enum class MenuState : uint8_t {
            NoMenu, // display chaotic model
            ShowingModelList,
            ShowingOptions,
        } menu_state;

        friend decltype(init_ui) init_ui;

    public:
        GraphPage(ModelData*, const sample_ring_t*);

        MenuState get_menu_state();

        void OnFocusGained() override;

        bool OnMenuEncoderActivityChanged(bool is_currently_active) override;
        bool OnMenuEncoderTurned(int16_t turns, uint16_t steps_per_revolution) override;
        bool OnEncoderActivityChanged(uint16_t encoder_id, bool is_currently_active) override;

        void Draw(const daisy::UiCanvasDescriptor& canvas) override;
    };
}
