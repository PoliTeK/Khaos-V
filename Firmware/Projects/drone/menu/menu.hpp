#pragma once

#include <array>

#include <daisy.h>
#include "../app/patch.hpp"
#include "../khaos_defs.hpp"
#include "../io/display/display.hpp" 

namespace khaos {
    /// Initializes the UI. `patch` is the state that the UI displays and modifies.
    bool init_ui(daisy::UI &ui, daisy::UiEventQueue &queue, PatchState& patch,
                 const sample_ring_t& sample_ring,
                display::DisplayDriver& display);

    class ModelListMenu : public daisy::AbstractMenu {
        private:
            PatchState *patch;

            friend decltype(init_ui) init_ui;

        public:
            static constexpr size_t ITEM_COUNT = NUM_MODELS;

            std::array<daisy::AbstractMenu::ItemConfig, ITEM_COUNT> menu_items;

            /// Default initialization for the model list menu.
            ModelListMenu(PatchState*);

            /// Starts from the model in use
            void OnShow() override;

            bool OnMenuEncoderActivityChanged(bool is_currently_active) override;
            bool OnValueEncoderActivityChanged(bool is_currently_active) override;
        
            /// Draws the menu.
            void Draw(const daisy::UiCanvasDescriptor& canvas) override;
    };

    class ParametersMenu : public daisy::AbstractMenu {
        private:
            PatchState *patch;

            // true if P1, false if P2
            bool isP1;

            /// Number of parameters of the current model, set in OnShow().
            /// NOT the array capacity ITEM_COUNT. Used by Draw().
            uint8_t active_items = 0;
            
            friend decltype(init_ui) init_ui;

        public:
            constexpr static size_t ITEM_COUNT = MAX_PARAMS;

            std::array<AbstractMenu::ItemConfig, ITEM_COUNT> menu_items;

            ParametersMenu(PatchState *patch, bool isP1);

            [[nodiscard]] bool IsP1() const;
            PatchState *GetPatch();

            // Sets the parameters dinamically based on the model chosen
            void OnShow() override;

            bool IsConfirmItem(int16_t idx) const;

            bool OnMenuEncoderActivityChanged(bool is_currently_active) override;
            bool OnValueEncoderActivityChanged(bool is_currently_active) override;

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
        /// State of all models, both running and suspended.
        PatchState *patch;
        const sample_ring_t *sample_ring;

        /// Zoom of the graph: at 1, the full output range fits the screen
        param_t display_scale{
            0.5f, 2.0f, 1.0f, mapping_log, "", 2, false
        };

        enum class MenuState : uint8_t {
            NoMenu, // display chaotic model
            ShowingModelList,
            ShowingOptions,
        } menu_state;

        friend decltype(init_ui) init_ui;

    public:
        GraphPage(PatchState*, const sample_ring_t*);

        MenuState get_menu_state();

        void OnFocusGained() override;

        // Generic event for P1 and P2
        bool OnEncoderTurned(uint16_t encoder_id, int16_t turns, uint16_t steps_per_revolution) override;

        bool OnMenuEncoderActivityChanged(bool is_currently_active) override;
        bool OnMenuEncoderTurned(int16_t turns, uint16_t steps_per_revolution) override;
        bool OnValueEncoderActivityChanged(bool is_currently_active) override;
        bool OnValueEncoderTurned(int16_t turns, uint16_t steps_per_revolution) override;
        
        void Draw(const daisy::UiCanvasDescriptor& canvas) override;
    };
}
