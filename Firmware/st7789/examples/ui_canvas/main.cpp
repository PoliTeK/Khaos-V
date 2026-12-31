// Milestone 5: two libDaisy UI pages on the display.
//
//   GraphPage     A moving Lorenz attractor that fills the screen.
//   SettingsMenu  A menu based on libDaisy's AbstractMenu. It opens on top of
//                 the graph, which keeps moving behind it.
//
// No buttons or encoders are needed: the program plays a list of input events
// (see SCRIPT) in a loop of 16 s. To use real controls, add their events
// to `events` instead of calling PlayScript().
//
//    3 s  the menu opens
//    4 s  the speed goes from 4 to 10
//    7 s  the colour goes from GREEN to CYAN, then ORANGE
//   10 s  the grid is switched on
//   12 s  the menu closes
//
// The numbers of sent and dropped frames go to USB serial after each round.
// Expect no dropped frames.
#include "daisy_seed.h"
#include "st7789/st7789_ui.h"

using namespace daisy;
using namespace st7789;

constexpr int16_t WIDTH  = 240;
constexpr int16_t HEIGHT = 240;

// Numbers of our own choice that identify the controls.
constexpr uint16_t BUTTON_OK     = 0;
constexpr uint16_t ENCODER_MENU  = 0; // chooses a menu item
constexpr uint16_t ENCODER_VALUE = 1; // changes its value
constexpr uint16_t STEPS_PER_REV = 24;

// ---------------------------------------------------------------- settings

struct Settings
{
    MappedFloatValue      speed;
    MappedStringListValue color;
    bool                  grid;
};

static const char*         color_names[]  = {"GREEN", "CYAN", "ORANGE"};
static const ColorIndex<8> color_values[] = {pal8::GREEN, pal8::CYAN, pal8::ORANGE};

static Settings settings = {
    MappedFloatValue(0.0f, 20.0f, 4.0f, MappedFloatValue::Mapping::lin, "", 0),
    MappedStringListValue(color_names, 3, 0),
    false,
};

// ------------------------------------------------------------------- pages

class SettingsMenu : public AbstractMenu
{
  public:
    SettingsMenu()
    {
        items_list_[0].type = ItemType::valueItem;
        items_list_[0].text = "Speed";
        items_list_[0].asMappedValueItem.valueToModify = &settings.speed;

        items_list_[1].type = ItemType::valueItem;
        items_list_[1].text = "Color";
        items_list_[1].asMappedValueItem.valueToModify = &settings.color;

        items_list_[2].type = ItemType::checkboxItem;
        items_list_[2].text = "Grid";
        items_list_[2].asCheckboxItem.valueToModify = &settings.grid;

        items_list_[3].type = ItemType::closeMenuItem;
        items_list_[3].text = "Close";

        Init(items_list_, NUM_ITEMS, Orientation::upDownSelectLeftRightModify, false);
    }

    /** False: UI draws the page below first, then this one on top. */
    bool IsOpaque(const UiCanvasDescriptor&) override { return false; }

    void Draw(const UiCanvasDescriptor& canvas) override
    {
        constexpr int16_t LEFT = 30, TOP = 60, BOX_W = 180, ROW_H = 28;
        auto&             display = DisplayFrom<8>(canvas);

        display.FillRect(LEFT, TOP, BOX_W, NUM_ITEMS * ROW_H + 8, pal8::DARK_BLUE);
        display.DrawRect(LEFT, TOP, BOX_W, NUM_ITEMS * ROW_H + 8, pal8::WHITE);

        for(int i = 0; i < NUM_ITEMS; i++)
        {
            const int16_t       y        = TOP + 4 + i * ROW_H;
            const bool          selected = i == GetSelectedItemIdx();
            const ColorIndex<8> text     = selected ? pal8::BLACK : pal8::WHITE;
            if(selected)
                display.FillRect(LEFT + 4, y, BOX_W - 8, ROW_H, pal8::YELLOW);

            const Rectangle row(LEFT + 10, y, BOX_W - 20, ROW_H);
            display.DrawStringAligned(
                items_list_[i].text, Font_11x18, row, Alignment::centeredLeft, text);

            FixedCapStr<16> value;
            if(items_list_[i].type == ItemType::valueItem)
                items_list_[i].asMappedValueItem.valueToModify->AppentToString(value);
            else if(items_list_[i].type == ItemType::checkboxItem)
                value.Append(*items_list_[i].asCheckboxItem.valueToModify ? "ON" : "OFF");
            display.DrawStringAligned(
                value.Cstr(), Font_11x18, row, Alignment::centeredRight, text);
        }
    }

  private:
    static constexpr int NUM_ITEMS = 4;
    ItemConfig           items_list_[NUM_ITEMS];
};

class GraphPage : public UiPage
{
  public:
    explicit GraphPage(UiPage& menu) : menu_(menu) {}

    bool OnOkayButton(uint8_t presses, bool) override
    {
        if(presses > 0) // 0 means released
            GetParentUI()->OpenPage(menu_);
        return true;
    }

    void Draw(const UiCanvasDescriptor& canvas) override
    {
        auto& display = DisplayFrom<8>(canvas);

        if(settings.grid)
            for(int16_t i = 1; i < 8; i++)
            {
                display.DrawVLine(i * WIDTH / 8, 0, HEIGHT, pal8::DARK_GREY);
                display.DrawHLine(0, i * HEIGHT / 8, WIDTH, pal8::DARK_GREY);
            }

        for(int i = 0; i < int(settings.speed.Get()); i++)
            AddPoint();
        display.DrawPolyline(points_, num_points_, color_values[settings.color.GetIndex()]);

        display.DrawString(6, 6, "LORENZ", Font_11x18, pal8::WHITE);
    }

  private:
    /** Moves the attractor one step and adds its position to the trail. */
    void AddPoint()
    {
        constexpr float DT = 0.01f;
        const float     dx = 10.0f * (y_ - x_);
        const float     dy = x_ * (28.0f - z_) - y_;
        const float     dz = x_ * y_ - 8.0f / 3.0f * z_;
        x_ += dx * DT;
        y_ += dy * DT;
        z_ += dz * DT;

        if(num_points_ == MAX_POINTS)
        {
            for(size_t i = 1; i < MAX_POINTS; i++)
                points_[i - 1] = points_[i];
            num_points_--;
        }
        points_[num_points_++]
            = {int16_t(WIDTH / 2 + x_ * 5.0f), int16_t(HEIGHT - 4 - z_ * 4.2f)};
    }

    static constexpr size_t MAX_POINTS = 600;
    Point                   points_[MAX_POINTS];
    size_t                  num_points_ = 0;
    float                   x_ = 1.0f, y_ = 1.0f, z_ = 20.0f;
    UiPage&                 menu_;
};

// ----------------------------------------------------------------- objects

DaisySeed             hw;
ExclusiveSpiTransport transport;
ST7789Display<8>      display;

static uint8_t frames[FrameBufferSize(8, WIDTH, HEIGHT)];
static Color565 DMA_BUFFER_MEM_SECTION chunks[ChunkBufferSize(WIDTH, HEIGHT)];

// The pages come before `ui`, which closes them when it is destroyed.
static SettingsMenu settings_menu;
static GraphPage    graph_page(settings_menu);
static UiEventQueue events;
static UI           ui;

// ---------------------------------------------------------- scripted input

struct ScriptStep
{
    enum Action
    {
        PRESS_OK,
        TURN_MENU,
        TURN_VALUE,
        END
    };
    uint32_t time_ms;
    Action   action;
    int16_t  turns;
};

static const ScriptStep SCRIPT[] = {
    {3000, ScriptStep::PRESS_OK, 0}, // open the menu
    {4000, ScriptStep::TURN_VALUE, 10},
    {5000, ScriptStep::TURN_VALUE, 10},
    {5500, ScriptStep::TURN_VALUE, 10},
    {6000, ScriptStep::TURN_MENU, 1}, // to "Color"
    {7000, ScriptStep::TURN_VALUE, 1},
    {8000, ScriptStep::TURN_VALUE, 1},
    {9000, ScriptStep::TURN_MENU, 1}, // to "Grid"
    {10000, ScriptStep::TURN_VALUE, 1},
    {11000, ScriptStep::TURN_MENU, 1}, // to "Close"
    {12000, ScriptStep::PRESS_OK, 0},
    {16000, ScriptStep::END, 0},
};

/** Adds the events that are due. At the end it prints the frame counts, puts
 *  the settings back and starts again. */
static void PlayScript()
{
    static uint32_t start = System::GetNow();
    static size_t   next  = 0;

    const ScriptStep& step = SCRIPT[next];
    if(System::GetNow() - start < step.time_ms)
        return;
    next++;

    switch(step.action)
    {
        case ScriptStep::PRESS_OK:
            events.AddButtonPressed(BUTTON_OK, 1);
            events.AddButtonReleased(BUTTON_OK);
            break;
        case ScriptStep::TURN_MENU:
            events.AddEncoderTurned(ENCODER_MENU, step.turns, STEPS_PER_REV);
            break;
        case ScriptStep::TURN_VALUE:
            events.AddEncoderTurned(ENCODER_VALUE, step.turns, STEPS_PER_REV);
            break;
        case ScriptStep::END:
            hw.PrintLine("sent %lu, dropped %lu, failed %lu, spi errors %lu",
                         (unsigned long)display.SentFrames(),
                         (unsigned long)display.DroppedFrames(),
                         (unsigned long)display.FailedFrames(),
                         (unsigned long)transport.ErrorCount());
            settings.speed.ResetToDefault();
            settings.color.ResetToDefault();
            settings.grid = false;
            start         = System::GetNow();
            next          = 0;
            break;
    }
}

// -------------------------------------------------------------------- main

/** Blinks the LED forever. */
static void Fail(const char* message)
{
    hw.PrintLine("%s", message);
    while(1)
    {
        hw.SetLed(true);
        System::Delay(100);
        hw.SetLed(false);
        System::Delay(100);
    }
}

int main(void)
{
    hw.Init();
    hw.StartLog(false); // set true to wait for a serial monitor

    ExclusiveSpiTransport::Config bus; // SPI1: D7 CS, D8 SCK, D10 MOSI
    bus.dc    = seed::D28;             // Khaos-V wiring
    bus.reset = seed::D2;
    if(transport.Init(bus) != ExclusiveSpiTransport::Result::OK)
        Fail("transport init failed");

    ST7789Display<8>::Config cfg;
    cfg.panel  = ST7789Panel::Config::Square240(); // Adafruit 4313
    cfg.frames = frames;
    cfg.chunks = chunks;
    if(display.Init(transport, cfg) != ST7789Display<8>::Result::OK)
        Fail("display init failed");

    UI::SpecialControlIds controls;
    controls.okBttnId       = BUTTON_OK;
    controls.menuEncoderId  = ENCODER_MENU;
    controls.valueEncoderId = ENCODER_VALUE;

    ui.Init(events, controls, {MakeUiCanvas(display)});
    ui.OpenPage(graph_page);

    while(1)
    {
        PlayScript();
        ui.Process();
    }
}
