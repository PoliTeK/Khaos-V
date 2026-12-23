// Milestone 6: libDaisy's own FullScreenItemMenu on the colour display, through
// OneBitAdapter, with a menu item that dims the backlight.
//
// No buttons or encoders are needed: the program plays a list of input events
// (see SCRIPT) in a loop of 14 s.
//
//    0 s  a colour page: the title in cyan over a colour strip
//    2 s  the menu opens at "Backlight", 100 %
//    3 s  the backlight goes down in steps to 10 %
//    7 s  and back up to 100 %
//    9 s  the next item, "Invert", with an empty checkbox
//   10 s  the checkbox is ticked: the menu turns black on orange
//   12 s  the menu closes; the colour page now has an orange background
//
// The backlight only changes if the display's backlight input (Lite on Adafruit
// boards) is connected to BACKLIGHT_PIN. The rest works without it.
#include "daisy_seed.h"
#include "st7789/st7789_backlight.h"
#include "st7789/st7789_ui.h"
#include "ui/FullScreenItemMenu.h"

using namespace daisy;
using namespace st7789;

constexpr int16_t WIDTH  = 240;
constexpr int16_t HEIGHT = 240;

// Any pin from the table in st7789_backlight.h that is free on your board.
constexpr Pin BACKLIGHT_PIN = seed::D30;

// Numbers of our own choice that identify the controls.
constexpr uint16_t BUTTON_OK     = 0;
constexpr uint16_t BUTTON_CANCEL = 1;
constexpr uint16_t ENCODER_MENU  = 0; // chooses a menu item
constexpr uint16_t ENCODER_VALUE = 1; // changes its value
constexpr uint16_t STEPS_PER_REV = 24;

DaisySeed             hw;
ExclusiveSpiTransport transport;
ST7789Display<8>      display;
OneBitAdapter<8>      one_bit(display, pal::ORANGE, pal::BLACK);
Backlight             backlight;

static uint8_t frames[FrameBufferSize(8, WIDTH, HEIGHT)];
static Color565 DMA_BUFFER_MEM_SECTION chunks[ChunkBufferSize(WIDTH, HEIGHT)];

// ---------------------------------------------------------------- settings

static MappedFloatValue brightness(0.0f, 100.0f, 100.0f, MappedFloatValue::Mapping::lin, " %", 0);
static bool             invert = false;

// ------------------------------------------------------------------- pages

/** A colour page, in the same UI as the black-and-white menu. */
class ColorPage : public UiPage
{
  public:
    explicit ColorPage(UiPage& menu) : menu_(menu) {}

    bool OnOkayButton(uint8_t presses, bool) override
    {
        if(presses > 0) // 0 means released
            GetParentUI()->OpenPage(menu_);
        return true;
    }

    void Draw(const UiCanvasDescriptor& canvas) override
    {
        auto& tft = DisplayFrom<8>(canvas);
        tft.DrawString(20, 60, "KHAOS-V", Font_16x26, invert ? pal::BLACK : pal::CYAN);
        for(int16_t i = 0; i < 8; i++)
            tft.FillRect(i * 30, 160, 30, 40, ColorIndex(pal::RED + i));
    }

  private:
    UiPage& menu_;
};

static AbstractMenu::ItemConfig menu_items[3];
static FullScreenItemMenu       menu;
static ColorPage                color_page(menu);
static UiEventQueue             events;
static UI                       ui;

static void InitMenu()
{
    menu_items[0].type = AbstractMenu::ItemType::valueItem;
    menu_items[0].text = "Backlight";
    menu_items[0].asMappedValueItem.valueToModify = &brightness;

    menu_items[1].type = AbstractMenu::ItemType::checkboxItem;
    menu_items[1].text = "Invert";
    menu_items[1].asCheckboxItem.valueToModify = &invert;

    menu_items[2].type = AbstractMenu::ItemType::closeMenuItem;
    menu_items[2].text = "Close";

    menu.Init(menu_items, 3);
}

// ---------------------------------------------------------- scripted input

struct ScriptStep
{
    enum Action
    {
        PRESS_OK,
        PRESS_CANCEL,
        TURN_MENU,
        TURN_VALUE,
        END
    };
    uint32_t time_ms;
    Action   action;
    int16_t  turns;
};

static const ScriptStep SCRIPT[] = {
    {2000, ScriptStep::PRESS_OK, 0}, // open the menu
    {2500, ScriptStep::PRESS_OK, 0}, // start changing the value
    {3000, ScriptStep::TURN_VALUE, -30},
    {4000, ScriptStep::TURN_VALUE, -30},
    {5000, ScriptStep::TURN_VALUE, -30},
    {7000, ScriptStep::TURN_VALUE, 90},
    {8000, ScriptStep::PRESS_OK, 0}, // done with the value
    {9000, ScriptStep::TURN_MENU, 1}, // to "Invert"
    {10000, ScriptStep::TURN_VALUE, 1},
    {12000, ScriptStep::PRESS_CANCEL, 0}, // close the menu
    {14000, ScriptStep::END, 0},
};

static void PressButton(uint16_t button)
{
    events.AddButtonPressed(button, 1);
    events.AddButtonReleased(button);
}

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
        case ScriptStep::PRESS_OK: PressButton(BUTTON_OK); break;
        case ScriptStep::PRESS_CANCEL: PressButton(BUTTON_CANCEL); break;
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
            brightness.ResetToDefault();
            invert = false;
            start  = System::GetNow();
            next   = 0;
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

    Backlight::Config light;
    light.pin = BACKLIGHT_PIN;
    if(backlight.Init(light) != Backlight::Result::OK)
        Fail("backlight init failed");

    UI::SpecialControlIds controls;
    controls.okBttnId       = BUTTON_OK;
    controls.cancelBttnId   = BUTTON_CANCEL;
    controls.menuEncoderId  = ENCODER_MENU;
    controls.valueEncoderId = ENCODER_VALUE;

    InitMenu();
    // The last argument tells FullScreenItemMenu to draw on canvas 0.
    ui.Init(events, controls, {MakeUiCanvas(one_bit)}, 0);
    ui.OpenPage(color_page);

    while(1)
    {
        PlayScript();
        ui.Process();

        backlight.Set(brightness.Get() / 100.0f);
        if(invert)
            one_bit.SetColors(pal::BLACK, pal::ORANGE);
        else
            one_bit.SetColors(pal::ORANGE, pal::BLACK);
    }
}
