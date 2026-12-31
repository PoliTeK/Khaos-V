# Menu organization

## Inputs

There are 4 encoders (+ with one button each) in the Khaos-V.
From now on, these encoders will be referred to as:
- `MS`: Model Selection
- `DS`: Display Scale
- `P1`: First parameter knob
- `P2`: Second parameter knob

## Startup
The logo is shown for 2 seconds, then the graph page opens. The encoders have no
effect until then, but the output CVs are already active.

## Model Selection `MS`
`MS` by default is used to switch between 3 modes:
- `A1`: Analog model 1
- `A2`: Analog model 2
- `D`: Digital model

Three LEDs show the current mode, one for each.

These modes decide which model _is currently receiving_ the inputs from
`P1`, `P2` and the input CVs. In `A1` and `A2` they control the digipots of that analog
model.
All three models are executed in parallel and are always producing output CVs.

The screen always shows the digital model: the analog ones have their own outputs,
which the microcontroller does not see.

Pressing the `MS` button opens a list which lets the user choose the *digital*
model to run and display; it starts from the model in use. Choosing one also
switches to `D`.

## Choosing the parameters
After a model is chosen, two pages let the user pick which of its parameters are
controlled by `P1` and `P2`.
In every menu:
- turning `MS` moves the selection;
- pressing `MS` confirms it and moves on;
- pressing `DS` closes the page.

The menus start from the current choices, so pressing `MS` repeatedly
changes nothing. Each model remembers its own parameters and assignments.

`P1` and `P2` never control the same parameter:
- if `P1` takes the parameter of `P2`, the two are swapped;
- `P2` cannot take the parameter of `P1`: pressing `MS` does nothing.
  The page of `P2` shows which parameter `P1` controls.

If the model has a single parameter, the `P2` page is skipped and `P2` does nothing.

## Display Scale `DS`
Turning `DS` zooms the graph of the *digital* model, from 0.5 to 2.
At 1, the whole output range fits the screen.

`DS` only affects the display. The scale of the output CVs is computed
automatically from the parameters of the model, so that they don't clip.

## Options
Pressing `DS` opens the options:
- turning `MS` selects an option;
- turning `DS` changes its value;
- pressing `MS` opens the selected page, for `Show credits`;
- pressing `DS` closes the page.

| Option | Effect |
|---|---|
| Model speed | Multiplies the speed of the current digital model, from 0.25 to 4. It changes the pace of both the output CVs and the graph |
| Backlight | Brightness of the display, from 5% to 100%. It starts at 70% |
| Show credits | Shows the logo until any button is pressed |

Each model remembers its own speed while the module is on.
The options are not saved when the module is turned off.

## Parameter knobs `P1` and `P2`
The parameter knobs control the values of the two editable parameters
of the model selected with `MS`.
Since these are encoders, the parameters are edited only by increments
and not by the "angle" of the encoder
(it doesn't really make sense to talk about the encoder angle).

The values set with the encoders are stored in memory.
Each input CV is added to the parameter of its knob (`CV1` to `P1`, `CV2` to `P2`)
to calculate the final value, which always stays within the limits of the parameter.
The graph page shows the values set with the encoders, without the CVs.

## Messages
- `Unstable: model reset`: the model diverged and was restarted from its starting
  point. This can happen when its parameters change while it is running.
- `Digipots not found`: the digipots did not answer when the module was turned on,
  so `P1`, `P2` and the CVs cannot control the analog models.
  It is shown for 5 seconds after the logo, and always in `A1` and `A2`.
  The digital model works normally.
