# sweep

Finds and verifies the allowed parameter limits of the digital models used by
`../drone`. It runs on the PC and needs `g++` with OpenMP.

    make map      # show where each model diverges, around its limits
    make check    # verify the allowed limits; fails if any check fails

To run a single model:

    ./build/sweep check Rossler

## Checks

- **Info:** the entry in `MODELS` is complete and its values make sense.
- **No divergence** for any combination of the allowed parameters.
- **No clipping:** the x and y outputs stay within [-1, 1] after scaling.
- **Initial parameters** make both x and y move.

Each run simulates 200 seconds of output at the sample rate and speed used by the
firmware, using the `Oscillator` class and the models of `../drone`.

## Changing a limit or adding a model

Edit `../drone/models/model_list.hpp`, use `make map` to choose the limits, then
run `make check`. The map goes 25% beyond the current limits of the first and last
parameter; for a new model, start with wide limits and narrow them down.

## What it does not cover

Every run uses fixed parameters and one starting point. Changing a parameter
while the model is running, for example with a CV, could still make it diverge.
The grid can also miss narrow unstable regions between its points.
