# sweep

Finds and verifies the allowed parameter limits of the digital models used by
`../drone`. It runs on the PC and needs `g++` with OpenMP.

    make map      # explore each model and show where it diverges
    make check    # verify the allowed limits; fails if any check fails

To run a single model:

    ./build/sweep check Rossler

## Checks

- **No divergence** for any combination of the allowed parameters.
- **No clipping:** the x and y outputs stay within [-1, 1] after scaling.
- **Initial parameters** make the output move.

Each run simulates 200 seconds of output at the sample rate and speed used by the
firmware, using the equations in `../drone/math`.

## Changing a limit or adding a model

Edit `models_under_test.hpp`, use `make map` to choose the limits, then run
`make check`.

## What it does not cover

Every run uses fixed parameters and one starting point. Changing a parameter
while the model is running, for example with a CV, could still make it diverge.
The grid can also miss narrow unstable regions between its points.
