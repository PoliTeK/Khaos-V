// Finds and verifies the allowed parameter limits of the chaotic models.
// See README.md.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string_view>
#include <vector>

#include "../drone/math/chaos_osc.hpp"
#include "models_under_test.hpp"

/* --- Settings ------------------------------------------------------------ */

// Same as the firmware (OUTPUT_SAMPLE_RATE and freq_mult in drone)
constexpr float SAMPLE_RATE = 2048.0f;
constexpr float FREQ_MULT = 3.0f;

/// Length of each run, in seconds of output
constexpr float RUN_SECONDS = 200.0f;
/// Initial part of each run ignored when measuring the amplitude
constexpr float TRANSIENT_SECONDS = 50.0f;

/// Beyond this value a model is considered diverged
constexpr float MAX_STATE = 1000.0f;
/// An output that moves less than this (after scaling) is considered constant
constexpr float MIN_MOVEMENT = 0.1f;

constexpr size_t MAP_POINTS = 12; // per parameter

/// Points per parameter for `sweep check`, by number of parameters.
/// Models with fewer parameters can afford a finer grid.
constexpr std::array<size_t, MAX_PARAMS> CHECK_POINTS{400, 40, 12};

/* --- Simulation ---------------------------------------------------------- */

struct Result {
    bool diverged = false;
    // x and y only: they are the ones sent to the DAC
    float lo = std::numeric_limits<float>::max();
    float hi = std::numeric_limits<float>::lowest();

    float peak() const { return std::max(std::fabs(lo), std::fabs(hi)); }
};

template <class T> Result simulate(const ParamValues &params) {
    using Model = decltype(T::make(params));
    ChaosOsc<Model> osc{T::make(params), T::X0, SAMPLE_RATE, FREQ_MULT};

    constexpr auto STEPS = static_cast<size_t>(RUN_SECONDS * SAMPLE_RATE);
    constexpr auto TRANSIENT = static_cast<size_t>(TRANSIENT_SECONDS * SAMPLE_RATE);

    Result result;
    for (size_t i = 0; i < STEPS; i++) {
        const math::vec3f state = osc.step();

        for (size_t k = 0; k < state.size(); k++) {
            // written this way so that NaN counts as diverged too
            if (!(std::fabs(state[k]) < MAX_STATE)) {
                result.diverged = true;
                return result;
            }
        }

        if (i >= TRANSIENT) {
            result.lo = std::min({result.lo, state.x(), state.y()});
            result.hi = std::max({result.hi, state.x(), state.y()});
        }
    }
    return result;
}

/* --- Parameter grid ------------------------------------------------------ */

float grid_value(float min, float max, size_t i, size_t points) {
    return min + (max - min) * static_cast<float>(i) / static_cast<float>(points - 1);
}

struct Point {
    ParamValues params{};
    Result result;
};

/// Simulates every combination of the parameters, in parallel.
/// The first parameter changes slowest.
template <class T> std::vector<Point> run_grid(size_t points, bool explore) {
    size_t count = 1;
    for (size_t p = 0; p < T::PARAMS.size(); p++) {
        count *= points;
    }

    std::vector<Point> grid(count);

#pragma omp parallel for schedule(dynamic)
    for (size_t n = 0; n < count; n++) {
        size_t rest = n;
        for (size_t p = T::PARAMS.size(); p-- > 0;) {
            const ParamRange &range = T::PARAMS[p];
            const float min = explore ? range.explore_min : range.min;
            const float max = explore ? range.explore_max : range.max;
            grid[n].params[p] = grid_value(min, max, rest % points, points);
            rest /= points;
        }
        grid[n].result = simulate<T>(grid[n].params);
    }
    return grid;
}

template <class T> void print_params(const ParamValues &params) {
    for (size_t p = 0; p < T::PARAMS.size(); p++) {
        std::printf(" %s=%.3f", T::PARAMS[p].name, params[p]);
    }
}

/* --- sweep map ----------------------------------------------------------- */

/// Prints the peak of |x| and |y| over the exploration range.
/// Rows are the first parameter and columns the last one. Any parameter in
/// between is swept too, and the worst case is shown.
template <class T> void print_map() {
    constexpr size_t N = T::PARAMS.size();
    const auto grid = run_grid<T>(MAP_POINTS, true);
    const ParamRange &row = T::PARAMS.front();

    std::printf("\n== %s: peak of |x|, |y| ('-' = diverges)\n", T::NAME);

    if constexpr (N == 1) {
        std::printf("%8s %8s %8s %8s\n", row.name, "peak", "min", "max");
        for (const Point &pt : grid) {
            std::printf("%8.3f ", pt.params[0]);
            if (pt.result.diverged) {
                std::printf("%8s\n", "-");
            } else {
                std::printf("%8.2f %8.2f %8.2f\n", pt.result.peak(), pt.result.lo, pt.result.hi);
            }
        }
    } else {
        const ParamRange &col = T::PARAMS.back();
        std::printf("%4s \\ %-2s", row.name, col.name);
        for (size_t c = 0; c < MAP_POINTS; c++) {
            std::printf("%7.2f", grid[c].params[N - 1]);
        }
        std::printf("\n");

        const size_t row_size = grid.size() / MAP_POINTS;
        for (size_t r = 0; r < MAP_POINTS; r++) {
            std::printf("%8.3f ", grid[r * row_size].params[0]);
            for (size_t c = 0; c < MAP_POINTS; c++) {
                bool diverged = false;
                float peak = 0.0f;
                for (size_t i = c; i < row_size; i += MAP_POINTS) {
                    const Result &result = grid[r * row_size + i].result;
                    diverged |= result.diverged;
                    if (!result.diverged) {
                        peak = std::max(peak, result.peak());
                    }
                }
                if (diverged) {
                    std::printf("%7s", "-");
                } else {
                    std::printf("%7.2f", peak);
                }
            }
            std::printf("\n");
        }
    }
}

/* --- sweep check --------------------------------------------------------- */

/// Verifies the allowed limits. Returns the number of failures.
template <class T> int check() {
    int failures = 0;
    std::printf("\n== %s\n", T::NAME);

    // 1. Nothing diverges, and the scaled output stays within [-1, 1]
    const auto grid = run_grid<T>(CHECK_POINTS[T::PARAMS.size() - 1], false);
    size_t diverged = 0, clipped = 0;
    float max_peak = 0.0f;

    for (const Point &pt : grid) {
        if (pt.result.diverged) {
            if (diverged++ < 5) {
                std::printf("   diverges:");
                print_params<T>(pt.params);
                std::printf("\n");
            }
            continue;
        }

        const Normalization norm = T::normalization(pt.params);
        const float peak = std::max(std::fabs(pt.result.lo - norm.center),
                                    std::fabs(pt.result.hi - norm.center)) /
                           norm.half_range;
        max_peak = std::max(max_peak, peak);
        if (peak > 1.0f && clipped++ < 5) {
            std::printf("   clips (%.2f):", peak);
            print_params<T>(pt.params);
            std::printf("\n");
        }
    }

    std::printf("%s no divergence: %zu of %zu diverged\n", diverged ? "FAIL" : "ok  ", diverged,
                grid.size());
    std::printf("%s no clipping: %zu clipped, highest scaled peak %.2f\n", clipped ? "FAIL" : "ok  ",
                clipped, max_peak);
    failures += (diverged > 0) + (clipped > 0);

    // 2. The model actually moves with its initial parameters
    ParamValues initial{};
    for (size_t p = 0; p < T::PARAMS.size(); p++) {
        initial[p] = T::PARAMS[p].initial;
    }
    const Result result = simulate<T>(initial);
    const float movement =
        result.diverged ? 0.0f : (result.hi - result.lo) / T::normalization(initial).half_range;
    const bool moves = movement >= MIN_MOVEMENT;
    std::printf("%s initial parameters: output spans %.2f of 2\n", moves ? "ok  " : "FAIL", movement);
    failures += !moves;

    return failures;
}

/* ------------------------------------------------------------------------- */

int main(int argc, char **argv) {
    const std::string_view mode = argc >= 2 ? argv[1] : "";
    const std::string_view model = argc >= 3 ? argv[2] : "";

    if ((mode != "map" && mode != "check") || argc > 3) {
        std::fprintf(stderr,
                     "Usage: %s map|check [model]\n"
                     "  map    explore each model and show where it diverges\n"
                     "  check  verify the allowed limits\n",
                     argv[0]);
        return 2;
    }

    int failures = 0;
    bool found = false;

    // Runs the selected mode on a model, unless another one was requested
    auto run = [&](auto test) {
        using T = decltype(test);
        if (!model.empty() && model != T::NAME) {
            return;
        }
        found = true;
        if (mode == "map") {
            print_map<T>();
        } else {
            failures += check<T>();
        }
    };

    run(RosslerTest{});
    run(HalvorsenTest{});
    run(SprottTest{});

    if (!found) {
        std::fprintf(stderr, "Unknown model: %s\n", argv[2]);
        return 2;
    }

    if (mode == "check") {
        std::printf("\n%s\n", failures ? "FAILED" : "All checks passed");
    }
    return failures ? 1 : 0;
}
