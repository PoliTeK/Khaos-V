// Finds and verifies the allowed parameter limits of the digital models.
// See README.md.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string_view>
#include <vector>

#include "../drone/engine/oscillator.hpp"
#include "../drone/models/model_list.hpp"

using namespace khaos;

/* --- Settings ------------------------------------------------------------ */

// Same as the firmware (OUTPUT_SAMPLE_RATE in drone/khaos_defs.hpp)
constexpr float SAMPLE_RATE = 2048.0f;

/// Length of each run, in seconds of output
constexpr float RUN_SECONDS = 200.0f;
/// Initial part of each run ignored when measuring the amplitude
constexpr float TRANSIENT_SECONDS = 50.0f;

/// An output that moves less than this (after scaling) is considered constant
constexpr float MIN_MOVEMENT = 0.1f;

/// Only x and y are measured: they are the ones sent to the DAC
constexpr size_t NUM_AXES = 2;

constexpr size_t MAP_POINTS = 12; // per parameter
/// How far `sweep map` goes beyond the limits, as a fraction of the allowed range
constexpr float MAP_MARGIN = 0.25f;

/// Points per parameter for `sweep check`, by number of parameters.
/// Models with fewer parameters can afford a finer grid.
constexpr size_t CHECK_POINTS[MAX_PARAMS] = {400, 40, 12};

/* --- Simulation ---------------------------------------------------------- */

struct Result {
    bool diverged = false;

    // Lowest and highest value of each axis
    float lo[NUM_AXES];
    float hi[NUM_AXES];

    Result() {
        for (size_t k = 0; k < NUM_AXES; k++) {
            lo[k] = std::numeric_limits<float>::max();
            hi[k] = std::numeric_limits<float>::lowest();
        }
    }

    /// Highest distance from `center` on any axis
    float peak(math::vec3f center = {0.0f, 0.0f, 0.0f}) const {
        float peak = 0.0f;
        for (size_t k = 0; k < NUM_AXES; k++) {
            peak = std::max({peak, std::fabs(lo[k] - center[k]), std::fabs(hi[k] - center[k])});
        }
        return peak;
    }

    /// Range covered by the axis that moves the least
    float movement() const {
        float movement = std::numeric_limits<float>::max();
        for (size_t k = 0; k < NUM_AXES; k++) {
            movement = std::min(movement, hi[k] - lo[k]);
        }
        return movement;
    }
};

Result simulate(const ModelInfo &model, const ParamValues &params) {
    Oscillator osc;
    osc.init(model, SAMPLE_RATE);
    osc.set_params(params);

    constexpr auto STEPS = static_cast<size_t>(RUN_SECONDS * SAMPLE_RATE);
    constexpr auto TRANSIENT = static_cast<size_t>(TRANSIENT_SECONDS * SAMPLE_RATE);

    Result result;
    for (size_t i = 0; i < STEPS; i++) {
        const math::vec3f state = osc.step();

        if (osc.has_diverged()) {
            result.diverged = true;
            return result;
        }

        if (i >= TRANSIENT) {
            for (size_t k = 0; k < NUM_AXES; k++) {
                result.lo[k] = std::min(result.lo[k], state[k]);
                result.hi[k] = std::max(result.hi[k], state[k]);
            }
        }
    }
    return result;
}

/* --- Parameter grid ------------------------------------------------------ */

struct Point {
    ParamValues params{};
    Result result;
};

/// Simulates every combination of the parameters, in parallel.
/// The first parameter changes slowest.
/// @param margin How far to go beyond the limits of the first and last parameter,
///               as a fraction of their range
std::vector<Point> run_grid(const ModelInfo &model, size_t points, float margin) {
    size_t count = 1;
    for (size_t p = 0; p < model.num_params; p++) {
        count *= points;
    }

    std::vector<Point> grid(count);

#pragma omp parallel for schedule(dynamic)
    for (size_t n = 0; n < count; n++) {
        size_t rest = n;
        for (size_t p = model.num_params; p-- > 0;) {
            const ParamInfo &param = model.params[p];
            const bool extend = p == 0 || p == model.num_params - 1;
            const float extra = extend ? margin * (param.max - param.min) : 0.0f;
            const float min = param.min - extra;
            const float max = param.max + extra;

            const float t = static_cast<float>(rest % points) / static_cast<float>(points - 1);
            grid[n].params[p] = min + (max - min) * t;
            rest /= points;
        }
        grid[n].result = simulate(model, grid[n].params);
    }
    return grid;
}

void print_params(const ModelInfo &model, const ParamValues &params) {
    for (size_t p = 0; p < model.num_params; p++) {
        std::printf(" %s=%.3f", model.params[p].name, params[p]);
    }
}

/* --- sweep map ----------------------------------------------------------- */

/// Prints the peak of |x| and |y| over the allowed range and a bit beyond.
/// Rows are the first parameter and columns the last one. Any parameter in
/// between is swept too, and the worst case is shown.
void print_map(const ModelInfo &model) {
    const auto grid = run_grid(model, MAP_POINTS, MAP_MARGIN);
    const size_t last = model.num_params - 1;

    std::printf("\n== %s: peak of |x|, |y| ('-' = diverges)\n", model.name);
    std::printf("   allowed:");
    for (size_t p = 0; p < model.num_params; p++) {
        std::printf(" %s=[%.2f, %.2f]", model.params[p].name, model.params[p].min,
                    model.params[p].max);
    }
    std::printf("\n");

    if (model.num_params == 1) {
        std::printf("%8s %8s %8s %8s %8s %8s\n", model.params[0].name, "peak", "x min", "x max",
                    "y min", "y max");
        for (const Point &pt : grid) {
            std::printf("%8.3f ", pt.params[0]);
            if (pt.result.diverged) {
                std::printf("%8s\n", "-");
            } else {
                const Result &r = pt.result;
                std::printf("%8.2f %8.2f %8.2f %8.2f %8.2f\n", r.peak(), r.lo[0], r.hi[0], r.lo[1],
                            r.hi[1]);
            }
        }
        return;
    }

    std::printf("%4s \\ %-2s", model.params[0].name, model.params[last].name);
    for (size_t c = 0; c < MAP_POINTS; c++) {
        std::printf("%7.2f", grid[c].params[last]);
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

/* --- sweep check --------------------------------------------------------- */

/// Verifies the rules on ModelInfo that the compiler does not check.
/// Prints what is wrong and returns false if the model can't be simulated.
bool check_info(const ModelInfo &model) {
    if (model.name == nullptr || model.gradient == nullptr || model.normalization == nullptr) {
        std::printf("FAIL info: name, gradient or normalization is not set\n");
        return false;
    }
    if (model.num_params < 1 || model.num_params > MAX_PARAMS) {
        std::printf("FAIL info: num_params must be between 1 and %zu\n", MAX_PARAMS);
        return false;
    }

    if (!(model.speed > 0.0f)) {
        std::printf("FAIL info: speed must be positive\n");
        return false;
    }

    for (size_t p = 0; p < MAX_PARAMS; p++) {
        const ParamInfo &param = model.params[p];
        const bool used = p < model.num_params;
        if (used != (param.name != nullptr)) {
            std::printf("FAIL info: num_params does not match the parameters listed\n");
            return false;
        }
        if (used && !(param.min < param.max && param.min <= param.initial &&
                      param.initial <= param.max)) {
            std::printf("FAIL info: wrong limits or initial value for %s\n", param.name);
            return false;
        }
    }

    std::printf("ok   info\n");
    return true;
}

/// Verifies the allowed limits. Returns the number of failures.
int check(const ModelInfo &model) {
    std::printf("\n== %s\n", model.name ? model.name : "(no name)");

    // 1. The model is described correctly
    if (!check_info(model)) {
        return 1;
    }

    // 2. Nothing diverges, and the scaled output stays within [-1, 1]
    const auto grid = run_grid(model, CHECK_POINTS[model.num_params - 1], 0.0f);
    size_t diverged = 0, clipped = 0;
    float max_peak = 0.0f;

    for (const Point &pt : grid) {
        if (pt.result.diverged) {
            if (diverged++ < 5) {
                std::printf("   diverges:");
                print_params(model, pt.params);
                std::printf("\n");
            }
            continue;
        }

        const Normalization norm = model.normalization(pt.params);
        const float peak = pt.result.peak(norm.center) / norm.half_range;
        max_peak = std::max(max_peak, peak);
        if (peak > 1.0f && clipped++ < 5) {
            std::printf("   clips (%.2f):", peak);
            print_params(model, pt.params);
            std::printf("\n");
        }
    }

    std::printf("%s no divergence: %zu of %zu diverged\n", diverged ? "FAIL" : "ok  ", diverged,
                grid.size());
    std::printf("%s no clipping: %zu clipped, highest scaled peak %.2f\n", clipped ? "FAIL" : "ok  ",
                clipped, max_peak);

    // 3. Both outputs actually move with the initial parameters
    const ParamValues initial = initial_params(model);
    const Result result = simulate(model, initial);
    const float movement =
        result.diverged ? 0.0f : result.movement() / model.normalization(initial).half_range;
    const bool moves = movement >= MIN_MOVEMENT;
    std::printf("%s initial parameters: x and y span at least %.2f of 2\n", moves ? "ok  " : "FAIL", movement);

    return (diverged > 0) + (clipped > 0) + !moves;
}

/* ------------------------------------------------------------------------- */

int main(int argc, char **argv) {
    const std::string_view mode = argc >= 2 ? argv[1] : "";
    const std::string_view requested = argc >= 3 ? argv[2] : "";

    if ((mode != "map" && mode != "check") || argc > 3) {
        (void) std::fprintf(stderr,
                     "Usage: %s map|check [model]\n"
                     "  map    show where each model diverges, around its limits\n"
                     "  check  verify the allowed limits\n",
                     argv[0]);
        return 2;
    }

    int failures = 0;
    bool found = false;

    for (const ModelInfo &model : MODELS) {
        if (!requested.empty() && (model.name == nullptr || requested != model.name)) {
            continue;
        }
        found = true;
        if (mode == "map") {
            print_map(model);
        } else {
            failures += check(model);
        }
    }

    if (!found) {
        (void) std::fprintf(stderr, "Unknown model: %s\n", argv[2]);
        return 2;
    }

    if (mode == "check") {
        std::printf("\n%s\n", failures ? "FAILED" : "All checks passed");
    }
    return failures ? 1 : 0;
}
