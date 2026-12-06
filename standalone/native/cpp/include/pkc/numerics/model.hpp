// The continuous problem: the checked request every numerical stage solves, and the analysis model it extends.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/coefficients.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"

namespace pkc {

enum class NumericalObjectiveKind { position, motion, coast };
enum class ObjectiveMode { configured, constant_zero };

struct NumericalObjective {
    Axis axis = Axis::x;  // X or Z
    ObjectiveSense sense = ObjectiveSense::maximize;
    std::optional<double> custom_yaw;  // scores the position along this facing instead of the axis
    std::int64_t tick = 0;
    NumericalObjectiveKind type = NumericalObjectiveKind::position;
    std::optional<double> coast;  // COAST: scores position + coast * velocity at the tick
    double smooth_lambda{};
};

using Branches = std::array<std::int64_t, 2>;  // one branch per axis

// The physics of a scheduled plan: the coefficients extended by the plan's ticks, start, walls and contacts. An
// analysis model is exactly this; a Problem adds the facings and the run settings.
struct Model {
    std::vector<double> magnitude, friction, base;  // per tick
    std::optional<CompiledMovement> movement;
    std::optional<VerticalSetup> vertical;
    std::optional<std::string> label;  // key "model": the coefficient compiler's name
    std::int64_t ticks = 0;
    std::array<double, 2> position{}, velocity{};  // X, Z
    double threshold{};
    std::vector<ConstraintRow> walls;
    std::vector<HorizontalContact> contacts;
    std::optional<std::vector<bool>> ladder_ticks;  // one per state
    std::optional<std::vector<Branches>> inertia_pattern, ladder_pattern;  // one row per tick
    // (X, Z) bounds in place of the exact start: position lo, position hi, velocity lo, velocity hi.
    std::optional<std::array<std::array<double, 2>, 4>> initial_intervals;
};

struct Problem : Model {
    std::int64_t version = 1;
    std::vector<double> yaw;
    NumericalObjective objective;
    std::optional<std::vector<double>> warm_yaw;  // post-alarm hint (numerics/post_alarm.hpp): the parent's facings
    double start_yaw{};
    // null: no wall limit (a work-only run, pkc/work.hpp); JSON carries no infinity
    std::optional<double> seconds{10.};
    bool stop_on_feasible = false;
    ObjectiveMode objective_mode = ObjectiveMode::configured;
    std::int64_t max_iterations = 10000;
    std::optional<std::vector<double>> fallback_yaw;
};

// The checked request with its defaults filled in. An invalid request throws std::invalid_argument.
Problem prepare_problem(const Value& request);

// An analysis model's JSON, strictly: unknown keys and wrong types throw std::invalid_argument naming the path.
Model model_from_value(const Value& value);
Value to_value(const Model& model);
Value to_value(const Problem& problem);

// SHA-256 of the problem without its run settings.
std::string fingerprint(const Problem& problem);

}  // namespace pkc
