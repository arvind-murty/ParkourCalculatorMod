// The continuous problem: the checked request every numerical stage solves, and the analysis model it extends.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// At `state` the player stops against `plane` on `axis` (0 is X, 1 is Z), moving in `direction` (-1 or 1).
struct HorizontalContact {
    std::int64_t state = 0, axis = 0;
    Num plane, direction;
};

struct NumericalObjective {
    std::string axis, sense;  // X or Z; MAX or MIN
    std::optional<Num> custom_yaw;  // scores the position along this facing instead of the axis
    std::int64_t tick = 0;
    std::string type = "POSITION";  // or MOTION: the custom-yaw score of the last tick's displacement
    Num smooth_lambda;
};

// The input state the coefficient compiler derived for each tick.
struct CompiledMovement {
    std::string profile, compiler;
    std::vector<bool> horizontal_collision;  // one per state
    std::vector<bool> ground, sprinting, air_sprinting;
    std::vector<Num> move_forward, move_strafe;
};

using Branches = std::array<std::int64_t, 2>;  // one branch per axis

// The physics of a scheduled plan: the coefficients extended by the plan's ticks, start, walls and contacts. An
// analysis model is exactly this; a Problem adds the facings and the run settings.
struct Model {
    std::vector<Num> magnitude, friction, base;  // per tick
    std::optional<CompiledMovement> movement;
    std::optional<VerticalSetup> vertical;
    std::optional<std::string> label;  // key "model": the coefficient compiler's name
    std::int64_t ticks = 0;
    std::array<Num, 2> position, velocity;  // X, Z
    Num threshold;
    std::vector<Value> walls;  // constraint rows stay JSON until they have a record
    std::vector<HorizontalContact> contacts;
    std::optional<std::vector<bool>> ladder_ticks;  // one per state
    std::optional<std::vector<Branches>> inertia_pattern, ladder_pattern;  // one row per tick
    // (X, Z) bounds in place of the exact start: position lo, position hi, velocity lo, velocity hi.
    std::optional<std::array<std::array<Num, 2>, 4>> initial_intervals;
};

struct Problem : Model {
    std::int64_t version = 1;
    std::vector<Num> yaw;
    NumericalObjective objective;
    std::optional<std::vector<Num>> warm_yaw;  // post-alarm hint (numerics/post_alarm.hpp): the parent's facings
    Num start_yaw;
    Nullable<Num> seconds;  // null: no wall limit (a work-only run, pkc/work.hpp); JSON carries no infinity
    bool stop_on_feasible = false;
    std::string objective_mode = "configured";  // or constant_zero
    std::int64_t max_iterations = 10000;
    std::optional<std::vector<Num>> fallback_yaw;
    std::optional<Value> source;  // where a captured request came from
};

// The checked request with its defaults filled in. An invalid request throws std::invalid_argument.
Problem prepare_problem(const Value& request);

// An analysis model's JSON, strictly: unknown keys and wrong types throw std::invalid_argument naming the path.
Model model_from_value(const Value& value);
Value to_value(const Model& model);
Value to_value(const Problem& problem);

// SHA-256 of the problem without its run settings.
std::string fingerprint(const Problem& problem);

// A solve result's "problem" block: the sizes, threshold, objective and source.
Value problem_summary(const Problem& problem);

}  // namespace pkc
