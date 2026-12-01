// Scalar replay of a fixed continuous request.
#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "pkc/numerics/model.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct ReplayResume {  // the vertical state after the last tick
    Num y, vy;
    bool on_ground = false, previous_horizontal_collision = false;
};

// A replayed candidate: its facings (and a relaxed candidate's controls), the trajectory they produce and how they
// fail the problem. The solve and the route search add the model, the raw movement, the movement and the friction.
struct Candidate {
    bool feasible = false;
    Num violation;
    Value worst_constraint;  // the worst constraint's name, or null
    Num objective;
    Array missed_contacts, wrong_side_contacts, pattern_mismatches;
    std::vector<Num> yaw;
    std::vector<std::array<Num, 2>> positions, velocity;
    std::optional<Array> movement_mismatches;
    std::optional<std::vector<bool>> horizontal_collision;
    std::optional<Array> ladder_pattern, ladder_pattern_mismatches;
    std::optional<std::vector<Num>> y, vy;
    std::optional<std::vector<bool>> on_ground;
    std::optional<Array> vertical_failures;
    std::optional<ReplayResume> resume;
    std::optional<std::vector<std::array<Num, 2>>> controls;
    std::optional<std::string> model;
    std::optional<std::vector<std::array<Num, 2>>> raw_movement;
    std::optional<Value> movement;
    std::optional<std::vector<Num>> friction;
};

// Replays `yaw` on a prepared problem. Malformed input throws std::invalid_argument.
Candidate validate(const Problem& problem, const Value& yaw);

// Replays a relaxed (|a| <= magnitude) candidate's controls.
Candidate validate_controls(const Problem& problem, const Value& controls);

// The candidate's per-tick movement before collision: a relaxed candidate's velocity plus its controls, else its
// velocity above the problem's threshold plus the facing's full acceleration.
std::vector<std::array<Num, 2>> raw_movement(const Problem& problem, const Candidate& candidate);

Value to_value(const Candidate& candidate);
Candidate candidate_from_value(const Value& value);

}  // namespace pkc
