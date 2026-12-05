// Scalar replay of a fixed continuous request.
#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "pkc/numerics/model.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"
#include "pkc/vertical.hpp"

namespace pkc {

struct ReplayResume {  // the vertical state after the last tick
    Num y, vy;
    bool on_ground = false, previous_horizontal_collision = false;
};

// The replay's findings: a contact the move missed (short by how far) or started on the wrong side of, a tick whose
// incoming velocity disagrees with the inertia pattern's branch, a ladder tick whose clamp branch disagrees with the
// ladder pattern, and a state whose collision or ground disagrees with the compiled movement.
struct ContactMiss {
    std::int64_t state = 0, axis = 0;
    Num short_by;
};
struct WrongSideContact {
    std::int64_t state = 0, axis = 0;
    Num violation;
};
struct PatternMismatch {
    std::int64_t tick = 0, axis = 0;
    Num incoming;
    std::int64_t branch = 0;
};
struct CapMismatch {
    std::int64_t tick = 0, axis = 0;
    Num raw;
    std::int64_t branch = 0;
};
enum class MovementMismatchReason { ground_schedule, horizontal_collision_schedule };

struct MovementMismatch {
    std::int64_t state = 0;
    MovementMismatchReason reason = MovementMismatchReason::ground_schedule;
};

enum class CandidateModel { relaxed_disk };

// A replayed candidate: its facings (and a relaxed candidate's controls), the trajectory they produce and how they
// fail the problem. The solve and the route search add the model, the raw movement, the movement and the friction.
struct Candidate {
    bool feasible = false;
    Num violation;
    std::optional<std::string> worst_constraint;
    Num objective;
    std::vector<ContactMiss> missed_contacts;
    std::vector<WrongSideContact> wrong_side_contacts;
    std::vector<PatternMismatch> pattern_mismatches;
    std::vector<Num> yaw;
    std::vector<std::array<Num, 2>> positions, velocity;
    std::optional<std::vector<MovementMismatch>> movement_mismatches;
    std::optional<std::vector<bool>> horizontal_collision;
    std::optional<std::vector<Branches>> ladder_pattern;  // each tick's clamp branches
    std::optional<std::vector<CapMismatch>> ladder_pattern_mismatches;
    std::optional<std::vector<Num>> y, vy;
    std::optional<std::vector<bool>> on_ground;
    std::optional<std::vector<VerticalFailure>> vertical_failures;
    std::optional<ReplayResume> resume;
    std::optional<std::vector<std::array<Num, 2>>> controls;
    std::optional<CandidateModel> model;
    std::optional<std::vector<std::array<Num, 2>>> raw_movement;
    std::optional<CompiledMovement> movement;
    std::optional<std::vector<Num>> friction;
};

// Replays `yaw` (one facing per tick) on a prepared problem; a wrong facing count throws std::invalid_argument.
Candidate validate(const Problem& problem, const std::vector<Num>& yaw);

// Replays a relaxed (|a| <= magnitude) candidate's controls, one per tick.
Candidate validate_controls(const Problem& problem, const std::vector<std::array<Num, 2>>& controls);

// The candidate's per-tick movement before collision: a relaxed candidate's velocity plus its controls, else its
// velocity above the problem's threshold plus the facing's full acceleration.
std::vector<std::array<Num, 2>> raw_movement(const Problem& problem, const Candidate& candidate);

Value to_value(const Candidate& candidate);
Candidate candidate_from_value(const Value& value);

}  // namespace pkc
