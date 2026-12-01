// Vertical movement: per-tick vertical physics and the vertical profiles of movement traces.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/program.hpp"

namespace pkc {

inline double f32(double value) { return static_cast<double>(static_cast<float>(value)); }

inline const double kStepHeight = f32(0.6);
inline const double kGravity = 0.08;
inline const double kYDrag = f32(0.98);
inline const double kClimbCarry = (0.2 - kGravity) * kYDrag;
inline const double kCap = f32(0.15);
inline const double kJumpVelocity = f32(.42);

struct VerticalContactRow {
    std::int64_t state, direction;
    Num plane;
    bool step = false;
    std::optional<std::string> movement_case;
    std::optional<Num> lower_height, higher_height, clearance;
};

struct StepResult {
    Num proposed, carry;
    bool ground;
    bool failed;
};

// A vertical step's failure: the state and why, with the invalid movement case or how far a missed contact was short.
struct VerticalFailure {
    std::int64_t state = 0;
    std::string reason;
    std::optional<std::string> movement_case;  // key "case"
    std::optional<Num> short_by;
};

// One tick's vertical step; jumps[t] is the config's jumpVelocity[t]. `failures`, when given, receives the
// itemized failures.
StepResult vertical_step(const std::vector<VerticalContactRow>& contacts, const std::vector<std::optional<Num>>& jumps,
                         const std::vector<bool>& sneak, const Num& threshold, std::int64_t tick, const Num& position,
                         const Num& velocity, bool on_ladder, bool grounded, double tolerance,
                         std::vector<VerticalFailure>* failures = nullptr);

// vertical_move(config, tick, velocity, on_ladder) on a vertical config's threshold, jumpVelocity and sneak.
Value vertical_move(const Object& config, std::int64_t tick, const Value& velocity, bool on_ladder);

Num vertical_carry(const Num& movement, bool on_ladder, bool previous_horizontal_collision);

// Vertical contacts as vertical_step rows (a case is a nonempty `case`, else `step`); callers have checked them.
std::vector<VerticalContactRow> vertical_rows(const std::vector<VerticalContact>& contacts);

// A ladder schedule's vertical trace with a 0.42 (f32) jump on each jump tick, not stopping on landing: the form
// append_choice traces, without a target top or occupied y bounds. Failures are not itemized; callers read only the status.
Trace trace_ladder_schedule(const ScalarState& initial, const std::vector<bool>& ladder,
                            const std::vector<bool>& sneak, const std::vector<bool>& hit,
                            const std::vector<bool>& jump, const std::vector<VerticalContact>& contacts,
                            const Num& threshold);

}  // namespace pkc
