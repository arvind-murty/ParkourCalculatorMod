// Vertical movement: per-tick vertical physics and the vertical profiles of movement traces.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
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

// One tick's vertical step; jumps[t] is the config's jumpVelocity[t]. `failures`, when given, receives the
// itemized failures.
StepResult vertical_step(const std::vector<VerticalContactRow>& contacts, const std::vector<std::optional<Num>>& jumps,
                         const std::vector<bool>& sneak, const Num& threshold, std::int64_t tick, const Num& position,
                         const Num& velocity, bool on_ladder, bool grounded, double tolerance,
                         std::vector<VerticalFailure>* failures = nullptr);

// One tick's movement from `velocity`: none under the threshold, the jump impulse on a jump tick, and on a ladder at
// least -0.15 and none downward while sneaking.
Num vertical_move(const Num& threshold, const Nullable<Num>& jump, bool sneak, const Num& velocity, bool on_ladder);
// The same on a vertical trace's (or JSON vertical config's) threshold, jumpVelocity and sneak at `tick`.
Num vertical_move(const VerticalTrace& config, std::int64_t tick, const Num& velocity, bool on_ladder);
Value vertical_move(const Object& config, std::int64_t tick, const Value& velocity, bool on_ladder);

Num vertical_carry(const Num& movement, bool on_ladder, bool previous_horizontal_collision);

// The contacts merged by state, sorted by state: contacts on one state must agree (std::invalid_argument
// otherwise), and the first is kept.
std::vector<VerticalContact> merge_vertical_contacts(const std::vector<VerticalContact>& contacts);
// Vertical contacts as vertical_step rows (a case is a nonempty `case`, else `step`); callers have checked them.
std::vector<VerticalContactRow> vertical_rows(const std::vector<VerticalContact>& contacts);

// A traced schedule's landing and region rules: a descent through `target_top` from `min_landing_state` on gains a
// landing contact there, every ladder state must keep its height inside `occupied_y` ([lower, upper)), and
// `stop_on_landing` ends the trace at its first landing.
struct TraceOptions {
    std::optional<Num> target_top;
    std::int64_t min_landing_state = 0;
    std::optional<std::pair<Num, Num>> occupied_y;
    bool stop_on_landing = false;
};

// The vertical trace of a ladder schedule; `jump` holds each tick's jump impulse (null on a tick without one), and the
// failures are itemized. Malformed input throws std::invalid_argument.
Trace trace_ladder_schedule(const ScalarState& initial, const std::vector<bool>& ladder,
                            const std::vector<bool>& sneak, const std::vector<bool>& hit,
                            const std::vector<Nullable<Num>>& jump, const std::vector<VerticalContact>& contacts,
                            const Num& threshold, const TraceOptions& options = {});

// A jump schedule's impulses: 0.42 (f32) on each jump tick.
std::vector<Nullable<Num>> jump_impulses(const std::vector<bool>& jump);

}  // namespace pkc
