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
// The fastest fall in one tick: the terminal speed v = (v + kGravity) * kYDrag solves to (3.92).
inline const double kTerminalFall = kGravity * kYDrag / (1 - kYDrag);
// What the first tick off an edge drops a player who stood on it (0.0784).
inline const double kRestFall = kGravity * kYDrag;
inline const double kClimbCarry = (0.2 - kGravity) * kYDrag;
inline const double kCap = f32(0.15);
inline const double kJumpVelocity = f32(.42);

struct VerticalContactRow {
    std::int64_t state, direction;
    double plane{};
    bool step = false;
    std::optional<MovementCase> movement_case;
    std::optional<double> lower_height, higher_height, clearance;
};

struct StepResult {
    double proposed{}, carry{};
    bool ground;
    bool failed;
};

// One tick's vertical step; jumps[t] is the config's jumpVelocity[t]. `failures`, when given, receives the
// itemized failures.
StepResult vertical_step(const std::vector<VerticalContactRow>& contacts,
                         const std::vector<std::optional<double>>& jumps, const std::vector<bool>& sneak,
                         double threshold, std::int64_t tick, double position, double velocity, bool on_ladder,
                         bool grounded, double tolerance, std::vector<VerticalFailure>* failures = nullptr);

// One tick's movement from `velocity`: none under the threshold, the jump impulse on a jump tick, and on a ladder at
// least -0.15 and none downward while sneaking.
double vertical_move(double threshold, const std::optional<double>& jump, bool sneak, double velocity,
                  bool on_ladder);
// The same on a vertical trace's threshold, jump velocity and sneak at `tick`.
double vertical_move(const VerticalTrace& config, std::int64_t tick, double velocity, bool on_ladder);

double vertical_carry(double movement, bool on_ladder, bool previous_horizontal_collision);

// The contacts merged by state, sorted by state: contacts on one state must agree (std::invalid_argument
// otherwise), and the first is kept.
std::vector<VerticalContact> merge_vertical_contacts(const std::vector<VerticalContact>& contacts);
// Vertical contacts as vertical_step rows (a case is a nonempty `case`, else `step`); callers have checked them.
std::vector<VerticalContactRow> vertical_rows(const std::vector<VerticalContact>& contacts);

// A traced schedule's landing and region rules: a descent through `target_top` from `min_landing_state` on gains a
// landing contact there, every ladder state must keep its height inside `occupied_y` ([lower, upper)), and
// `stop_on_landing` ends the trace at its first landing.
struct TraceOptions {
    std::optional<double> target_top;
    std::int64_t min_landing_state = 0;
    std::optional<std::pair<double, double>> occupied_y;
    bool stop_on_landing = false;
};

// The vertical trace of a ladder schedule; `jump` holds each tick's jump impulse (null on a tick without one), and the
// failures are itemized. Malformed input throws std::invalid_argument.
Trace trace_ladder_schedule(const ScalarState& initial, const std::vector<bool>& ladder,
                            const std::vector<bool>& sneak, const std::vector<bool>& hit,
                            const std::vector<std::optional<double>>& jump,
                            const std::vector<VerticalContact>& contacts, double threshold,
                            const TraceOptions& options = {});

// A jump schedule's impulses: 0.42 (f32) on each jump tick.
std::vector<std::optional<double>> jump_impulses(const std::vector<bool>& jump);

}  // namespace pkc
