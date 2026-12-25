// Stepping and ceiling case geometry and the generator helpers of movement/contact_combinations.hpp.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

// The row keeping the player outside an edge's line at `state`: past it by kSolverMargin on the `sign` side.
ConstraintRow outside_row(const Edge& edge, std::int64_t state, const std::string& name = "case:outside");
// Whether `face` (a top or underside) has a side along `edge` at feet height `y`, clamped just inside the face's plane.
bool exposed(const Face& face, const Edge& edge, double y);

// A convex corner of a top face: the X edge a corner case enters across and the Z edge it passes.
struct Corner {
    Edge x, z;
};
// The convex corners of `face` entered across its X edge facing -x_direction and passed at its Z edge facing
// z_escape, whose two sides are exposed at the corner at feet height `y`.
std::vector<Corner> convex_corners(const Face& face, std::int64_t x_direction, std::int64_t z_escape, double y);
std::vector<ConstraintRow> corner_rows(const Corner& corner, std::int64_t first, std::int64_t second,
                                       std::int64_t x_direction);

// The rows holding the player on one reachable rectangle of a face (`backward` its verdict, `measures` its R1 and R3
// measures when asked for).
struct TopChoice {
    std::vector<ConstraintRow> rows;
    std::optional<BackwardVerdict> backward;
    std::vector<BackwardMeasures> measures;
};
// The rows holding the player within `rectangle` of a top or underside at `state`, named `name`.
std::vector<ConstraintRow> rectangle_rows(const Region& rectangle, std::int64_t state, const std::string& name);
// The entries into `rectangle` (one of `face`'s regions) from off the face: per way off it (ways_off) sharing with the
// rectangle an edge whose side is exposed at feet height `y`, the way's rows at `state` named `name`, the shared edge's
// row first (the side entered, which side_variants reads). The edge and the rectangle are chosen together (user): a
// way and a rectangle sharing no edge are no entry. A rectangle shares at most one edge line with a way (it is convex).
// Each entry carries that shared edge (the line it crosses, at the face's own coordinate).
struct EdgeEntry {
    Edge edge;
    std::vector<ConstraintRow> rows;
};
std::vector<EdgeEntry> entries(const Face& face, const Region& rectangle, double y, std::int64_t state,
                               const std::string& name);
// A TopChoice per reachable rectangle of `face` (a top, or a grind's underside) at `state` (reachable_option), its rows
// named `name`. `rules` as reachable_option's.
std::vector<TopChoice> top_choices(const GenerationContext& context, const Face& face, std::int64_t state,
                                   const std::string& name, bool jumping, bool rules = false);
// The reachable rectangles of a stepping case's position after (heuristics/stepping): its top's or underside's at the
// case's state, judged with R1 and R3 unless on the launch face (its hops are the take-off search's) or the decision's
// anchor. A corner's position after is bounded by its own rows, built per corner: one empty choice, judged by
// corner_after.
std::vector<TopChoice> after_choices(const GenerationContext& context, const CaseEvent& event, bool jumping);
// Whether the landing rules judge a region over `face`, the face a move's landing or position after lies over: never
// the launch face (hops back onto it are the hop hold's, O11) nor the decision's target face (any reachable part of it
// reaches the anchor).
bool judged_face(const GenerationContext& context, const std::string& face);
// A corner case's position after, judged at an ordinary decision: the region its `rows` bound at the case's state
// (after_rows: past the corner, beside the Z edge along its run), its far Z side closed by the approach reach there.
// Only the verdict and measures are set; nothing is judged without a known reach (the region is unbounded), nor for a
// corner blip or corner blip-up ending over a face judged_face skips (its lower face, retained_launch).
TopChoice corner_after(const GenerationContext& context, const CaseEvent& event, const std::vector<ConstraintRow>& rows,
                       bool jumping);

// The contact with `option` at `offset`, named by `block_id` when given. It carries no regions: its program's rows hold
// its rectangle (ladder geometry adds its own).
ContactEvent contact_event(const Face& option, Axis axis, std::int64_t direction, std::int64_t offset, ContactRole role,
                           std::optional<std::string> block_id = std::nullopt);
// One reachable rectangle of an option, with its R1 and R3 measures (when asked for and not all off) and the landing
// rules' verdict when they call it backward at an ordinary decision (heuristics/backward.hpp).
struct ReachedOption {
    Region rectangle;
    std::vector<BackwardMeasures> measures;
    std::optional<BackwardVerdict> backward;
};
// Each of the option's rectangles reachable at `tick`, in face order, each its own choice (O10 judges each). Only with
// `rules` do R1 and R3 judge them (a landing, a ceiling hit, a stepping case's position after, never on the launch face
// or the anchor's face); without, every reachable rectangle passes.
std::vector<ReachedOption> reachable_option(const GenerationContext& context, const Face& option, std::int64_t tick,
                                            bool jumping, const GateLabel& label, bool rules = false);
// One of them: `rectangle` when reachable at `tick` (its finite rows' reach, under `label`), judged as above.
std::optional<ReachedOption> reachable_rectangle(const GenerationContext& context, const Region& rectangle,
                                                 std::int64_t tick, bool jumping, const GateLabel& label, bool rules);
// One rectangle of a stepping case's position after (not a corner's), checked and judged as after_choices does its
// face's.
std::optional<ReachedOption> after_rectangle(const GenerationContext& context, const CaseEvent& event,
                                             const Region& rectangle, bool jumping);
// Whether `rows` can all hold: at every state, the horizontal rows held there alone bound a region, not an inverted
// box. Geometry only; travel between states is the reach's.
bool rows_bound_regions(const std::vector<ConstraintRow>& rows);
// Whether the approach reach leaves room for a move's `rows`: at each state they constrain, the region of the
// horizontal rows held there alone, open sides closed by the reach at that state, meets the reach; rows that fail
// rows_bound_regions never do. A face rectangle's check is this on its region's rows. True without a gate.
bool rows_reachable(const GenerationContext& context, const std::vector<ConstraintRow>& rows, bool jumping,
                    const GateLabel& label);
// Whether a built move's rows reach together, its constrained states within reach of each other with its own push and
// friction (InteractionGate::rows_together); every generator asks it of each move it builds. True without a gate.
bool choice_reachable(const GenerationContext& context, const MovementChoice& choice, bool jumping,
                      const GateLabel& label);
// A corner move's own extra check: in the X phase of its `first` tick the player is at the next state's x and still at
// state `first`'s z, which `rows` (the move's, with corner_rows over first and first + 1) put over the face. Both
// per-state regions lie off the face, so rows_reachable never meets that point or its travel distance. Whether the
// approach reach meets it. True without a gate.
bool corner_crossing_reachable(const GenerationContext& context, const std::vector<ConstraintRow>& rows,
                               std::int64_t first, bool jumping, const GateLabel& label);

}  // namespace pkc
