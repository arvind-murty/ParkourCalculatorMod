// Stepping and ceiling case geometry and the generator helpers of movement/contact_combinations.hpp.
#pragma once

#include <cstdint>
#include <optional>
#include <set>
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
// The entries into `rectangle` (one of `face`'s regions) from off the face: per way off it (Face::ways) sharing with the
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
// The feet heights at which a face's `entries` and convex_corners can change: where a side beside it begins or ends.
class SideHeights {
public:
    explicit SideHeights(const Face& face);
    double same_as(double y) const;  // the lowest height with the same entries and corners as `y`

private:
    const Face& face_;
    std::set<double> heights_;
};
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
// One rectangle of a stepping case's position after (heuristics/stepping; not a corner's, which corner_after judges
// from its rows): its top's or underside's at the case's state, reachable, judged with R1 and R3 unless over a face
// judged_face skips.
std::optional<ReachedOption> after_rectangle(const GenerationContext& context, const CaseEvent& event,
                                             const Region& rectangle, bool jumping);
// Whether `rows` can all hold: at every state, the horizontal rows held there alone bound a region, not an inverted
// box. Geometry only; travel between states is the reach's.
bool rows_bound_regions(const std::vector<ConstraintRow>& rows);
// The region the horizontal rows held at each state alone bound there, open sides infinite; whether two parts of a move
// can hold together: rows_bound_regions of both parts' rows, from the regions of each; and where both hold the player
// then.
HeldRegions held_regions(const std::vector<ConstraintRow>& rows);
bool hold_together(const HeldRegions& a, const HeldRegions& b);
HeldRegions held_by_both(HeldRegions a, const HeldRegions& b);
// Whether the approach reach leaves room for a move's `rows`: at each state they constrain, the region of the
// horizontal rows held there alone, open sides closed by the reach at that state, meets the reach; rows that fail
// rows_bound_regions never do. A face rectangle's check is this on its region's rows. True without a gate.
bool rows_reachable(const GenerationContext& context, const std::vector<ConstraintRow>& rows, bool jumping,
                    const GateLabel& label);
// Whether every path in reach that `rows` allow is one `other` allow too: at each state `other` hold, the reachable part
// of the region `rows` hold there lies inside theirs. Reach is never too small, so true is a proof. False without a
// gate.
bool covered(const GenerationContext& context, const std::vector<ConstraintRow>& rows,
             const std::vector<ConstraintRow>& other, bool jumping);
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
