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

// The rows and region choices holding the player on one part of reachable_option (`backward` its verdict, `measures`
// its regions' R1 and R3 measures when asked for).
struct TopChoice {
    std::vector<ConstraintRow> rows;
    std::vector<RegionChoice> regions;
    std::optional<BackwardVerdict> backward;
    std::vector<BackwardMeasures> measures;
};
// The rows holding the player within the bounding rectangle of `regions` of `face` at `state`, named `name`, and with
// more than one region and the context's region items the choice among them (no verdict or measures).
TopChoice top_choice(const GenerationContext& context, const Face& face, const std::vector<Region>& regions,
                     std::int64_t state, const std::string& name);
// A TopChoice per part of the reachable regions of `face` (a top, or a grind's underside) at `state`, its rows named
// `name`: the passed regions first, then the backward ones. `rules` as reachable_option's.
std::vector<TopChoice> top_choices(const GenerationContext& context, const Face& face, std::int64_t state,
                                   const std::string& name, bool jumping, bool rules = false);
// The reachable parts of a stepping case's position after (heuristics/stepping): its top's or underside's rectangles at
// the case's state, judged with R1 and R3 unless on the launch face (its hops are the take-off search's) or the
// decision's anchor. A corner's position after is bounded by its own rows, built per corner: one empty choice, judged
// by corner_after.
std::vector<TopChoice> after_choices(const GenerationContext& context, const CaseEvent& event, bool jumping);
// A corner case's position after, judged at an ordinary decision: the region its `rows` bound at the case's state
// (after_rows: past the corner, beside the Z edge along its run), its far Z side closed by the approach reach there.
// Only the verdict and measures are set; nothing is judged without a known reach (the region is unbounded).
TopChoice corner_after(const GenerationContext& context, const CaseEvent& event, const std::vector<ConstraintRow>& rows,
                       bool jumping);
// Row sets keeping a step's, slab boost's or corner jump cancel's take-off from `feet` out from under every low
// ceiling below `top` (one outside row per exposed edge per ceiling).
std::vector<std::vector<ConstraintRow>> ceiling_clearances(const GenerationContext& context, double feet, double top,
                                                           bool jumping);
// The top faces at or below `feet` under a corner jump cancel's jump tick, in table order: those at `feet` are the
// faces it lands on in two inputs (the airtime table).
std::vector<const Face*> corner_ledge_faces(const GenerationContext& context, const Corner& corner,
                                            std::int64_t x_direction, double feet);

// The contact with `option` at `offset`, named by `block_id` when given.
ContactEvent contact_event(const Face& option, Axis axis, std::int64_t direction, std::int64_t offset, ContactRole role,
                           std::optional<std::string> block_id = std::nullopt);
std::vector<RegionChoice> region_choices(const GenerationContext& context, const ContactEvent& event);
// One part of an option's reachable regions: those the landing rules pass, or those they call backward at an
// ordinary decision, with the verdict of the one that needs least (heuristics/backward.hpp).
struct ReachedOption {
    Face face;
    std::vector<BackwardMeasures> measures;  // each region's R1 and R3 measures, when asked for and not all off
    std::optional<BackwardVerdict> backward;
};
// The option's regions reachable at `tick`, in at most two parts: the passed ones first, then the backward ones (O10).
// Only with `rules` do R1 and R3 judge its regions (a landing, a ceiling hit, a stepping case's position after, never
// on the launch face or the anchor's face); without, every reachable region passes.
std::vector<ReachedOption> reachable_option(const GenerationContext& context, const Face& option, std::int64_t tick,
                                            bool jumping, const GateLabel& label, bool rules = false);
// Whether the approach reach leaves room for a move's `rows`: at each state they constrain, the region of the
// horizontal rows held there alone, open sides closed by the reach at that state, meets the reach; rows bounding no
// region at a state never do. A face rectangle's check is this on its region's rows. Each reach it closes open sides
// with goes to the context's observe_approach first. True without a gate.
bool rows_reachable(const GenerationContext& context, const std::vector<ConstraintRow>& rows, bool jumping,
                    const GateLabel& label);
// A corner move's own extra check: in the X phase of its `first` tick the player is at the next state's x and still at
// state `first`'s z, which `rows` (the move's, with corner_rows over first and first + 1) put over the face. Both
// per-state regions lie off the face, so rows_reachable never meets that point or its travel distance. Whether the
// approach reach meets it. True without a gate.
bool corner_crossing_reachable(const GenerationContext& context, const std::vector<ConstraintRow>& rows,
                               std::int64_t first, bool jumping, const GateLabel& label);

}  // namespace pkc
