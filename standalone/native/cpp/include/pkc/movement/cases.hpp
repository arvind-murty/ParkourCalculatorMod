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

// Zero or one (rows, region choices) holding the player on the reachable regions of `face` at `state`.
std::vector<std::pair<std::vector<ConstraintRow>, std::vector<RegionChoice>>> top_choices(
    const GenerationContext& context, const Face& face, std::int64_t state, const std::string& name, bool jumping);
// Row sets keeping a step's, slab boost's or corner jump cancel's take-off from `feet` out from under every low
// ceiling below `top` (one outside row per exposed edge per ceiling).
std::vector<std::vector<ConstraintRow>> ceiling_clearances(const GenerationContext& context, double feet, double top,
                                                           bool jumping);
// The planes, ascending, of the top faces at or below `feet` under a corner jump cancel's jump tick.
std::vector<double> corner_ledges(const GenerationContext& context, const Corner& corner, std::int64_t x_direction,
                                  double feet);

// The contact with `option` at `offset`, named by `block_id` when given.
ContactEvent contact_event(const Face& option, Axis axis, std::int64_t direction, std::int64_t offset, ContactRole role,
                           std::optional<std::string> block_id = std::nullopt);
std::vector<RegionChoice> region_choices(const GenerationContext& context, const ContactEvent& event);
// The option with only its regions reachable at `tick` and not behind the decision (O10). A landing passes
// `measures`: the backward rules then also drop regions, and it receives each kept region's measures.
std::optional<Face> reachable_option(const GenerationContext& context, const Face& option, std::int64_t tick,
                                     bool jumping, const GateLabel& label,
                                     std::vector<BackwardMeasures>* measures = nullptr);

}  // namespace pkc
