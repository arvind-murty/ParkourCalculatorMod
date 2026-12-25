// Leave classes and leave sets over a face's ways off, a way's rows and the drop rule (the walk-off generation builds
// from the transfer table's landing groups, the repair and the table itself).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

// How a crossing leaves toward the region the player is next in, judged by that region alone (geometry; the side
// release's SideRole judges by the arrival instead). Forward and side are tried together, backward only when neither
// has a reachable crossing. Side is the default: a crossing neither forward nor backward, and every variant of a move
// with no crossing (a jump, a ceiling hit).
enum class LeaveClass { forward, side, backward };

// The class of a crossing toward `next`, launched from `face`: each SideBound is a line (`plane`) the player crosses
// and the direction it moves (`direction`). Backward when, for one of `behind`, `next` lies entirely past `face`'s
// extent against that direction (the whole face between them); else forward when `next` lies entirely past one of
// `ahead`'s lines in its direction; else side.
LeaveClass leave_class(const Face& face, const std::vector<SideBound>& ahead, const std::vector<SideBound>& behind,
                       const Region& next);
// The class of leaving `face` by `way` (one of its ways_off) toward `next`, over the lines of the face edges the way
// touches, for backward as for forward (a side where the way is cut back at a wall is crossed by no one).
LeaveClass way_class(const Face& face, const FaceSide& way, const Region& next);
// Which of `ways` (ways_off of `face`) to leave by toward `next`, as sets of indices tried in turn (the next one only
// when no way in a set is reachable), by way_class (every way side with no `next`). First set: forward, then side
// ways; second: backward ways; an empty set is left out, so backward ways stay last even when a wall leaves no forward
// way. Each set nearest `midpoint` (x, z) first.
std::vector<std::vector<std::size_t>> leave_sets(const Face& face, const std::vector<FaceSide>& ways,
                                                 const std::optional<Region>& next,
                                                 const std::array<double, 2>& midpoint);
// The sets tried in turn from classes already found (indices into `regions`, each crossing's rectangle): forward then
// side, then backward, an empty set left out; with a `midpoint`, each class nearest it first (nearest_first), else in
// the given order. leave_sets' assembly, and that of a transfer's start variants by their landing groups.
std::vector<std::vector<std::size_t>> landing_sets(const std::vector<std::size_t>& forward,
                                                   const std::vector<std::size_t>& side,
                                                   const std::vector<std::size_t>& backward,
                                                   const std::vector<Rect>& regions,
                                                   const std::optional<std::array<double, 2>>& midpoint);
// The drop rule: every way of the first of `sets` with a way `open` accepts, in set order (none: no set has one).
// `open` is asked of every way of a set before the next set.
std::vector<std::size_t> open_ways(const std::vector<std::vector<std::size_t>>& sets,
                                   const std::function<bool(std::size_t)>& open);
// The ways `set` (indices into `regions`, each way's rectangle) nearest `midpoint` (x, z) first: its distance to the
// way's rectangle (the repair's order, and a walk-off landing group's).
std::vector<std::size_t> nearest_first(const std::vector<Rect>& regions, std::vector<std::size_t> set,
                                       const std::array<double, 2>& midpoint);
// A way's rows at `state`, named `name`: one per bound, kSolverMargin past it.
std::vector<ConstraintRow> way_rows(const FaceSide& way, std::int64_t state, const std::string& name);

}  // namespace pkc
