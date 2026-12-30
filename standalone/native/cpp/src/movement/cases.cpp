// Stepping and ceiling case geometry and the contact generators' helpers.
#include "pkc/movement/cases.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "../schema.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/heuristics/backward.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

Axis horizontal_axis(int axis) { return axis == 0 ? Axis::x : Axis::z; }

// Rows keeping the player within an edge's run at `state`, kSolverMargin inside its ends.
std::vector<ConstraintRow> tangent_rows(const Edge& edge, std::int64_t state) {
    const ConstraintMode along = coordinate_mode(horizontal_axis(2 - edge.axis));
    return {ConstraintRow{Comparison::greater_equal, along, "case:finite", edge.lo + kSolverMargin, state},
            ConstraintRow{Comparison::less_equal, along, "case:finite", edge.hi - kSolverMargin, state}};
}

// Feet height `y` just inside a top's plane (below it) or an underside's (above it).
double clamped(const Face& face, double y) {
    return face.sign > 0 ? std::min(y, face.plane - 1e-7) : std::max(y, face.plane + 1e-7);
}

// Whether a side along `edge` has a cover rectangle at height `y` meeting the line `along` == `at` (closed), or, with
// no `at`, overlapping the edge.
bool side_at(const Edge& edge, double y, std::optional<double> at) {
    for (const Face* side : edge.sides)
        for (std::size_t k = 0; k < side->cover.size(); ++k) {
            const auto [y0, y1, h0, h1] = side_extent(*side, k);
            if (!(y0 <= y && y < y1)) continue;
            if (at ? h0 - kEdgeTolerance <= *at && *at <= h1 + kEdgeTolerance
                   : std::min(h1, edge.hi) - std::max(h0, edge.lo) > kEdgeTolerance)
                return true;
        }
    return false;
}

std::vector<ConstraintRow> named_rows(std::vector<ConstraintRow> rows, const std::string& name) {
    for (auto& row : rows) row.name = name;
    return rows;
}

}  // namespace

ConstraintRow outside_row(const Edge& edge, std::int64_t state, const std::string& name) {
    const double rhs = edge.sign > 0 ? edge.coordinate + kSolverMargin : edge.coordinate - kSolverMargin;
    return ConstraintRow{edge.sign > 0 ? Comparison::greater_equal : Comparison::less_equal,
                         coordinate_mode(horizontal_axis(edge.axis)), name, rhs, state};
}

bool exposed(const Face& face, const Edge& edge, double y) { return side_at(edge, clamped(face, y), std::nullopt); }

std::vector<Corner> convex_corners(const Face& face, std::int64_t x_direction, std::int64_t z_escape, double y) {
    y = clamped(face, y);
    const std::vector<Edge>& all = face.edges;
    std::vector<Corner> out;
    for (const Edge& x : all) {
        if (x.axis != 0 || x.sign != -x_direction) continue;
        const double z_at = z_escape > 0 ? x.hi : x.lo;
        for (const Edge& z : all) {
            if (z.axis != 2 || z.sign != z_escape || std::fabs(z.coordinate - z_at) > kEdgeTolerance) continue;
            // The Z edge runs from the corner into the face, away from the X edge's outside.
            if (std::fabs((x_direction > 0 ? z.lo : z.hi) - x.coordinate) > kEdgeTolerance) continue;
            if (side_at(x, y, z.coordinate) && side_at(z, y, x.coordinate))
                out.push_back({x, z});
        }
    }
    return out;
}

std::vector<ConstraintRow> corner_rows(const Corner& corner, std::int64_t first, std::int64_t second,
                                       std::int64_t x_direction) {
    std::vector<ConstraintRow> result{outside_row(corner.x, first), outside_row(corner.z, second)};
    for (auto& r : tangent_rows(corner.x, first)) result.push_back(r);
    ConstraintRow cross = outside_row(corner.x, second);
    cross.cmp = x_direction > 0 ? Comparison::greater_equal : Comparison::less_equal;
    // Flipped from the outside side (face - margin) to the margin past the face.
    cross.rhs = cross.rhs + x_direction * 2 * kSolverMargin;
    cross.name = "case:cross_x";
    result.push_back(std::move(cross));
    for (auto& r : tangent_rows(corner.z, second)) result.push_back(r);
    return result;
}

std::vector<ConstraintRow> rectangle_rows(const Region& rectangle, std::int64_t state, const std::string& name) {
    return named_rows(finite_rows(1, rectangle, state), name);
}

std::vector<EdgeEntry> entries(const Face& face, const Region& rectangle, double y, std::int64_t state,
                               const std::string& name) {
    std::vector<EdgeEntry> out;
    for (const FaceSide& way : face.ways)
        for (const Edge* e : touched_edges(face, way.region)) {
            if (e->axis == 1 || !exposed(face, *e, y) || !borders(*e, rectangle, way.region)) continue;
            const std::size_t k = e->axis == 0 ? 0 : 1;
            std::vector<ConstraintRow> rows = with_part(way_rows(way, state, name), RowPart::variant);
            const ConstraintMode mode = k == 0 ? ConstraintMode::x : ConstraintMode::z;
            const Comparison cmp = e->sign > 0 ? Comparison::greater_equal : Comparison::less_equal;
            std::stable_partition(rows.begin(), rows.end(),
                                  [&](const ConstraintRow& r) { return r.mode == mode && r.cmp == cmp; });
            out.push_back(EdgeEntry{*e, std::move(rows)});
            break;
        }
    return out;
}

SideHeights::SideHeights(const Face& face) : face_(face), heights_{-std::numeric_limits<double>::infinity()} {
    for (const Edge& edge : face.edges)
        for (const Face* side : edge.sides)
            for (std::size_t k = 0; k < side->cover.size(); ++k) {
                const auto [low, high, from, to] = side_extent(*side, k);
                heights_.insert(low), heights_.insert(high);
            }
}

// A side counts from its bottom up to under its top (side_at), so nothing changes from one of the heights to the next.
double SideHeights::same_as(double y) const { return *std::prev(heights_.upper_bound(clamped(face_, y))); }

bool judged_face(const GenerationContext& context, const std::string& face) {
    return !(context.launch && context.launch->face == face) &&
           !(context.forward && context.forward->target_face == face);
}

std::optional<ReachedOption> after_rectangle(const GenerationContext& context, const CaseEvent& event,
                                             const Region& rectangle, bool jumping) {
    const Stepping s = stepping(event);
    const std::string& face = *s.face;
    return reachable_rectangle(context, rectangle, s.state, jumping,
                               {face, s.after == After::underside ? "grind" : "top"}, judged_face(context, face));
}

TopChoice corner_after(const GenerationContext& context, const CaseEvent& event, const std::vector<ConstraintRow>& rows,
                       bool jumping) {
    TopChoice out;
    // A corner blip or corner blip-up ends over its lower face (retained_launch); a corner jump cancel over none.
    if (!context.forward || (event.lower_face && !judged_face(context, *event.lower_face))) return out;
    const Stepping s = stepping(event);
    const std::optional<SpaceBox> reach = approach_state(context, s.state, jumping);
    if (!reach) return out;
    const std::optional<Region> part = within(rows_region(after_rows(event, rows)), *reach);
    if (!part) return out;
    const std::optional<BackwardMeasures> measured = backward_measures(*context.forward, part);
    if (!measured) return out;
    out.measures.push_back(*measured);
    out.backward = judge_region(*context.forward, *measured);
    return out;
}

ContactEvent contact_event(const Face& option, Axis axis, std::int64_t direction, std::int64_t offset,
                           ContactRole role, std::optional<std::string> block_id) {
    ContactEvent event;
    event.offset = offset;
    event.axis = axis;
    event.direction = direction;
    event.plane = option.plane;
    event.role = role;
    // Ladder geometry has no face table: its faces are named by their surface id, and its callers add the boxes.
    event.face = option.name.empty() ? option.id : option.name;
    event.block_id = std::move(block_id);
    return event;
}

std::optional<ReachedOption> reachable_rectangle(const GenerationContext& context, const Region& rectangle,
                                                 std::int64_t tick, bool jumping, const GateLabel& label, bool rules) {
    // Its reachability, then the landing rules.
    if (!rows_reachable(context, finite_rows(1, rectangle, tick), jumping, label)) return std::nullopt;
    ReachedOption reached{rectangle, {}, std::nullopt};
    if (!context.forward || !rules) return reached;
    const std::optional<BackwardMeasures> measured =
        backward_measures(*context.forward, reachable_part(context, rectangle, tick, jumping));
    if (!measured) return reached;
    reached.measures.push_back(*measured);
    reached.backward = judge_region(*context.forward, *measured);
    return reached;
}

std::vector<ReachedOption> reachable_option(const GenerationContext& context, const Face& option, std::int64_t tick,
                                            bool jumping, const GateLabel& label, bool rules) {
    std::vector<ReachedOption> out;
    for (const Region& r : option.regions)
        if (std::optional<ReachedOption> reached = reachable_rectangle(context, r, tick, jumping, label, rules))
            out.push_back(std::move(*reached));
    return out;
}

namespace {

// Whether a row is a horizontal one held at one state.
bool held_alone(const ConstraintRow& r) {
    return (r.mode == ConstraintMode::x || r.mode == ConstraintMode::z) && r.t1 && !r.t2;
}

// The horizontal rows held at one state, by state.
std::map<std::int64_t, std::vector<ConstraintRow>> held_by_state(const std::vector<ConstraintRow>& rows) {
    std::map<std::int64_t, std::vector<ConstraintRow>> held;
    for (const ConstraintRow& r : rows)
        if (held_alone(r)) held[*r.t1].push_back(r);
    return held;
}

}  // namespace

HeldRegions held_regions(const std::vector<ConstraintRow>& rows) {
    HeldRegions out;
    for (const ConstraintRow& row : rows) {  // not held_by_state: the transfer table asks this of every variant
        if (!held_alone(row)) continue;
        auto at = std::find_if(out.begin(), out.end(), [&](const auto& held) { return held.first == *row.t1; });
        if (at == out.end()) at = out.insert(at, {*row.t1, kUnbounded});
        narrow(at->second, row);
    }
    return out;
}

bool hold_together(const HeldRegions& a, const HeldRegions& b) {
    const auto holds = [](const auto& held) {
        const Region& r = held.second;
        return r[0] <= r[2] && r[1] <= r[3];
    };
    if (!std::all_of(a.begin(), a.end(), holds) || !std::all_of(b.begin(), b.end(), holds)) return false;
    for (const auto& [state, r] : a)
        for (const auto& [other, o] : b)
            if (state == other && !within(r, o)) return false;
    return true;
}

HeldRegions held_by_both(HeldRegions a, const HeldRegions& b) {
    for (const auto& [state, r] : b) {
        const auto same = std::find_if(a.begin(), a.end(), [&](const auto& held) { return held.first == state; });
        if (same == a.end()) a.push_back({state, r});
        else same->second = within(same->second, r).value();
    }
    return a;
}

bool rows_bound_regions(const std::vector<ConstraintRow>& rows) { return hold_together(held_regions(rows), {}); }

bool rows_reachable(const GenerationContext& context, const std::vector<ConstraintRow>& rows, bool jumping,
                    const GateLabel& label) {
    if (!context.gate) return true;
    // Rows that bound no region cannot all hold (a corner's approach off its lower landing's face). The gate's overlap
    // test would pass the inverted box.
    if (!rows_bound_regions(rows)) return false;
    for (const auto& [state, at] : held_by_state(rows)) {  // the rows the envelope applies, by state
        Region r = rows_region(at);
        // Open sides closed by the reach, so the gate records a finite box; with no reach the query records none.
        if (std::any_of(r.begin(), r.end(), [](double v) { return std::isinf(v); }))
            if (const std::optional<SpaceBox> reach = approach_state(context, state, jumping))
                r = rows_region(at, *reach);
        // The state itself, not the tick's Y phase (the same x/z): a move can end on the approach's last state.
        if (!bounds_allowed_many(context, {Box{r[0], 0., r[1], r[2], 0., r[3]}}, state, label, jumping,
                                 {MovementPhase::state})[0])
            return false;
    }
    return true;
}

bool covered(const GenerationContext& context, const std::vector<ConstraintRow>& rows,
             const std::vector<ConstraintRow>& other, bool jumping) {
    if (!context.gate) return false;
    // A row that names no one state's x or z is not compared by region: both must have it.
    for (const ConstraintRow& r : other)
        if (!held_alone(r) && std::find(rows.begin(), rows.end(), r) == rows.end()) return false;
    const auto own = held_by_state(rows);
    for (const auto& [state, at] : held_by_state(other)) {
        const auto held = own.find(state);
        const std::optional<Region> part = reachable_part(
            context, rows_region(held == own.end() ? std::vector<ConstraintRow>{} : held->second), state, jumping);
        if (!part) return true;  // `rows` allow no path
        const Region allowed = rows_region(at);
        if ((*part)[0] < allowed[0] || (*part)[1] < allowed[1] || (*part)[2] > allowed[2] || (*part)[3] > allowed[3])
            return false;
    }
    return true;
}

bool choice_reachable(const GenerationContext& context, const MovementChoice& choice, bool jumping,
                      const GateLabel& label) {
    return !context.gate || context.gate->rows_together(context, choice, jumping, label);
}

bool corner_crossing_reachable(const GenerationContext& context, const std::vector<ConstraintRow>& rows,
                               std::int64_t first, bool jumping, const GateLabel& label) {
    if (!context.gate) return true;
    auto held = [&](std::int64_t state, ConstraintMode mode) {
        std::vector<ConstraintRow> out;
        for (const ConstraintRow& r : rows)
            if (r.mode == mode && r.t1 == state && !r.t2) out.push_back(r);
        return rows_region(out);
    };
    // The corner's tangent rows bound both sides of x at first + 1 and of z at first, so the box is finite.
    const Region x = held(first + 1, ConstraintMode::x), z = held(first, ConstraintMode::z);
    return bounds_allowed_many(context, {Box{x[0], 0., z[1], x[2], 0., z[3]}}, first, label, jumping,
                               {MovementPhase::x})[0];
}

}  // namespace pkc
