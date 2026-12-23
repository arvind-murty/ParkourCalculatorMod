// Stepping and ceiling case geometry and the contact generators' helpers.
#include "pkc/movement/cases.hpp"

#include <algorithm>
#include <array>
#include <cmath>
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

std::vector<TopChoice> top_choices(const GenerationContext& context, const Face& face, std::int64_t state,
                                   const std::string& name, bool jumping, bool rules) {
    std::vector<TopChoice> out;
    // The gate role: a grind's underside, else a top.
    const std::string role = name == region_rows(After::underside) ? "grind" : "top";
    for (ReachedOption& part : reachable_option(context, face, state, jumping, {face.name, role}, rules))
        out.push_back({with_part(rectangle_rows(part.rectangle, state, name), RowPart::variant),
                       std::move(part.backward), std::move(part.measures)});
    return out;
}

std::vector<TopChoice> after_choices(const GenerationContext& context, const CaseEvent& event, bool jumping) {
    const Stepping s = stepping(event);
    if (s.after == After::corner) return {TopChoice{}};
    const std::string& face = *s.face;
    const bool rules = !(context.launch && context.launch->face == face) &&
                       !(context.forward && context.forward->target_face == face);
    return top_choices(context, context_geometry(context).face(face), s.state, region_rows(s.after), jumping, rules);
}

TopChoice corner_after(const GenerationContext& context, const CaseEvent& event, const std::vector<ConstraintRow>& rows,
                       bool jumping) {
    TopChoice out;
    if (!context.forward) return out;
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

std::vector<std::vector<ConstraintRow>> ceiling_clearances(const GenerationContext& context, double feet, double top,
                                                           bool jumping, const std::optional<Region>& next) {
    // The take-off's reach centre orders the ways inside a set only; without a reach (no gate) any point does.
    std::array<double, 2> midpoint{0., 0.};
    if (const std::optional<SpaceBox> reach = approach_state(context, 0, jumping))
        midpoint = {(0. + reach->x[0] + reach->x[1]) / 2, (0. + reach->z[0] + reach->z[1]) / 2};
    std::vector<std::vector<std::vector<ConstraintRow>>> choices;  // per ceiling, its ways' rows
    for (const Face* listed : context_geometry(context).contact_faces(1, -1)) {
        const Face& option = *listed;
        if (!(feet <= option.plane && option.plane < top) ||
            !candidate_option(context, option, FaceTableKind::ceiling))
            continue;
        const GateLabel label{option.name, "take-off ceiling"};
        bool reachable = false;  // the first reachable region stops the queries
        for (const Region& r : option.regions) {
            if (rows_reachable(context, finite_rows(1, r, 0), jumping, label)) {
                reachable = true;
                break;
            }
        }
        if (!reachable) continue;
        // Its ways off toward `next`, as the walk-off and the repair leave a face: every way of the first leave set with
        // one in reach alone at the take-off.
        const std::vector<FaceSide> ways = ways_off(option);
        const std::string name = "ceiling_clear:" + option.name;
        std::vector<std::vector<ConstraintRow>> rows;
        for (std::size_t i : open_ways(leave_sets(option, ways, next, midpoint), [&](std::size_t way) {
                 return rows_reachable(context, way_rows(ways[way], 0, name), jumping, label);
             }))
            rows.push_back(with_part(way_rows(ways[i], 0, name), RowPart::variant));
        choices.push_back(std::move(rows));
    }
    // The cartesian product of the choices: one way from each ceiling's set, the last ceiling varying fastest.
    std::vector<std::vector<ConstraintRow>> product{{}};
    for (const auto& ways : choices) {
        std::vector<std::vector<ConstraintRow>> extended;
        for (const auto& prefix : product)
            for (const auto& way : ways) {
                std::vector<ConstraintRow> rows = prefix;
                rows.insert(rows.end(), way.begin(), way.end());
                extended.push_back(std::move(rows));
            }
        product = std::move(extended);
    }
    return product;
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

std::vector<ReachedOption> reachable_option(const GenerationContext& context, const Face& option, std::int64_t tick,
                                            bool jumping, const GateLabel& label, bool rules) {
    std::vector<ReachedOption> out;
    for (const Region& r : option.regions) {  // each rectangle's reachability, then the landing rules
        if (!rows_reachable(context, finite_rows(1, r, tick), jumping, label)) continue;
        ReachedOption& reached = out.emplace_back(ReachedOption{r, {}, std::nullopt});
        if (!context.forward || !rules) continue;
        const std::optional<BackwardMeasures> measured =
            backward_measures(*context.forward, reachable_part(context, r, tick, jumping));
        if (!measured) continue;
        reached.measures.push_back(*measured);
        reached.backward = judge_region(*context.forward, *measured);
    }
    return out;
}

bool rows_reachable(const GenerationContext& context, const std::vector<ConstraintRow>& rows, bool jumping,
                    const GateLabel& label) {
    if (!context.gate) return true;
    std::map<std::int64_t, std::vector<ConstraintRow>> held;  // the rows the envelope applies, by state
    for (const ConstraintRow& r : rows)
        if ((r.mode == ConstraintMode::x || r.mode == ConstraintMode::z) && r.t1 && !r.t2) held[*r.t1].push_back(r);
    for (const auto& [state, at] : held) {
        // Rows that bound no region cannot all hold (a corner's approach off its lower landing's face). The gate's
        // overlap test would pass the inverted box.
        Region r = rows_region(at);
        if (r[0] > r[2] || r[1] > r[3]) return false;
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
