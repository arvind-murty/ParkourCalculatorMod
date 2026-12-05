// Stepping and ceiling case geometry and the contact generators' helpers.
#include "pkc/movement/cases.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <tuple>

#include "../schema.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

double n(const Value& v) { return num(v).value; }

const char* axis_name(int axis) { return axis == 0 ? "X" : "Z"; }

// Rows keeping the player within an edge's run at `state`, kSolverMargin inside its ends.
Array tangent_rows(const Edge& edge, std::int64_t state) {
    const char* along = axis_name(2 - edge.axis);
    return {object({{"mode", text(along)}, {"t1", integer_value(state)}, {"cmp", text("GE")},
                    {"rhs", value(add(edge.lo, flt(kSolverMargin)))}, {"name", text("case:finite")}}),
            object({{"mode", text(along)}, {"t1", integer_value(state)}, {"cmp", text("LE")},
                    {"rhs", value(sub(edge.hi, flt(kSolverMargin)))}, {"name", text("case:finite")}})};
}

// Feet height `y` just inside a top's plane (below it) or an underside's (above it).
double clamped(const Face& face, double y) {
    const double plane = n(face.plane);
    return face.sign > 0 ? std::min(y, plane - 1e-7) : std::max(y, plane + 1e-7);
}

// Whether a side along `edge` has a cover rectangle at height `y` meeting the line `along` == `at` (closed), or, with
// no `at`, overlapping the edge.
bool side_at(const SceneGeometry& geometry, const Face& face, const Edge& edge, double y, std::optional<double> at) {
    for (const Face* side : geometry.sides(face, edge))
        for (std::size_t k = 0; k < side->cover.size(); ++k) {
            const auto [y0, y1, h0, h1] = side_extent(*side, k);
            if (!(y0 <= y && y < y1)) continue;
            if (at ? h0 - kEdgeTolerance <= *at && *at <= h1 + kEdgeTolerance
                   : std::min(h1, edge.hi.value) - std::max(h0, edge.lo.value) > kEdgeTolerance)
                return true;
        }
    return false;
}

Value with_name(const Value& row, const std::string& name) { return object(with(fields(row), "name", text(name))); }

}  // namespace

Value outside_row(const Edge& edge, std::int64_t state, const std::string& name) {
    const Num rhs = edge.sign > 0 ? add(edge.coordinate, flt(kSolverMargin)) : sub(edge.coordinate, flt(kSolverMargin));
    return object({{"mode", text(axis_name(edge.axis))}, {"t1", integer_value(state)},
                   {"cmp", text(edge.sign > 0 ? "GE" : "LE")}, {"rhs", value(rhs)}, {"name", text(name)}});
}

bool exposed(const GenerationContext& context, const Face& face, const Edge& edge, double y) {
    return side_at(context_geometry(context), face, edge, clamped(face, y), std::nullopt);
}

std::vector<Corner> convex_corners(const GenerationContext& context, const Face& face, std::int64_t x_direction,
                                   std::int64_t z_escape, double y) {
    const SceneGeometry& geometry = context_geometry(context);
    y = clamped(face, y);
    const std::vector<Edge> all = edges(face);
    std::vector<Corner> out;
    for (const Edge& x : all) {
        if (x.axis != 0 || x.sign != -x_direction) continue;
        const Num& z_at = z_escape > 0 ? x.hi : x.lo;
        for (const Edge& z : all) {
            if (z.axis != 2 || z.sign != z_escape || std::fabs(z.coordinate.value - z_at.value) > kEdgeTolerance) continue;
            // The Z edge runs from the corner into the face, away from the X edge's outside.
            if (std::fabs((x_direction > 0 ? z.lo : z.hi).value - x.coordinate.value) > kEdgeTolerance) continue;
            if (side_at(geometry, face, x, y, z.coordinate.value) && side_at(geometry, face, z, y, x.coordinate.value))
                out.push_back({x, z});
        }
    }
    return out;
}

Array corner_rows(const Corner& corner, std::int64_t first, std::int64_t second, std::int64_t x_direction) {
    Array result{outside_row(corner.x, first), outside_row(corner.z, second)};
    for (auto& r : tangent_rows(corner.x, first)) result.push_back(r);
    Object cross = fields(outside_row(corner.x, second));
    put(cross, "cmp", text(x_direction > 0 ? "GE" : "LE"));
    // Flipped from the outside side (face - margin) to the margin past the face.
    put(cross, "rhs", value(add(num(at(cross, "rhs")), flt(x_direction * 2 * kSolverMargin))));
    put(cross, "name", text("case:cross_x"));
    result.push_back(object(std::move(cross)));
    for (auto& r : tangent_rows(corner.z, second)) result.push_back(r);
    return result;
}

std::vector<std::pair<Array, Array>> top_choices(const GenerationContext& context, const Face& face, std::int64_t state,
                                                 const std::string& name, bool jumping) {
    auto option = reachable_option(context, face, state, jumping,
                                   {{"owner", text(face.name)},
                                    {"role", text(name == "case:lower_landing" ? "lower landing" : "top")}});
    if (!option) return {};
    Array rows;
    for (const auto& r : finite_rows(1, items(bounding_region(option->regions)), {{"t1", integer_value(state)}}))
        rows.push_back(with_name(r, name));
    Array choices;
    if (option->regions.size() > 1 && context.region_items) {
        Array options;
        for (const auto& region : option->regions) {
            Array named;
            for (const auto& r : finite_rows(1, items(region), {{"t1", integer_value(state)}}))
                named.push_back(with_name(r, name));
            options.push_back(array(std::move(named)));
        }
        choices.push_back(object({{"offset", integer_value(state)}, {"face", text(face.name)},
                                  {"options", array(std::move(options))}}));
    }
    return {{std::move(rows), std::move(choices)}};
}

std::vector<Array> ceiling_clearances(const GenerationContext& context, double feet, double top, bool jumping) {
    std::vector<Array> choices;
    for (const auto& option : context_geometry(context).contact_faces(1, -1)) {
        if (!(feet <= n(option.plane) && n(option.plane) < top) || !candidate_option(context, option, "ceiling"))
            continue;
        const Object label{{"owner", text(option.name)}, {"role", text("take-off ceiling")}};
        bool reachable = false;  // the first reachable region stops the queries
        for (const auto& rv : option.regions) {
            const Array& r = items(rv);
            if (bounds_allowed_many(context, {Array{r[0], integer_value(0), r[1], r[2], integer_value(0), r[3]}}, 0,
                                    label, jumping, {"Y"})[0]) {
                reachable = true;
                break;
            }
        }
        if (!reachable) continue;
        Array rows;
        std::set<std::tuple<int, std::int64_t, double>> sides;
        for (const Edge& edge : edges(option))
            if (exposed(context, option, edge, n(option.plane))) {
                Value row = outside_row(edge, 0, "ceiling_clear:" + option.name);
                if (sides.insert({edge.axis, edge.sign, n(at(fields(row), "rhs"))}).second) rows.push_back(std::move(row));
            }
        choices.push_back(std::move(rows));
    }
    // The cartesian product of the choices: one row from each ceiling's set, the last ceiling varying fastest.
    std::vector<Array> product{Array{}};
    for (const Array& rows : choices) {
        std::vector<Array> next;
        for (const Array& prefix : product)
            for (const auto& row : rows) {
                Array extended = prefix;
                extended.push_back(row);
                next.push_back(std::move(extended));
            }
        product = std::move(next);
    }
    return product;
}

std::vector<double> corner_ledges(const GenerationContext& context, const Corner& corner, std::int64_t x_direction,
                                  double feet) {
    double lo = -INFINITY, hi = INFINITY;
    std::optional<double> z;
    for (const auto& rv : corner_rows(corner, 0, 1, x_direction)) {
        const Object& r = fields(rv);
        if (as_int(at(r, "t1")) != 1) continue;
        const std::string& mode = as_text(at(r, "mode"));
        const double rhs = n(at(r, "rhs"));
        if (mode == "X" && as_text(at(r, "cmp")) == "GE") lo = std::max(lo, rhs);
        if (mode == "X" && as_text(at(r, "cmp")) == "LE") hi = std::min(hi, rhs);
        if (mode == "Z" && !z) z = rhs;
    }
    std::set<double> planes;
    for (const auto& option : context_top_faces(context))
        if (n(option.plane) <= feet)
            for (const auto& rv : option.regions) {
                const Array& r = items(rv);
                if (n(r[0]) <= hi && n(r[2]) >= lo && n(r[1]) <= *z && *z <= n(r[3])) planes.insert(n(option.plane));
            }
    return {planes.begin(), planes.end()};
}

Value contact_event(const Face& option, const std::string& axis, std::int64_t direction, std::int64_t offset,
                    const std::string& role, Object extra) {
    // Ladder geometry has no face table: its faces are named by their surface id.
    Object event{{"offset", integer_value(offset)}, {"axis", text(axis)},
                 {"direction", integer_value(direction)}, {"plane", option.plane}, {"boxes", array(option.boxes)},
                 {"regions", array(option.regions)}, {"role", text(role)},
                 {"face", text(option.name.empty() ? option.id : option.name)}};
    for (auto& f : extra) event.push_back(std::move(f));
    return object(std::move(event));
}

Array region_choices(const GenerationContext& context, const Value& event_value) {
    const Object& event = fields(event_value);
    const Array& regions = items(at(event, "regions"));
    if (regions.size() == 1 || !context.region_items) return {};
    const std::string& axis = as_text(at(event, "axis"));
    const std::int64_t offset = as_int(at(event, "offset")) +
                                (axis == "Z" || (axis == "Y" && json_equal(get_or_null(event, "role"), text("step"))));
    Array options;
    for (const auto& r : regions)
        options.push_back(array(finite_rows(axis == "X" ? 0 : axis == "Y" ? 1 : 2, items(r),
                                            {{"t1", integer_value(offset)}})));
    return {object({{"offset", integer_value(offset)}, {"face", at(event, "face")}, {"options", array(std::move(options))}})};
}

std::optional<Face> reachable_option(const GenerationContext& context, const Face& option,
                                           std::int64_t tick, bool jumping, const Object& label) {
    Face kept = option;
    kept.regions.clear();
    for (const auto& rv : option.regions) {  // each region's reachability, then its O10 check
        const Array& r = items(rv);
        const Array bounds{r[0], integer_value(0), r[1], r[2], integer_value(0), r[3]};
        if (bounds_allowed_many(context, {bounds}, tick, label, jumping, {"Y"})[0] &&
            !behind_decision(context, r, tick, jumping, label))
            kept.regions.push_back(rv);
    }
    if (kept.regions.empty()) return std::nullopt;
    return kept;
}

}  // namespace pkc
