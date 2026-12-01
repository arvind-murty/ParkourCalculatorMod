#include "pkc/frame/moves.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>

#include "pkc/frame/held_strats.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "../schema.hpp"
#include "../value_ops.hpp"

namespace pkc::frame {
namespace {

using Rect = std::array<double, 4>;  // [x lo, z lo, x hi, z hi]

Rect bounding_value(const Array& regions) {
    Rect out{INFINITY, INFINITY, -INFINITY, -INFINITY};
    for (const Value& r : regions)
        for (int k = 0; k < 4; ++k) {
            const double v = num(items(r).at(static_cast<std::size_t>(k))).value;
            out[k] = k < 2 ? std::min(out[k], v) : std::max(out[k], v);
        }
    return out;
}

Rect bounding(const std::vector<Region>& regions) {
    Rect out{INFINITY, INFINITY, -INFINITY, -INFINITY};
    for (const Region& r : regions)
        for (int k = 0; k < 4; ++k) out[k] = k < 2 ? std::min(out[k], r[k].value) : std::max(out[k], r[k].value);
    return out;
}

// Where a case heads: the expanded boxes of its event (the face a slab boost steps onto, the ceiling a grind enters
// under), in player space.
std::optional<Rect> case_region(const CaseEvent& event) {
    Array solids;
    for (const Box& b : event.boxes)
        solids.push_back(array({real(b[0].value), real(b[1].value), real(b[2].value), real(b[3].value),
                                real(b[4].value), real(b[5].value)}));
    if (solids.empty()) return std::nullopt;
    const SceneGeometry geometry(array(std::move(solids)));
    Rect out{INFINITY, INFINITY, -INFINITY, -INFINITY};
    for (const NumBox& b : geometry.boxes()) {
        out[0] = std::min(out[0], b[0].value);
        out[1] = std::min(out[1], b[2].value);
        out[2] = std::max(out[2], b[3].value);
        out[3] = std::max(out[3], b[5].value);
    }
    return out;
}

// The region of the last contact event `child` added to `parent`.
std::optional<Rect> end_region(const Program& parent, const Program& child) {
    const auto& events = child.profile.contact_events;
    std::optional<Rect> last;
    for (std::size_t i = parent.profile.contact_events.size(); i < events.size(); ++i) {
        if (!events[i].regions || events[i].regions->empty()) continue;
        last = bounding(*events[i].regions);
    }
    return last;
}

double distance(const Rect& r, const std::array<double, 2>& p) {
    const double dx = std::max({0., r[0] - p[0], p[0] - r[2]});
    const double dz = std::max({0., r[1] - p[1], p[1] - r[3]});
    return std::hypot(dx, dz);
}

std::array<double, 2> centre(const Rect& r) { return {(r[0] + r[2]) / 2, (r[1] + r[3]) / 2}; }

// Where `program` departs from: the face it stands on; in the air after a case that came at or after its take-off,
// where that case heads (the face a slab boost steps onto, the ceiling a grind enters under).
std::optional<Rect> departure_region(const GenerationContext& context, const Program& program) {
    if (std::optional<Rect> face = face_region(context, program)) return face;
    const std::vector<bool>& grounded = program.profile.grounded;
    const auto& cases = program.profile.case_events;
    if (cases.empty() || grounded.empty() || grounded.back()) return std::nullopt;
    std::int64_t takeoff = static_cast<std::int64_t>(grounded.size()) - 1;
    while (takeoff >= 0 && !grounded[static_cast<std::size_t>(takeoff)]) --takeoff;
    if (cases.back().input < takeoff) return std::nullopt;
    return case_region(cases.back());
}

// The arc length along the polyline `route` of its point nearest `p` (the first such point on ties).
double route_position(const std::vector<std::array<double, 2>>& route, const std::array<double, 2>& p) {
    double best = INFINITY, at = 0., arc = 0.;
    for (std::size_t i = 0; i + 1 < route.size(); ++i) {
        const double sx = route[i + 1][0] - route[i][0], sz = route[i + 1][1] - route[i][1];
        const double length = std::hypot(sx, sz);
        const double t = length > 0.
            ? std::clamp(((p[0] - route[i][0]) * sx + (p[1] - route[i][1]) * sz) / (length * length), 0., 1.)
            : 0.;
        const double d = std::hypot(route[i][0] + t * sx - p[0], route[i][1] + t * sz - p[1]);
        if (d < best) best = d, at = arc + t * length;
        arc += length;
    }
    return at;
}

Value rect_value(const Rect& r) { return array({real(r[0]), real(r[1]), real(r[2]), real(r[3])}); }

}  // namespace

std::optional<std::array<double, 4>> face_region(const GenerationContext& context, const Program& program) {
    if (!program.terminal_support.value || program.profile.position.empty()) return std::nullopt;
    const double feet = program.profile.position.back().value;
    std::optional<std::array<double, 4>> out;
    for (const FaceOption& face : context_top_faces(context)) {
        if (num(face.plane).value != feet || face_name(face, context_owners(context)) != *program.terminal_support.value)
            continue;
        const Rect r = bounding_value(face.regions);
        out = out ? std::array<double, 4>{std::min((*out)[0], r[0]), std::min((*out)[1], r[1]), std::max((*out)[2], r[2]),
                         std::max((*out)[3], r[3])}
                  : r;
    }
    return out;
}

Value choice_facts(const GenerationContext& context, const Program& parent, const MovementChoice& choice,
                   const Program& child, const std::vector<std::array<double, 2>>& route) {
    const std::array<double, 2>& target = route.back();
    Object out{{"kind", text(move_of(choice))},
               {"ticks", integer_value(choice.profile.duration)},
               {"jumps", boolean(!choice.profile.jump.empty() && choice.profile.jump.front())},
               {"onto", choice.terminal_support.value ? text(*choice.terminal_support.value) : kNull}};
    const std::optional<Rect> departure = departure_region(context, parent);
    if (!departure) {
        for (const char* key : {"entries", "end", "progress", "offset", "routeProgress"}) out.emplace_back(key, kNull);
        return object(std::move(out));
    }
    const std::array<double, 2> from = centre(*departure);
    const double dx = target[0] - from[0], dz = target[1] - from[1], length = std::hypot(dx, dz);
    const std::optional<LegClass> leg = length > 0. ? std::optional<LegClass>(leg_class(dx, dz)) : std::nullopt;
    Array entries;
    for (const PositionConstraint& row : choice.profile.position_constraints) {
        const std::string& name = row.name ? *row.name : "";
        if (name.size() <= 8 || name.compare(name.size() - 8, 8, ":outside") != 0 || (row.mode != "X" && row.mode != "Z"))
            continue;
        // Outside at or above the plane enters moving down the axis, and the reverse.
        const std::int64_t sign = row.cmp == "GE" ? -1 : 1;
        const int a = row.mode == "X" ? 0 : 1;
        const double plane = row.rhs.value;
        const bool beyond = sign > 0 ? (*departure)[a] < plane : (*departure)[a + 2] > plane;
        std::string heading = "none";
        if (leg) {
            if (!leg->allowed.count({row.mode, sign})) heading = "backward";
            else heading = leg->heading[a] * static_cast<double>(sign) > 0. ? "forward" : "sideways";
        }
        entries.push_back(object({{"axis", text(row.mode)}, {"sign", integer_value(sign)}, {"plane", real(plane)},
                                  {"beyond", boolean(beyond)}, {"heading", text(heading)}}));
    }
    out.emplace_back("entries", array(std::move(entries)));
    // Grounded at the end: the face it stands on. In the air: where its case heads, else its last contact.
    std::optional<Rect> end = face_region(context, child);
    if (!end && !choice.terminal_support.value && !choice.profile.case_events.empty())
        end = case_region(choice.profile.case_events.back());
    if (!end) end = end_region(parent, child);
    if (!end) {
        for (const char* key : {"end", "progress", "offset", "routeProgress"}) out.emplace_back(key, kNull);
        return object(std::move(out));
    }
    out.emplace_back("end", rect_value(*end));
    out.emplace_back("progress", real(distance(*departure, target) - distance(*end, target)));
    // The end region's least distance from the line through the departure centre toward the target.
    double offset = 0.;
    if (length > 0.) {
        const std::array<double, 2> normal{-dz / length, dx / length};
        double lo = 0., hi = 0.;
        for (int k = 0; k < 2; ++k) {
            const double u = ((*end)[k] - from[k]) * normal[k], v = ((*end)[k + 2] - from[k]) * normal[k];
            lo += std::min(u, v);
            hi += std::max(u, v);
        }
        offset = lo > 0. ? lo : hi < 0. ? -hi : 0.;
    }
    out.emplace_back("offset", real(offset));
    out.emplace_back("routeProgress", real(route_position(route, centre(*end)) - route_position(route, from)));
    return object(std::move(out));
}

Value state_facts(const GenerationContext& context, const Program& program,
                  const std::vector<std::array<double, 2>>& route) {
    const std::array<double, 2>& target = route.back();
    // One flag per tick boundary: ticks between grounded boundaries are run ticks; an airborne stretch of n
    // boundaries is an airtime of n + 1 (the jump tick and the air ticks).
    const std::vector<bool>& grounded = program.profile.grounded;
    std::size_t i = grounded.size();
    while (i > 0 && grounded[i - 1]) --i;
    const std::size_t ground = grounded.size() - i;
    std::size_t air_start = i;
    while (air_start > 0 && !grounded[air_start - 1]) --air_start;
    const std::size_t air = i - air_start;
    Object out{{"ticks", integer_value(program.profile.duration)},
               {"groundTicks", integer_value(static_cast<std::int64_t>(ground > 0 ? ground - 1 : 0))},
               {"airTicks", integer_value(static_cast<std::int64_t>(ground > 0 && air > 0 ? air + 1 : 0))}};
    const std::optional<Rect> face = departure_region(context, program);
    if (!face) {
        for (const char* key : {"depth", "gap", "routeLeft"}) out.emplace_back(key, kNull);
        return object(std::move(out));
    }
    const double dx = target[0] - ((*face)[0] + (*face)[2]) / 2, dz = target[1] - ((*face)[1] + (*face)[3]) / 2;
    const double length = std::hypot(dx, dz);
    const double depth = length > 0.
        ? (((*face)[2] - (*face)[0]) * std::abs(dx) + ((*face)[3] - (*face)[1]) * std::abs(dz)) / (2 * length)
        : 0.;
    out.emplace_back("depth", real(depth));
    out.emplace_back("gap", real(distance(*face, target)));
    double length_total = 0.;
    for (std::size_t k = 0; k + 1 < route.size(); ++k)
        length_total += std::hypot(route[k + 1][0] - route[k][0], route[k + 1][1] - route[k][1]);
    out.emplace_back("routeLeft", real(length_total - route_position(route, centre(*face))));
    return object(std::move(out));
}

}  // namespace pkc::frame
