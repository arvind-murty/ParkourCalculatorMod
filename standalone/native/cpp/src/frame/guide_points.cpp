#include "pkc/frame/guide_points.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "pkc/canonical.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/validation/numerical.hpp"
#include "../schema.hpp"
#include "../value_ops.hpp"

namespace pkc::frame {
namespace {

// How far an obstacle row's rhs may sit from its solid's expanded face: the avoidance clearance.
constexpr double kFaceTolerance = 1e-2;

struct Support {
    std::int64_t tick;
    Array region;  // [x lo, z lo, x hi, z hi]
    std::set<std::string> blocks;
    Value surface;  // the merged top face's id
};

Array names(const std::set<std::string>& set) {
    Array out;
    for (const auto& name : set) out.push_back(text(name));
    return out;
}

std::set<std::string> owners_of(const std::vector<std::int64_t>& solids, const SolidOwners& owners) {
    std::set<std::string> out;
    for (auto solid : solids)
        if (auto found = owners.find(solid); found != owners.end()) out.insert(found->second.begin(), found->second.end());
    return out;
}

// The scene solid index of each of `boxes`.
std::vector<std::int64_t> solid_indices(const Array& boxes, const Array& solids) {
    std::map<std::string, std::int64_t> index;
    for (std::size_t i = 0; i < solids.size(); ++i) index[canonical_json(solids[i])] = static_cast<std::int64_t>(i);
    std::vector<std::int64_t> out;
    for (const Value& box : boxes)
        if (auto found = index.find(canonical_json(box)); found != index.end()) out.push_back(found->second);
    return out;
}

// The route's ground contacts with the tick of their region rows and the blocks owning their boxes.
std::vector<Support> supports(const Object& route, const Object& plan, const Array& solids, const SolidOwners& owners) {
    std::map<std::int64_t, std::int64_t> jumps;
    for (const Value& e : items(at(plan, "events"))) {
        const Object& event = fields(e);
        if (const Value* leg = get(event, "leg"); leg && !is_null(get_or_null(event, "jump")))
            jumps[as_int(*leg)] = as_int(at(event, "jump"));
    }
    std::vector<Support> out;
    for (const Value& e : items(get_or_null(route, "contactEvents"))) {
        const Object& event = fields(e);
        if (as_text(at(event, "axis")) != "Y" || as_int(at(event, "direction")) != -1) continue;
        const auto jump = jumps.find(as_int(at(event, "leg")));
        if (jump == jumps.end()) continue;
        const bool step = as_text(at(event, "role")) == "step";
        out.push_back({jump->second + as_int(at(event, "offset")) + (step ? 1 : 0),
                       items(bounding_region(items(at(event, "regions")))),
                       owners_of(solid_indices(items(at(event, "boxes")), solids), owners),
                       get_or_null(event, "surface")});
    }
    return out;
}

std::map<std::int64_t, std::vector<std::int64_t>> clusters(const SceneGeometry& geometry) {
    std::vector<std::int64_t> all(geometry.boxes().size());
    for (std::size_t s = 0; s < all.size(); ++s) all[s] = static_cast<std::int64_t>(s);
    std::map<std::int64_t, std::vector<std::int64_t>> cluster_of;
    for (const auto& members : geometry.cluster_groups(all))
        for (auto member : members) cluster_of[member] = members;
    return cluster_of;
}

// The expanded face of `solid` on `axis` (0 X, 1 Z) that bounds the player from below (`lo`) or above, extended over
// the flush members of its cluster that `level` accepts: the cluster's side there, from..to along the other axis.
template <class Level>
std::pair<double, double> cluster_face(const SceneGeometry& geometry, const std::vector<std::int64_t>& members,
                                       std::int64_t solid, int axis, bool lo, const Level& level) {
    const int a = axis == 0 ? 0 : 2, b = axis == 0 ? 2 : 0;
    auto face = [&](std::int64_t s) { return (lo ? geometry.boxes()[s][a + 3] : geometry.boxes()[s][a]).value; };
    double from = geometry.boxes()[solid][b].value, to = geometry.boxes()[solid][b + 3].value;
    for (auto m : members)
        if (level(m) && face(m) == face(solid)) {
            from = std::min(from, geometry.boxes()[m][b].value);
            to = std::max(to, geometry.boxes()[m][b + 3].value);
        }
    return {from, to};
}

// `list` split at `separator`.
std::vector<std::string> split(const std::string& list, char separator) {
    std::vector<std::string> out;
    std::size_t begin = 0;
    for (std::size_t end; (end = list.find(separator, begin)) != std::string::npos; begin = end + 1)
        out.push_back(list.substr(begin, end - begin));
    out.push_back(list.substr(begin));
    return out;
}

// A guide point with what the tight variant needs: its wall, and an obstacle row's named solids.
struct Point {
    std::size_t wall;
    Object fields;
    std::vector<std::int64_t> solids;
};

struct Face {
    double plane, from, to;  // the plane, and the extent from..to along the other axis
};

// The expanded face of `solids` (none empty) that a row on `mode` holds the player beyond, from below (`lo`) or above.
Face face_of(const SceneGeometry& geometry, const std::vector<std::int64_t>& solids, const std::string& mode, bool lo) {
    const int a = mode == "X" ? 0 : 2, b = mode == "X" ? 2 : 0;
    auto plane_of = [&](std::int64_t s) { return (lo ? geometry.boxes()[s][a + 3] : geometry.boxes()[s][a]).value; };
    Face face{plane_of(solids.front()), std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
    for (auto s : solids) face.plane = lo ? std::max(face.plane, plane_of(s)) : std::min(face.plane, plane_of(s));
    for (auto s : solids)
        if (plane_of(s) == face.plane) {
            face.from = std::min(face.from, geometry.boxes()[s][b].value);
            face.to = std::max(face.to, geometry.boxes()[s][b + 3].value);
        }
    return face;
}

Value corner(const std::string& mode, double plane, double end) {
    return mode == "X" ? array({real(plane), real(end)}) : array({real(end), real(plane)});
}

using RowKey = std::tuple<std::string, std::int64_t, std::string, double>;  // mode, tick, cmp, rhs

struct Contact {
    std::string kind;
    std::set<std::string> blocks;
    Value surface;
};

// The region rows of the route's contact events, as the route compiles them, with the contact they bound.
std::map<RowKey, Contact> contact_rows(const Object& route, const Object& plan, const Array& solids,
                                       const SolidOwners& owners) {
    const Array& events = items(at(plan, "events"));
    std::map<RowKey, Contact> out;
    for (const Value& e : items(get_or_null(route, "contactEvents"))) {
        const Object& event = fields(e);
        const std::int64_t leg = as_int(at(event, "leg"));
        if (leg >= static_cast<std::int64_t>(events.size())) continue;
        const Object& at_leg = fields(events[static_cast<std::size_t>(leg)]);
        if (is_null(get_or_null(at_leg, "landing")) && is_null(get_or_null(at_leg, "end"))) continue;
        const std::string kind = as_text(at(event, "axis")) != "Y"             ? "wall"
                                 : as_int(at(event, "direction")) < 0 ? "support"
                                                                       : "ceiling";
        const std::set<std::string> blocks = owners_of(solid_indices(items(at(event, "boxes")), solids), owners);
        for (const Value& r : contact_region_rows(event, as_int(at(at_leg, "jump")))) {
            const Object& row = fields(r);
            Contact& contact = out[{as_text(at(row, "mode")), as_int(at(row, "t1")), as_text(at(row, "cmp")),
                                    num(at(row, "rhs")).value}];
            contact.kind = kind;
            contact.blocks.insert(blocks.begin(), blocks.end());
            contact.surface = get_or_null(event, "surface");
        }
    }
    return out;
}

// The scene block whose region a route-level row bounds (scene/route.cpp): '<initial|run|landing|contact>:<i>:<axis>:
// <side>' for route block i, 'contact_enter:<leg>' and 'contact_outside:<leg>' for the block the leg enters. A route
// block's id is its scene block's id with '@<i>' appended (gate.cpp).
std::string route_block(const std::string& name, const Array& route_blocks) {
    const std::vector<std::string> parts = split(name, ':');
    auto digits = [](const std::string& s) {
        return !s.empty() && std::all_of(s.begin(), s.end(), [](char c) { return c >= '0' && c <= '9'; });
    };
    std::size_t block;
    if (parts.size() == 4 && (parts[0] == "initial" || parts[0] == "run" || parts[0] == "landing" || parts[0] == "contact") &&
        digits(parts[1]))
        block = std::stoull(parts[1]);
    else if (parts.size() == 2 && (parts[0] == "contact_enter" || parts[0] == "contact_outside") && digits(parts[1]))
        block = std::stoull(parts[1]) + 1;
    else
        return "";
    const std::string& id = as_text(at(fields(route_blocks.at(block)), "id"));
    return id.substr(0, id.size() - ("@" + std::to_string(block)).size());
}

// The solids an obstacle row holds the player off, from its name; none for any other row.
std::vector<std::int64_t> named_solids(const std::string& name, const SolidOwners& owners) {
    const std::size_t colon = name.find(':');
    const std::string family = name.substr(0, colon);
    std::vector<std::int64_t> out;
    if (colon == std::string::npos) return out;
    if (family == "avoidance") {
        for (const std::string& solid : split(name.substr(colon + 1), ',')) out.push_back(std::stoll(solid));
    } else if (family == "walk_off" || family == "earlier_floor") {
        const std::vector<std::string> blocks = split(name.substr(colon + 1), '+');
        for (const auto& [solid, names] : owners)
            for (const std::string& block : blocks)
                if (names.count(block)) {
                    out.push_back(solid);
                    break;
                }
    }
    return out;
}

std::vector<Point> points(const Value& scene_value, const Value& route_value, const Value& plan_value,
                          const Value& problem_value, const SceneGeometry& geometry) {
    const Object& route = fields(route_value);
    const Array& solids = items(at(fields(at(fields(scene_value), "collisionScene")), "solids"));
    const SolidOwners owners = solid_owners(scene_value);
    const std::map<RowKey, Contact> contacts = contact_rows(route, fields(plan_value), solids, owners);
    const Array& route_blocks = items(at(route, "blocks"));
    const Array& walls = items(at(fields(problem_value), "walls"));
    std::set<RowKey> seen;
    std::vector<Point> out;
    for (std::size_t i = 0; i < walls.size(); ++i) {
        const Object& wall = fields(walls[i]);
        const std::string& mode = as_text(at(wall, "mode"));
        if ((mode != "X" && mode != "Z") || !is_null(get_or_null(wall, "t2"))) continue;
        const std::string& cmp = as_text(at(wall, "cmp"));
        const std::int64_t tick = as_int(at(wall, "t1"));
        const RowKey key{mode, tick, cmp, num(at(wall, "rhs")).value};
        if (cmp == "EQ" || !seen.insert(key).second) continue;
        const Value& name_value = get_or_null(wall, "name");
        const std::string name = is_null(name_value) ? "" : as_text(name_value);
        const bool lo = cmp == "GE";
        Point point{i, {{"tick", integer_value(tick)}, {"axis", text(mode)}, {"side", text(lo ? "lo" : "hi")},
                        {"coordinate", at(wall, "rhs")}, {"name", name_value}},
                    {}};
        std::string kind = "unmapped";
        std::set<std::string> blocks;
        Value surface;
        Array corners;
        if (std::vector<std::int64_t> named = named_solids(name, owners); !named.empty()) {
            const Face face = face_of(geometry, named, mode, lo);
            kind = "obstacle";
            blocks = owners_of(named, owners);
            for (const double end : {face.from, face.to}) corners.push_back(corner(mode, face.plane, end));
            point.solids = std::move(named);
        } else if (name == "contact:region") {
            if (const auto found = contacts.find(key); found != contacts.end()) {
                kind = found->second.kind;
                blocks = found->second.blocks;
                surface = found->second.surface;
            }
        } else if (const std::string block = route_block(name, route_blocks); !block.empty()) {
            kind = "support";
            blocks.insert(block);
        }
        point.fields.emplace_back("kind", text(kind));
        point.fields.emplace_back("blocks", array(names(blocks)));
        if (kind == "support" || kind == "ceiling" || kind == "wall") point.fields.emplace_back("surface", surface);
        if (kind == "obstacle") point.fields.emplace_back("corners", array(std::move(corners)));
        out.push_back(std::move(point));
    }
    return out;
}

}  // namespace

Value ground_contacts(const Value& scene_value, const Value& route_value, const Value& plan_value) {
    const Array& solids = items(at(fields(at(fields(scene_value), "collisionScene")), "solids"));
    Array out;
    for (const Support& ground : supports(fields(route_value), fields(plan_value), solids, solid_owners(scene_value)))
        out.push_back(object({{"tick", integer_value(ground.tick)}, {"region", array(ground.region)},
                              {"surface", ground.surface}, {"blocks", array(names(ground.blocks))}}));
    return array(std::move(out));
}

Value guide_points(const Value& scene_value, const Value& route_value, const Value& plan_value,
                   const Value& problem_value) {
    const SceneGeometry geometry(at(fields(at(fields(scene_value), "collisionScene")), "solids"));
    Array out;
    for (Point& point : points(scene_value, route_value, plan_value, problem_value, geometry))
        out.push_back(object(std::move(point.fields)));
    return array(std::move(out));
}

Value contact_guides(const Value& scene_value, const Value& route_value, const Value& plan_value,
                     const Value& beyond_value) {
    const Object& route = fields(route_value);
    const Array& events = items(at(fields(plan_value), "events"));
    const Array& solids = items(at(fields(at(fields(scene_value), "collisionScene")), "solids"));
    const SolidOwners owners = solid_owners(scene_value);
    constexpr double kInf = std::numeric_limits<double>::infinity();
    struct Guide {
        std::int64_t tick;
        Object fields;
        std::array<double, 4> bounds;  // x lo, z lo, x hi, z hi of the region rows at the contact's first tick
    };
    std::vector<Guide> guides;
    for (const Value& e : items(get_or_null(route, "contactEvents"))) {
        const Object& event = fields(e);
        const std::int64_t leg = as_int(at(event, "leg"));
        if (leg >= static_cast<std::int64_t>(events.size())) continue;
        const Object& at_leg = fields(events[static_cast<std::size_t>(leg)]);
        if (is_null(get_or_null(at_leg, "landing")) && is_null(get_or_null(at_leg, "end"))) continue;
        const std::int64_t jump = as_int(at(at_leg, "jump"));
        const Array rows = contact_region_rows(event, jump);
        std::int64_t tick = std::numeric_limits<std::int64_t>::max();
        for (const Value& row : rows) tick = std::min(tick, as_int(at(fields(row), "t1")));
        std::array<double, 4> bounds{-kInf, -kInf, kInf, kInf};
        for (const Value& r : rows) {
            const Object& row = fields(r);
            if (as_int(at(row, "t1")) != tick) continue;
            const int axis = as_text(at(row, "mode")) == "X" ? 0 : 1;
            const std::string& cmp = as_text(at(row, "cmp"));
            const double rhs = num(at(row, "rhs")).value;
            if (cmp != "LE") bounds[axis] = std::max(bounds[axis], rhs);
            if (cmp != "GE") bounds[axis + 2] = std::min(bounds[axis + 2], rhs);
        }
        const std::string kind = as_text(at(event, "axis")) != "Y"             ? "wall"
                                 : as_int(at(event, "direction")) < 0 ? "support"
                                                                       : "ceiling";
        Array region;
        for (const double bound : bounds) region.push_back(std::isfinite(bound) ? real(bound) : kNull);
        guides.push_back({tick,
                          {{"kind", text(kind)}, {"tick", integer_value(tick)}, {"region", array(std::move(region))},
                           {"surface", get_or_null(event, "surface")},
                           {"blocks", array(names(owners_of(solid_indices(items(at(event, "boxes")), solids), owners)))}},
                          bounds});
    }
    std::stable_sort(guides.begin(), guides.end(), [](const Guide& a, const Guide& b) { return a.tick < b.tick; });
    std::array<double, 2> next{num(items(beyond_value)[0]).value, num(items(beyond_value)[1]).value};
    for (auto guide = guides.rbegin(); guide != guides.rend(); ++guide) {
        for (int axis = 0; axis < 2; ++axis) next[axis] = std::clamp(next[axis], guide->bounds[axis], guide->bounds[axis + 2]);
        guide->fields.emplace_back("point", array({real(next[0]), real(next[1])}));
    }
    Array out;
    for (Guide& guide : guides) out.push_back(object(std::move(guide.fields)));
    return array(std::move(out));
}

Value tight_guide_points(const Value& scene_value, const Value& route_value, const Value& plan_value,
                         const Value& problem_value, const Value& replay_value, const Value& y_value) {
    const SceneGeometry geometry(at(fields(at(fields(scene_value), "collisionScene")), "solids"));
    const Object& replay = fields(replay_value);
    const Array& positions = items(at(replay, "positions"));
    const Array& ys = items(y_value);
    const Array slacks = items(wall_slacks(problem_value, at(replay, "positions"), at(replay, "yaw")));
    Array out;
    for (Point& point : points(scene_value, route_value, plan_value, problem_value, geometry)) {
        const double slack = num(slacks[point.wall]).value;
        if (slack > kTightSlack) continue;
        if (!point.solids.empty()) {
            const std::int64_t tick = as_int(at(point.fields, "tick"));
            const std::string& mode = as_text(at(point.fields, "axis"));
            const int other_axis = mode == "X" ? 1 : 0;
            const double other = num(items(positions.at(tick)).at(other_axis)).value;
            const double step = tick + 1 < static_cast<std::int64_t>(positions.size())
                                    ? num(items(positions.at(tick + 1)).at(other_axis)).value - other
                                    : 0.;
            // The name lists every solid of the face over the heights the player could have; the witness's feet
            // decide which of them it passes beside.
            const double feet = num(ys.at(tick)).value;
            std::vector<std::int64_t> beside;
            for (auto s : point.solids)
                if (feet > geometry.boxes()[s][1].value && feet < geometry.boxes()[s][4].value) beside.push_back(s);
            Array tight;
            if (!beside.empty()) {
                const Face face = face_of(geometry, beside, mode, as_text(at(point.fields, "side")) == "lo");
                for (const double end : {face.from, face.to}) {
                    const bool past = end == face.from ? other <= end : other >= end;
                    const bool reaches = (end - other) * step > 0 && std::fabs(end - other) <= std::fabs(step);
                    if (past || reaches) tight.push_back(corner(mode, face.plane, end));
                }
            }
            put(point.fields, "corners", array(std::move(tight)));
        }
        point.fields.emplace_back("slack", real(slack));
        out.push_back(object(std::move(point.fields)));
    }
    return array(std::move(out));
}

Value cluster_corners(const Value& scene_value, std::int64_t solid, double feet) {
    const SceneGeometry geometry(at(fields(at(fields(scene_value), "collisionScene")), "solids"));
    // The members beside feet at `feet` (as tight_guide_points filters them), the solid itself always.
    const auto cluster_of = clusters(geometry);
    std::vector<std::int64_t> beside;
    for (auto m : cluster_of.at(solid))
        if (m == solid || (feet > geometry.boxes()[m][1].value && feet < geometry.boxes()[m][4].value)) beside.push_back(m);
    auto covered = [&](double x, double z) {
        return std::any_of(beside.begin(), beside.end(), [&](std::int64_t m) {
            const NumBox& b = geometry.boxes()[m];
            return b[0].value < x && x < b[3].value && b[2].value < z && z < b[5].value;
        });
    };
    // A box corner is an outer corner of the union when exactly one of the four quadrants around it is covered
    // (two: along an edge, three: an inner corner, four: inside), whether boxes share it or repeat it.
    constexpr double kNudge = 1e-9;
    std::set<std::pair<double, double>> corners;
    for (auto m : beside) {
        const NumBox& b = geometry.boxes()[m];
        for (const double x : {b[0].value, b[3].value})
            for (const double z : {b[2].value, b[5].value}) {
                int quadrants = 0;
                for (const double dx : {-kNudge, kNudge})
                    for (const double dz : {-kNudge, kNudge}) quadrants += covered(x + dx, z + dz);
                if (quadrants == 1) corners.emplace(x, z);
            }
    }
    Array out;
    for (const auto& [x, z] : corners) out.push_back(array({real(x), real(z)}));
    return array(std::move(out));
}

Value side_corners(const Value& scene_value, std::int64_t solid, const std::string& axis_name, bool lo, double rhs) {
    const SceneGeometry geometry(at(fields(at(fields(scene_value), "collisionScene")), "solids"));
    const int axis = axis_name == "X" ? 0 : 1, a = axis == 0 ? 0 : 2;
    const NumBox& box = geometry.boxes().at(static_cast<std::size_t>(solid));
    const double plane = (lo ? box[a + 3] : box[a]).value;
    if (std::fabs(plane - rhs) > kFaceTolerance) return kNull;
    // Cluster members beside the obstacle: their expanded heights overlap its own.
    auto level = [&](std::int64_t s) {
        return geometry.boxes()[s][1].value < box[4].value && geometry.boxes()[s][4].value > box[1].value;
    };
    const auto [from, to] = cluster_face(geometry, clusters(geometry).at(solid), solid, axis, lo, level);
    auto corner = [&](double end) { return axis == 0 ? array({real(plane), real(end)}) : array({real(end), real(plane)}); };
    return array({corner(from), corner(to)});
}

}  // namespace pkc::frame
