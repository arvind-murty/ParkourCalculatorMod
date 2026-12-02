#include "pkc/frame/guide_points.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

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
    Value surface;  // the merged top face's id
};

Array names(const std::set<std::string>& set) {
    Array out;
    for (const auto& name : set) out.push_back(text(name));
    return out;
}

// The route's ground contacts with the tick of their region rows.
std::vector<Support> supports(const Object& route, const Object& plan) {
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
                       items(bounding_region(items(at(event, "regions")))), get_or_null(event, "surface")});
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

// One region of an obstacle's face: its height range (the expanded face's Y extent) and its extent along the other
// horizontal axis.
struct Span {
    double y_lo, y_hi, from, to;
};

// A guide point with what the tight variant needs: its wall, and an obstacle's face plane and regions.
struct Point {
    std::size_t wall;
    Object fields;
    double plane = 0;
    std::vector<Span> spans;
};

Value corner(const std::string& mode, double plane, double end) {
    return mode == "X" ? array({real(plane), real(end)}) : array({real(end), real(plane)});
}

// The scene's merged faces, labelled as its contacts label them (scene_contact_options), per axis and outward normal.
class Faces {
public:
    Faces(const Value& scene, const SceneGeometry& geometry) : scene_(scene), geometry_(geometry) {}
    const std::vector<FaceOption>& on(int axis, std::int64_t sign) {
        auto found = options_.find({axis, sign});
        if (found == options_.end())
            found = options_.emplace(std::make_pair(axis, sign), scene_contact_options(scene_, geometry_, axis, sign)).first;
        return found->second;
    }
    // The ids of the top faces that `solids` stand in.
    std::set<std::string> tops_of(const std::vector<std::int64_t>& solids) {
        std::set<std::string> out;
        for (const FaceOption& option : on(1, 1))
            for (auto s : solids)
                if (std::find(option.members.begin(), option.members.end(), s) != option.members.end())
                    out.insert(option.surface);
        return out;
    }

private:
    const Value& scene_;
    const SceneGeometry& geometry_;
    std::map<std::pair<int, std::int64_t>, std::vector<FaceOption>> options_;
};

// The scene solids of the blocks named `ids`.
std::vector<std::int64_t> block_solids(const Value& scene, const std::vector<std::string>& ids) {
    std::vector<std::int64_t> out;
    for (const Value& b : items(at(fields(scene), "blocks"))) {
        const Object& block = fields(b);
        if (std::find(ids.begin(), ids.end(), as_text(at(block, "id"))) != ids.end()) out.push_back(as_int(at(block, "solidIndex")));
    }
    return out;
}

using RowKey = std::tuple<std::string, std::int64_t, std::string, double>;  // mode, tick, cmp, rhs

struct Contact {
    std::string kind;
    std::set<std::string> faces;
};

// The region rows of the route's contact events, as the route compiles them, with the contact they bound.
std::map<RowKey, Contact> contact_rows(const Object& route, const Object& plan) {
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
        const Value& surface = get_or_null(event, "surface");
        for (const Value& r : contact_region_rows(event, as_int(at(at_leg, "jump")))) {
            const Object& row = fields(r);
            Contact& contact = out[{as_text(at(row, "mode")), as_int(at(row, "t1")), as_text(at(row, "cmp")),
                                    num(at(row, "rhs")).value}];
            contact.kind = kind;
            if (!is_null(surface)) contact.faces.insert(as_text(surface));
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

std::vector<Point> points(const Value& scene_value, const Value& route_value, const Value& plan_value,
                          const Value& problem_value, const SceneGeometry& geometry) {
    const Object& route = fields(route_value);
    Faces faces(scene_value, geometry);
    const std::map<RowKey, Contact> contacts = contact_rows(route, fields(plan_value));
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
        const std::string family = name.substr(0, name.find(':'));
        const std::string listed = name.find(':') == std::string::npos ? "" : name.substr(name.find(':') + 1);
        const bool lo = cmp == "GE";
        const int axis = mode == "X" ? 0 : 2;
        Point point{i, {{"tick", integer_value(tick)}, {"axis", text(mode)}, {"side", text(lo ? "lo" : "hi")},
                        {"coordinate", at(wall, "rhs")}, {"name", name_value}},
                    0.,
                    {}};
        std::string kind = "unmapped";
        std::set<std::string> ids;
        if (family == "avoidance") {
            // The named faces, which the row holds the player beyond: outward normal + for a GE row.
            const std::vector<std::string> named = split(listed, ',');
            ids.insert(named.begin(), named.end());
            for (const FaceOption& option : faces.on(axis, lo ? 1 : -1)) {
                if (!ids.count(option.surface)) continue;
                point.plane = num(option.plane).value;
                for (const Value& r : option.regions) {  // tangent rectangles: (Y, Z) on an X face, (X, Y) on a Z face
                    const Array& rect = items(r);
                    const double a0 = num(rect[0]).value, b0 = num(rect[1]).value, a1 = num(rect[2]).value,
                                 b1 = num(rect[3]).value;
                    point.spans.push_back(axis == 0 ? Span{a0, a1, b0, b1} : Span{b0, b1, a0, a1});
                }
            }
            kind = "obstacle";
        } else if (family == "walk_off" || family == "earlier_floor") {
            // These rows name the blocks they hold the player off (constraints/contacts); their faces are those
            // blocks' tops, and the side is the blocks' expanded side on the row's plane.
            const std::vector<std::int64_t> solids = block_solids(scene_value, split(listed, '+'));
            ids = faces.tops_of(solids);
            const int a = mode == "X" ? 0 : 2, b = mode == "X" ? 2 : 0;
            auto plane_of = [&](std::int64_t s) { return (lo ? geometry.boxes()[s][a + 3] : geometry.boxes()[s][a]).value; };
            if (!solids.empty()) {
                point.plane = plane_of(solids.front());
                for (auto s : solids) point.plane = lo ? std::max(point.plane, plane_of(s)) : std::min(point.plane, plane_of(s));
                for (auto s : solids)
                    if (plane_of(s) == point.plane)
                        point.spans.push_back({geometry.boxes()[s][1].value, geometry.boxes()[s][4].value,
                                               geometry.boxes()[s][b].value, geometry.boxes()[s][b + 3].value});
                kind = "obstacle";
            }
        } else if (name == "contact:region") {
            if (const auto found = contacts.find(key); found != contacts.end()) {
                kind = found->second.kind;
                ids = found->second.faces;
            }
        } else if (const std::string block = route_block(name, route_blocks); !block.empty()) {
            kind = "support";
            ids = faces.tops_of(block_solids(scene_value, {block}));
        }
        point.fields.emplace_back("kind", text(kind));
        point.fields.emplace_back("faces", array(names(ids)));
        if (kind == "obstacle") {
            double from = std::numeric_limits<double>::infinity(), to = -from;
            for (const Span& span : point.spans) {
                from = std::min(from, span.from);
                to = std::max(to, span.to);
            }
            point.fields.emplace_back("corners", array({corner(mode, point.plane, from), corner(mode, point.plane, to)}));
        }
        out.push_back(std::move(point));
    }
    return out;
}

}  // namespace

Value ground_contacts(const Value& route_value, const Value& plan_value) {
    Array out;
    for (const Support& ground : supports(fields(route_value), fields(plan_value)))
        out.push_back(object({{"tick", integer_value(ground.tick)}, {"region", array(ground.region)},
                              {"surface", ground.surface}}));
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
        if (!point.spans.empty()) {
            const std::int64_t tick = as_int(at(point.fields, "tick"));
            const std::string& mode = as_text(at(point.fields, "axis"));
            const int other_axis = mode == "X" ? 1 : 0;
            const double other = num(items(positions.at(tick)).at(other_axis)).value;
            const double step = tick + 1 < static_cast<std::int64_t>(positions.size())
                                    ? num(items(positions.at(tick + 1)).at(other_axis)).value - other
                                    : 0.;
            // The face spans every height the player could have; the witness's feet decide which regions it passes.
            const double feet = num(ys.at(tick)).value;
            double from = std::numeric_limits<double>::infinity(), to = -from;
            for (const Span& span : point.spans)
                if (feet > span.y_lo && feet < span.y_hi) {
                    from = std::min(from, span.from);
                    to = std::max(to, span.to);
                }
            Array tight;
            if (from <= to)
                for (const double end : {from, to}) {
                    const bool past = end == from ? other <= end : other >= end;
                    const bool reaches = (end - other) * step > 0 && std::fabs(end - other) <= std::fabs(step);
                    if (past || reaches) tight.push_back(corner(mode, point.plane, end));
                }
            put(point.fields, "corners", array(std::move(tight)));
        }
        point.fields.emplace_back("slack", real(slack));
        out.push_back(object(std::move(point.fields)));
    }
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
