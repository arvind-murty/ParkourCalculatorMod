#include "pkc/frame/guide_points.hpp"

#include <algorithm>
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
// How far past an obstacle's span the player may be while its avoidance row still binds.
constexpr double kSpanTolerance = 1.;
// Two rows bound the same region edge when their rhs agree to this.
constexpr double kSameBound = 1e-9;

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

// The route's ground contacts with the tick of their region rows and the blocks owning their boxes.
std::vector<Support> supports(const Object& route, const Object& plan, const Array& solids, const SolidOwners& owners) {
    std::map<std::int64_t, std::int64_t> jumps;
    for (const Value& e : items(at(plan, "events"))) {
        const Object& event = fields(e);
        if (const Value* leg = get(event, "leg"); leg && !is_null(get_or_null(event, "jump")))
            jumps[as_int(*leg)] = as_int(at(event, "jump"));
    }
    std::map<std::string, std::int64_t> index;
    for (std::size_t i = 0; i < solids.size(); ++i) index[canonical_json(solids[i])] = static_cast<std::int64_t>(i);
    std::vector<Support> out;
    for (const Value& e : items(get_or_null(route, "contactEvents"))) {
        const Object& event = fields(e);
        if (as_text(at(event, "axis")) != "Y" || as_int(at(event, "direction")) != -1) continue;
        const auto jump = jumps.find(as_int(at(event, "leg")));
        if (jump == jumps.end()) continue;
        const bool step = as_text(at(event, "role")) == "step";
        std::vector<std::int64_t> members;
        for (const Value& box : items(at(event, "boxes")))
            if (auto found = index.find(canonical_json(box)); found != index.end()) members.push_back(found->second);
        out.push_back({jump->second + as_int(at(event, "offset")) + (step ? 1 : 0),
                       items(bounding_region(items(at(event, "regions")))), owners_of(members, owners),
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

}  // namespace

Value ground_contacts(const Value& scene_value, const Value& route_value, const Value& plan_value) {
    const Array& solids = items(at(fields(at(fields(scene_value), "collisionScene")), "solids"));
    Array out;
    for (const Support& ground : supports(fields(route_value), fields(plan_value), solids, solid_owners(scene_value)))
        out.push_back(object({{"tick", integer_value(ground.tick)}, {"region", array(ground.region)},
                              {"surface", ground.surface}, {"blocks", array(names(ground.blocks))}}));
    return array(std::move(out));
}

Value tight_guide_points(const Value& scene_value, const Value& route_value, const Value& plan_value,
                         const Value& problem_value, const Value& replay_value, const Value& y_value) {
    const Object& scene = fields(scene_value);
    const Object& replay = fields(replay_value);
    const Array& solids = items(at(fields(at(scene, "collisionScene")), "solids"));
    const SolidOwners owners = solid_owners(scene_value);
    const SceneGeometry geometry(at(fields(at(scene, "collisionScene")), "solids"));
    const std::vector<Support> grounds = supports(fields(route_value), fields(plan_value), solids, owners);
    const std::map<std::int64_t, std::vector<std::int64_t>> cluster_of = clusters(geometry);
    const Array& positions = items(at(replay, "positions"));
    const Array& ys = items(y_value);
    const Array slacks = items(wall_slacks(problem_value, at(replay, "positions"), at(replay, "yaw")));
    const Array& walls = items(at(fields(problem_value), "walls"));
    std::set<std::tuple<std::string, std::int64_t, std::string, double>> seen;
    Array out;
    for (std::size_t i = 0; i < walls.size(); ++i) {
        const Object& wall = fields(walls[i]);
        const std::string& mode = as_text(at(wall, "mode"));
        const double slack = num(slacks[i]).value;
        if ((mode != "X" && mode != "Z") || !is_null(get_or_null(wall, "t2")) || slack > kTightSlack) continue;
        const std::int64_t tick = as_int(at(wall, "t1"));
        const std::string& cmp = as_text(at(wall, "cmp"));
        const double rhs = num(at(wall, "rhs")).value;
        if (cmp == "EQ" || !seen.insert({mode, tick, cmp, rhs}).second) continue;
        const int axis = mode == "X" ? 0 : 1;
        const bool lo = cmp == "GE";
        std::string kind = "unmapped";
        std::set<std::string> blocks;
        Value surface, corners;
        for (const Support& ground : grounds) {
            // A route-level row and the contact's own row bound the same region, rounded apart in the last bits.
            if (ground.tick != tick || std::fabs(num(ground.region.at(axis + (lo ? 0 : 2))).value - rhs) > kSameBound)
                continue;
            kind = "support";
            blocks.insert(ground.blocks.begin(), ground.blocks.end());
            surface = ground.surface;
        }
        if (kind == "unmapped") {
            // An avoidance row holds over its encounter's whole phase window, so the player can already be past the
            // obstacle's span on the other axis: take the face's solid nearest the player.
            const double other = num(items(positions.at(tick)).at(1 - axis)).value;
            const double feet = num(ys.at(tick)).value;
            const int a = axis == 0 ? 0 : 2, b = axis == 0 ? 2 : 0;
            auto face = [&](std::int64_t s) { return (lo ? geometry.boxes()[s][a + 3] : geometry.boxes()[s][a]).value; };
            auto level = [&](std::int64_t s) { return feet > geometry.boxes()[s][1].value && feet < geometry.boxes()[s][4].value; };
            double best = kSpanTolerance;
            std::int64_t nearest = -1;
            for (std::size_t s = 0; s < geometry.boxes().size(); ++s) {
                const NumBox& box = geometry.boxes()[s];
                if (!level(s) || std::fabs(face(s) - rhs) > kFaceTolerance) continue;
                const double away = std::max({0., box[b].value - other, other - box[b + 3].value});
                if (away < best) {
                    best = away;
                    nearest = static_cast<std::int64_t>(s);
                }
            }
            if (nearest >= 0) {
                kind = "obstacle";
                // The face flush members share at the player's height spans one side of the cluster; its ends are
                // the cluster's corners there.
                const std::vector<std::int64_t>& members = cluster_of.at(nearest);
                const auto [from, to] = cluster_face(geometry, members, nearest, axis, lo, level);
                // An end is a tight corner when the player is at or past it, or reaches it before the next tick;
                // a face pressed only along its middle has no tight corner.
                const double step = tick + 1 < static_cast<std::int64_t>(positions.size())
                                        ? num(items(positions.at(tick + 1)).at(1 - axis)).value - other
                                        : 0.;
                Array tight;
                for (const double end : {from, to}) {
                    const bool past = end == from ? other <= end : other >= end;
                    const bool reaches = (end - other) * step > 0 && std::fabs(end - other) <= std::fabs(step);
                    if (!past && !reaches) continue;
                    tight.push_back(axis == 0 ? array({real(face(nearest)), real(end)}) : array({real(end), real(face(nearest))}));
                }
                corners = array(std::move(tight));
                blocks = owners_of(members, owners);
            }
        }
        Object point{{"tick", integer_value(tick)}, {"axis", text(mode)}, {"side", text(lo ? "lo" : "hi")},
                     {"coordinate", at(wall, "rhs")}, {"slack", real(slack)}, {"name", get_or_null(wall, "name")},
                     {"kind", text(kind)}, {"blocks", array(names(blocks))}};
        if (kind == "support") point.emplace_back("surface", surface);
        if (kind == "obstacle") point.emplace_back("corners", corners);
        out.push_back(object(std::move(point)));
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
