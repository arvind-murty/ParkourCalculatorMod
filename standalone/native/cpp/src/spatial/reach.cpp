// Each top's step neighbours and reachable-faces table, built once with the face table, and a pretend face's table on
// first use: docs/design/OBSTACLE_RELEVANCE.md.
#include <algorithm>
#include <cmath>
#include <limits>

#include "../schema.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

std::size_t direction(int axis, std::int64_t sign) { return static_cast<std::size_t>(2 * axis + (sign > 0)); }

// The horizontal rectangles [x0, z0, x1, z1] a face's tangent rectangles [u0, v0, u1, v1] project to: a side's are
// segments.
std::vector<Region> horizontal(const Face& face, const std::vector<Rect>& rects) {
    std::vector<Region> out;
    for (const Rect& r : rects) {
        if (face.axis == 0) out.push_back({face.plane, r[1], face.plane, r[3]});  // tangents Y, Z
        else if (face.axis == 1) out.push_back(r);                               // tangents X, Z
        else out.push_back({r[0], face.plane, r[2], face.plane});                // tangents X, Y
    }
    return out;
}

// A face's lowest player-space point: a top or underside's plane, a side face's lowest cover height.
double bottom(const Face& f) {
    if (f.axis == 1) return f.plane;
    double low = std::numeric_limits<double>::infinity();
    for (const Rect& r : f.cover) low = std::min(low, r[f.axis == 0 ? 0 : 1]);
    return low;
}

}  // namespace

double apart(const Region& a, const Region& b) {
    return std::hypot(std::max({0., b[0] - a[2], a[0] - b[2]}), std::max({0., b[1] - a[3], a[1] - b[3]}));
}

double gap(const std::vector<Region>& a, const std::vector<Region>& b) {
    double least = std::numeric_limits<double>::infinity();
    for (const auto& p : a)
        for (const auto& q : b) least = std::min(least, apart(p, q));
    return least;
}

std::optional<Launch> retained_launch(MovementCase movement_case, const std::optional<std::string>& face,
                                      const std::optional<std::string>& lower_face, double plane) {
    const bool over_face = movement_case == MovementCase::blip_up || movement_case == MovementCase::step_over;
    if (!over_face && movement_case != MovementCase::corner_blip && movement_case != MovementCase::corner_blip_up)
        return std::nullopt;
    const std::optional<std::string>& under = over_face ? face : lower_face;
    if (!under) fail("A retained-height case must name the face it ends over");
    return Launch{*under, plane, false};
}

double reach_radius(Takeoff takeoff, std::int64_t airtime) {
    return (takeoff == Takeoff::jump ? kJumpTick : kRunTick) + kAirTick * static_cast<double>(airtime - 1);
}

bool within_reach(const Face& launch, const Face& face, Takeoff takeoff, std::int64_t airtime) {
    const std::vector<Region> from = horizontal(launch, launch.regions), cover = horizontal(face, face.cover);
    return gap(from, cover) <= reach_radius(takeoff, airtime);
}

const std::set<std::string>& FaceTable::of(FaceTableKind kind) const {
    if (kind == FaceTableKind::reach) return reach;
    if (kind == FaceTableKind::landing) return landing;
    if (kind == FaceTableKind::walk_off) return walk_off;
    return ceiling;
}

const FaceTable& SceneGeometry::reachable(const std::optional<std::string>& launch) const {
    static const FaceTable kNone;
    if (!launch) return kNone;
    const auto found = reach_.find(*launch);
    if (found == reach_.end()) fail("A launch face must be a top face: " + *launch);
    return found->second;
}

const FaceTable& SceneGeometry::reachable(const Launch& launch) const {
    const FaceTable& own = reachable(std::optional<std::string>(launch.face));
    const Face& top = face(launch.face);
    if (launch.supported || launch.feet == top.plane) return own;
    const auto key = std::make_pair(launch.face, launch.feet);
    auto found = raised_.find(key);
    if (found == raised_.end())
        found = raised_.emplace(key, table_at(top, launch.feet, *free_trace(launch.feet, true),
                                              *free_trace(launch.feet, false)))
                    .first;
    return found->second;
}

const std::shared_ptr<const Trace>& SceneGeometry::free_trace(double feet, bool jumping) const {
    auto found = free_.find({feet, jumping});
    if (found == free_.end())
        found = free_.emplace(std::make_pair(feet, jumping),
                              std::make_shared<const Trace>(replay(rest_state(feet), 200, jumping, {}, {},
                                                                   kVerticalThreshold)))
                    .first;
    return found->second;
}

Launch SceneGeometry::launch_on(const std::string& top) const {
    reachable(std::optional<std::string>(top));  // fails on a name that is no top
    return Launch{top, face(top).plane, true};
}

void SceneGeometry::build_reach() {
    projected_.clear();
    for (const auto& direction_faces : faces_)
        for (const Face& f : direction_faces) projected_.push_back({&f, horizontal(f, f.cover)});
    lowest_top_ = std::numeric_limits<double>::infinity();
    for (const Face& f : faces_[direction(1, 1)]) lowest_top_ = std::min(lowest_top_, f.plane);
    for (Face& launch : faces_[direction(1, 1)]) {
        // Step neighbours: other tops with regions, higher or lower by less than a step over's drop, near enough for one
        // step.
        const std::vector<Region> own = horizontal(launch, launch.cover);
        for (const Face* c : contact_faces_[direction(1, 1)])
            if (c != &launch && launch.plane - kRestFall < c->plane &&
                c->plane <= launch.plane + kTerminalFall + kStepHeight &&
                gap(own, horizontal(*c, c->cover)) <= kAirTick + kJumpTick)
                launch.step_neighbours.push_back(c);
        reach_[launch.name] =
            table_at(launch, launch.plane, *free_trace(launch.plane, true), *free_trace(launch.plane, false));
    }
}

FaceTable SceneGeometry::table_at(const Face& launch, double feet, const Trace& jump, const Trace& fall) const {
    FaceTable table;
    const double peak = feet + jump_rise();
    const std::optional<std::int64_t> longest = first_descent(jump, lowest_top_);
    table.flight = longest ? *longest + 1 : 200;
    const std::vector<Region> from = horizontal(launch, launch.regions);
    // Within reach_radius at `airtime`, none when the replay never meets the face.
    auto reached = [&](const Projected& p, Takeoff takeoff, std::optional<std::int64_t> airtime) {
        return airtime && gap(from, p.cover) <= reach_radius(takeoff, *airtime);
    };
    auto plus_one = [](std::optional<std::int64_t> t) { return t ? std::optional<std::int64_t>(*t + 1) : t; };
    // A hit's airtime is over 1 but for a hit on the jump tick, whose underside may be a grind's too.
    auto for_a_ceiling = [](std::optional<std::int64_t> airtime) { return airtime ? std::max(airtime, std::optional(kGrindAirtime)) : airtime; };
    for (const Projected& p : projected_) {
        const Face& f = *p.face;
        // Each top and underside at its own airtime: a walk-off's or a plain jump's landing on it (its first descent
        // through the plane, plus one), a plain jump's hit on it plus one.
        if (f.axis == 1 && f.sign > 0 && f.plane <= feet &&
            reached(p, Takeoff::walk_off, plus_one(first_descent(fall, f.plane))))
            table.walk_off.insert(f.name);
        const bool near = bottom(f) <= peak && reached(p, Takeoff::jump, table.flight);
        if (!near && &f != &launch) continue;
        table.reach.insert(f.name);  // the launch face always
        table.reach_faces[direction(static_cast<int>(f.axis), f.sign)].push_back(&f);
        if (!near) continue;
        if (f.axis == 1 && f.sign > 0 && f.plane <= peak &&
            reached(p, Takeoff::jump, plus_one(first_descent(jump, f.plane))))
            table.landing.insert(f.name);
        if (f.axis == 1 && f.sign < 0 && feet <= f.plane &&
            reached(p, Takeoff::jump, for_a_ceiling(plus_one(first_rise(jump, f.plane)))))
            table.ceiling.insert(f.name);
    }
    return table;
}

}  // namespace pkc
