// Each top's step neighbours and reachable-faces table, built once with the face table, and a pretend face's table on
// first use: docs/design/OBSTACLE_RELEVANCE.md.
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>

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

// The least horizontal distance between two sets of rectangles (infinite when either is empty).
double gap(const std::vector<Region>& a, const std::vector<Region>& b) {
    double least = std::numeric_limits<double>::infinity();
    for (const auto& p : a)
        for (const auto& q : b)
            least = std::min(least, std::hypot(std::max({0., q[0] - p[2], p[0] - q[2]}),
                                               std::max({0., q[1] - p[3], p[1] - q[3]})));
    return least;
}

// The bounding rectangle of `rects` (empty when none).
std::vector<Region> bounding(const std::vector<Region>& rects) {
    if (rects.empty()) return {};
    Region out = rects[0];
    for (const Region& r : rects) out = {std::min(out[0], r[0]), std::min(out[1], r[1]), std::max(out[2], r[2]),
                                         std::max(out[3], r[3])};
    return {out};
}

// Whether the cover `cover` (bounding box `box`) lies within `radius` of the regions `from` (bounding box `from_box`):
// the bounding boxes first, then the rectangles.
bool within(const std::vector<Region>& from, const std::vector<Region>& from_box, const std::vector<Region>& cover,
            const std::vector<Region>& box, double radius) {
    return gap(from_box, box) <= radius && gap(from, cover) <= radius;
}

// A face's lowest player-space point: a top or underside's plane, a side face's lowest cover height.
double bottom(const Face& f) {
    if (f.axis == 1) return f.plane;
    double low = std::numeric_limits<double>::infinity();
    for (const Rect& r : f.cover) low = std::min(low, r[f.axis == 0 ? 0 : 1]);
    return low;
}

// The plain jump's (`jumping`) or the walk-off's vertical replay from rest at `feet`.
Trace replay_from(double feet, bool jumping) {
    const ScalarState state{true, feet, false, -kGravity * kYDrag};
    return replay(state, 200, jumping, {}, {}, kVerticalThreshold);
}

}  // namespace

std::optional<Launch> retained_launch(MovementCase movement_case, const std::optional<std::string>& face,
                                      const std::optional<std::string>& lower_face, double plane) {
    const bool blip_up = movement_case == MovementCase::blip_up;
    if (!blip_up && movement_case != MovementCase::corner_blip && movement_case != MovementCase::corner_blip_up)
        return std::nullopt;
    const std::optional<std::string>& under = blip_up ? face : lower_face;
    if (!under) fail("A retained-height case must name the face it ends over");
    return Launch{*under, plane, false};
}

double reach_radius(Takeoff takeoff, std::int64_t airtime) {
    return (takeoff == Takeoff::jump ? kJumpTick : kRunTick) + kAirTick * static_cast<double>(airtime - 1);
}

bool within_reach(const Face& launch, const Face& face, Takeoff takeoff, std::int64_t airtime) {
    const std::vector<Region> from = horizontal(launch, launch.regions), cover = horizontal(face, face.cover);
    return within(from, bounding(from), cover, bounding(cover), reach_radius(takeoff, airtime));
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
        found = raised_.emplace(key, table_at(top, launch.feet, replay_from(launch.feet, true),
                                              replay_from(launch.feet, false)))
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
        for (const Face& f : direction_faces) {
            std::vector<Region> cover = horizontal(f, f.cover);
            std::vector<Region> box = bounding(cover);
            projected_.push_back({&f, std::move(cover), std::move(box)});
        }
    lowest_top_ = std::numeric_limits<double>::infinity();
    for (const Face& f : faces_[direction(1, 1)]) lowest_top_ = std::min(lowest_top_, f.plane);
    // The plain jump's and the walk-off's vertical replays from each launch height (a function of the height alone).
    std::map<std::pair<double, bool>, Trace> replays;
    auto replayed = [&](double feet, bool jumping) -> const Trace& {
        auto found = replays.find({feet, jumping});
        if (found == replays.end()) found = replays.emplace(std::make_pair(feet, jumping), replay_from(feet, jumping)).first;
        return found->second;
    };
    for (Face& launch : faces_[direction(1, 1)]) {
        // Step neighbours: higher tops with regions, near enough for one step.
        const std::vector<Region> own = horizontal(launch, launch.cover), own_box = bounding(own);
        for (const Face* c : contact_faces_[direction(1, 1)])
            if (launch.plane < c->plane && c->plane <= launch.plane + kTerminalFall + kStepHeight) {
                const std::vector<Region> theirs = horizontal(*c, c->cover);
                if (gap(own_box, bounding(theirs)) <= kAirTick + kJumpTick && gap(own, theirs) <= kAirTick + kJumpTick)
                    launch.step_neighbours.push_back(c);
            }
        reach_[launch.name] = table_at(launch, launch.plane, replayed(launch.plane, true), replayed(launch.plane, false));
    }
}

FaceTable SceneGeometry::table_at(const Face& launch, double feet, const Trace& jump, const Trace& fall) const {
    FaceTable table;
    const double peak = feet + jump_rise();
    const std::optional<std::int64_t> longest = first_descent(jump, lowest_top_);
    table.flight = longest ? *longest + 1 : 200;
    const std::vector<Region> from = horizontal(launch, launch.regions), from_box = bounding(from);
    // Within reach_radius at `airtime`, none when the replay never meets the face.
    auto reached = [&](const Projected& p, Takeoff takeoff, std::optional<std::int64_t> airtime) {
        return airtime && within(from, from_box, p.cover, p.box, reach_radius(takeoff, *airtime));
    };
    auto plus_one = [](std::optional<std::int64_t> t) { return t ? std::optional<std::int64_t>(*t + 1) : t; };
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
            reached(p, Takeoff::jump, plus_one(first_rise(jump, f.plane))))
            table.ceiling.insert(f.name);
    }
    return table;
}

}  // namespace pkc
