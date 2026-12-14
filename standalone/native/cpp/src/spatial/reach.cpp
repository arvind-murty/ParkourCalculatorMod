// Each top's step neighbours and reachable-faces table, built once with the face table: docs/design/
// OBSTACLE_RELEVANCE.md.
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

// A face's lowest player-space point: a top or underside's plane, a side face's lowest cover height.
double bottom(const Face& f) {
    if (f.axis == 1) return f.plane;
    double low = std::numeric_limits<double>::infinity();
    for (const Rect& r : f.cover) low = std::min(low, r[f.axis == 0 ? 0 : 1]);
    return low;
}

}  // namespace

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

void SceneGeometry::build_reach() {
    // Every face in table order with its cover's horizontal projection and that projection's bounding rectangle.
    struct Projected {
        const Face* face;
        std::vector<Region> cover, box;
    };
    std::vector<Projected> all;
    for (const auto& direction_faces : faces_)
        for (const Face& f : direction_faces) {
            std::vector<Region> cover = horizontal(f, f.cover);
            std::vector<Region> box = bounding(cover);
            all.push_back({&f, std::move(cover), std::move(box)});
        }
    double lowest = std::numeric_limits<double>::infinity();
    for (const Face& f : faces_[direction(1, 1)]) lowest = std::min(lowest, f.plane);
    // The jump's and the walk-off's ticks from each launch height to their descent through the lowest top, plus one (a
    // function of the height alone).
    std::map<double, std::int64_t> flights, walk_offs;
    auto descent = [&](std::map<double, std::int64_t>& cache, double feet, bool jumping) {
        auto found = cache.find(feet);
        if (found == cache.end()) {
            const ScalarState state{true, feet, false, -kGravity * kYDrag};
            const auto t = first_descent(replay(state, 200, jumping, {}, {}, 0.), lowest);
            found = cache.emplace(feet, t ? *t + 1 : 200).first;
        }
        return found->second;
    };
    const double rise = jump_rise();
    for (Face& launch : faces_[direction(1, 1)]) {
        // Step neighbours: higher tops with regions, near enough for one step.
        const std::vector<Region> own = horizontal(launch, launch.cover), own_box = bounding(own);
        for (const Face* c : contact_faces_[direction(1, 1)])
            if (launch.plane < c->plane && c->plane <= launch.plane + kTerminalFall + kStepHeight) {
                const std::vector<Region> theirs = horizontal(*c, c->cover);
                if (gap(own_box, bounding(theirs)) <= kAirTick + kJumpTick && gap(own, theirs) <= kAirTick + kJumpTick)
                    launch.step_neighbours.push_back(c);
            }
        // The reachable-faces table.
        FaceTable& table = reach_[launch.name];
        const double feet = launch.plane, peak = feet + rise;
        table.flight = descent(flights, feet, true);
        // One air tick for the landing tick that ended the prefix, one jump tick, then an air tick per tick of the
        // descent. A walk-off takes a run tick instead of the jump tick, and falls from the feet without rising.
        const double radius = kAirTick + kJumpTick + kAirTick * static_cast<double>(table.flight - 1);
        const double walk_radius =
            kAirTick + kRunTick + kAirTick * static_cast<double>(descent(walk_offs, feet, false) - 1);
        const std::vector<Region> from = horizontal(launch, launch.regions), from_box = bounding(from);
        for (const Projected& p : all) {
            const Face& f = *p.face;
            if (!from.empty() && f.axis == 1 && f.sign > 0 && f.plane <= feet && gap(from_box, p.box) <= walk_radius &&
                gap(from, p.cover) <= walk_radius)
                table.walk_off.insert(f.name);
            const bool near = !from.empty() && bottom(f) <= peak && gap(from_box, p.box) <= radius &&
                              gap(from, p.cover) <= radius;
            if (!near && &f != &launch) continue;
            table.reach.insert(f.name);  // the launch face always
            table.reach_faces[direction(static_cast<int>(f.axis), f.sign)].push_back(&f);
            if (!near) continue;
            if (f.axis == 1 && f.sign > 0 && f.plane <= peak) table.landing.insert(f.name);
            if (f.axis == 1 && f.sign < 0 && feet <= f.plane) table.ceiling.insert(f.name);
        }
    }
}

}  // namespace pkc
