// File-local parts of static_collision.cpp that the C++ tests reach.
#pragma once

#include <array>
#include <cstdint>
#include <set>
#include <string>
#include <vector>

#include "pkc/scene/scene.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

using Aabb = std::array<double, 6>;  // min x, y, z, max x, y, z: a region of feet points
using Vector = std::array<double, 3>;
using Cell = std::array<std::int64_t, 3>;

struct Clip {
    const Face* face;  // the face of the table that stopped the move
    int axis;
    double requested, value;
    Vector at;  // the feet point where the clipped move stops
};

struct Motion {
    Vector position, velocity;
    bool on_ground, blocked_x, blocked_z, vertical, stepped;
    std::vector<Clip> clips, step_triggers;
};

// scene/static_collision.StaticScene(scene): the validated supplied collision scene, colliding the player's feet point
// with the faces of `geometry` (the modeled ones when `modeled` lists face names).
class StaticScene {
public:
    // A sceneCheck message's scene.
    StaticScene(const SceneGeometry& geometry, const Value* scene, const std::vector<std::string>* modeled);
    StaticScene(const SceneGeometry& geometry, const CollisionScene& scene, const std::vector<std::string>* modeled);
    const SceneGeometry& geometry() const { return geometry_; }
    bool ladder(const Vector& position) const;
    // Whether the feet point is inside an obstacle: the nearest horizontal face above it holding its (x, z) is a top
    // and none is at its height (standing on a top or with the head at an underside is outside).
    bool inside(const Vector& p) const;
    Vector start(const Vector& p) const;  // the start point, inside the bounds and outside every obstacle
    Motion move(const Vector& point, const Vector& velocity, bool grounded, bool sneak) const;

private:
    // The step height and solid bounds, and the modeled faces, shared by both constructors.
    void check(const std::vector<Aabb>& solids, const std::vector<std::string>* modeled);
    void check_bounds(const Aabb& region) const;  // the player's body over `region` lies inside the bounds
    bool occupied(const Aabb& point) const;        // a bounds-checked inside test
    // Moves `region` (a single value on `axis`) by `value` along `axis`, stopped by the nearest face it meets: then it
    // lies exactly on that face's plane (adding the shortened move could round past it). Returns the move made.
    double clip(Aabb& region, double value, int axis, std::vector<Clip>* clips) const;

    const SceneGeometry& geometry_;
    Aabb bounds_{};
    double step_height_ = 0.;
    std::array<std::vector<const Face*>, 6> faces_;  // the modeled faces by direction: 2 * axis + (sign > 0)
    std::set<Cell> ladders_;
};

}  // namespace pkc
