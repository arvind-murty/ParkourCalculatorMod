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

// Faces by direction, 2 * axis + (sign > 0), each in table order: the faces a move collides with.
using FaceLists = std::array<std::vector<const Face*>, 6>;

// scene/static_collision.StaticScene(scene): the validated supplied collision scene, colliding the player's feet point
// with faces of `geometry`: every face, or a launch face's reachable faces (FaceTable::reach_faces).
class StaticScene {
public:
    // A sceneCheck message's scene.
    StaticScene(const SceneGeometry& geometry, const Value* scene);
    StaticScene(const SceneGeometry& geometry, const CollisionScene& scene);
    const SceneGeometry& geometry() const { return geometry_; }
    const FaceLists& every_face() const { return faces_; }
    bool ladder(const Vector& position) const;
    // Whether the feet point is inside an obstacle: the nearest top or underside of `faces` at or below it holding its
    // (x, z) is an underside (leaving a block downward crosses its underside) and none is at its height (standing on a
    // top or with the head at an underside is outside). The faces below a grounded player's feet are all in the launch
    // face's reachable faces.
    bool inside(const Vector& p, const FaceLists& faces) const;
    // The start point, inside the bounds and outside every obstacle of `faces`.
    Vector start(const Vector& p, const FaceLists& faces) const;
    // A top at the feet' height holding their (x, z) on its closed cover, the first in table order; null when none.
    const Face* top_under(const Vector& p) const;
    Motion move(const Vector& point, const Vector& velocity, bool grounded, bool sneak, const FaceLists& faces) const;

private:
    // The step height and the faces, shared by both constructors.
    void check();
    void check_bounds(const Aabb& region) const;                   // the player's body over `region` lies inside
    bool occupied(const Aabb& point, const FaceLists& faces) const;  // a bounds-checked inside test
    // Moves `region` (a single value on `axis`) by `value` along `axis`, stopped by the nearest face of `faces` it
    // meets: then it lies exactly on that face's plane (adding the shortened move could round past it). Returns the
    // move made.
    double clip(Aabb& region, double value, int axis, const FaceLists& faces, std::vector<Clip>* clips) const;

    const SceneGeometry& geometry_;
    Aabb bounds_{};
    double step_height_ = 0.;
    FaceLists faces_;  // every face
    std::set<Cell> ladders_;
};

}  // namespace pkc
