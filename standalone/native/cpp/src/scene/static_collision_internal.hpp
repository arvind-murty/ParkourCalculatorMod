// File-local parts of static_collision.cpp that the C++ tests reach.
#pragma once

#include <array>
#include <cstdint>
#include <set>
#include <vector>

#include "pkc/scene/scene.hpp"
#include "pkc/value.hpp"

namespace pkc {

using Aabb = std::array<double, 6>;  // min x, y, z, max x, y, z
using Vector = std::array<double, 3>;
using Cell = std::array<std::int64_t, 3>;

struct Clip {
    Aabb obstacle;
    int axis;
    double requested, value;
};

struct Motion {
    Aabb box;
    Vector position, velocity;
    bool on_ground, blocked_x, blocked_z, vertical, stepped;
    std::vector<Clip> clips, step_triggers;
};

// scene/static_collision.StaticScene(scene): the validated supplied collision scene.
class StaticScene {
public:
    explicit StaticScene(const Value* value);  // a sceneCheck message's scene
    explicit StaticScene(const CollisionScene& scene);
    bool ladder(const Vector& position) const;
    std::vector<Aabb> collisions(const Aabb& area) const;
    Aabb start_box(const Vector& p) const;
    const Aabb* member(const Box& box) const;  // the scene's solid equal to `box`, if any
    Motion move(const Aabb& original, const Vector& velocity, bool grounded, bool sneak) const;

private:
    void check();  // the step height and solid bounds, shared by both constructors

    Aabb bounds_{};
    double step_height_ = 0.;
    std::vector<Aabb> solids_;
    std::set<Aabb> solid_set_;
    std::set<Cell> ladders_;
};

}  // namespace pkc
