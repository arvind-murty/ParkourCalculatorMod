// The interaction gate's model preparation for a program prefix (used by reachability/service.hpp).
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/value.hpp"

namespace pkc {

// A program prefix prepared for solving: its route from the start face to the goal face, the program's vertical
// profile, the route's plan with its vertical reference and the vertical schedule check.
struct Preparation {
    std::string key;  // the identity a gate session caches it under; empty from gate_prepare
    Route route;
    RouteProfile profile;
    Plan plan;
    VerticalCheck vertical;
};

// The preparation of an open or complete program prefix: compile_program, schedule and the program's own vertical
// schedule (scheduled_vertical: the program's trace is its one simulation, so nothing is replayed here). Supports the
// routes compile_program builds on a collision_boxes scene without ladder events (production never builds those);
// anything else throws std::invalid_argument.
Preparation gate_prepare(const Scene& scene, const SceneGeometry& geometry, const Program& program,
                         bool require_complete);

// {key?, route, profile, plan, vertical}; the key only when set.
Value to_value(const Preparation& preparation);

}  // namespace pkc
