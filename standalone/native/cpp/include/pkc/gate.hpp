// The interaction gate's model preparation for a program prefix (used by reachability/service.hpp).
#pragma once

#include <optional>
#include <string>

#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/value.hpp"

namespace pkc {

// A program prefix prepared for solving: its one-leg route, the program's vertical profile, the route's plan with its
// vertical reference and the vertical schedule check. The plan and the check stay JSON until they have records.
struct Preparation {
    std::string key;  // the identity a gate session caches it under; empty from gate_prepare
    Route route;
    Array profiles;
    Value plan, vertical;
};

// The preparation of an open or complete program prefix: compile_program, prepare_route, schedule([0]) and
// validate_vertical_schedule. nullopt when the vertical schedule is infeasible. Supports the routes compile_program
// builds on a collision_boxes scene without ladder events (production never builds those); anything else throws
// std::invalid_argument.
std::optional<Preparation> gate_prepare(const Scene& scene, const Program& program, bool require_complete);

// {key?, route, profiles, plan, vertical}; the key only when set.
Value to_value(const Preparation& preparation);

}  // namespace pkc
