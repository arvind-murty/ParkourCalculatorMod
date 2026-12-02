// The interaction gate's model preparation for a program prefix (used by reachability/service.hpp).
#pragma once

#include <optional>

#include "pkc/program.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

// InteractionGate.prepare's build for an open or complete program prefix:
// compile_program (which prepares the route) -> schedule -> validate_vertical_schedule.
// Returns {route, profile, plan, vertical}, or nullopt when the vertical
// schedule is infeasible. Supports the routes compile_program builds on a
// collision_boxes scene without ladder events (production never builds those);
// anything else throws std::invalid_argument.
std::optional<Value> gate_prepare(const Value& scene, const SceneGeometry& geometry, const Program& program,
                                  bool require_complete);

}  // namespace pkc
