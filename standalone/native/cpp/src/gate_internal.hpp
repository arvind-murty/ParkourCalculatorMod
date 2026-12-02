// Pieces of gate.cpp that the C++ tests reach.
#pragma once

#include "pkc/program.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The program's prepared route and profile on `scene`: {status, route, profile}.
Value compile_program(const Value& scene_value, const SceneGeometry& geometry, const Program& program,
                      bool require_complete);

}  // namespace pkc
