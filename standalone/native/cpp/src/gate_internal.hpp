// Pieces of gate.cpp that the C++ tests reach.
#pragma once

#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

// movement/program.compile_program(scene, program, require_complete=...): {status, route, profiles}.
Value compile_program(const Value& scene_value, const Program& program, bool require_complete);

}  // namespace pkc
