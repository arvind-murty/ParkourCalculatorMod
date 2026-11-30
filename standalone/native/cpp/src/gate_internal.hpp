// Pieces of gate.cpp that the C++ tests reach.
#pragma once

#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The program's route and profiles on `scene`: {status, route, profiles}.
Value compile_program(const Scene& scene, const Program& program, bool require_complete);

}  // namespace pkc
