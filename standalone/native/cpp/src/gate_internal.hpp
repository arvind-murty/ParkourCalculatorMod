// Pieces of gate.cpp that the C++ tests reach.
#pragma once

#include "pkc/scene/route.hpp"

namespace pkc {

// A checked scene's program compiled to its one-leg route, including the selected vertical profile.
Route compile_program(const Scene& scene, const Program& program, bool require_complete);

}  // namespace pkc
