// Pieces of gate.cpp that the C++ tests reach.
#pragma once

#include "pkc/scene/route.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

// A checked scene's program compiled to its route from the start face to the goal face, including the selected
// vertical profile.
Route compile_program(const Scene& scene, const SceneGeometry& geometry, const Program& program,
                      bool require_complete);

}  // namespace pkc
