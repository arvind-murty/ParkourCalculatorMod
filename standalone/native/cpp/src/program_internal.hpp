// File-local parts of program.cpp that the C++ tests reach.
#pragma once

#include <cstdint>
#include <optional>

#include "pkc/program.hpp"

namespace pkc {

// A test seam: append_choice with Python's _extend patched to _rebuild, so every append traces the whole program
// again (the ladder appends' path) where production extends a traced parent.
std::optional<Program> append_choice_rebuilt(const Program& program, const MovementChoice& choice,
                                             std::int64_t max_inputs = 200);

}  // namespace pkc
