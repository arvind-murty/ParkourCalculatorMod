// Moves as the learned search names them: what a generated choice does and where a program stands.
#pragma once

#include <array>
#include <optional>
#include <string>

#include "pkc/movement/generation.hpp"
#include "pkc/program.hpp"

namespace pkc::frame {

// The top face a grounded program stands on, as the search finds it (`program_faces`): the face its terminal support
// names at its feet's height, as the bounding region [x lo, z lo, x hi, z hi] of its regions in player space.
std::optional<std::array<double, 4>> face_region(const GenerationContext& context, const Program& program);

// What a choice does: its named case (slab_boost, grind, ...), else jump or run by its first input.
std::string move_of(const MovementChoice& choice);

// A choice described for reports: its move with the sides its outside rows enter from (a grind entering b15's strip
// from x+ is "grind x+"), its ticks and the name of the face it lands on ("air" when none).
std::string describe(const MovementChoice& choice);

}  // namespace pkc::frame
