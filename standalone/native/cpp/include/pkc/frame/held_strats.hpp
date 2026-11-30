// Held strats: the moves a frame tries on its held faces before a hard jump, in order of held time (register S15).
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "pkc/movement/generation.hpp"
#include "pkc/program.hpp"

namespace pkc::frame {

struct HeldStrat {
    Program program;                 // the start with the strat appended, grounded on the last held face
    std::vector<std::string> moves;  // each appended choice, described
    std::int64_t held = 0;           // ticks from the first landing on a held face to the strat's end
    std::int64_t jumps = 0;          // jumps back onto a held face
    std::int64_t meeting_steps = 0;  // steps between held faces across the edge where their regions meet
    std::string face;                // the face the program ends grounded on, empty before the first landing
};

struct HeldFace {
    std::string face;   // a generator face name, as choices name their terminal support
    std::string entry;  // the move that lands on it (move_of), or empty for any
};

// The ways to land on `face` from `from`'s program: one choice landing there, or a choice ending in the air (a slab
// boost ends at its step) and the landing after it; with `move` not empty, only those whose first choice is that move.
// Each is `from` with the moves appended, at most two variants per shape of moves.
std::vector<HeldStrat> landings(const GenerationContext& base, const HeldStrat& from, const std::string& face,
                                const std::string& move);

// The held strats over a held set: the takeoff face and the faces a short move joins to it, held as one (register
// S12). From `start`, land on `entry`'s face by its entry move (an ordinary move, not held), then over the set run ticks
// while fewer than the shortest jump from the landing onto a face of the set, then run ticks followed by one, two, ...
// such jumps (all run ticks first; a slab boost from one face of the set to another is one of these jumps), ending
// grounded on `takeoff`. Strats of at most `max_held` ticks from the entry landing, ordered by held ticks, then jumps,
// then most meeting steps (a step across the edge where two faces' regions meet is the natural one; geometry orders,
// never excludes).
std::vector<HeldStrat> held_strats(const GenerationContext& base, const Program& start, const HeldFace& entry,
                                   const std::vector<std::string>& faces, const std::string& takeoff,
                                   std::int64_t max_held);

// What a choice does: its named case (slab_boost, grind, ...), else jump or run by its first input.
std::string move_of(const MovementChoice& choice);

// A choice described for reports: its move, its ticks and the face it lands on ("air" when none).
std::string describe(const MovementChoice& choice);

}  // namespace pkc::frame
