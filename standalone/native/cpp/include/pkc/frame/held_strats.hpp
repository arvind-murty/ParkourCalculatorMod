// Held strats: the moves a frame tries on its held faces before a hard jump, in order of held time (register S15).
#pragma once

#include <cstdint>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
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
    std::vector<std::int64_t> ends;  // the program's duration after each move
    std::size_t entry = 0;           // moves before the first landing on the held set
    bool forward = false;            // a move entered a region forward along the direction of progress
    // Per axis, how far forward along it (the coordinate times the direction's sign there) the rows have held the
    // player at some tick.
    std::array<double, 2> reached{-INFINITY, -INFINITY};
};

struct HeldFace {
    std::string face;   // a generator face name, as choices name their terminal support
    std::string entry;  // the move that lands on it (move_of), or empty for any
};

// The ways to land on `face` from `from`'s program: one choice landing there, or a choice ending in the air (a slab
// boost ends at its step) and the landing after it; with `move` not empty, only those whose first choice is that move.
// Each is `from` with the moves appended, one per shape of moves (the moves with the sides they enter from).
std::vector<HeldStrat> landings(const GenerationContext& base, const HeldStrat& from, const std::string& face,
                                const std::string& move);

// The held strats over a held set: the takeoff face and the faces a short move joins to it, held as one (register
// S12). From `start`, land on `entry`'s face by its entry move (an ordinary move, not held), then over the set run ticks
// while fewer than the shortest jump from the landing onto a face of the set, then run ticks followed by one, two, ...
// such jumps (all run ticks first; a slab boost from one face of the set to another is one of these jumps), ending
// grounded on `takeoff`. Moves keep to the direction of `progress` (a horizontal vector; zero for none), read from
// their outside rows' sides with the leg's class as O10 reads it: no move enters a region across a plane forward along
// it once earlier rows held the player past that plane (getting behind it again means going back), and none enters
// backward after a forward one; sideways entries are free (user, 2026-11-30: at most one z+ grind into b15's strip,
// first, then any number of x+ grinds). Strats of at most `max_held` ticks from the
// entry landing, ordered by held ticks, then jumps, then most meeting steps (a step across the edge where two faces'
// regions meet is the natural one; geometry orders, never excludes).
std::vector<HeldStrat> held_strats(const GenerationContext& base, const Program& start, const HeldFace& entry,
                                   const std::vector<std::string>& faces, const std::string& takeoff,
                                   const std::array<double, 2>& progress, std::int64_t max_held);

// A move's facts against the next guide point: its ticks; offset, how far its rows hold the player off the line through
// the guide point along the direction of progress; distance, how far they hold it from the guide point. Each is the
// largest over the move's ticks of the least distance from the points the rows at that tick allow (within the held
// set's faces) to the line or point.
struct MoveFacts {
    std::string move;
    std::int64_t ticks = 0;
    double offset = 0., distance = 0.;
};

// The facts of `strat`'s moves from move `first` on, against `guide` [x, z] and the unit `direction` of progress there.
std::vector<MoveFacts> move_facts(const HeldStrat& strat, std::size_t first, const std::array<double, 2>& guide,
                                  const std::array<double, 2>& direction);

// The bounding region [x lo, z lo, x hi, z hi] of the program's last ground contact.
std::optional<std::array<double, 4>> ground_region(const Program& program);

// What a choice does: its named case (slab_boost, grind, ...), else jump or run by its first input.
std::string move_of(const MovementChoice& choice);

// A choice described for reports: its move with the sides its outside rows enter from (a grind entering b15's strip
// from x+ is "grind x+"), its ticks and the face it lands on ("air" when none).
std::string describe(const MovementChoice& choice);

}  // namespace pkc::frame
