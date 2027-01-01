// Planned hits on walls the game may step over (PlaceMove::Hit::may_step): the pushes with which it doesn't.
//
// Blocked by a low wall, the game also tries the tick from higher up and takes that way when it gets farther. Lifted, the player goes past
// the low wall, but a taller one may stop them on the other axis. Say the low wall faces x, and all ways are measured in the direction the
// tick goes. Plain it gets to the low wall and as far in z as it wants; lifted as far in x as it wants and to the taller wall. The game
// compares x^2 + z^2 of the two and keeps the plain move when
//
//     past_tall * sum_z >= past_low * sum_x
//
//     past_tall   how far past the taller wall the tick ends          sum_z   its way in z and the way to the taller wall
//     past_low    how far past the low wall it wants to go            sum_x   its way in x without the wall and the way to the low wall
//
// Where another wall behind the low one stops the lifted player, past_low and sum_x go to that one instead. The game lifts the tick to up to
// two heights, each with a rule of its own (PlaceMove::Hit::lifted), and all of them have to hold. All four are linear in the pushes and
// positive. So with r = past_tall / past_low it is past_tall = r past_low and r sum_z >= sum_x. For every r from a to b that asks for
// past_tall >= a past_low and b sum_z >= sum_x. Both are linear: when some mix of the two can't be brought to 0, which is one solve with
// TickProblem::pull, no such r works. Ranges of r that aren't ruled out are cut in two, where the path in hand fails in both halves.
#pragma once

#include <array>
#include <optional>
#include <vector>

#include "pkc/search/backward/list.hpp"

namespace pkc::backward {

using Pushes = std::vector<std::array<double, 2>>;  // by a list problem's ticks, the two made-up ones too

struct Unstepped {
    std::optional<Pushes> pushes;  // the game keeps the plain move at every such wall
    bool none = false;             // proven: no pushes do. Without either it isn't known
    int solves = 0;
};
// `problem` is the one of `moves` from `arrival`, and `pushes` are any that solve it.
Unstepped unstepped(const PlaceMoves& all, const std::vector<int>& moves, ListProblem problem, const Arrival& arrival, Pushes pushes);

}  // namespace pkc::backward
