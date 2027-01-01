// Which ticks the game ends at a wall, from the ground or landing, where it also tries to step up (StaticScene::move).
//
// Blocked, the game tries the tick again from two heights above where it starts: as far up as there is room over the start, and up to the
// lowest underside over the whole way; at most .6. It takes the better one when that gets farther. At given heights the answer depends on
// four numbers: where the tick starts and where it would end without walls, in x and z. Cut wherever a block near begins or ends, they make
// cells in which all else is the same everywhere: the two heights, and what stops the plain move and each lifted one. Lifted no farther than
// the plain move on both axes the tick ends at the wall, farther on one and as far on the other it steps. Farther on one and less far on the
// other it is the comparison of x^2 + z^2, which depends on the path (low_walls.hpp). Cells with one answer are put together to boxes.
#pragma once

#include <vector>

#include "pkc/search/backward/moves.hpp"
#include "pkc/spatial/cells.hpp"

namespace pkc::backward {

struct StoppedTicks {
    Region starts = kAnywhere, ends = kAnywhere;    // PlaceMove::Hit's
    std::vector<PlaceMove::Hit::Lifted> lifted;     // farther past the wall
    std::vector<PlaceMove::Hit::Lifted> lifted_past_corner;  // farther past the corner's other wall, and stopped sooner on this one's axis
};
struct Stretch {
    double low, high;
};
// The ticks from height `from` to `to` that end at `wall` on its axis, and on the other one are free or end at `corner`, if there is one.
// `steps`: the tick is a planned step, so what counts is where the lifted moves end. `known`: stretches along the wall to leave out.
std::vector<StoppedTicks> ticks_stopped_at(const std::vector<NumBox>& blocks, const PlaceMove::Hit& wall, const PlaceMove::Hit* corner, double from, double to, bool steps,
                                           const std::vector<Stretch>& known);

}  // namespace pkc::backward
