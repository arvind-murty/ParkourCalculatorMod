// Whether a list gets past the scene, by the solver's own repair loop (docs/design/BACKWARD_SEARCH.md#repairing-a-list).
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/search/backward/list.hpp"
#include "pkc/search/backward/moves.hpp"

namespace pkc::backward {

// Only `hits` drops a list. `undecided`: the tries ran out, a check failed for another reason than a hit, or the moves don't
// compose, so nobody knows.
enum class Verdict { clear, hits, undecided };

struct RepairedList {
    Verdict verdict = Verdict::hits;
    std::optional<Path> path;  // the clear one
    std::vector<ConstraintRow> way;  // the rows the repair ended with for it, their ticks counted back from the list's end
    std::int64_t checks = 0;  // scene checks
    std::int64_t waited = 0;  // wall hits in the first jump left to the move in front of it
};

// A repair's rows as limits of a list whose first state is their state `lead`. Those of RepairedList::way: minus the list's
// ticks.
std::vector<Limit> as_limits(const std::vector<ConstraintRow>& rows, std::int64_t lead);

// A clear path solved at full strength within the rows its repair ended with, by the program's states; none when that fails.
using FullStrength = std::function<std::optional<Path>(const Path& relaxed, const std::vector<ConstraintRow>& rows)>;

struct ListRepair {
    std::vector<int> moves;
    Begin begin;
    int tries = 400;  // solves before the list counts as undecided
    // Moves come in front of the list, and may settle a wall hit in its first jump. A way past a wall or missing floor says
    // which side of it the player is on, not on which tick they round a corner, and the ways that move the path least are
    // solved first. A lone move and a whole route try the generator's ways, every tick of each.
    bool unfinished = false;
    FullStrength at_full_strength;  // set: a clear path counts only when it is also clear at full strength
    // RepairedList::way of the list without its first move. The repair begins with it, and again without it when that gives
    // no clear path within `way_tries` solves per arrival: the new move may need another way round.
    std::vector<ConstraintRow> way;
    int way_tries = 3;
    // A list to the goal ends as soon as the player touches its top: the last landing may blip or step up from it.
    bool touch_ends = false;
};

// Repairs the list from each arrival until one gives a clear path. A wall hit and missing floor are repaired alike. `check`,
// asked before each solve, throws a Timeout when the run is out of time or cancelled; it passes through, never a verdict.
RepairedList repair_list(const Scene& scene, const PlaceMoves& all, ListSolver& solver, const ListRepair& list,
                         const std::function<void()>& check);

}  // namespace pkc::backward
