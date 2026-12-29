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
    // The climbs left ticks out that weren't competitive, so `hits` is as good as the forward search's, no proof.
    bool ticks_left_out = false;
    std::int64_t checks = 0;  // scene checks
    std::int64_t waited = 0;  // wall hits in the first jump left to the move in front of it
};

// A clear path solved at full strength within the rows its repair ended with, by the program's states; none when that fails.
using FullStrength = std::function<std::optional<Path>(const Path& relaxed, const std::vector<ConstraintRow>& rows)>;

struct ListRepair {
    std::vector<int> moves;
    Begin begin;
    int tries = 400;  // solves before the list counts as undecided
    // Set for an unfinished list (way_back): every way past a hit is climbed from the hit's tick with its best 3 ticks kept,
    // ranked by how far this way the list can start. A lone move and a whole route have none: nothing ranks their ticks, so
    // every one is tried.
    std::optional<std::array<double, 2>> aim;
    FullStrength at_full_strength;  // set: a clear path counts only when it is also clear at full strength
    // RepairedList::way of the list without its first move. The repair begins with it, and again without it when that gives
    // no clear path within `way_tries` solves per arrival: the new move may need another way round.
    std::vector<ConstraintRow> way;
    int way_tries = 3;
};

// Repairs the list from each arrival until one gives a clear path. A wall hit and missing floor are repaired alike. `check`,
// asked before each solve, throws a Timeout when the run is out of time or cancelled; it passes through, never a verdict.
RepairedList repair_list(const Scene& scene, const PlaceMoves& all, ListSolver& solver, const ListRepair& list,
                         const std::function<void()>& check);

// The way back from a place, toward the last anchor before it (the player's start before the first): how the lists there
// are ranked, as the forward search ranks its solves by how far they get toward the next anchor.
std::array<double, 2> way_back(const Scene& scene, const PlaceMoves& all, PlaceState from);

}  // namespace pkc::backward
