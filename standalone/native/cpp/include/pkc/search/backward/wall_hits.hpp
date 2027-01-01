// Planned wall hits: which walls a tick can run into, and which hits make a run of moves that fails work
// (docs/design/BACKWARD_SEARCH.md#planned-wall-hits).
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/search/backward/list.hpp"
#include "pkc/search/backward/list_repair.hpp"
#include "pkc/search/backward/moves.hpp"

namespace pkc::backward {

// A run with one of its moves put in for the same with a hit.
struct Rescue {
    std::size_t at;
    int with;
};
std::vector<int> rescued(std::vector<int> run, const Rescue& by);

class WallHits {
public:
    // The moves with hits it makes are `lister`'s. `fastest`: the most speed a player arrives with on a place. `check` may throw to
    // stop, `before_solve` is asked before each solve of a repair.
    WallHits(const Scene& scene, MoveLister& lister, ListSolver& solver, std::function<double(int)> fastest, std::function<void()> check,
             std::function<void()> before_solve);
    ~WallHits();

    // Every wall the move's tick can end on: at the height the tick ends at, wall parts in one plane that touch being one. From the
    // ground and on a landing tick the game also tries to go from up to 0.6 higher than the tick starts, less under a ceiling, so there
    // the wall has to stop the player at those heights too. One that does so only because of a ceiling is a hit for each block of that
    // ceiling, with what the tick has to do for it (`under`, `ends_under`, `past`). On a tick that steps only those heights count.
    // A wall the game can step over is one too for each taller wall beside it that may keep the game from that (`may_step`).
    std::vector<PlaceMove::Hit> on_tick(const PlaceMove& move, std::int64_t tick);

    // Each hit that alone makes the run work, a run that is impossible or always hits something from every way to arrive on its first
    // place (or from the player's own start), at `begin`'s speed: possible with it, and not always hitting something else. An
    // undecided repair counts as working. Small questions come first, each more generous than the next, and their answers are kept
    // until the place gains a way to arrive or a faster one.
    std::vector<Rescue> rescue(const std::vector<int>& run, const Begin& begin);
    // The hits that alone make the run possible in open air: all of `rescue`'s and maybe more, without any repair. Enough for a limit,
    // which more hits only make weaker.
    std::vector<Rescue> in_open_air(const std::vector<int>& run, const Begin& begin);
    // Whether `rescue`'s answer is known already and there is none.
    bool hopeless(const std::vector<int>& run, const Begin& begin) const;
    // Each hit that may, by the smallest of those questions only. For a run that fails at full strength alone: the others solve
    // relaxed, so they would pass nearly all.
    std::vector<Rescue> in_reach(const std::vector<int>& run, const Begin& begin);

    // Raises each place's fastest arrival (fastest_arrivals) to the most a hit in the move onto it gives, and what follows from that
    // on the places behind it. `without` as there; `alone`: moves that hit alone, by the ones with a hit that don't.
    void raise(std::vector<double>& fastest, const std::set<int>& without, const std::map<int, std::vector<int>>& alone);

    struct Counts {
        std::int64_t runs = 0, rescued = 0;                   // asked, and those a hit makes work
        std::int64_t solves = 0, repairs = 0;                 // of lists with a hit
        std::int64_t proven = 0;                              // impossible by an earlier one's proof, without a solve
        UndecidedByReason undecided;                          // of those repairs
        double seconds = 0, repair_seconds = 0;               // all, and of it the repairs
        std::int64_t raised = 0;                              // places reached faster with a hit, at each limit
        double raise_seconds = 0;
    };
    const Counts& counts() const { return counts_; }

private:
    class Asking;
    std::unique_ptr<Asking> asking_;
    Counts counts_;
};

}  // namespace pkc::backward
