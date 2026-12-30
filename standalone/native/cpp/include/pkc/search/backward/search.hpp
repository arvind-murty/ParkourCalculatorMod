// The backward search over a whole course (docs/design/BACKWARD_SEARCH.md).
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "pkc/gate.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/search/backward/limits.hpp"
#include "pkc/search/backward/list_repair.hpp"
#include "pkc/search/backward/moves.hpp"
#include "pkc/value.hpp"
#include "pkc/work.hpp"

namespace pkc::backward {

// The rules that leave lists out or put them later, each off only to test that it loses no route.
struct BackwardOptions {
    bool drop_moves_that_hit_alone = true;
    bool lower_arrivals = true;     // fastest_arrivals, else kFastest everywhere
    bool learn_impossible = true;   // ImpossibleRuns
    bool time_first_moves = true;   // EarliestTicks::begins, else only `at`
    bool repair_lists = true;       // an unfinished list that always hits is dropped
    bool meet_beginnings = true;    // Beginnings, else every list is made longer back to the player's start
    std::int64_t first_rows = 312, most_rows = 20000;  // EarliestTicks::make
    std::int64_t free_solves = 5000;                   // that beginnings may take whatever the lists cost
    bool solve_to_faces = true;           // KnownTicks by searches of their own; only with meet_beginnings
    std::int64_t before_faces = 100000;   // solves a search takes before it asks for any
    bool known_routes_first = true;       // a list is tried behind the known route to the face it begins on
    bool spare_like_failed = true;        // a whole route isn't solved at full strength when one like it failed
};

struct BackwardServices {
    std::function<NumericalResult(const Problem&)> full_strength;  // of a whole route; brings its own time limit
    // Each throws a Timeout when the run is out of time, out of solver calls or cancelled. `before_solve` counts one call: a
    // solve a list's repair asks for, or a whole route's at full strength.
    std::function<void()> check, before_solve;
    std::function<bool(const Program&)> allowed;  // whether the case allows a whole route (within_caps); empty: every one
};

// A whole route solved at full strength.
struct BackwardRoute {
    std::vector<int> moves;  // of BackwardResult::moves
    std::int64_t ticks = 0;
    Program program;
    Route route;  // with its repair's rows
    Plan plan;
    Problem problem;
    Candidate candidate;
};

// A whole route that isn't the answer but may be possible.
struct OpenRoute {
    std::vector<int> moves;
    std::int64_t ticks = 0;
    // Its repair ended undecided; else a clear way was found and none solved at full strength, for it or for one like it.
    bool undecided = false;
};

struct BackwardCounts {
    std::int64_t taken = 0, impossible = 0, known_impossible = 0, hits = 0, undecided = 0;  // unfinished lists judged
    std::int64_t routes_that_hit = 0, routes_not_allowed = 0;                               // whole ones
    std::int64_t routes_spared = 0;  // not solved at full strength, as one like it failed; among the open ones too
    std::int64_t pairs = 0;  // whole routes made of a beginning and a list, possible or not
    std::int64_t moves_that_hit_alone = 0;
    std::int64_t solves = 0, checks = 0, waited = 0;  // of lists; scene checks; hits left to an earlier move
};

// What became of the unfinished lists that begin on one place.
struct PlaceCounts {
    std::int64_t clear = 0, impossible = 0, hits = 0, undecided = 0;
};

// A face the run searched its way to, as many lists went through it.
struct SearchedFace {
    std::string face;
    int behind = 0;           // the last anchor its routes had to visit before
    std::int64_t tick = 0;    // nobody lands there earlier
    bool reached = false;     // the search found a route there; else it stopped before
    std::int64_t solves = 0;  // it took
};

struct BackwardResult {
    PlaceMoves moves;
    std::optional<BackwardRoute> route;  // the first that works, so the fewest ticks these moves allow
    // How the search ended: first_feasible with a route, search_exhausted with nothing left to try, or what stopped it. A
    // stopped search keeps everything it had.
    Ending ending;
    std::vector<OpenRoute> open;
    std::int64_t total = 0;  // every list of fewer ticks was judged; 0: stopped in the setup
    BackwardCounts counts;
    std::vector<PlaceCounts> by_place;
    std::vector<std::int64_t> earliest;  // the earliest tick of each anchor (EarliestTicks::anchors); empty: stopped before
    std::vector<SearchedFace> faces;     // by name; the counts above are the course's own search's
    double setup_seconds = 0, repair_seconds = 0, full_strength_seconds = 0;  // of all searches; `repair` without its full-strength solves
};

// What the search does, for the tests and the port's comparison; every one may be empty.
struct BackwardEvents {
    std::function<void(const EarliestTicks& earliest, const ImpossibleRuns& impossible, std::int64_t rows)> made_rows;
    // Where the lists of this total meet the beginnings: at its start, and again when that was too late.
    std::function<void(std::int64_t total, std::int64_t cut)> chose_cut;
    // A list judged: how, and what its repair found (none for `whole`, `impossible` and `known impossible`).
    std::function<void(PlaceState begins, std::int64_t total, std::int64_t ticks, const std::vector<int>& moves, const std::string& verdict,
                       const RepairedList* repair)>
        judged;
};

// Lists of moves that end on the goal are taken by the least total they could still have: their own ticks and the earliest
// tick their first move can begin. Nothing is left out but the impossible and what always hits, so the first route from the
// player's own start that works at full strength is the fastest one.
BackwardResult search_backward(const Scene& scene, const std::vector<std::string>& anchors, const BackwardOptions& options,
                               const BackwardServices& services, const BackwardEvents& events = {});

// The report's `backwardSearch` part (docs/RESULTS_AND_DEBUGGING.md#backward-reports).
Value to_value(const BackwardResult& result);

}  // namespace pkc::backward
