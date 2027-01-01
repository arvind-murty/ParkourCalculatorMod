// The backward search over a whole course (docs/design/BACKWARD_SEARCH.md).
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "pkc/gate.hpp"
#include "pkc/numerics/full_strength_proof.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/search/backward/limits.hpp"
#include "pkc/search/backward/list_repair.hpp"
#include "pkc/search/backward/moves.hpp"
#include "pkc/search/backward/wall_hits.hpp"
#include "pkc/value.hpp"
#include "pkc/work.hpp"

namespace pkc::backward {

// The rules that leave lists out or put them later, each off only to test that it loses no route.
struct BackwardOptions {
    bool drop_moves_that_hit_alone = true;
    bool lower_arrivals = true;     // fastest_arrivals, else kFastest everywhere
    bool learn_failing = true;      // FailingRuns
    bool remember_reasons = true;   // Reasons say as much as they can, else only of the very list they were found for
    bool time_first_moves = true;   // EarliestTicks::begins, else only `at`
    bool repair_lists = true;       // an unfinished list that always hits is dropped
    std::int64_t rows = 312;        // EarliestTicks::make
    bool solve_to_faces = true;     // on the way, to learn how late a player can be there
    std::int64_t before_faces = 500;  // lists judged before that
    bool solve_inside_faces = true;   // on the way to a face too
    bool learn_full_strength = true;  // which of a route's moves are impossible at full strength, for the routes that share them
    bool press_short_ticks = true;    // weaker keys only on ticks that lack push, else on every tick on the ground
    // What a route may have besides the plain moves. Off, routes that need one are lost.
    bool wall_hits = true;       // planned wall hits (WallHits), where a list fails without one
    bool weaker_presses = true;  // weaker keys on single ticks (WeakerPress), where moves are impossible at full strength without
};

struct BackwardServices {
    // Whether a whole route can be done at full strength, by the proof or any solve. A solve brings its own time limit.
    std::function<FullStrengthProof(const Problem&)> full_strength;
    // Each throws a Timeout when the run is out of time, out of solver calls or cancelled. `before_solve` counts one call: a
    // solve a list's repair asks for, or a whole route's at full strength.
    std::function<void()> check, before_solve;
    std::function<bool(const Program&)> allowed;  // whether the case allows a whole route (within_caps); empty: every one
    // The same as `full_strength` of some of a route's moves, by the proof alone; empty: nothing is learned from a route that can't.
    PushProof pushes;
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
    // Its repair ended undecided; else a clear way was found, none solved at full strength, and not every one was ruled out.
    bool undecided = false;
};

struct BackwardCounts {
    std::int64_t taken = 0, impossible = 0, hits = 0, undecided = 0;  // unfinished lists judged
    // Whole routes. Impossible: every way past the walls was, at full strength.
    std::int64_t routes_that_hit = 0, routes_impossible = 0, routes_not_allowed = 0;
    std::int64_t runs_at_full_strength = 0;  // learned from those impossible: moves in a row that are from anywhere
    std::int64_t runs_pressed = 0, press_tries = 0, presses = 0;  // moves asked for weaker presses; those tried and those that work
    std::int64_t full_hit_tries = 0, full_hits = 0;               // wall hits tried on the same moves, and those that work
    std::int64_t moves_that_hit_alone = 0;
    std::int64_t solves = 0, checks = 0, waited = 0;  // of lists; scene checks; hits left to an earlier move
};

// What became of the unfinished lists that begin on one place.
struct PlaceCounts {
    std::int64_t clear = 0, impossible = 0, hits = 0, undecided = 0;
};

// A face on the way the search solved to, as many lists went through it.
struct SearchedFace {
    std::string face;
    int behind = 0;          // the last anchor its routes had visited before
    std::int64_t tick = 0;   // nobody stands there earlier
    bool reached = false;    // a route there works; else it stopped before
    std::int64_t lists = 0;  // judged for it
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
    WallHits::Counts wall_hits;          // of all searches
    UndecidedRepairs undecided;          // repairs of any kind, of all searches
    double setup_seconds = 0, repair_seconds = 0, full_strength_seconds = 0;  // of all searches; `repair` without its full-strength solves
};

// What the search does, for the tests and the port's comparison; every one may be empty.
struct BackwardEvents {
    std::function<void(const EarliestTicks& earliest, const FailingRuns& failing)> set_up;  // for each limit
    // A list judged: how, and what its repair found (none for `whole` and `impossible`).
    std::function<void(PlaceState begins, std::int64_t total, std::int64_t ticks, const std::vector<int>& moves, const std::string& verdict,
                       const RepairedList* repair)>
        judged;
};

// Lists of moves that end on the goal are made longer back to the player's own start, for one total of ticks after another.
// Nothing is left out but what can't make the total, the impossible and what always hits, so the first route that works at full
// strength is the fastest one.
BackwardResult search_backward(const Scene& scene, const std::vector<std::string>& anchors, const BackwardOptions& options,
                               const BackwardServices& services, const BackwardEvents& events = {});

// The report's `backwardSearch` part (docs/RESULTS_AND_DEBUGGING.md#backward-reports).
Value to_value(const BackwardResult& result);

}  // namespace pkc::backward
