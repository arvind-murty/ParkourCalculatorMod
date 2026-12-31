// Checks of the backward search that need no answer known beforehand, for the suite and for pkc_backward_courses.
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "pkc/numerics/full_strength_proof.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/search/backward/list_repair.hpp"
#include "pkc/search/backward/search.hpp"
#include "pkc/value.hpp"
#include "support/random_courses.hpp"

namespace pkc::test {

struct Solved {
    bool finished = false;              // within the solver calls
    std::optional<std::int64_t> ticks;  // of the route found
    bool replays = false;               // the route passes the final replay
};
// The task as `pkc_solve --search backward` solves it, full strength and all, but limited by solver calls and never by time.
Solved solve_backward(const Value& fixture, int solves, const std::string& worker);
// The task with nothing the route has to visit on the way.
Value without_anchors(const Value& fixture);

// Whether a route passes the final replay.
bool replays(const Scene& scene, const backward::BackwardRoute& route);

// Stands in for the full-strength solve: the relaxed one, with `strength` of every push. It has a path whenever there is one, so
// two searches that differ in their answer differ in the search. What it has no path for is impossible, by a proof.
std::function<FullStrengthProof(const Problem&)> weakened(double strength);
backward::PushProof weakened_pushes(double strength);  // the same for BackwardServices::pushes

// The search without what may leave out a route it need not try: what failed is remembered of the very list only, and nothing is
// solved to on the way.
backward::BackwardOptions plain_search();
// The search with all of it, and faces solved to from its first list on: a small course is over before it would begin them.
backward::BackwardOptions eager_search();

struct Compared {
    bool finished = false;  // within the solves; else nothing is known of the course
    std::optional<std::int64_t> ticks;  // the plain search's; none: no route
    std::size_t hits = 0, presses = 0;  // planned wall hits and weaker presses of the route
    // What the course had to check: faces solved to on the way, whole routes of the plain search that failed at full strength, and
    // the moves the other one learned from those.
    std::int64_t faces = 0, open = 0, learned = 0;
    std::vector<std::string> wrong;  // in words; empty: right
};
// Both searches of a course, each with `solves` solver calls: the same ticks, both routes pass the final replay, and no face on the
// way is known to be reached later than a search of its own, or a route found, gets there. `wall_hits`: all of them plan wall hits.
// `weaker_presses`: all of them press weaker keys, the plain ones on any tick, and full strength is the game's own by the proof, as
// `strength` of every push is what no weaker key helps with.
Compared compare_with_plain(const RandomCourse& course, double strength, int solves, bool wall_hits = false, bool weaker_presses = false);

struct Played {
    bool finished = false;                      // the search, within its solves
    std::optional<std::int64_t> ticks, played;  // the search's route, and the fastest of the plays
    std::vector<std::string> wrong;             // the play that shows a route left out
};
// The search against `tries` plays of random keys (random_player.hpp): no play is faster than its route. It is the one check here
// whose answer owes nothing to the search, the moves it lists or its repair.
Played compare_with_plays(const RandomCourse& course, int tries, int solves);

// Whether `path` passes its scene with nothing left to the move in front.
bool strictly_clear(const Scene& scene, backward::ListSolver& solver, const backward::ListRepair& list, const backward::Path& path);
// Looks for a clear path of a list: `times` other paths, each made to miss the first one's places by up to three limits, repaired on
// from there. None found proves nothing.
std::optional<backward::Path> path_past_the_hits(const Scene& scene, const backward::PlaceMoves& all, backward::ListSolver& solver, backward::ListRepair list,
                                                 std::mt19937& random, int times);

struct Attacked {
    int tried = 0, hit = 0;          // lists, and those the repair says always hit
    int passed = 0;                  // hits the clear paths found were followed past
    std::vector<std::string> wrong;  // the lists with a clear path that always hit, or where no way past a hit fits it
};
// Every jump from `start` to `goal`, behind some run ticks.
Attacked attack_jumps(const RandomCourse& course, int times);
// Every `step`th move of a course alone.
Attacked attack_moves(const Scene& scene, const std::vector<std::string>& anchors, std::size_t step, int times);

}  // namespace pkc::test
