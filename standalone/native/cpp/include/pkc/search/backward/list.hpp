// A list, a row of moves from some place on: its tick problem with an open start, its solve, its path, and the solver's own
// program for it (docs/design/BACKWARD_SEARCH.md).
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include "pkc/coefficients.hpp"
#include "pkc/gate.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/numerics/tick_solver.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/search/backward/moves.hpp"

namespace pkc::backward {

// The farthest a player moves in one tick on ordinary ground (owner, 2026-12-28): in the air, and on the ground without a
// jump. Jumping every other tick gets there and no further. An air tick leaves the most speed, 0.91 of it.
inline constexpr double kMostInAir = .407, kMostOnGround = .5004;
// The most speed a player arrives anywhere with.
inline constexpr double kFastest = .3704;
// The farthest an arrival's tick moves when it leaves at most `speed`. The player's own start is what it is.
double most_moved(const Arrival& arrival, double speed);

// Where a list begins and how fast the player is there at most: anywhere a move arrives, or the player's own start.
struct Begin {
    int place = 0;
    double speed = 0;
    bool players_start = false;
};
Begin players_begin(const PlaceMoves& all);

// A list's problem behind two made-up ticks: the first ends anywhere the arrival's tick may start, the second is that tick
// and gives the list its speed. Positions are counted from `origin`. A move that may stand in several rectangles has the
// box around them: too generous, so "impossible" is still sure.
struct ListProblem {
    TickProblem ticks;
    std::array<double, 2> origin{};
};
// `more`: limits besides the moves' own, at states counted from the list's start.
ListProblem list_problem(const PlaceMoves& all, const std::vector<int>& moves, const Arrival& arrival, double speed,
                         const std::vector<Limit>& more = {});
// The answer holds the pushes of the two ticks in front too. An arrival at one place and one speed is where the solver
// counts from: held by limits instead it leaves the solver no room, and it gives up on lists that are possible.
TickAnswer solve_list(const ListProblem& problem, const Arrival& arrival);

struct Path {
    std::vector<std::array<double, 2>> positions;  // from the list's first state
    std::vector<std::array<double, 2>> pushes;
    std::array<double, 2> stood{}, stepped{};  // the tick in front: where it starts and its movement
    double keeps = 0;                          // the share of `stepped` that is the list's first speed
    double score = 0;                          // how far back it starts, along the aim it was solved for
    std::array<double, 2> leaves{};            // its speed at the last state
    std::array<double, 2> carried() const { return {stepped[0] * keeps, stepped[1] * keeps}; }
};

// Where a solved list ends and how fast.
struct ListEnd {
    std::array<double, 2> at{}, speed{};
};

// The solver's own program for a list, with its arrival's tick in front, prepared for the scene check and the repair.
struct ListProgram {
    Program program;
    Preparation ready;
    Coefficients coefficients;
    Problem problem;
};

class ListSolver {
public:
    ListSolver(const Scene& scene, const PlaceMoves& all) : scene_(scene), all_(all), players_{all.player_start} {}

    // Every way a list can begin there.
    const std::vector<Arrival>& arrivals(const Begin& begin) const;

    // The list from one arrival; none when it is impossible. With `aim` it starts as far that way as it can.
    std::optional<Path> solve(const std::vector<int>& moves, const Arrival& arrival, double speed, const std::vector<Limit>& more = {},
                              const std::optional<std::array<double, 2>>& aim = std::nullopt);
    // Whether the list is possible from any arrival, whatever it hits.
    bool possible(const std::vector<int>& moves, const Begin& begin) { return end_of(moves, begin).has_value(); }
    std::optional<ListEnd> end_of(const std::vector<int>& moves, const Begin& begin);
    // The end after one more move. Only a yes is sure: the list may have other ways to end.
    std::optional<ListEnd> one_more(const ListEnd& from, const PlaceMove& move);

    // None when the moves don't compose.
    std::optional<ListProgram> program(const std::vector<int>& moves, const Arrival& arrival, const Path& path) const;

    std::int64_t solves() const { return solves_; }

private:
    const Scene& scene_;
    const PlaceMoves& all_;
    std::vector<Arrival> players_;
    std::int64_t solves_ = 0;
};

// A path as the solver's candidate for its list's program, for its checks. The program's problem gets the path's start.
Candidate candidate_of(ListProgram& list, const Arrival& arrival, const Path& path);

}  // namespace pkc::backward
