// A list, a row of moves from some place on: its tick problem with an open start, its solve, its path, and the solver's own
// program for it (docs/design/BACKWARD_SEARCH.md).
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include "pkc/coefficients.hpp"
#include "pkc/gate.hpp"
#include "pkc/numerics/full_strength_proof.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/numerics/tick_solver.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/search/backward/moves.hpp"

namespace pkc::backward {

// Whether it is at one place and one speed, as the player's own start is.
bool one_place(const Arrival& arrival);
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
inline constexpr std::size_t kMadeUp = 2;  // those ticks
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
    std::array<double, 2> leaves{};            // its speed at the last state
    std::array<double, 2> carried() const { return {stepped[0] * keeps, stepped[1] * keeps}; }
};

// Whether ticks can be done with every push at full strength (prove_full_strength): their problem, and each tick's full push, 0
// where any will do.
using PushProof = std::function<FullStrengthPushes(const TickProblem& ticks, const std::vector<double>& full)>;
// The list at full strength, whatever it hits. The tick in front of it may be any the arrival allows.
struct FullPath {
    FullStrengthVerdict verdict;
    std::optional<Path> path;  // when possible
    std::vector<std::int64_t> short_ticks = {};  // FullStrengthPushes::short_ticks, by the list's ticks
};
FullPath list_at_full_strength(const ListProblem& problem, const Arrival& arrival, const PushProof& proof);

// Where a solved list ends and how fast. `unsprinted`: whether its last tick and the one behind it have no sprint, by S+A or a planned
// wall hit in the tick before, which leaves the next pushes weaker.
struct ListEnd {
    std::array<double, 2> at{}, speed{};
    std::array<bool, 2> unsprinted{};
};

// On the state a planned hit ends in the player is on the wall, so no row holds that keeps them in front of it. One that keeps them
// behind it does, as over the top of the step it is the side of. Takes the rows out of a route and its plan that have these moves
// from state `first` on; list_problem leaves out the limits alike.
void stand_on_the_walls(Route& route, Plan& plan, const PlaceMoves& all, const std::vector<int>& moves, std::int64_t first);
// Whether a bound on the hit's axis there only says "in front of the wall". `upper`: the most, else the least.
bool in_front_of(const PlaceMove::Hit& hit, double bound, bool upper);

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

    // Any path of the list from one arrival; none when it is impossible.
    std::optional<Path> solve(const std::vector<int>& moves, const Arrival& arrival, double speed, const std::vector<Limit>& more = {});
    // Whether the list is possible from any arrival, whatever it hits. `paths` gets what each arrival asked gave, in the order
    // of `arrivals`, up to the first path (ListRepair::first_paths).
    bool possible(const std::vector<int>& moves, const Begin& begin, std::vector<std::optional<Path>>* paths = nullptr) {
        return end_of(moves, begin, paths).has_value();
    }
    std::optional<ListEnd> end_of(const std::vector<int>& moves, const Begin& begin, std::vector<std::optional<Path>>* paths = nullptr);
    // The end after one more move. Only a yes is sure: the list may have other ways to end.
    std::optional<ListEnd> one_more(const ListEnd& from, const PlaceMove& move);

    // For hits on walls the game may step over (PlaceMove::Hit::may_step): a path on which it doesn't, from `path`, which `solve` gave for
    // the same. `none`: proven that there is none; without either nobody knows. A list without such hits keeps its path.
    struct Unstepped {
        std::optional<Path> path;
        bool none = false;
    };
    Unstepped unstepped(const std::vector<int>& moves, const Arrival& arrival, double speed, const std::vector<Limit>& more, const Path& path);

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
