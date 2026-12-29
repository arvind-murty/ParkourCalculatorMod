// A list, a row of moves from some place on: its tick problem with an open start, its solve, its path, and the solver's own
// program for it (docs/design/BACKWARD_SEARCH.md).
#pragma once

#include <array>
#include <cstdint>
#include <map>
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

// Why some ways of one list from one arrival are impossible. Each entry holds limits a repair added that clash with the
// list's own, whatever else a way adds: a way that holds all of them, as strict or stricter, needs no solve.
struct KnownClashes {
    struct Bound {
        std::size_t axis = 0, state = 0;  // of the list's problem, whose origin the limit counts from
        double sign = 1.;                 // 1: at most `limit`, -1: at least
        double limit = 0.;
    };
    std::vector<std::vector<Bound>> clashes;
    std::vector<Limit> fine;  // the added limits that are possible alone
    // Look for one limit that is impossible alone, the newest first: 1 after a way failed, 2 before it is solved.
    int alone = 0;
    // The clashes of the lists this one ends with, which hold for it too when they hold from every arrival there.
    struct Shared;
    Shared* shared = nullptr;
    std::int64_t passed_on = 0;  // of `skipped`, those by another list's clash
    std::optional<ListProblem> own;  // the list without a repair's limits
    bool check = false;              // solve the ways to skip too, to count those that are possible after all
    bool plain = false;     // take the proof from one more solve without the aim
    bool smallest = false;  // to measure: solve again without each added limit, the oldest first, until none can go
    std::int64_t extra = 0, sets = 0, limits = 0, given = 0;  // those solves; the clashes, their limits, and the ways' limits
    std::int64_t solved = 0, skipped = 0, at_odds = 0, unproven = 0, wrong = 0;  // at_odds: one state's limits left no room
};

// The clashes of every list, for those one move longer. A longer list arrives where this one begins in one of that place's
// ways, so a clash is its too once it holds from all of them, which is asked when it is first wanted.
struct KnownClashes::Shared {
    struct Clash {
        std::vector<Bound> bounds;      // states counted back from the list's end, limits in the world
        std::vector<signed char> from;  // per arrival: 1 holds, 0 doesn't, -1 not asked
    };
    struct List {
        std::vector<int> moves;
        Begin begin;
        std::vector<Clash> clashes;
        List* rest = nullptr;  // without its first move
    };
    std::map<std::vector<int>, List> lists;
    std::int64_t asked = 0, refused = 0;  // solves to ask an arrival; clashes that don't hold from every one

    List& of(const std::vector<int>& moves, const Begin& begin);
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
                              const std::optional<std::array<double, 2>>& aim = std::nullopt, KnownClashes* known = nullptr);
    // Whether the list is possible from any arrival, whatever it hits.
    bool possible(const std::vector<int>& moves, const Begin& begin) { return end_of(moves, begin).has_value(); }
    std::optional<ListEnd> end_of(const std::vector<int>& moves, const Begin& begin);
    // The end after one more move. Only a yes is sure: the list may have other ways to end.
    std::optional<ListEnd> one_more(const ListEnd& from, const PlaceMove& move);

    // None when the moves don't compose.
    std::optional<ListProgram> program(const std::vector<int>& moves, const Arrival& arrival, const Path& path) const;

    std::int64_t solves() const { return solves_; }

private:
    // Whether no path meets these limits from this arrival; with `clash`, why.
    bool rules_out(const std::vector<int>& moves, const Arrival& arrival, double speed, const std::vector<Limit>& limits,
                   std::vector<KnownClashes::Bound>* clash = nullptr) const;
    bool holds_everywhere(KnownClashes::Shared& shared, KnownClashes::Shared::List& list, KnownClashes::Shared::Clash& clash) const;
    bool passed_on(const ListProblem& problem, KnownClashes::Shared& shared, const std::vector<int>& moves) const;
    void remember(const ListProblem& problem, const std::vector<int>& moves, const Arrival& arrival, double speed,
                  std::vector<KnownClashes::Bound> clash, std::size_t given, KnownClashes& known) const;
    bool one_rules_out(const ListProblem& problem, const std::vector<int>& moves, const Arrival& arrival, double speed,
                       const std::vector<Limit>& more, KnownClashes& known) const;

    const Scene& scene_;
    const PlaceMoves& all_;
    std::vector<Arrival> players_;
    std::int64_t solves_ = 0;
};

// A path as the solver's candidate for its list's program, for its checks. The program's problem gets the path's start.
Candidate candidate_of(ListProgram& list, const Arrival& arrival, const Path& path);

}  // namespace pkc::backward
