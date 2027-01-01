// The disk relaxation solved tick by tick: every tick's push is free inside a disk, positions have limits per tick, and
// the end of the path may have a goal. Contract: docs/reference/NUMERICAL_SOLVER.md#tick-solver
#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

namespace pkc {

inline constexpr double kTickLimitTolerance = 1e-9;  // a feasible answer breaks no limit or disk by more
inline constexpr double kTickGapWanted = 1e-6;

// One problem over `radius.size()` ticks: position' = position + velocity + push, velocity' = friction * (velocity +
// push), on each axis (0 is X, 1 is Z). Positions are offsets from the start.
struct TickProblem {
    static constexpr double kOpen = std::numeric_limits<double>::infinity();

    std::array<double, 2> velocity{};              // at the start
    std::vector<double> radius, friction;          // per tick; a push stays within its radius
    std::array<std::vector<double>, 2> low, high;  // per axis and state 0..ticks, infinite where free

    // Maximizes aim . (position + coast * velocity) at the last state.
    struct Goal {
        std::array<double, 2> aim{};
        double coast = 0.;
    };
    std::optional<Goal> goal;
    std::vector<std::array<double, 2>> pull;  // per tick, or empty: the maximum also counts pull . push

    // The solve stops once its answer is proven this close to the best; when the rounds stall before that, it answers
    // with the point of the smallest gap, which TickAnswer::gap reports.
    double gap_wanted = kTickGapWanted;

    struct Cut {  // normal . push[tick] >= least; at most one per tick
        std::int64_t tick = 0;
        std::array<double, 2> normal{};
        double least = 0.;
    };
    std::vector<Cut> cuts;
    struct Level {  // the last state is worth at least `least` to `goal`
        Goal goal;
        double least = 0.;
    };
    std::optional<Level> level;
    struct Stop {  // the tick's move runs into a wall: it ends at `plane` on that axis and carries no speed on
        std::int64_t tick = 0;
        int axis = 0;
        double plane = 0.;
        int direction = 1;  // of the move into the wall: 1 up, -1 down
        double past = 0.;   // without the wall it would have gone at least this far past the plane
        double most = kOpen;  // and at most this far
    };
    std::vector<Stop> stops;  // at most one per tick and axis
};

enum class TickVerdict { feasible, infeasible, undecided };

enum class TickLimit { position, cut, level, stop };

// One limit's share in the proof that no pushes meet the limits. A position limit is sign * position[axis][state] <=
// sign * limit; a cut or a stop is the one on tick `state`.
struct TickProofTerm {
    int axis = 0;
    std::int64_t state = 0;
    double sign = 1.;  // 1 for a high limit, -1 for a low one
    double weight = 0.;
    TickLimit limit = TickLimit::position;
};

struct TickAnswer {
    TickVerdict verdict = TickVerdict::undecided;
    std::vector<std::array<double, 2>> pushes;  // a feasible answer's
    double value = 0.;                          // the maximized value there
    double gap = 0.;                            // the best value is proven to be at most value + gap
    std::vector<TickProofTerm> proof;           // an infeasible answer's: the weighted limits no pushes can meet
    std::int64_t rounds = 0;
};

// Reads no clock, so an answer never depends on the machine's load.
TickAnswer solve_ticks(const TickProblem& problem);

// Whether a proof, of another problem over as many ticks, shows that no pushes meet this one's limits either: a cheap question
// before a solve of one much alike. Any weights that do are a proof, so a yes is sure. A no says nothing. Weights on what this
// problem doesn't have are left out, and so are those on cuts and levels.
bool proves_impossible(const TickProblem& problem, const std::vector<TickProofTerm>& proof);

}  // namespace pkc
