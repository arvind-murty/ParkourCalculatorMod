// The disk relaxation solved tick by tick: every tick's push is free inside a disk, positions have limits per tick, and
// the end of the path may have a goal. Contract: docs/reference/NUMERICAL_SOLVER.md#tick-solver
#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

namespace pkc {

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
};

enum class TickVerdict { feasible, infeasible, undecided };

// One limit's share in the proof that no pushes meet the limits: sign * position[axis][state] <= sign * limit.
struct TickProofTerm {
    int axis = 0;
    std::int64_t state = 0;
    double sign = 1.;  // 1 for a high limit, -1 for a low one
    double weight = 0.;
};

struct TickAnswer {
    TickVerdict verdict = TickVerdict::undecided;
    std::vector<std::array<double, 2>> pushes;  // a feasible answer's
    double value = 0.;                          // the goal's value there
    double gap = 0.;                            // the best value is proven to be at most value + gap
    std::vector<TickProofTerm> proof;           // an infeasible answer's: the weighted limits no pushes can meet
    std::int64_t rounds = 0;
};

inline constexpr double kTickLimitTolerance = 1e-9;  // a feasible answer breaks no limit or disk by more
// The solve stops once its answer is proven this close to the best; when the rounds stall before that, it answers with
// the point of the smallest gap, which `gap` reports.
inline constexpr double kTickGapWanted = 1e-6;

// Reads no clock, so an answer never depends on the machine's load.
TickAnswer solve_ticks(const TickProblem& problem);

}  // namespace pkc
