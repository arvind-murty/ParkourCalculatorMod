#include "pkc/numerics/tick_solver.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

#include <gtest/gtest.h>

#include "angles.hpp"
#include "pkc/numerics/disk.hpp"
#include "support/random.hpp"

namespace pkc {
namespace {

constexpr double kOpen = TickProblem::kOpen;
constexpr double kRounding = 1e-12;

using test::Random;

TickProblem open_problem(std::size_t ticks, double radius, double friction = .546) {
    TickProblem p;
    p.radius.assign(ticks, radius);
    p.friction.assign(ticks, friction);
    for (int axis = 0; axis < 2; ++axis) p.low[axis].assign(ticks + 1, -kOpen), p.high[axis].assign(ticks + 1, kOpen);
    return p;
}

struct Path {
    std::array<std::vector<double>, 2> position;
    std::array<double, 2> velocity;  // at the end
};

Path replay(const TickProblem& p, const std::vector<std::array<double, 2>>& pushes) {
    Path out;
    for (int axis = 0; axis < 2; ++axis) {
        double at = 0., v = p.velocity[axis];
        out.position[axis] = {at};
        for (std::size_t t = 0; t < p.radius.size(); ++t) {
            const double move = v + pushes[t][axis];
            at += move;
            v = p.friction[t] * move;
            out.position[axis].push_back(at);
        }
        out.velocity[axis] = v;
    }
    return out;
}

double goal_value(const TickProblem& p, const Path& path) {
    double out = 0.;
    for (int axis = 0; axis < 2; ++axis)
        out += p.goal->aim[axis] * (path.position[axis].back() + p.goal->coast * path.velocity[axis]);
    return out;
}

// The pushes stay inside their disks and the replayed path inside its limits, and the value is the path's.
void expect_answer_holds(const TickProblem& p, const TickAnswer& answer) {
    ASSERT_EQ(p.radius.size(), answer.pushes.size());
    const double most = kTickLimitTolerance + kRounding;
    for (std::size_t t = 0; t < p.radius.size(); ++t)
        ASSERT_LE(std::hypot(answer.pushes[t][0], answer.pushes[t][1]), p.radius[t] + most) << "tick " << t;
    const Path path = replay(p, answer.pushes);
    for (int axis = 0; axis < 2; ++axis)
        for (std::size_t s = 0; s <= p.radius.size(); ++s) {
            ASSERT_LE(path.position[axis][s], p.high[axis][s] + most) << "axis " << axis << " state " << s;
            ASSERT_GE(path.position[axis][s], p.low[axis][s] - most) << "axis " << axis << " state " << s;
        }
    if (p.goal) ASSERT_NEAR(goal_value(p, path), answer.value, 1e-10);
}

// The weighted limits cannot all hold: the least their weighted sum of positions can be, over all pushes inside the
// disks, is above what they allow.
void expect_proof_holds(const TickProblem& p, const TickAnswer& answer) {
    ASSERT_FALSE(answer.proof.empty());
    const int ticks = static_cast<int>(p.radius.size());
    double allowed = 0., least = 0.;
    std::array<std::vector<double>, 2> weights;  // of each state's position
    for (std::vector<double>& w : weights) w.assign(ticks + 1, 0.);
    for (const TickProofTerm& term : answer.proof) {
        ASSERT_GT(term.weight, 0.);
        const double limit = (term.sign > 0 ? p.high : p.low)[term.axis][term.state];
        ASSERT_TRUE(std::isfinite(limit));
        allowed += term.weight * term.sign * limit;
        weights[term.axis][term.state] += term.weight * term.sign;
    }
    const Path unpushed = replay(p, std::vector<std::array<double, 2>>(ticks));
    std::vector<std::array<double, 2>> pull(ticks);  // the weighted sum's change per unit of each tick's push
    for (int axis = 0; axis < 2; ++axis)
        for (int s = 0; s <= ticks; ++s) {
            if (weights[axis][s] == 0.) continue;
            least += weights[axis][s] * unpushed.position[axis][s];
            double reach = 1.;  // position at s per unit of push at t, from the last tick back
            for (int t = s - 1; t >= 0; --t) {
                pull[t][axis] += weights[axis][s] * reach;
                if (t > 0) reach = 1. + p.friction[t - 1] * reach;
            }
        }
    for (int t = 0; t < ticks; ++t) least -= p.radius[t] * std::hypot(pull[t][0], pull[t][1]);
    EXPECT_GT(least, allowed);
}

void expect_holds(const TickProblem& p, const TickAnswer& answer) {
    if (answer.verdict == TickVerdict::feasible) expect_answer_holds(p, answer);
    if (answer.verdict == TickVerdict::infeasible) expect_proof_holds(p, answer);
}

// Limits around a random path the pushes can make: some open, some wide, some narrow, some a single value. Then, for
// most problems, the last position's limit moves to about as far as it can go, just short of it or just past it.
TickProblem random_problem(Random& random) {
    const int ticks = 1 + random.randbelow(100);
    TickProblem p = open_problem(ticks, 0.);
    std::vector<std::array<double, 2>> pushes;
    double heading = random.uniform(-M_PI, M_PI);
    for (int t = 0; t < ticks; ++t) {
        p.radius[t] = (random.randbelow(8) == 0 ? .3274 : random.randbelow(3) == 0 ? .13 : .026) + kDiskAllowance;
        p.friction[t] = random.randbelow(3) == 0 ? .546 : .91;
        heading += random.uniform(-.3, .3);
        const double size = p.radius[t] * random.uniform(.3, 1.);
        pushes.push_back({size * std::cos(heading), size * std::sin(heading)});
    }
    p.velocity = {random.uniform(-.2, .2), random.uniform(-.2, .2)};
    const Path path = replay(p, pushes);
    const bool fixed = random.randbelow(4) == 0;  // whether some limits fix a position
    for (int axis = 0; axis < 2; ++axis)
        for (int s = 1; s <= ticks; ++s) {
            const int kind = random.randbelow(12);
            if (kind > 5) continue;
            const double at = path.position[axis][s], room = kind < 3 ? random.uniform(0., 2.) : random.uniform(0., .05);
            if (kind != 1) p.low[axis][s] = at - room;
            if (kind != 2) p.high[axis][s] = at + random.uniform(0., room);
            if (kind == 5 && fixed) p.low[axis][s] = p.high[axis][s] = at;
        }
    const double angle = random.uniform(-M_PI, M_PI);
    p.goal = TickProblem::Goal{{-std::sin(angle), std::cos(angle)}, random.randbelow(4) == 0 ? 0. : 1.};
    if (random.randbelow(4) != 0) {
        const int axis = random.randbelow(2);
        TickProblem reach = p;
        reach.goal = TickProblem::Goal{{axis == 0 ? 1. : 0., axis == 0 ? 0. : 1.}, 0.};
        const TickAnswer farthest = solve_ticks(reach);
        if (farthest.verdict == TickVerdict::feasible) {
            const double past = std::pow(10., random.uniform(-8., -1.)) * (random.randbelow(2) == 0 ? 1. : -1.);
            p.low[axis][ticks] = farthest.value + past;
            p.high[axis][ticks] = std::max(p.high[axis][ticks], p.low[axis][ticks]);
        }
    }
    return p;
}

// Clarabel's verdict and value on `p`, every limit moved out by `by` (in when negative).
struct Reference {
    bool feasible;
    double value;
};
Reference clarabel(const TickProblem& p, double by) {
    DiskSpec spec;
    spec.ticks = static_cast<std::int64_t>(p.radius.size());
    spec.velocity = p.velocity;
    spec.friction = p.friction;
    for (double radius : p.radius) spec.magnitude.push_back(radius - kDiskAllowance + by);
    for (int axis = 0; axis < 2; ++axis)
        for (std::int64_t s = 1; s <= spec.ticks; ++s) {
            const ConstraintMode mode = axis == 0 ? ConstraintMode::x : ConstraintMode::z;
            const double low = p.low[axis][s], high = p.high[axis][s];
            if (low > -kOpen)
                spec.rows.emplace_back(mode, s, std::nullopt, RowOperation::plus, Comparison::greater_equal, low - by);
            if (high < kOpen)
                spec.rows.emplace_back(mode, s, std::nullopt, RowOperation::plus, Comparison::less_equal, high + by);
        }
    DiskObjective goal;
    goal.tick = spec.ticks;
    goal.axis = Axis::x;
    goal.sense = ObjectiveSense::maximize;
    goal.custom_yaw = degrees(std::atan2(-p.goal->aim[0], p.goal->aim[1]));
    goal.type = NumericalObjectiveKind::coast;
    goal.coast = p.goal->coast;
    spec.objective = goal;
    const DiskDecision decided = disk_decide(spec, INFINITY, DiskLimits{}).first;
    return {decided.outcome == DiskOutcome::feasible, decided.objective.value_or(0.)};
}

TEST(TickSolverTests, AFreeTickPushesFullyTowardTheGoal) {
    TickProblem p = open_problem(1, .1);
    p.velocity = {.2, -.1};
    p.goal = TickProblem::Goal{{.6, .8}, 1.};
    const TickAnswer answer = solve_ticks(p);
    ASSERT_EQ(TickVerdict::feasible, answer.verdict);
    EXPECT_NEAR(.06, answer.pushes[0][0], 1e-4);
    EXPECT_NEAR(.08, answer.pushes[0][1], 1e-4);
    EXPECT_NEAR(1.546 * (.6 * .2 - .8 * .1 + .1), answer.value, 1e-6);
    expect_answer_holds(p, answer);
}

TEST(TickSolverTests, APinnedAxisLeavesTheRestOfThePushToTheOther) {
    TickProblem p = open_problem(1, .5);
    p.low[0][1] = p.high[0][1] = .3;
    p.goal = TickProblem::Goal{{0., 1.}, 0.};
    const TickAnswer answer = solve_ticks(p);
    ASSERT_EQ(TickVerdict::feasible, answer.verdict);
    EXPECT_NEAR(.4, answer.value, 1e-6);
    expect_answer_holds(p, answer);
}

TEST(TickSolverTests, WithoutPushesThePathIsTheOnlyAnswer) {
    TickProblem p = open_problem(3, 0.);
    p.velocity = {.1, 0.};
    p.high[0][3] = .1 * (1. + .546 + .546 * .546) + 1e-6;
    EXPECT_EQ(TickVerdict::feasible, solve_ticks(p).verdict);
    p.high[0][3] -= 1e-3;
    const TickAnswer refused = solve_ticks(p);
    ASSERT_EQ(TickVerdict::infeasible, refused.verdict);
    expect_proof_holds(p, refused);
}

TEST(TickSolverTests, NoLimitsAndNoGoalIsFeasible) {
    const TickProblem p = open_problem(5, .1);
    const TickAnswer answer = solve_ticks(p);
    ASSERT_EQ(TickVerdict::feasible, answer.verdict);
    expect_answer_holds(p, answer);
}

TEST(TickSolverTests, AStartOutsideItsLimitsAndLimitsThatCrossAreInfeasible) {
    TickProblem start = open_problem(2, .1);
    start.low[1][0] = .01;
    TickProblem crossed = open_problem(2, .1);
    crossed.low[0][2] = .02, crossed.high[0][2] = .01;
    for (const TickProblem& p : {start, crossed}) {
        const TickAnswer answer = solve_ticks(p);
        ASSERT_EQ(TickVerdict::infeasible, answer.verdict);
        expect_proof_holds(p, answer);
    }
}

// A yes is checked by replaying its pushes and a no by its proof, so neither relies on another solver.
TEST(TickSolverTests, RandomAnswersHoldAndTheGoalDoesNotChangeTheVerdict) {
    Random random(20261224);
    int feasible = 0, infeasible = 0, undecided = 0, undecided_without = 0;
    for (int i = 0; i < 4000; ++i) {
        SCOPED_TRACE(i);
        TickProblem p = random_problem(random);
        const TickAnswer best = solve_ticks(p);
        ASSERT_NO_FATAL_FAILURE(expect_holds(p, best));
        p.goal.reset();
        const TickAnswer any = solve_ticks(p);
        ASSERT_NO_FATAL_FAILURE(expect_holds(p, any));
        if (best.verdict != TickVerdict::undecided && any.verdict != TickVerdict::undecided)
            EXPECT_EQ(best.verdict, any.verdict);
        undecided_without += any.verdict == TickVerdict::undecided;
        undecided += best.verdict == TickVerdict::undecided;
        feasible += best.verdict == TickVerdict::feasible;
        infeasible += best.verdict == TickVerdict::infeasible;
    }
    EXPECT_GT(feasible, 2000);
    EXPECT_GT(infeasible, 800);
    EXPECT_LT(undecided, 80);  // the next test says which
    EXPECT_LT(undecided_without, 8);
}

// A radius of almost nothing (a tick's magnitude may be zero, and every radius has kDiskAllowance on top).
TEST(TickSolverTests, TicksThatBarelyPushAreDecided) {
    for (const double radius : {0., kDiskAllowance}) {
        TickProblem p = open_problem(4, .1);
        p.radius[0] = p.radius[2] = radius;
        p.velocity = {.1, 0.};
        p.low[0][4] = p.high[0][4] = .1;
        p.low[1][2] = .09;
        const TickAnswer answer = solve_ticks(p);
        ASSERT_EQ(TickVerdict::feasible, answer.verdict);
        expect_answer_holds(p, answer);
        p.low[1][2] = .11;
        const TickAnswer refused = solve_ticks(p);
        ASSERT_EQ(TickVerdict::infeasible, refused.verdict);
        expect_proof_holds(p, refused);
    }
}

// Clarabel answers within its own tolerance, so it brackets each problem: solved with every limit and disk a little
// tighter, and a little looser. Counting an undecided answer as infeasible is safe because of this test: a problem with
// even the tighter limits' room is always decided.
TEST(TickSolverTests, RandomAnswersLieBetweenClarabelsOnTighterAndLooserLimits) {
    constexpr double kMoved = 1e-7;
    Random random(7);
    int decided = 0;
    for (int i = 0; i < 2000; ++i) {
        SCOPED_TRACE(i);
        const TickProblem p = random_problem(random);
        const TickAnswer answer = solve_ticks(p);
        TickProblem without_goal = p;
        without_goal.goal.reset();
        const TickVerdict any = solve_ticks(without_goal).verdict;
        const Reference tighter = clarabel(p, -kMoved), looser = clarabel(p, kMoved);
        if (tighter.feasible) {
            EXPECT_EQ(TickVerdict::feasible, answer.verdict);
            EXPECT_EQ(TickVerdict::feasible, any);
        }
        if (!looser.feasible) {
            EXPECT_EQ(TickVerdict::infeasible, answer.verdict);
            EXPECT_EQ(TickVerdict::infeasible, any);
        }
        decided += tighter.feasible || !looser.feasible;
        if (tighter.feasible && looser.feasible && answer.verdict == TickVerdict::feasible) {
            EXPECT_GE(answer.value, tighter.value - std::max(answer.gap, kTickGapWanted));
            EXPECT_LE(answer.value, looser.value + kTickGapWanted);
        }
    }
    EXPECT_GT(decided, 1200);
}

}  // namespace
}  // namespace pkc
