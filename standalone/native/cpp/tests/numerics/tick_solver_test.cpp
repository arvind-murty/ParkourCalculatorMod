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
#include "schema.hpp"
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
    std::array<std::vector<double>, 2> reached;  // where each tick would have ended without its stop
    std::array<double, 2> velocity;              // at the end
};

const TickProblem::Stop* stop_at(const TickProblem& p, int axis, int tick) {
    const auto stop = std::find_if(p.stops.begin(), p.stops.end(), [&](const auto& s) { return s.axis == axis && s.tick == tick; });
    return stop == p.stops.end() ? nullptr : &*stop;
}

Path replay(const TickProblem& p, const std::vector<std::array<double, 2>>& pushes) {
    Path out;
    for (int axis = 0; axis < 2; ++axis) {
        double at = 0., v = p.velocity[axis];
        out.position[axis] = {at};
        for (std::size_t t = 0; t < p.radius.size(); ++t) {
            const double move = v + pushes[t][axis];
            at += move;
            v = p.friction[t] * move;
            out.reached[axis].push_back(at);
            if (const TickProblem::Stop* stop = stop_at(p, axis, static_cast<int>(t))) at = stop->plane, v = 0.;
            out.position[axis].push_back(at);
        }
        out.velocity[axis] = v;
    }
    return out;
}

double goal_value(const TickProblem::Goal& goal, const Path& path) {
    double out = 0.;
    for (int axis = 0; axis < 2; ++axis)
        out += goal.aim[axis] * (path.position[axis].back() + goal.coast * path.velocity[axis]);
    return out;
}

// What the solve maximizes, at `pushes`.
double value_of(const TickProblem& p, const std::vector<std::array<double, 2>>& pushes) {
    double out = p.goal ? goal_value(*p.goal, replay(p, pushes)) : 0.;
    for (std::size_t t = 0; t < p.pull.size(); ++t) out += p.pull[t][0] * pushes[t][0] + p.pull[t][1] * pushes[t][1];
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
    for (const TickProblem::Cut& cut : p.cuts)
        ASSERT_GE(cut.normal[0] * answer.pushes[cut.tick][0] + cut.normal[1] * answer.pushes[cut.tick][1],
                  cut.least - most);
    for (const TickProblem::Stop& stop : p.stops) {
        const double past = stop.direction * (path.reached[stop.axis][stop.tick] - stop.plane);
        ASSERT_GE(past, stop.past - most) << "stop at tick " << stop.tick;
        ASSERT_LE(past, stop.most + most) << "stop at tick " << stop.tick;
    }
    if (p.level) ASSERT_GE(goal_value(p.level->goal, path), p.level->least - most);
    if (p.goal) ASSERT_NEAR(value_of(p, answer.pushes), answer.value, 1e-10);
}

// The weighted limits cannot all hold: the least their weighted sum can be, over all pushes inside the disks, is above
// what they allow.
void expect_proof_holds(const TickProblem& p, const TickAnswer& answer) {
    ASSERT_FALSE(answer.proof.empty());
    const int ticks = static_cast<int>(p.radius.size());
    const Path unpushed = replay(p, std::vector<std::array<double, 2>>(ticks));
    double allowed = 0., least = 0.;
    std::array<std::vector<double>, 2> weights;  // of each state's position
    for (std::vector<double>& w : weights) w.assign(ticks + 1, 0.);
    std::vector<std::array<double, 2>> pull(ticks);  // the weighted sum's change per unit of each tick's push
    // A weight on where tick `last` ends, from there back to the stop before it. With `reaches` it is on where the tick's own
    // stop kept it from getting.
    const auto put = [&](int axis, int last, double weight, bool reaches) {
        double reach = 1.;  // the position per unit of push at t
        for (int t = last; t >= 0 && (!stop_at(p, axis, t) || (reaches && t == last)); --t) {
            pull[t][axis] += weight * reach;
            if (t > 0) reach = 1. + p.friction[t - 1] * reach;
        }
    };
    for (const TickProofTerm& term : answer.proof) {
        ASSERT_GT(term.weight, 0.);
        switch (term.limit) {
        case TickLimit::position: {
            const double limit = (term.sign > 0 ? p.high : p.low)[term.axis][term.state];
            ASSERT_TRUE(std::isfinite(limit));
            allowed += term.weight * term.sign * limit;
            weights[term.axis][term.state] += term.weight * term.sign;
            break;
        }
        case TickLimit::cut: {
            const auto cut = std::find_if(p.cuts.begin(), p.cuts.end(), [&](const auto& c) { return c.tick == term.state; });
            ASSERT_NE(p.cuts.end(), cut);
            allowed -= term.weight * cut->least;
            for (int axis = 0; axis < 2; ++axis) pull[cut->tick][axis] -= term.weight * cut->normal[axis];
            break;
        }
        case TickLimit::stop: {
            const TickProblem::Stop* stop = stop_at(p, term.axis, static_cast<int>(term.state));
            ASSERT_TRUE(stop);
            const double past = term.sign * stop->direction < 0 ? stop->past : stop->most;  // its least or its most
            ASSERT_TRUE(std::isfinite(past));
            allowed += term.weight * term.sign * (stop->plane + stop->direction * past);
            least += term.weight * term.sign * unpushed.reached[term.axis][term.state];
            put(term.axis, static_cast<int>(term.state), term.weight * term.sign, true);
            break;
        }
        case TickLimit::level:
            ASSERT_TRUE(p.level);
            allowed -= term.weight * p.level->least;
            for (int axis = 0; axis < 2; ++axis) {
                const double weight = term.weight * p.level->goal.aim[axis], coast = p.level->goal.coast;
                weights[axis][ticks] -= weight;
                least -= weight * coast * unpushed.velocity[axis];
                double kept = coast;  // the end velocity's share per unit of push at t, from the last tick back
                for (int t = ticks - 1; t >= 0 && !stop_at(p, axis, t); --t) {
                    kept *= p.friction[t];
                    pull[t][axis] -= weight * kept;
                }
            }
        }
    }
    for (int axis = 0; axis < 2; ++axis)
        for (int s = 0; s <= ticks; ++s) {
            if (weights[axis][s] == 0.) continue;
            least += weights[axis][s] * unpushed.position[axis][s];
            put(axis, s - 1, weights[axis][s], false);
        }
    for (int t = 0; t < ticks; ++t) least -= p.radius[t] * std::hypot(pull[t][0], pull[t][1]);
    EXPECT_GT(least, allowed);
}

void expect_holds(const TickProblem& p, const TickAnswer& answer) {
    if (answer.verdict == TickVerdict::feasible) expect_answer_holds(p, answer);
    if (answer.verdict == TickVerdict::infeasible) expect_proof_holds(p, answer);
}

// Limits around a random path the pushes can make: some open, some wide, some narrow, some a single value. Then, for
// most problems, the last position's limit moves to about as far as it can go, just short of it or just past it. `walls`:
// one to three stops too, each where the path moves on its axis.
TickProblem random_problem(Random& random, bool walls = false) {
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
    for (int left = walls ? 1 + static_cast<int>(random.randbelow(3)) : 0; left > 0; --left) {
        const int tick = static_cast<int>(random.randbelow(ticks)), axis = static_cast<int>(random.randbelow(2));
        const Path now = replay(p, pushes);
        const double from = now.position[axis][tick], to = now.position[axis][tick + 1];
        if (stop_at(p, axis, tick) || std::abs(to - from) < 1e-2) continue;
        const double plane = from + (to - from) * random.uniform(.05, .9), past = std::abs(to - plane);
        p.stops.push_back({tick, axis, plane, to > from ? 1 : -1, kSolverMargin});
        if (random.randbelow(2)) p.stops.back().most = past + random.uniform(0., .02);  // and no farther, at times only just
    }
    const Path path = replay(p, pushes);
    const bool fixed =random.randbelow(4) == 0;  // whether some limits fix a position
    for (int axis = 0; axis < 2; ++axis)
        for (int s = 1; s <= ticks; ++s) {
            const int kind = random.randbelow(12);
            if (kind > 5) continue;
            const double at = path.position[axis][s], room = kind < 3 ? random.uniform(0., 2.) : random.uniform(0., .05);
            if (kind != 1) p.low[axis][s] = at - room;
            if (kind != 2) p.high[axis][s] = at + random.uniform(0., room);
            if (kind == 5 && fixed) p.low[axis][s] = p.high[axis][s] = at;
        }
    for (const TickProblem::Stop& stop : p.stops) {  // the tick starts in front of its wall
        double &low = p.low[stop.axis][stop.tick], &high = p.high[stop.axis][stop.tick];
        if (stop.direction > 0) high = std::min(high, stop.plane);
        else low = std::max(low, stop.plane);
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

// `p` with a direction limit on up to 3 ticks and, on every other problem, a level about as high as the goal can reach.
TickProblem with_cuts_and_level(TickProblem p, Random& random) {
    const int ticks = static_cast<int>(p.radius.size());
    for (int c = random.randbelow(4); c > 0; --c) {
        const double angle = random.uniform(-M_PI, M_PI);
        const int tick = random.randbelow(ticks);
        if (std::any_of(p.cuts.begin(), p.cuts.end(), [&](const auto& cut) { return cut.tick == tick; })) continue;
        p.cuts.push_back({tick, {std::cos(angle), std::sin(angle)}, p.radius[tick] * random.uniform(-.2, .9)});
    }
    if (random.randbelow(2) == 0) return p;
    const TickAnswer best = solve_ticks(p);
    const double off = std::pow(10., random.uniform(-7., -1.)) * (random.randbelow(3) == 0 ? 1. : -1.);
    if (best.verdict == TickVerdict::feasible) p.level = TickProblem::Level{*p.goal, best.value + off};
    return p;
}

// Whether the pushes really meet every limit of `p`. Clarabel's `AlmostSolved` points may not.
bool keeps(const TickProblem& p, const std::vector<std::array<double, 2>>& pushes) {
    const Path path = replay(p, pushes);
    for (std::size_t t = 0; t < p.radius.size(); ++t)
        if (std::hypot(pushes[t][0], pushes[t][1]) > p.radius[t]) return false;
    for (int axis = 0; axis < 2; ++axis)
        for (std::size_t s = 1; s <= p.radius.size(); ++s)
            if (path.position[axis][s] > p.high[axis][s] || path.position[axis][s] < p.low[axis][s]) return false;
    for (const TickProblem::Stop& stop : p.stops)
        if (const double past = stop.direction * (path.reached[stop.axis][stop.tick] - stop.plane); past < stop.past || past > stop.most) return false;
    for (const TickProblem::Cut& cut : p.cuts)
        if (cut.normal[0] * pushes[cut.tick][0] + cut.normal[1] * pushes[cut.tick][1] < cut.least) return false;
    return !p.level || goal_value(p.level->goal, path) >= p.level->least;
}

DiskObjective disk_objective(const TickProblem::Goal& goal, std::int64_t ticks) {
    DiskObjective out;
    out.tick = ticks;
    out.axis = Axis::x;
    out.sense = ObjectiveSense::maximize;
    out.custom_yaw = degrees(std::atan2(-goal.aim[0], goal.aim[1]));
    out.type = NumericalObjectiveKind::coast;
    out.coast = goal.coast;
    return out;
}

// Clarabel's verdict and value on `p`, every limit moved out by `by`; moved in (negative), a yes must also keep `p`.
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
    for (const TickProblem::Stop& stop : p.stops) {
        spec.contacts.push_back({stop.tick + 1, stop.axis, stop.plane, double(stop.direction)});
        if (stop.most < kOpen) spec.contacts.back().most = stop.most + by;
    }
    spec.objective = disk_objective(*p.goal, spec.ticks);
    std::vector<DiskCut> cuts;
    for (const TickProblem::Cut& cut : p.cuts) cuts.push_back({cut.tick, cut.normal[0], cut.normal[1], cut.least - by});
    std::optional<DiskLevel> level;
    if (p.level) level = DiskLevel{disk_objective(p.level->goal, spec.ticks), p.level->least - by};
    DiskProblem built(spec, INFINITY, 500, cuts, level);
    if (!p.pull.empty()) {
        std::vector<double> cost = built.cost();  // of a goal of length 1
        for (double& c : cost) c *= std::hypot(p.goal->aim[0], p.goal->aim[1]);
        for (std::size_t t = 0; t < p.pull.size(); ++t)
            for (int k = 0; k < 2; ++k) cost[built.columns()[t][k]] -= p.pull[t][k];
        built.update_q(cost);
    }
    const DiskDecision decided = built.run();
    if (decided.outcome != DiskOutcome::feasible) return {false, 0.};
    return {by > 0. || keeps(p, *decided.controls), value_of(p, *decided.controls)};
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
    EXPECT_GT(decided, 1000);  // enough problems with a clear verdict; 1149 to 1198 over six seeds
}

// The same with what the post-alarm pipeline adds: direction limits, a level, and a pull on every push.
TEST(TickSolverTests, RandomAnswersWithCutsALevelAndPullsHoldAndLieBetweenClarabels) {
    constexpr double kMoved = 1e-7;
    Random random(99);
    int feasible = 0, infeasible = 0, undecided = 0, compared = 0;
    for (int i = 0; i < 1000; ++i) {
        SCOPED_TRACE(i);
        const TickProblem p = with_cuts_and_level(random_problem(random), random);
        TickProblem without_goal = p, pulled = p;
        without_goal.goal.reset();
        for (double& aim : pulled.goal->aim) aim *= .3;
        for (const double radius : p.radius) {
            const double angle = random.uniform(-M_PI, M_PI);
            pulled.pull.push_back({radius * std::cos(angle), radius * std::sin(angle)});
        }
        const Reference tighter = clarabel(pulled, -kMoved), looser = clarabel(pulled, kMoved);
        for (const TickProblem& q : {without_goal, p, pulled}) {
            const TickAnswer answer = solve_ticks(q);
            ASSERT_NO_FATAL_FAILURE(expect_holds(q, answer));
            if (tighter.feasible) EXPECT_EQ(TickVerdict::feasible, answer.verdict);
            if (!looser.feasible) EXPECT_EQ(TickVerdict::infeasible, answer.verdict);
            feasible += answer.verdict == TickVerdict::feasible;
            infeasible += answer.verdict == TickVerdict::infeasible;
            undecided += answer.verdict == TickVerdict::undecided;
            if (q.pull.empty() || !tighter.feasible || answer.verdict != TickVerdict::feasible) continue;
            ++compared;
            EXPECT_GE(answer.value, tighter.value - std::max(answer.gap, kTickGapWanted));
            EXPECT_LE(answer.value, looser.value + kTickGapWanted);
        }
    }
    EXPECT_GT(feasible, 1500);
    EXPECT_GT(infeasible, 1000);
    EXPECT_LT(undecided, 60);
    EXPECT_GT(compared, 250);
}

TEST(TickSolverTests, AStopEndsTheTickOnTheWallAtRest) {
    TickProblem p = open_problem(2, .1, .5);
    p.velocity = {.2, .2};
    p.stops.push_back({0, 0, .15, 1, kSolverMargin});
    p.high[0][0] = .15;
    p.goal = TickProblem::Goal{{-1., 0.}, 0.};
    const TickAnswer answer = solve_ticks(p);
    ASSERT_EQ(TickVerdict::feasible, answer.verdict);
    EXPECT_NEAR(-.05, answer.value, 1e-6);  // a push of .1 back from the wall at .15, with nothing left of the speed into it
    expect_answer_holds(p, answer);
    p.stops[0].plane = p.high[0][0] = .3 - kSolverMargin / 2;  // the hardest push gets less than the margin past it
    const TickAnswer refused = solve_ticks(p);
    ASSERT_EQ(TickVerdict::infeasible, refused.verdict);
    expect_proof_holds(p, refused);
    // The softest push still goes .1 into the wall, .05 past the plane.
    p.stops[0].plane = p.high[0][0] = .05, p.stops[0].most = .06;
    const TickAnswer held = solve_ticks(p);
    ASSERT_EQ(TickVerdict::feasible, held.verdict);
    expect_answer_holds(p, held);
    p.stops[0].most = .04;
    const TickAnswer too_far = solve_ticks(p);
    ASSERT_EQ(TickVerdict::infeasible, too_far.verdict);
    expect_proof_holds(p, too_far);
    EXPECT_TRUE(proves_impossible(p, too_far.proof));
}

TEST(TickSolverTests, RandomAnswersWithStopsHoldAndLieBetweenClarabels) {
    constexpr double kMoved = 1e-6;
    Random random(20261230);
    int feasible = 0, infeasible = 0, undecided = 0, stops = 0;
    for (int i = 0; i < 1000; ++i) {
        SCOPED_TRACE(i);
        const TickProblem p = random_problem(random, true);
        stops += static_cast<int>(p.stops.size());
        TickProblem without_goal = p;
        without_goal.goal.reset();
        const Reference tighter = clarabel(p, -kMoved), looser = clarabel(p, kMoved);
        for (const TickProblem& q : {p, without_goal}) {
            const TickAnswer answer = solve_ticks(q);
            ASSERT_NO_FATAL_FAILURE(expect_holds(q, answer));
            if (tighter.feasible) EXPECT_EQ(TickVerdict::feasible, answer.verdict);
            if (!looser.feasible) EXPECT_EQ(TickVerdict::infeasible, answer.verdict);
            feasible += answer.verdict == TickVerdict::feasible;
            infeasible += answer.verdict == TickVerdict::infeasible;
            undecided += answer.verdict == TickVerdict::undecided;
            if (!q.goal || !tighter.feasible || !looser.feasible || answer.verdict != TickVerdict::feasible) continue;
            EXPECT_GE(answer.value, tighter.value - std::max(answer.gap, kTickGapWanted));
            EXPECT_LE(answer.value, looser.value + kTickGapWanted);
        }
    }
    EXPECT_GT(stops, 1000);
    EXPECT_GT(feasible, 900);
    EXPECT_GT(infeasible, 300);
    EXPECT_LT(undecided, 40);
}

TEST(TickSolverTests, AProofHoldsForOtherProblemsOnlyWhereTheyAreImpossible) {
    // Each problem's proof asked about the problem itself and ones much like it: every limit moved a bit, a stop on another tick or
    // gone.
    Random random(20261231);
    int own = 0, own_yes = 0, yes = 0, no = 0, missed = 0;
    for (int i = 0; i < 3000; ++i) {
        SCOPED_TRACE(i);
        TickProblem p = random_problem(random, i % 2 == 0);
        p.goal.reset();
        const TickAnswer answer = solve_ticks(p);
        if (answer.verdict != TickVerdict::infeasible) continue;
        ++own, own_yes += proves_impossible(p, answer.proof);
        for (int k = 0; k < 4; ++k) {
            TickProblem other = p;
            const double by = std::pow(10., random.uniform(-6., -1.));
            for (int axis = 0; axis < 2; ++axis)
                for (std::size_t s = 1; s <= p.radius.size(); ++s) {
                    other.low[axis][s] -= random.uniform(-.2, 1.) * by;
                    other.high[axis][s] += random.uniform(-.2, 1.) * by;
                }
            if (!other.stops.empty() && k % 2) {
                TickProblem::Stop& stop = other.stops.back();
                if (k == 1) other.stops.pop_back();
                else if (stop.tick + 1 < static_cast<std::int64_t>(p.radius.size()) && !stop_at(p, stop.axis, static_cast<int>(stop.tick) + 1)) ++stop.tick;
            }
            const TickVerdict verdict = solve_ticks(other).verdict;
            if (proves_impossible(other, answer.proof)) {
                EXPECT_NE(TickVerdict::feasible, verdict);
                ++yes;
            } else {
                ++(verdict == TickVerdict::infeasible ? missed : no);
            }
        }
    }
    EXPECT_GT(own, 300);
    EXPECT_GT(own_yes, own * 99 / 100);  // but for what is impossible by less than the rounding of longer sums
    EXPECT_GT(yes, 300);
    EXPECT_GT(no, 300);
    EXPECT_GT(yes, missed);
}

}  // namespace
}  // namespace pkc
