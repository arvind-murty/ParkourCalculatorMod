#include "pkc/numerics/full_strength_proof.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/numerics/disk.hpp"
#include "pkc/numerics/tick_solver.hpp"
#include "support/random.hpp"

namespace pkc {
namespace {

using Verdict = FullStrengthVerdict;

// From rest at the origin, each tick's full push as given.
Problem free_problem(const std::vector<double>& magnitude) {
    Problem p;
    p.ticks = static_cast<std::int64_t>(magnitude.size());
    p.magnitude = magnitude;
    p.friction.assign(magnitude.size(), .91);
    p.base.assign(magnitude.size(), 0.);
    p.yaw.assign(magnitude.size(), 0.);
    p.objective.axis = Axis::x;
    p.objective.sense = ObjectiveSense::maximize;
    p.objective.tick = p.ticks;
    return p;
}

void limit(Problem& p, ConstraintMode mode, std::int64_t state, Comparison cmp, double rhs) {
    ConstraintRow row;
    row.mode = mode;
    row.t1 = state;
    row.cmp = cmp;
    row.rhs = rhs;
    p.walls.push_back(row);
}

// A full first push of 1 that goes .5 along Z goes .866 along X, either way. X has to end up between `low` and `high`.
Problem half_sideways(double low, double high, std::vector<double> magnitude = {1., 1.}) {
    Problem p = free_problem(magnitude);
    limit(p, ConstraintMode::z, 1, Comparison::equal, .5);
    limit(p, ConstraintMode::x, 1, Comparison::greater_equal, low);
    limit(p, ConstraintMode::x, 1, Comparison::less_equal, high);
    return p;
}

FullStrengthProof prove(const Problem& p, std::int64_t most_parts = kFullStrengthParts) {
    return prove_full_strength(p, [] {}, most_parts);
}

bool relaxed_feasible(const Problem& p) {
    return solve_ticks(tick_problem(disk_spec(p, {}, nullptr, true).value())).verdict == TickVerdict::feasible;
}

TEST(FullStrengthProofTests, TicksOfSomeMovesAreProvenLikeAWholeRoute) {
    // The same problems as bare ticks. One that needs no full push may stay short, as those in front of a list may.
    const auto ticks_of = [](const Problem& p) { return tick_problem(disk_spec(p, {}, nullptr, true).value()); };
    const TickProblem only_shorter = ticks_of(half_sideways(.7, .8));
    const FullStrengthPushes none = prove_full_strength(only_shorter, {1., 1.}, [] {});
    EXPECT_EQ(Verdict::impossible, none.verdict);
    EXPECT_FALSE(none.short_ticks.empty());
    TickProblem out_of_reach = only_shorter;
    out_of_reach.low[0].back() = 3.;  // two pushes of 1 don't get there
    out_of_reach.high[0].back() = 4.;
    const FullStrengthPushes never = prove_full_strength(out_of_reach, {1., 1.}, [] {});
    EXPECT_EQ(Verdict::impossible, never.verdict);
    EXPECT_TRUE(never.short_ticks.empty());  // no weaker push would help
    const FullStrengthPushes free = prove_full_strength(only_shorter, {0., 1.}, [] {});
    ASSERT_EQ(Verdict::possible, free.verdict);
    EXPECT_TRUE(free.short_ticks.empty());
    EXPECT_LT(std::hypot(free.pushes[0][0], free.pushes[0][1]), .98);
    EXPECT_GT(std::hypot(free.pushes[1][0], free.pushes[1][1]), 1. - 1e-5);
    EXPECT_EQ(Verdict::possible, prove_full_strength(ticks_of(half_sideways(.8, .9)), {1., 1.}, [] {}).verdict);
    EXPECT_EQ(Verdict::undecided, prove_full_strength(only_shorter, {1., 1.}, [] {}, 1).verdict);
}

TEST(FullStrengthProofTests, WhatOnlyShorterPushesMeetIsImpossible) {
    const Problem p = half_sideways(.7, .8);
    EXPECT_TRUE(relaxed_feasible(p));
    const FullStrengthProof proof = prove(p);
    EXPECT_EQ(Verdict::impossible, proof.verdict);
    EXPECT_FALSE(proof.path);
}

TEST(FullStrengthProofTests, APossibleProblemComesWithAValidatedPath) {
    const Problem p = half_sideways(.7, .87);
    const FullStrengthProof proof = prove(p);
    ASSERT_EQ(Verdict::possible, proof.verdict);
    ASSERT_TRUE(proof.path);
    EXPECT_TRUE(validate(p, proof.path->yaw).feasible);
    EXPECT_NEAR(std::sqrt(.75), proof.path->positions[1][0], 1e-6);
}

TEST(FullStrengthProofTests, PathsFlownAtFullStrengthAreNeverImpossible) {
    test::Random random(20261230);
    int found = 0;
    const int flights = 300;
    for (int n = 0; n < flights; ++n) {
        std::vector<double> magnitude;
        const std::int64_t ticks = random.randint(2, 30);
        for (std::int64_t t = 0; t < ticks; ++t) magnitude.push_back(random.uniform(.02, .3));
        Problem p = free_problem(magnitude);
        std::vector<double> yaw;
        double facing = random.uniform(-180., 180.);
        for (std::int64_t t = 0; t < ticks; ++t) yaw.push_back(facing += random.uniform(-60., 60.));
        const Candidate flown = validate(p, yaw);
        // Limits on some states, each up to a thousandth of a block off the path.
        for (std::int64_t state = 1; state <= ticks; ++state) {
            const std::array<double, 2> at = {flown.positions[state][0], flown.positions[state][1]};
            for (std::size_t axis = 0; axis < 2; ++axis) {
                const ConstraintMode mode = axis ? ConstraintMode::z : ConstraintMode::x;
                if (random.random() < .3) limit(p, mode, state, Comparison::less_equal, at[axis] + random.uniform(0., 1e-3));
                if (random.random() < .3) limit(p, mode, state, Comparison::greater_equal, at[axis] - random.uniform(0., 1e-3));
            }
        }
        const FullStrengthProof proof = prove(p);
        EXPECT_NE(Verdict::impossible, proof.verdict) << "flight " << n;
        if (proof.verdict != Verdict::possible) continue;
        ++found;
        EXPECT_TRUE(validate(p, proof.path->yaw).feasible) << "flight " << n;
    }
    EXPECT_GT(found, flights * 9 / 10);
}

TEST(FullStrengthProofTests, FlightsIntoWallsAreNeverImpossible) {
    test::Random random(20261231);
    int found = 0, hits = 0, flights = 0;
    for (int n = 0; n < 300; ++n) {
        std::vector<double> magnitude, yaw;
        const std::int64_t ticks = random.randint(2, 30);
        double facing = random.uniform(-180., 180.);
        for (std::int64_t t = 0; t < ticks; ++t) magnitude.push_back(random.uniform(.02, .3)), yaw.push_back(facing += random.uniform(-60., 60.));
        Problem p = free_problem(magnitude);
        // One to three walls the flight runs into, first to last, as each one changes what comes after it.
        std::vector<std::int64_t> into;
        for (std::int64_t k = random.randint(1, 3); k > 0; --k) into.push_back(random.randbelow(ticks));
        std::sort(into.begin(), into.end());
        into.erase(std::unique(into.begin(), into.end()), into.end());
        for (const std::int64_t t : into) {
            const Candidate now = validate(p, yaw);
            const std::int64_t axis = random.randbelow(2);
            const double from = now.positions[t][axis], to = now.positions[t + 1][axis];
            if (std::abs(to - from) > 1e-3) p.contacts.push_back({t + 1, axis, from + (to - from) * random.uniform(.05, .85), to > from ? 1. : -1.});
        }
        const Candidate flown = validate(p, yaw);
        if (!flown.feasible || p.contacts.empty()) continue;
        ++flights, hits += static_cast<int>(p.contacts.size());
        for (std::int64_t state = 1; state <= ticks; ++state)
            for (std::int64_t axis = 0; axis < 2; ++axis) {
                if (std::any_of(p.contacts.begin(), p.contacts.end(), [&](const HorizontalContact& c) { return c.state == state && c.axis == axis; })) continue;
                const ConstraintMode mode = axis ? ConstraintMode::z : ConstraintMode::x;
                const double at = flown.positions[state][axis];
                if (random.random() < .3) limit(p, mode, state, Comparison::less_equal, at + random.uniform(0., 1e-3));
                if (random.random() < .3) limit(p, mode, state, Comparison::greater_equal, at - random.uniform(0., 1e-3));
            }
        const FullStrengthProof proof = prove(p);
        EXPECT_NE(Verdict::impossible, proof.verdict) << "flight " << n;
        if (proof.verdict != Verdict::possible) continue;
        ++found;
        EXPECT_TRUE(validate(p, proof.path->yaw).feasible) << "flight " << n;
    }
    EXPECT_GT(hits, 300);
    EXPECT_GT(found, flights * 9 / 10);
}

TEST(FullStrengthProofTests, TicksThatOnlyHappenToBeShortAreNotSplit) {
    // Forty ticks to a line that takes far less than all of them: any pushes will do, and full ones do too.
    Problem p = free_problem(std::vector<double>(40, .1));
    limit(p, ConstraintMode::x, 40, Comparison::greater_equal, 5.);
    int parts = 0;
    EXPECT_EQ(Verdict::possible, prove_full_strength(p, [&] { ++parts; }).verdict);
    EXPECT_EQ(1, parts);
}

TEST(FullStrengthProofTests, RunningOutOfPartsSaysNothing) {
    EXPECT_EQ(Verdict::undecided, prove(half_sideways(.7, .8), 1).verdict);
    EXPECT_EQ(Verdict::undecided, prove(half_sideways(.7, .87), 0).verdict);
}

TEST(FullStrengthProofTests, AnUndecidedSolveIsNoProof) {
    // Straight on with every push, to lines from where that gets to a hair farther: somewhere between, rounding leaves the
    // relaxed solve undecided.
    int undecided = 0;
    for (std::int64_t ticks = 5; ticks < 9; ++ticks) {
        const Problem open = free_problem(std::vector<double>(static_cast<std::size_t>(ticks), 1.));
        const double farthest = validate(open, open.yaw).positions[ticks][0];
        for (int k = 0; k < 400; ++k) {
            Problem p = open;
            limit(p, ConstraintMode::x, ticks, Comparison::greater_equal, farthest + k * 1e-10);
            DiskSpec content = disk_spec(p, {}, nullptr, true).value();
            content.objective.reset();
            if (solve_ticks(tick_problem(content)).verdict != TickVerdict::undecided) continue;
            ++undecided;
            EXPECT_EQ(Verdict::undecided, prove(p).verdict) << ticks << " ticks, " << k;
        }
    }
    EXPECT_GT(undecided, 0);
}

TEST(FullStrengthProofTests, TheObjectiveDoesNotMatter) {
    for (const double high : {.8, .87}) {
        Problem p = half_sideways(.7, high);
        const Verdict verdict = prove(p).verdict;
        p.objective.sense = ObjectiveSense::minimize;
        EXPECT_EQ(verdict, prove(p).verdict);
        p.objective.tick = 1;  // one the relaxed solve refuses
        EXPECT_EQ(verdict, prove(p).verdict);
        p.objective_mode = ObjectiveMode::constant_zero;
        EXPECT_EQ(verdict, prove(p).verdict);
    }
}

TEST(FullStrengthProofTests, ATickWithoutAPushIsNeverShort) {
    EXPECT_EQ(Verdict::possible, prove(half_sideways(.7, .87, {1., 0., 1.})).verdict);
    EXPECT_EQ(Verdict::impossible, prove(half_sideways(.7, .8, {1., 0., 1.})).verdict);
}

TEST(FullStrengthProofTests, TheCheckComesBeforeEveryPartAndMayStop) {
    int asked = 0;
    const auto stop = [&] {
        if (++asked == 3) throw std::runtime_error("stopped");
    };
    EXPECT_THROW(prove_full_strength(half_sideways(.7, .8), stop), std::runtime_error);
    EXPECT_EQ(3, asked);
}

TEST(FullStrengthProofTests, AProblemTheRelaxedSolveDoesNotSupportIsUndecided) {
    Problem p = half_sideways(.7, .8);
    p.threshold = .005;
    EXPECT_EQ(Verdict::undecided, prove(p).verdict);
}

}  // namespace
}  // namespace pkc
