#include "pkc/heuristics/held_ticks.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/heuristics/takeoff.hpp"

namespace pkc {
namespace {

// Held faces a [0, 2] x [0, 2] and b [3, 4] x [0, 2] (player-space regions [x0, z0, x1, z1]); the anchor's guide set
// [6, 7] x [0, 2], higher up.
const std::vector<Region> kHeld{{0., 0., 2., 2.}, {3., 0., 4., 2.}};
const std::vector<NumBox> kAnchorSet{{6., 5., 0., 7., 5., 2.}};

TEST(HeldTicksTests, QIsTheHeldPointNearestTheAnchorSetAndGTheSetPointNearestQ) {
    // b's +x edge is nearest the set; along it the decision point picks q, and g faces q across the gap.
    for (const double z : {.5, 1.5}) {
        const NaturalFit fit = natural_fit({1., z}, {0., 0.}, kHeld, kAnchorSet, {1.}, {0.});
        EXPECT_EQ((std::array<double, 2>{4., z}), fit.q);
        EXPECT_EQ((std::array<double, 2>{6., z}), fit.g);
        EXPECT_EQ(3., fit.room);
    }
    // Past the edge's end the nearest edge point is its corner.
    const NaturalFit corner = natural_fit({1., 3.}, {0., 0.}, kHeld, kAnchorSet, {1.}, {0.});
    EXPECT_EQ((std::array<double, 2>{4., 2.}), corner.q);
    EXPECT_EQ(std::hypot(3., 1.), corner.room);
}

TEST(HeldTicksTests, TravelIsFullAccelerationTowardGFromTheSolvedVelocity) {
    const std::vector<double> magnitudes{.1, .1}, frictions{.5, .5};
    auto travel = [&](const std::vector<double>& velocity) {
        return natural_fit({1., .5}, velocity, kHeld, kAnchorSet, magnitudes, frictions).travel;
    };
    // Toward g (+x): the velocity's speed along it carries into the first tick, then the friction.
    EXPECT_EQ(0. + (.2 + .1) + (.5 * (.2 + .1) + .1), travel({.2, 0.}));
    // Across the heading: no speed along it.
    EXPECT_EQ(0. + (0. + .1) + (.5 * (0. + .1) + .1), travel({0., .2}));
    EXPECT_GT(travel({.2, 0.}), travel({0., .2}));
    EXPECT_GT(travel({0., .2}), travel({-.2, 0.}));
    // A run tick, a jump tick and an air tick add up the same way, whatever their magnitudes.
    const NaturalFit mixed = natural_fit({1., .5}, {0., 0.}, kHeld, kAnchorSet, {.13, .33, .03}, {.55, .91, .91});
    EXPECT_EQ(0. + .13 + (.55 * .13 + .33) + (.91 * (.55 * .13 + .33) + .03), mixed.travel);
}

TEST(HeldTicksTests, AStratFitsOnlyWhenTheRoomExceedsTheFactorOfItsTravel) {
    // Travel 2 from rest: room 1.4 is exactly the factor of it and does not fit; a little more room does.
    ASSERT_EQ(1.4, kSameFaceFitFactor * 2.);
    const NaturalFit exact = natural_fit({2.6, .5}, {0., 0.}, kHeld, kAnchorSet, {2.}, {0.});
    EXPECT_EQ(1.4, exact.room);
    EXPECT_EQ(2., exact.travel);
    EXPECT_FALSE(exact.fits);
    EXPECT_TRUE(natural_fit({2.59, .5}, {0., 0.}, kHeld, kAnchorSet, {2.}, {0.}).fits);
}

TEST(HeldTicksTests, StratTicksAreRunTicksThenEachJumpsJumpTickAndAirTicks) {
    const StratTicks hop = strat_ticks(0, {2});
    EXPECT_EQ((std::vector<bool>{true, false}), hop.grounded);
    EXPECT_EQ((std::vector<bool>{true, false}), hop.jump);
    const StratTicks mixed = strat_ticks(3, {2, 3});
    EXPECT_EQ((std::vector<bool>{true, true, true, true, false, true, false, false}), mixed.grounded);
    EXPECT_EQ((std::vector<bool>{false, false, false, true, false, true, false, false}), mixed.jump);
    const StratTicks run = strat_ticks(2, {});
    EXPECT_EQ((std::vector<bool>{true, true}), run.grounded);
    EXPECT_EQ((std::vector<bool>{false, false}), run.jump);
}

}  // namespace
}  // namespace pkc
