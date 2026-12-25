#include "pkc/heuristics/held_ticks.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "support/random.hpp"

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
    ASSERT_EQ(1.4, kNaturalFitFactor * 2.);
    const NaturalFit exact = natural_fit({2.6, .5}, {0., 0.}, kHeld, kAnchorSet, {2.}, {0.});
    EXPECT_EQ(1.4, exact.room);
    EXPECT_EQ(2., exact.travel);
    EXPECT_FALSE(exact.fits);
    EXPECT_TRUE(natural_fit({2.59, .5}, {0., 0.}, kHeld, kAnchorSet, {2.}, {0.}).fits);
}

TEST(HeldTicksTests, ARoomThroughARegionIsTheShortestPathThroughIt) {
    // Random rectangles between random decision points and the held faces, against a brute force over the rectangle
    // (a grid of its points, its boundary included): the room is the shortest path from the decision point through
    // the rectangle to q, never longer than the grid's best and within the grid's error of it; the path meets the
    // rectangle where `via` says; q, g, the travel and the verdict's rule are the straight fit's.
    test::Random random(5);
    std::map<std::string, int> cells;
    constexpr int kGrid = 200;
    for (int n = 0; n < 400; ++n) {
        const double x0 = random.uniform(-4., 6.), z0 = random.uniform(-4., 6.);
        const Region r{x0, z0, x0 + random.uniform(.05, 3.), z0 + random.uniform(.05, 3.)};
        const std::vector<double> point{random.uniform(-5., 7.), random.uniform(-5., 7.)};
        const std::vector<double> velocity{random.uniform(-.3, .3), random.uniform(-.3, .3)};
        const std::vector<double> magnitudes{.1, .03, .03}, frictions{.55, .91, .91};
        const NaturalFit straight = natural_fit(point, velocity, kHeld, kAnchorSet, magnitudes, frictions);
        const NaturalFit bent = natural_fit(point, velocity, kHeld, kAnchorSet, magnitudes, frictions, {r});
        SCOPED_TRACE(n);
        EXPECT_EQ(straight.q, bent.q);
        EXPECT_EQ(straight.g, bent.g);
        EXPECT_EQ(straight.travel, bent.travel);
        EXPECT_EQ(bent.room > kNaturalFitFactor * bent.travel, bent.fits);
        EXPECT_FALSE(straight.via);
        ASSERT_TRUE(bent.via);
        const std::array<double, 2> p{point[0], point[1]}, c = *bent.via, q = bent.q;
        EXPECT_TRUE(c[0] >= r[0] && c[0] <= r[2] && c[1] >= r[1] && c[1] <= r[3]);
        EXPECT_NEAR(std::hypot(c[0] - p[0], c[1] - p[1]) + std::hypot(q[0] - c[0], q[1] - c[1]), bent.room, 1e-12);
        double best = std::numeric_limits<double>::infinity();
        for (int i = 0; i <= kGrid; ++i)
            for (int j = 0; j <= kGrid; ++j) {
                const double x = r[0] + (r[2] - r[0]) * i / kGrid, z = r[1] + (r[3] - r[1]) * j / kGrid;
                best = std::min(best, std::hypot(x - p[0], z - p[1]) + std::hypot(q[0] - x, q[1] - z));
            }
        const double spacing = std::hypot(r[2] - r[0], r[3] - r[1]) / kGrid;
        EXPECT_LE(bent.room, best + 1e-12);
        EXPECT_GE(bent.room, best - 2. * spacing);
        EXPECT_GE(bent.room, straight.room - 1e-12);
        const bool inside = p[0] >= r[0] && p[0] <= r[2] && p[1] >= r[1] && p[1] <= r[3];
        if (std::fabs(bent.room - straight.room) <= 1e-12) {
            ++cells[inside ? "p inside" : "segment crosses"];
        } else {
            for (std::size_t k = 0; k < 2; ++k)
                for (std::size_t side = 0; side < 2; ++side)
                    if (c[k] == r[k + 2 * side]) ++cells["edge " + std::to_string(k + 2 * side)];
        }
    }
    for (const char* cell : {"p inside", "segment crosses", "edge 0", "edge 1", "edge 2", "edge 3"})
        EXPECT_GT(cells[cell], 0) << cell;
    // A path through a rectangle the straight one already crosses is the straight one; of two, the nearer counts.
    const NaturalFit crossing = natural_fit({1., .5}, {0., 0.}, kHeld, kAnchorSet, {1.}, {0.}, {{2., 0., 2.5, 1.}});
    EXPECT_EQ(3., crossing.room);
    const NaturalFit two = natural_fit({1., .5}, {0., 0.}, kHeld, kAnchorSet, {1.}, {0.},
                                       {{2., 3., 2.5, 4.}, {2., 0., 2.5, 1.}});
    EXPECT_EQ(3., two.room);
}

}  // namespace
}  // namespace pkc
