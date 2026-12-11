#include "pkc/heuristics/held_ticks.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/heuristics/takeoff.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/normalize.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;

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

// A scene of named single-box blocks [x0, y0, z0, x1, y1, z1], starting on t (top 1).
Scene boxes(const std::string& blocks) {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-10, -8, -10, 20, 12, 10],
        "initial": {"position": [1, 1, 1], "velocity": [0, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "t", "goalBlock": "goal", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "t", "boxes": [[0, 0, 0, 2, 1, 2]]}, {"id": "goal", "boxes": [[12, 0, 0, 13, 1, 2]]}, )" +
                              blocks + "]}"));
}

HeldSet held_of(const Scene& scene, const std::vector<MovementType>& types = {MovementType::normal, MovementType::ceiling,
                                                                               MovementType::stepping}) {
    InteractionGate gate(scene);
    const AirtimeTable airtimes = [&gate](const Face& launch) -> const std::vector<LaunchJump>& {
        return gate.airtimes(launch.name, launch.plane);
    };
    return held_set(gate.geometry(), gate.geometry().block_top("t").name, airtimes, types);
}

std::vector<std::string> sorted(std::vector<std::string> names) {
    std::sort(names.begin(), names.end());
    return names;
}

TEST(HeldTicksTests, StepsSlabBoostsAndShortJumpsJoinTheTakeoffFaceEitherWayButTheSetDoesNotGrow) {
    // up: a step 0.3 above t; slab: 0.5 above (a step and a slab boost); low: 0.5 below, which steps and slab boosts up
    // onto t; far: only a 12-tick jump away; over: a step above up, 0.9 above t, joined to up but not to t.
    const Scene scene = boxes(R"({"id": "up", "boxes": [[2, 0, 0, 3, 1.3, 2]]},
                                 {"id": "slab", "boxes": [[0, 0, 2, 2, 1.5, 3]]},
                                 {"id": "low", "boxes": [[-1, 0, 0, 0, 0.5, 2]]},
                                 {"id": "far", "boxes": [[-5, 0, 0, -4, 1, 2]]},
                                 {"id": "over", "boxes": [[3, 0, 0, 4, 1.9, 2]]})");
    const HeldSet held = held_of(scene);
    ASSERT_FALSE(held.faces.empty());
    EXPECT_EQ("t", held.faces.front());
    EXPECT_EQ((std::vector<std::string>{"low", "slab", "t", "up"}), sorted(held.faces));
    // Without stepping searched, only the slab boosts' faces would have joined, and they are stepping moves too.
    EXPECT_EQ((std::vector<std::string>{"t"}), held_of(scene, {MovementType::normal}).faces);
}

TEST(HeldTicksTests, ACeilingJumpJoinsAFaceOnlyWithinItsThreeTickReach) {
    // A two-block ceiling over t bounces a jump down in 3 ticks: onto near (0.7 past t at the same height, too far to
    // merge with it) it joins; distant is out of a 3-tick flight's reach and only a 12-tick jump lands there.
    const Scene scene = boxes(R"({"id": "lid", "boxes": [[0, 3, 0, 2, 4, 2]]},
                                 {"id": "near", "boxes": [[2.7, 0, 0, 3.7, 1, 2]]},
                                 {"id": "distant", "boxes": [[6, 0, 0, 7, 1, 2]]})");
    const HeldSet held = held_of(scene);
    EXPECT_EQ((std::vector<std::string>{"near", "t"}), sorted(held.faces));
    // The airtime table alone (vertical only) has the 3-tick ceiling jump onto distant: the reach is what keeps it out.
    InteractionGate gate(scene);
    bool bounces_onto_distant = false;
    for (const LaunchJump& j : gate.airtimes(std::string("t"), 1.))
        bounces_onto_distant = bounces_onto_distant || (j.kind == JumpKind::ceiling && j.face == "distant" && j.airtime == 3);
    EXPECT_TRUE(bounces_onto_distant);
    // The strat's jumps: hops on t (12 ticks, 3 under the lid) and the ceiling jumps between t and near.
    std::vector<std::string> jumps;
    for (const HeldJump& j : held.jumps)
        jumps.push_back(j.from + ">" + j.to + ":" + std::to_string(j.airtime) + (j.kind == JumpKind::ceiling ? "c" : ""));
    EXPECT_NE(jumps.end(), std::find(jumps.begin(), jumps.end(), "t>t:12"));
    EXPECT_NE(jumps.end(), std::find(jumps.begin(), jumps.end(), "t>t:3c"));
    EXPECT_NE(jumps.end(), std::find(jumps.begin(), jumps.end(), "t>near:3c"));
    for (const HeldJump& j : held.jumps) EXPECT_NE("distant", j.to);
}

}  // namespace
}  // namespace pkc
