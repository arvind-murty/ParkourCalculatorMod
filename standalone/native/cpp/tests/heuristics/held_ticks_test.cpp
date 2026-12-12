#include "pkc/heuristics/held_ticks.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <gtest/gtest.h>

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
    ASSERT_EQ(1.4, kNaturalFitFactor * 2.);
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
                                                                               MovementType::stepping},
                const std::string& anchor = "goal") {
    InteractionGate gate(scene);
    const AirtimeTable airtimes = [&gate](const Face& launch) -> const std::vector<LaunchJump>& {
        return gate.airtimes(launch.name, launch.plane);
    };
    return held_set(gate.geometry(), gate.geometry().block_top("t").name, anchor, airtimes, types);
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
    // The steps up between held faces: low onto t, t onto up and slab, and up onto slab, whose blocks share only a
    // corner but whose player-space faces meet there.
    std::vector<std::string> steps;
    for (const auto& [from, onto] : held.steps) steps.push_back(from + ">" + onto);
    EXPECT_EQ((std::vector<std::string>{"low>t", "t>slab", "t>up", "up>slab"}), sorted(steps));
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
    // The anchor never joins: a ladder toward near holds t alone.
    const HeldSet toward_near = held_of(scene, {MovementType::normal, MovementType::ceiling}, "near");
    EXPECT_EQ((std::vector<std::string>{"t"}), toward_near.faces);
    for (const HeldJump& j : toward_near.jumps) EXPECT_EQ("t", j.to);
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

// A strat as text: its run ticks with the faces they step onto, then each jump's airtime ("2r(h)+2+12"), "!" for the
// end strat.
std::vector<std::string> named(const std::vector<Strat>& strats) {
    std::vector<std::string> out;
    for (const Strat& s : strats) {
        std::string text = s.run_ticks ? std::to_string(s.run_ticks) + "r" : "";
        for (std::size_t i = 0; i < s.steps.size(); ++i) text += (i ? "," : "(") + s.steps[i] + (i + 1 == s.steps.size() ? ")" : "");
        for (const HeldJump& j : s.jumps) text += (text.empty() ? "" : "+") + std::to_string(j.airtime);
        out.push_back(text + (s.end ? "!" : ""));
    }
    return out;
}

HeldJump jump(const std::string& from, const std::string& to, std::int64_t airtime) {
    return HeldJump{from, JumpKind::jump, std::nullopt, to, airtime};
}

TEST(HeldTicksTests, WhereNoHopFitsTheFittingRunTicksComeFirstThenTheHop) {
    // Seed3's face: only a 12-tick hop, which never fits. The run ticks stop below it (11) or where the fit does.
    const HeldSet held{{"b2"}, {jump("b2", "b2", 12)}};
    auto run_only_up_to = [](std::int64_t most) {
        return [most](const Strat& s) { return s.jumps.empty() && s.run_ticks <= most; };
    };
    EXPECT_EQ((std::vector<std::string>{"1r", "2r", "3r", "4r", "5r", "6r", "7r", "8r", "9r", "10r", "11r", "12!"}),
              named(strat_list("b2", held, run_only_up_to(40), 40)));
    EXPECT_EQ((std::vector<std::string>{"1r", "2r", "3r", "4r", "5r", "12!"}),
              named(strat_list("b2", held, run_only_up_to(5), 40)));
}

TEST(HeldTicksTests, RunTicksBeforeAJumpStopBelowTheShortestChainOfOneMoreJump) {
    // One 2-tick jump from the root face onto x, 12-tick hops on both faces; only the 2-tick jump fits. The shortest
    // two-jump chain is 14 ticks, so up to 11 run ticks go before the 2-tick jump; then that chain as the end strat.
    const HeldSet held{{"r", "x"}, {jump("r", "x", 2), jump("r", "r", 12), jump("x", "x", 12)}};
    auto two_tick_only = [](const Strat& s) {
        return std::all_of(s.jumps.begin(), s.jumps.end(), [](const HeldJump& j) { return j.airtime == 2; });
    };
    std::vector<std::string> expected{"1r", "2"};
    for (int run = 1; run <= 11; ++run) expected.push_back(std::to_string(run) + "r+2");
    expected.push_back("2+12!");
    EXPECT_EQ(expected, named(strat_list("r", held, two_tick_only, 40)));
}

TEST(HeldTicksTests, TheUsersSlabBoostAndThreeTickJumpOrder) {
    // A slab boost from r onto j and 3-tick jumps on both faces, everything up to 5 ticks fitting (user, 2026-12-08):
    // 1 run tick; slab boost; 3-tick jump; 1 run tick + slab boost; 1 run tick + 3-tick jump; 2 run ticks + slab
    // boost; slab boost + 3-tick jump; then the 3-tick jump + slab boost, and the shortest three-jump chain as the end.
    HeldJump slab{"r", JumpKind::slab_boost, std::string("j"), "j", 2};
    const HeldSet held{{"r", "j"}, {slab, jump("r", "r", 3), jump("j", "j", 3)}};
    const std::vector<Strat> strats = strat_list("r", held, [](const Strat& s) { return s.length <= 5; }, 40);
    EXPECT_EQ((std::vector<std::string>{"1r", "2", "3", "1r+2", "1r+3", "2r+2", "2+3", "3+2", "2+3+3!"}), named(strats));
    EXPECT_EQ(JumpKind::slab_boost, strats[1].jumps.at(0).kind);
}

TEST(HeldTicksTests, AOneMoreJumpStratThatFitsIsAnOrdinaryStrat) {
    // h (3 ticks) fits and g (2 ticks) does not alone, so g is never extended; the shortest two-jump chain g+g fits
    // after all and is an ordinary strat, with no end strat after it.
    const HeldSet held{{"r"}, {jump("r", "r", 2), jump("r", "r", 3)}};
    auto fits = [](const Strat& s) {
        if (s.jumps.empty()) return s.run_ticks <= 1;
        if (s.run_ticks) return false;
        return s.jumps.size() == 1 ? s.jumps[0].airtime == 3 : s.jumps.size() == 2 && s.length == 4;
    };
    const std::vector<Strat> strats = strat_list("r", held, fits, 40);
    EXPECT_EQ((std::vector<std::string>{"1r", "3", "2+2"}), named(strats));
    EXPECT_TRUE(std::all_of(strats.begin(), strats.end(), [](const Strat& s) { return s.fits && !s.end; }));
}

TEST(HeldTicksTests, WithNoJumpToAddOnlyTheFitLimitsRunTicks) {
    const HeldSet held{{"r"}, {}};
    EXPECT_EQ((std::vector<std::string>{"1r", "2r", "3r"}),
              named(strat_list("r", held, [](const Strat& s) { return s.run_ticks <= 3; }, 40)));
}

TEST(HeldTicksTests, AStepUpReplacesARunTickOnlyFromTheLowerFace) {
    // l steps up onto h; only a 12-tick hop on l, which never fits. From l each run count also comes with the step
    // (from 1 run tick, after the plain one); from h, nothing steps up, so no strat steps.
    const HeldSet held{{"l", "h"}, {jump("l", "l", 12)}, {{"l", "h"}}};
    auto runs_up_to_3 = [](const Strat& s) { return s.jumps.empty() && s.run_ticks <= 3; };
    EXPECT_EQ((std::vector<std::string>{"1r", "1r(h)", "2r", "2r(h)", "3r", "3r(h)", "12!"}),
              named(strat_list("l", held, runs_up_to_3, 40)));
    EXPECT_EQ((std::vector<std::string>{"1r", "2r", "3r"}), named(strat_list("h", held, runs_up_to_3, 40)));
}

TEST(HeldTicksTests, AfterAStepTheHopsStartOnTheHigherFaceAndCapTheRunTicks) {
    // A 2-tick hop on h, which fits up to 4 ticks: after the step it makes the shortest one-jump strat (3 ticks), so
    // run ticks alone stop below 3, and the stepped hop takes run ticks below the shortest two-jump strat (1 + 2 + 2).
    // The end strat is the shortest two-jump chain with no run ticks, so from l.
    const HeldSet held{{"l", "h"}, {jump("l", "l", 12), jump("h", "h", 2)}, {{"l", "h"}}};
    const std::vector<Strat> strats = strat_list("l", held, [](const Strat& s) { return s.length <= 4; }, 40);
    EXPECT_EQ((std::vector<std::string>{"1r", "1r(h)", "2r", "2r(h)", "1r(h)+2", "2r(h)+2", "12+12!"}), named(strats));
}

// A move fits when its run ticks and airtime are at most `most` ticks.
MoveFits up_to(std::int64_t most) {
    return [most](std::int64_t run, const std::optional<HeldJump>& j) { return run + (j ? j->airtime : 0) <= most; };
}

Strat prefix(std::int64_t run_ticks, std::vector<HeldJump> jumps) {
    Strat out;
    out.run_ticks = run_ticks;
    out.length = run_ticks;
    for (const HeldJump& j : jumps) out.length += j.airtime;
    out.jumps = std::move(jumps);
    return out;
}

TEST(HeldTicksTests, FromTheRootTheFirstMovesComeInTheUsersOrderAndEachLandingAddsItsJumps) {
    // The user's order (2026-12-08) with every move of at most 5 ticks fitting: from the root, the run-only strat and
    // the run ticks before the slab boost or the 3-tick jump, each below its cap; the slab boost's landing on j then
    // adds the 3-tick jump on j, the 3-tick jump's landing on r the slab boost and the 3-tick jump again.
    HeldJump slab{"r", JumpKind::slab_boost, std::string("j"), "j", 2};
    const HeldJump r3 = jump("r", "r", 3), j3 = jump("j", "j", 3);
    const HeldSet held{{"r", "j"}, {slab, r3, j3}};
    const StratExtensions root = strat_extensions(held, Strat{}, "r", up_to(5), 40);
    EXPECT_EQ((std::vector<std::string>{"1r", "2", "3", "1r+2", "1r+3", "2r+2"}), named(root.fitting));
    EXPECT_TRUE(root.unfit.empty());
    EXPECT_EQ(JumpKind::slab_boost, root.fitting[1].jumps.at(0).kind);
    EXPECT_EQ((std::vector<std::string>{"2+3"}), named(strat_extensions(held, prefix(0, {slab}), "j", up_to(5), 40).fitting));
    EXPECT_EQ((std::vector<std::string>{"3+2", "3+3"}),
              named(strat_extensions(held, prefix(0, {r3}), "r", up_to(5), 40).fitting));
}

TEST(HeldTicksTests, ALandingsJumpsAreJudgedAloneAndKeepThePrefixsRunTicks) {
    // The move after a landing is its jump alone: a 12-tick hop fits or not on its own ticks, and the strat keeps
    // the prefix's run ticks. Only a prefix with no run ticks reports a jump that does not fit (the end strat's).
    const HeldJump r2 = jump("r", "r", 2), r12 = jump("r", "r", 12);
    const HeldSet held{{"r"}, {r2, r12}};
    const StratExtensions bare = strat_extensions(held, prefix(0, {r2}), "r", up_to(2), 40);
    EXPECT_EQ((std::vector<std::string>{"2+2"}), named(bare.fitting));
    EXPECT_EQ((std::vector<std::string>{"2+12"}), named(bare.unfit));
    const StratExtensions run = strat_extensions(held, prefix(3, {r2}), "r", up_to(12), 40);
    EXPECT_EQ((std::vector<std::string>{"3r+2+2", "3r+2+12"}), named(run.fitting));
    EXPECT_TRUE(strat_extensions(held, prefix(3, {r2}), "r", up_to(2), 40).unfit.empty());
    // Nothing past the horizon.
    EXPECT_EQ((std::vector<std::string>{"3r+2+2"}), named(strat_extensions(held, prefix(3, {r2}), "r", up_to(12), 10).fitting));
}

TEST(HeldTicksTests, WhereNoHopFitsTheRunTicksStopBelowItAndTheHopIsReported) {
    // Seed3's face: only a 12-tick hop, which never fits. The run ticks stop below it (11) or where the fit does.
    const HeldSet held{{"b2"}, {jump("b2", "b2", 12)}};
    auto run_only_up_to = [](std::int64_t most) {
        return [most](std::int64_t run, const std::optional<HeldJump>& j) { return !j && run <= most; };
    };
    const StratExtensions all = strat_extensions(held, Strat{}, "b2", run_only_up_to(40), 40);
    EXPECT_EQ((std::vector<std::string>{"1r", "2r", "3r", "4r", "5r", "6r", "7r", "8r", "9r", "10r", "11r"}),
              named(all.fitting));
    EXPECT_EQ((std::vector<std::string>{"12"}), named(all.unfit));
    EXPECT_EQ((std::vector<std::string>{"1r", "2r", "3r", "4r", "5r"}),
              named(strat_extensions(held, Strat{}, "b2", run_only_up_to(5), 40).fitting));
}

TEST(HeldTicksTests, AJumpThatDoesNotFitWithItsFewestRunTicksTakesNoMore) {
    const HeldSet held{{"r"}, {jump("r", "r", 2)}};
    const MoveFits later = [](std::int64_t run, const std::optional<HeldJump>& j) { return !j || run >= 1; };
    const StratExtensions out = strat_extensions(held, Strat{}, "r", later, 40);
    EXPECT_EQ((std::vector<std::string>{"1r"}), named(out.fitting));
    EXPECT_EQ((std::vector<std::string>{"2"}), named(out.unfit));
}

TEST(HeldTicksTests, AStepUpIsRunTicksOfTheFirstMoveAndItsHopsStartOnTheHigherFace) {
    // l steps up onto h, a 12-tick hop on l and a 2-tick hop on h, moves of at most 4 ticks fitting: run ticks alone
    // stop below the stepped hop (3 ticks), the stepped hop's run ticks below the shortest two-jump strat (1 + 2 + 2).
    const HeldSet held{{"l", "h"}, {jump("l", "l", 12), jump("h", "h", 2)}, {{"l", "h"}}};
    const StratExtensions out = strat_extensions(held, Strat{}, "l", up_to(4), 40);
    EXPECT_EQ((std::vector<std::string>{"1r", "1r(h)", "2r", "2r(h)", "1r(h)+2", "2r(h)+2"}), named(out.fitting));
    EXPECT_EQ((std::vector<std::string>{"12"}), named(out.unfit));
}

TEST(HeldTicksTests, AStaircaseStepsUpEachFaceOnce) {
    // l, m and h each a step above the last: the steps follow l -> m -> h, each step between two faces at most once.
    const HeldSet held{{"l", "m", "h"}, {}, {{"l", "m"}, {"m", "h"}}};
    EXPECT_EQ((std::vector<std::string>{"1r", "1r(m)", "2r", "2r(m)", "2r(m,h)"}),
              named(strat_list("l", held, [](const Strat& s) { return s.run_ticks <= 2; }, 40)));
}

}  // namespace
}  // namespace pkc
