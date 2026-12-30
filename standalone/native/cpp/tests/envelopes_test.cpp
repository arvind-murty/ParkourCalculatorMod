#include "pkc/envelopes.hpp"

#include <algorithm>
#include <array>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/validation/numerical.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/values.hpp"
#include "support/variants.hpp"

namespace pkc {
namespace {

using test::expected;
using test::identical;
using test::json;
using test::key;

// reachable_envelopes reproduces the recorded envelopes on the Real11 analyses, their widened initial intervals and
// their blocked walls.
TEST(EnvelopeTests, Real11AnalysesBuildAsRecorded) {
    const Value g = expected("envelopes");
    std::set<std::string> reasons;
    for (const Value& row : items(key(g, "cases"))) {
        const Value& parent = key(row, "parentTicks");
        const std::optional<std::int64_t> parent_ticks =
            is_null(parent) ? std::nullopt : std::optional<std::int64_t>(std::get<std::int64_t>(parent.data));
        const Value& y = key(row, "y");
        const std::optional<std::vector<double>> heights = is_null(y) ? std::nullopt : std::optional(nums(y));
        const Value actual =
            to_value(reachable_envelopes(model_from_value(key(row, "problem")), heights, parent_ticks));
        EXPECT_TRUE(identical(key(row, "expected"), actual));
        const Value& contradiction = key(key(row, "expected"), "contradiction");
        reasons.insert(is_null(contradiction) ? "" : as_text(key(contradiction, "reason")));
    }
    EXPECT_TRUE(reasons.count(""));
    EXPECT_TRUE(reasons.count("interval_reach_contradiction"));
}

// A three-input straight-line model whose vertical setup has the given tick-1 jump and contacts.
Model stepping_model(const std::string& jump, const std::string& contacts) {
    return test::model_of(json(R"({"ticks": 3, "position": [0.0, 0.0], "velocity": [0.2, 0.1],
        "magnitude": [0.1, 0.1, 0.1], "friction": [0.5, 0.5, 0.5], "walls": [], "threshold": 0.0,
        "vertical": {"profile": "minecraft-1.8.9", "position": 1.0, "velocity": 0.0, "onGround": true,
                     "previousHorizontalCollision": false, "threshold": 0.005, "jumpVelocity": [null, )" +
                                 jump + R"(, null], "sneak": [false, false, false], "contacts": [)" + contacts +
                                 "]}}"));
}

void expect_same(const SpaceBox& expected, const SpaceBox& actual) {
    EXPECT_EQ(expected.x, actual.x);
    EXPECT_EQ(expected.y, actual.y);
    EXPECT_EQ(expected.z, actual.z);
}

// A stepping tick's Y phase moves to where its case stops the move and its X and Z phases run at that height; the
// boxes' x/z and every other tick are those of the same model without the case.
TEST(EnvelopeTests, SteppingTicksMoveAtTheirCasesStoppingHeight) {
    struct Case {
        std::string kind;
        std::vector<double> y;
        std::string jump, fields;
        double stop;
    };
    const std::vector<Case> cases{
        {"normal_step", {1., 1., 1.5, 1.5}, "null", "", 1.5},
        // Without a rise the feet drop off the edge first, below the top whose side they meet.
        {"normal_step", {1., 1., 1., 1.}, "null", "", 1. - kRestFall},
        {"step_over", {1., 1., 1., 1.}, "null", R"(, "higherHeight": 0.9375)", 1. - kRestFall},
        {"slab_boost", {1., 1., 1.5, 1.5}, "0.375", "", 1.5},
        {"blip", {2., 1.25, 1.5, 1.5}, "null", R"(, "lowerHeight": 1.0, "higherHeight": 1.5)", 1.},
        {"blip_up", {2., 1.25, 1.25, 1.25}, "null", R"(, "lowerHeight": 1.0, "higherHeight": 1.125)", 1.},
        {"corner_blip", {2., 1.25, 1.25, 1.25}, "null", R"(, "lowerHeight": 1.0, "higherHeight": 1.5)", 1.},
        {"corner_blip_up", {2., 1.25, 1.25, 1.25}, "null", R"(, "lowerHeight": 1.0, "higherHeight": 1.125)", 1.},
        {"grind", {1., 1., 1., 1.}, "0.375", R"(, "clearance": 0.25)", 1.25},
        {"corner_jump_cancel", {1., 1., 1., 1.}, "0.375", R"(, "higherHeight": 1.5)", 1.375},
        // Without its lower height a blip stops where it starts, as the vertical check reads it.
        {"blip", {2., 1.25, 1.5, 1.5}, "null", "", 1.25},
    };
    for (const Case& c : cases) {
        SCOPED_TRACE(c.kind + c.fields);
        const std::string contact = R"({"state": 2, "direction": -1, "plane": )" + std::to_string(c.y[2]) +
                                    R"(, "case": ")" + c.kind + "\"" + c.fields + "}";
        const Envelopes stepped = reachable_envelopes(stepping_model(c.jump, contact), c.y, std::nullopt);
        const Envelopes plain = reachable_envelopes(stepping_model(c.jump, ""), c.y, std::nullopt);
        ASSERT_EQ(plain.states.size(), stepped.states.size());
        for (std::size_t s = 0; s < plain.states.size(); ++s) expect_same(plain.states[s], stepped.states[s]);
        ASSERT_EQ(3u, stepped.phases.size());
        for (std::size_t t : {0u, 2u}) {
            expect_same(plain.phases[t].y, stepped.phases[t].y);
            expect_same(plain.phases[t].x, stepped.phases[t].x);
            expect_same(plain.phases[t].z, stepped.phases[t].z);
        }
        const double start = c.y[1];
        SpaceBox y = plain.phases[1].y, x = plain.phases[1].x, z = plain.phases[1].z;
        y.y = {std::min(start, c.stop), std::max(start, c.stop)};
        x.y = z.y = {c.stop, c.stop};
        expect_same(y, stepped.phases[1].y);
        expect_same(x, stepped.phases[1].x);
        expect_same(z, stepped.phases[1].z);
    }
    // A grind with no clearance is not a valid case: the vertical check rejects it, so no analysis models one.
    EXPECT_THROW(reachable_envelopes(stepping_model("0.375", R"({"state": 2, "direction": -1, "plane": 1.0, "case": "grind"})"),
                                     std::vector<double>{1., 1., 1., 1.}, std::nullopt),
                 std::invalid_argument);
    // Nor is a corner jump cancel off a jump tick: it has no attempted jump to stop.
    EXPECT_THROW(reachable_envelopes(stepping_model("null", R"({"state": 2, "direction": -1, "plane": 1.0,
                                                               "case": "corner_jump_cancel", "higherHeight": 1.5})"),
                                     std::vector<double>{1., 1., 1., 1.}, std::nullopt),
                 std::invalid_argument);
}

// A five-input straight model from rest at the origin, friction 0.5 on every tick, with `walls` and each tick's `push`.
Model rest_model(std::vector<ConstraintRow> walls, std::vector<double> push = {.1, .1, .1, .1, .1}) {
    Model model = test::model_of(json(R"({"ticks": 5, "position": [0.0, 0.0], "velocity": [0.0, 0.0],
        "magnitude": [0.1, 0.1, 0.1, 0.1, 0.1], "friction": [0.5, 0.5, 0.5, 0.5, 0.5]})"));
    model.walls = std::move(walls);
    model.magnitude = std::move(push);
    return model;
}

// From a start moving at 0.3 along +x, every state's reach runs from the replay that pushes back on every tick to the
// one that pushes on: the player cannot stop at once.
TEST(EnvelopeTests, AMovingStartKeepsItsSpeed) {
    Problem problem;
    static_cast<Model&>(problem) = rest_model({}, {.02, .02, .02, .02, .02});
    problem.velocity = {.3, 0.};
    problem.yaw = problem.base = std::vector<double>(5, 0.);
    const Envelopes reach = reachable_envelopes(problem, std::nullopt, std::nullopt);
    const auto pushed = [&](double x) {
        return validate_controls(problem, std::vector<std::array<double, 2>>(5, {x, 0.})).positions;
    };
    const auto back = pushed(-.02), on = pushed(.02);
    ASSERT_EQ(reach.states.size(), back.size());
    for (std::size_t t = 0; t < back.size(); ++t) {
        SCOPED_TRACE(t);
        EXPECT_LE(reach.states[t].x[0], back[t][0]);
        EXPECT_NEAR(reach.states[t].x[0], back[t][0], 1e-6);
        EXPECT_GE(reach.states[t].x[1], on[t][0]);
        EXPECT_NEAR(reach.states[t].x[1], on[t][0], 1e-6);
    }
    EXPECT_GT(reach.states[1].x[0], .27);
}

// From rest the player can go either way: the reach is the travel radius on both sides.
TEST(EnvelopeTests, AStartAtRestReachesAsFarBothWays) {
    const Envelopes reach = reachable_envelopes(rest_model({}), std::nullopt, std::nullopt);
    for (std::size_t t = 0; t < reach.states.size(); ++t) {
        SCOPED_TRACE(t);
        EXPECT_NEAR(reach.states[t].x[0], -reach.radii[t], 1e-6);
        EXPECT_NEAR(reach.states[t].x[1], reach.radii[t], 1e-6);
    }
}

ConstraintRow held_row(ConstraintMode mode, Comparison cmp, double rhs, std::int64_t state) {
    return ConstraintRow{cmp, mode, std::nullopt, rhs, state};
}

// A move's rows appended at state 1 of an unconstrained approach contradict one another exactly where the envelopes of
// the move's own model with those rows do (the move's own analysis), on the states the rows constrain, with the move's
// own push where it differs from the approach's.
TEST(EnvelopeTests, HeldRowsContradictWhereTheMovesOwnEnvelopesDo) {
    using M = ConstraintMode;
    using C = Comparison;
    const std::int64_t cut = 1;
    const Envelopes approach = test::envelopes(rest_model({}));
    // Each tick moves at most 0.1 more than its start velocity: reach 0.1, 0.25, 0.425 at states 1, 2, 3.
    struct Case {
        std::string name;
        std::vector<ConstraintRow> rows;  // relative to the cut
        std::optional<ProofReason> reason;
        std::int64_t state = 0;
        std::vector<double> push = {.1, .1, .1, .1, .1};  // the move's own model's
    };
    const std::vector<Case> cases{
        // Each in reach alone; one tick moves at most 0.175 back from x >= 0.2.
        {"back along x", {held_row(M::x, C::greater_equal, .2, 1), held_row(M::x, C::less_equal, -.2, 2)},
         ProofReason::interval_reach_contradiction, 3},
        // The same rows with the move's own push of 0.5 on that tick (a grounded input, say): 0.575 back is in reach.
        {"back along x, pushed harder",
         {held_row(M::x, C::greater_equal, .2, 1), held_row(M::x, C::less_equal, -.2, 2)},
         std::nullopt,
         0,
         {.1, .1, .5, .1, .1}},
        {"on along x", {held_row(M::x, C::greater_equal, .2, 1), held_row(M::x, C::greater_equal, .1, 2)}},
        // Within 0.175 on each axis, 0.226 apart.
        {"across the diagonal",
         {held_row(M::x, C::less_equal, -.1, 1), held_row(M::z, C::less_equal, -.1, 1),
          held_row(M::x, C::greater_equal, .06, 2), held_row(M::z, C::greater_equal, .06, 2)},
         ProofReason::norm_reach_contradiction, 3},
        // One state: its reach from the start is the per-state check's and the screen's.
        {"one state", {held_row(M::x, C::greater_equal, .2, 1), held_row(M::z, C::greater_equal, .2, 1)}},
    };
    for (const Case& c : cases) {
        SCOPED_TRACE(c.name);
        std::vector<ConstraintRow> absolute = c.rows;
        for (ConstraintRow& row : absolute) *row.t1 += cut;
        const Model model = rest_model(absolute, c.push);
        const std::optional<ReachContradiction> own = reachable_envelopes(model, std::nullopt, cut).contradiction;
        const auto own_ticks = [&](const std::vector<double>& values) {
            return std::vector<double>(values.begin() + cut, values.end());
        };
        const std::optional<ReachContradiction> held =
            held_contradiction(approach, cut, c.rows, own_ticks(model.magnitude), own_ticks(model.friction));
        if (c.name == "one state") {  // 0.283 from the start, out of the 0.25 reach: not a relation between the rows
            EXPECT_TRUE(own);
            EXPECT_FALSE(held);
            continue;
        }
        ASSERT_EQ(c.reason.has_value(), own.has_value());
        ASSERT_EQ(c.reason.has_value(), held.has_value());
        if (!held) continue;
        EXPECT_EQ(*c.reason, held->reason);
        EXPECT_EQ(own->reason, held->reason);
        EXPECT_EQ(c.state, held->state);
        EXPECT_EQ(own->state, held->state);
        if (c.reason == ProofReason::norm_reach_contradiction) EXPECT_EQ(own->previous_state, held->previous_state);
    }
}

}  // namespace
}  // namespace pkc
