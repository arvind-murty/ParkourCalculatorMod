#include "pkc/envelopes.hpp"

#include <algorithm>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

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

}  // namespace
}  // namespace pkc
