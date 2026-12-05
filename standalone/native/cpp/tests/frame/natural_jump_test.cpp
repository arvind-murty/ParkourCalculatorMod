#include "pkc/frame/natural_jump.hpp"

#include <cmath>

#include <gtest/gtest.h>

#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"
#include "schema.hpp"
#include "support/numerics.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::number;

// A flat sprint jump's shape: the take-off tick's boosted acceleration, then air ticks.
// (Functions, not file-scope constants: json() must not run during static initialization.)
Value coefficients() {
    return json(R"({"magnitude": [0.3274, 0.026, 0.026, 0.026, 0.026, 0.026],
                    "friction": [0.91, 0.91, 0.91, 0.91, 0.91, 0.91]})");
}
// Moving +X with a sideways drift toward -Z.
Value start() { return json(R"({"position": [1.5, 2.5], "velocity": [0.2, -0.08]})"); }

// The core's replay of `heading` held through the jump (the validator's base is the heading, its facing 0).
Value replay(double heading, const Value& state = start(), const Value& model = coefficients()) {
    const std::size_t ticks = items(key(model, "magnitude")).size();
    Object problem = test::problem(static_cast<std::int64_t>(ticks));
    put(problem, "position", key(state, "position"));
    put(problem, "velocity", key(state, "velocity"));
    put(problem, "magnitude", key(model, "magnitude"));
    put(problem, "friction", key(model, "friction"));
    put(problem, "base", array(Array(ticks, real(heading))));
    return validate(prepare_problem(object(problem)), array(Array(ticks, real(0.))));
}

// The coast point: where the replay ends without acceleration.
std::array<double, 2> coast() {
    const Value rest = replay(0., start(), json(R"({"magnitude": [0, 0, 0, 0, 0, 0],
                                                    "friction": [0.91, 0.91, 0.91, 0.91, 0.91, 0.91]})"));
    const Array& last = items(items(key(rest, "positions")).back());
    return {number(last[0]), number(last[1])};
}

TEST(NaturalJumpTests, ItsPositionsAreTheCoreReplayOfItsHeading) {
    const Value jump = frame::natural_jump(start(), coefficients(), json("[4.0, 2.5]"), json("[]"));
    EXPECT_TRUE(json_equal(key(jump, "positions"), key(replay(number(key(jump, "heading"))), "positions")));
}

TEST(NaturalJumpTests, AnUnconstrainedJumpHeadsFromTheCoastPointAtTheTarget) {
    // The drift carries the coast point below z = 2.5, so the heading turns toward +Z to correct it.
    const Value jump = frame::natural_jump(start(), coefficients(), json("[4.0, 2.5]"), json("[]"));
    EXPECT_TRUE(is_truthy(key(jump, "fits")));
    const auto [cx, cz] = coast();
    EXPECT_NEAR(number(key(jump, "heading")), std::atan2(2.5 - cz, 4.0 - cx), 1e-15);
    const Array& landing = items(items(key(jump, "positions")).back());
    const double reach = std::hypot(number(landing[0]) - cx, number(landing[1]) - cz);
    EXPECT_NEAR(number(key(jump, "distance")), std::fabs(std::hypot(4.0 - cx, 2.5 - cz) - reach), 1e-12);
    EXPECT_EQ(0., number(key(jump, "miss")));
    EXPECT_EQ(1., number(key(jump, "fit")));
    EXPECT_TRUE(is_null(key(jump, "fitTick")));
}

TEST(NaturalJumpTests, ItIsTheJumpHeldAtItsAimedHeading) {
    const Value rows = json(R"([{"mode": "X", "t1": 6, "cmp": "LE", "rhs": 2.5}])");
    const Value jump = frame::natural_jump(start(), coefficients(), json("[4.0, 2.5]"), rows);
    EXPECT_TRUE(json_equal(jump, frame::natural_jump_at(start(), coefficients(), number(key(jump, "heading")),
                                                        json("[4.0, 2.5]"), rows)));
}

TEST(NaturalJumpTests, AnyHeldHeadingIsTheCoreReplayOfIt) {
    for (const double heading : {0.3, 2.0}) {
        const Value jump = frame::natural_jump_at(start(), coefficients(), heading, json("[4.0, 2.5]"), json("[]"));
        const Value core = replay(heading);
        EXPECT_TRUE(json_equal(key(jump, "positions"), key(core, "positions")));
        EXPECT_TRUE(json_equal(key(jump, "velocities"), key(core, "velocity")));
    }
}

TEST(NaturalJumpTests, RowsNeverTurnTheHeading) {
    const Value free = frame::natural_jump(start(), coefficients(), json("[4.0, 2.5]"), json("[]"));
    const Value held = frame::natural_jump(start(), coefficients(), json("[4.0, 2.5]"),
                                           json(R"([{"mode": "Z", "t1": 6, "cmp": "LE", "rhs": 2.35}])"));
    EXPECT_EQ(number(key(free, "heading")), number(key(held, "heading")));
    EXPECT_TRUE(json_equal(key(free, "positions"), key(held, "positions")));
}

// Fit falls off with the miss over the jump's length, whichever side of the region the landing misses on.
TEST(NaturalJumpTests, ALandingPastTheRegionsFarEdgeLosesFitWithTheOvershoot) {
    // The region ends at x = 2.5, between the start (1.5, 2.5) and the landing.
    const Value jump = frame::natural_jump(start(), coefficients(), json("[4.0, 2.5]"),
                                           json(R"([{"mode": "X", "t1": 6, "cmp": "LE", "rhs": 2.5}])"));
    const Array& landing = items(items(key(jump, "positions")).back());
    const double x = number(landing[0]), z = number(landing[1]);
    ASSERT_GT(x, 2.5);
    EXPECT_FALSE(is_truthy(key(jump, "fits")));
    EXPECT_EQ(x - 2.5, number(key(jump, "miss")));
    EXPECT_EQ(1. - (x - 2.5) / std::hypot(x - 1.5, z - 2.5), number(key(jump, "fit")));
    EXPECT_EQ(6, as_int(key(jump, "fitTick")));
}

TEST(NaturalJumpTests, ALandingShortOfTheRegionLosesFitWithTheShortfall) {
    const Value jump = frame::natural_jump(start(), coefficients(), json("[9.0, 2.5]"),
                                           json(R"([{"mode": "X", "t1": 6, "cmp": "GE", "rhs": 5.0}])"));
    const Array& landing = items(items(key(jump, "positions")).back());
    const double x = number(landing[0]), z = number(landing[1]);
    ASSERT_LT(x, 5.0);
    EXPECT_FALSE(is_truthy(key(jump, "fits")));
    EXPECT_EQ(5.0 - x, number(key(jump, "miss")));
    EXPECT_EQ(1. - (5.0 - x) / std::hypot(x - 1.5, z - 2.5), number(key(jump, "fit")));
    EXPECT_GT(number(key(jump, "fit")), 0.);
}

TEST(NaturalJumpTests, AMissLongerThanTheJumpFloorsFitAtZero) {
    const Value jump = frame::natural_jump(start(), coefficients(), json("[9.0, 2.5]"),
                                           json(R"([{"mode": "X", "t1": 6, "cmp": "GE", "rhs": 8.0}])"));
    EXPECT_FALSE(is_truthy(key(jump, "fits")));
    const double landed = number(items(items(key(jump, "positions")).back())[0]);
    EXPECT_EQ(8.0 - landed, number(key(jump, "miss")));
    EXPECT_EQ(0., number(key(jump, "fit")));
}

}  // namespace
}  // namespace pkc
