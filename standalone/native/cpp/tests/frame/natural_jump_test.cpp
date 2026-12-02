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
    EXPECT_EQ(0., number(key(jump, "turn")));
}

TEST(NaturalJumpTests, ARowItCrossesHoldsTheHeadingAtTheRowsBound) {
    // The free heading lands above z = 2.35; the row allows only headings landing at or below it.
    const Value free = frame::natural_jump(start(), coefficients(), json("[4.0, 2.5]"), json("[]"));
    ASSERT_GT(number(items(items(key(free, "positions")).back())[1]), 2.35);
    const Value held = frame::natural_jump(start(), coefficients(), json("[4.0, 2.5]"),
                                           json(R"([{"mode": "Z", "t1": 6, "cmp": "LE", "rhs": 2.35}])"));
    EXPECT_TRUE(is_truthy(key(held, "fits")));
    EXPECT_NEAR(number(items(items(key(held, "positions")).back())[1]), 2.35, 1e-12);
    EXPECT_LT(number(key(held, "miss")), 1e-12);
    EXPECT_GT(number(key(held, "distance")), number(key(free, "distance")));
    EXPECT_NEAR(number(key(held, "turn")), std::fabs(number(key(held, "heading")) - number(key(free, "heading"))), 1e-15);
    // Turning further from the target only lands farther from it.
    for (const double away : {1e-3, 1e-2}) {
        const double heading = number(key(held, "heading")) - away;
        const Value turned = replay(heading);
        const Array& landing = items(items(key(turned, "positions")).back());
        EXPECT_GT(std::hypot(number(landing[0]) - 4.0, number(landing[1]) - 2.5), number(key(held, "distance")));
    }
}

TEST(NaturalJumpTests, ARegionOutOfReachDoesNotFitAndMeasuresTheMiss) {
    const Value jump = frame::natural_jump(start(), coefficients(), json("[9.0, 2.5]"),
                                           json(R"([{"mode": "X", "t1": 6, "cmp": "GE", "rhs": 8.0}])"));
    EXPECT_FALSE(is_truthy(key(jump, "fits")));
    const double landed = number(items(items(key(jump, "positions")).back())[0]);
    EXPECT_EQ(8.0 - landed, number(key(jump, "miss")));
}

}  // namespace
}  // namespace pkc
