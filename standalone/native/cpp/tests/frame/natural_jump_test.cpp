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

using frame::JumpStart;
using frame::NaturalJump;

// A flat sprint jump's shape: the take-off tick's boosted acceleration, then air ticks.
Model coefficients() {
    Model model;
    model.magnitude = {0.3274, 0.026, 0.026, 0.026, 0.026, 0.026};
    model.friction = std::vector<double>(6, 0.91);
    return model;
}
// Moving +X with a sideways drift toward -Z.
const JumpStart kStart{{1.5, 2.5}, {0.2, -0.08}};

ConstraintRow row(ConstraintMode mode, std::int64_t t1, Comparison cmp, double rhs) {
    ConstraintRow r;
    r.mode = mode;
    r.t1 = t1;
    r.cmp = cmp;
    r.rhs = rhs;
    return r;
}

// The core's replay of `heading` held through the jump (the validator's base is the heading, its facing 0).
Candidate replay(double heading, const Model& model = coefficients()) {
    const std::size_t ticks = model.magnitude.size();
    Object problem = test::problem(static_cast<std::int64_t>(ticks));
    put(problem, "position", array({real(kStart.position[0]), real(kStart.position[1])}));
    put(problem, "velocity", array({real(kStart.velocity[0]), real(kStart.velocity[1])}));
    Array magnitude, friction;
    for (std::size_t t = 0; t < ticks; ++t) {
        magnitude.push_back(real(model.magnitude[t]));
        friction.push_back(real(model.friction[t]));
    }
    put(problem, "magnitude", array(std::move(magnitude)));
    put(problem, "friction", array(std::move(friction)));
    put(problem, "base", array(Array(ticks, real(heading))));
    return validate(prepare_problem(object(problem)), std::vector<double>(ticks, 0.));
}

// The coast point: where the replay ends without acceleration.
std::array<double, 2> coast() {
    Model rest = coefficients();
    rest.magnitude.assign(rest.magnitude.size(), 0.);
    return replay(0., rest).positions.back();
}

bool same(const NaturalJump& a, const NaturalJump& b) {
    return a.fits == b.fits && a.fit == b.fit && a.fit_tick == b.fit_tick && a.heading == b.heading &&
           a.positions == b.positions && a.velocities == b.velocities && a.distance == b.distance && a.miss == b.miss;
}

TEST(NaturalJumpTests, ItsPositionsAreTheCoreReplayOfItsHeading) {
    const NaturalJump jump = frame::natural_jump(kStart, coefficients(), {4.0, 2.5}, {});
    EXPECT_EQ(jump.positions, replay(jump.heading).positions);
}

TEST(NaturalJumpTests, AnUnconstrainedJumpHeadsFromTheCoastPointAtTheTarget) {
    // The drift carries the coast point below z = 2.5, so the heading turns toward +Z to correct it.
    const NaturalJump jump = frame::natural_jump(kStart, coefficients(), {4.0, 2.5}, {});
    EXPECT_TRUE(jump.fits);
    const auto [cx, cz] = coast();
    EXPECT_NEAR(jump.heading, std::atan2(2.5 - cz, 4.0 - cx), 1e-15);
    const std::array<double, 2>& landing = jump.positions.back();
    const double reach = std::hypot(landing[0] - cx, landing[1] - cz);
    EXPECT_NEAR(jump.distance, std::fabs(std::hypot(4.0 - cx, 2.5 - cz) - reach), 1e-12);
    EXPECT_EQ(0., jump.miss);
    EXPECT_EQ(1., jump.fit);
    EXPECT_FALSE(jump.fit_tick);
}

TEST(NaturalJumpTests, ItIsTheJumpHeldAtItsAimedHeading) {
    const std::vector<ConstraintRow> rows{row(ConstraintMode::x, 6, Comparison::less_equal, 2.5)};
    const NaturalJump jump = frame::natural_jump(kStart, coefficients(), {4.0, 2.5}, rows);
    EXPECT_TRUE(same(jump, frame::natural_jump_at(kStart, coefficients(), jump.heading, {4.0, 2.5}, rows)));
}

TEST(NaturalJumpTests, AnyHeldHeadingIsTheCoreReplayOfIt) {
    for (const double heading : {0.3, 2.0}) {
        const NaturalJump jump = frame::natural_jump_at(kStart, coefficients(), heading, {4.0, 2.5}, {});
        const Candidate core = replay(heading);
        EXPECT_EQ(jump.positions, core.positions);
        EXPECT_EQ(jump.velocities, core.velocity);
    }
}

TEST(NaturalJumpTests, RowsNeverTurnTheHeading) {
    const NaturalJump free = frame::natural_jump(kStart, coefficients(), {4.0, 2.5}, {});
    const NaturalJump held = frame::natural_jump(kStart, coefficients(), {4.0, 2.5},
                                                 {row(ConstraintMode::z, 6, Comparison::less_equal, 2.35)});
    EXPECT_EQ(free.heading, held.heading);
    EXPECT_EQ(free.positions, held.positions);
}

// Fit falls off with the miss over the jump's length, whichever side of the region the landing misses on.
TEST(NaturalJumpTests, ALandingPastTheRegionsFarEdgeLosesFitWithTheOvershoot) {
    // The region ends at x = 2.5, between the start (1.5, 2.5) and the landing.
    const NaturalJump jump = frame::natural_jump(kStart, coefficients(), {4.0, 2.5},
                                                 {row(ConstraintMode::x, 6, Comparison::less_equal, 2.5)});
    const auto [x, z] = jump.positions.back();
    ASSERT_GT(x, 2.5);
    EXPECT_FALSE(jump.fits);
    EXPECT_EQ(x - 2.5, jump.miss);
    EXPECT_EQ(1. - (x - 2.5) / std::hypot(x - 1.5, z - 2.5), jump.fit);
    EXPECT_EQ(std::optional<std::int64_t>{6}, jump.fit_tick);
}

TEST(NaturalJumpTests, ALandingShortOfTheRegionLosesFitWithTheShortfall) {
    const NaturalJump jump = frame::natural_jump(kStart, coefficients(), {9.0, 2.5},
                                                 {row(ConstraintMode::x, 6, Comparison::greater_equal, 5.0)});
    const auto [x, z] = jump.positions.back();
    ASSERT_LT(x, 5.0);
    EXPECT_FALSE(jump.fits);
    EXPECT_EQ(5.0 - x, jump.miss);
    EXPECT_EQ(1. - (5.0 - x) / std::hypot(x - 1.5, z - 2.5), jump.fit);
    EXPECT_GT(jump.fit, 0.);
}

TEST(NaturalJumpTests, AMissLongerThanTheJumpFloorsFitAtZero) {
    const NaturalJump jump = frame::natural_jump(kStart, coefficients(), {9.0, 2.5},
                                                 {row(ConstraintMode::x, 6, Comparison::greater_equal, 8.0)});
    EXPECT_FALSE(jump.fits);
    EXPECT_EQ(8.0 - jump.positions.back()[0], jump.miss);
    EXPECT_EQ(0., jump.fit);
}

}  // namespace
}  // namespace pkc
