#include "pkc/frame/sweep.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/frame/natural_jump.hpp"

namespace pkc {
namespace {

using frame::NaturalJump;
using frame::Sweep;
using frame::SweepHit;
using frame::SweepOption;
using frame::SweepStop;
using frame::SweepTrigger;
using Point = std::array<double, 2>;

// natural_jump_test's flat sprint jump: from (1.5, 2.5) moving +X with a drift toward -Z, aimed at (4, 2.5); its aimed
// path runs at about z 2.5 and lands near (4.32, 2.58), and turning left (counterclockwise) moves it toward +Z.
Model coefficients() {
    Model model;
    model.magnitude = {0.3274, 0.026, 0.026, 0.026, 0.026, 0.026};
    model.friction = std::vector<double>(6, 0.91);
    return model;
}
const frame::JumpStart kStart{{1.5, 2.5}, {0.2, -0.08}};
const Point kTarget{4.0, 2.5};

constexpr double kStep = M_PI / 36;

ConstraintRow row(ConstraintMode mode, Comparison cmp, double rhs) {
    ConstraintRow r;
    r.mode = mode;
    r.t1 = 6;
    r.cmp = cmp;
    r.rhs = rhs;
    return r;
}

struct Pillar {
    std::string id;
    double x0, z0, x1, z1;
};

// The face of the box the segment a..b enters (the slab test, as a scene check sweeps each move), or nullopt:
// [axis 0 or 2, its plane].
std::optional<std::pair<std::int64_t, double>> entered(const Point& a, const Point& b, const Pillar& p) {
    double from = 0., to = 1.;
    std::optional<std::pair<std::int64_t, double>> face;
    for (const auto& [axis, lo, hi] : {std::tuple{0, p.x0, p.x1}, std::tuple{1, p.z0, p.z1}}) {
        const double start = a[axis], step = b[axis] - start;
        if (step == 0.) {
            if (start <= lo || start >= hi) return std::nullopt;
            continue;
        }
        const double t1 = (lo - start) / step, t2 = (hi - start) / step;
        if (std::min(t1, t2) > from) {
            from = std::min(t1, t2);
            face = {axis == 0 ? 0 : 2, step > 0 ? lo : hi};
        }
        to = std::min(to, std::max(t1, t2));
    }
    return from < to && face ? face : std::nullopt;
}

// A scene check over pillars: the first move entering one hits the face it enters through, whose two ends are the
// hit's corners.
std::function<std::optional<SweepHit>(const NaturalJump&)> pillars(std::vector<Pillar> all) {
    return [all](const NaturalJump& jump) -> std::optional<SweepHit> {
        for (std::size_t t = 1; t < jump.positions.size(); ++t)
            for (const Pillar& p : all)
                if (const auto face = entered(jump.positions[t - 1], jump.positions[t], p)) {
                    const auto [axis, plane] = *face;
                    SweepHit hit;
                    hit.face = p.id + (axis == 0 ? "x" : "z") + std::to_string(plane);
                    hit.rectangle = 0;
                    hit.tick = static_cast<std::int64_t>(t) - 1;
                    hit.axis = axis;
                    hit.corners = axis == 0 ? std::vector<Point>{{plane, p.z0}, {plane, p.z1}}
                                            : std::vector<Point>{{p.x0, plane}, {p.x1, plane}};
                    return hit;
                }
        return std::nullopt;
    };
}

const Pillar kOnTheLine{"p7", 2.8, 2.3, 3.2, 2.7};     // the aimed path and up to 10 degrees either way hit it
const Pillar kUpLeft{"p8", 3.0, 3.0, 3.3, 3.25};       // the paths 25 to 35 degrees left hit it
const Pillar kDownRight{"p9", 3.2, 1.5, 3.6, 1.8};     // the path 40 degrees right hits it
const Pillar kAlongside{"p10", 2.4, 2.52, 3.4, 3.0};   // its -z face lies along the aimed path, which clips it

// The jump held at `turn` off the aimed heading.
NaturalJump turned(const Sweep& swept, double turn, const std::vector<ConstraintRow>& rows) {
    return frame::natural_jump_at(kStart, coefficients(), swept.aimed.heading + turn, kTarget, rows);
}

bool starts_with(const std::optional<std::string>& face, const std::string& prefix) {
    return face && face->rfind(prefix, 0) == 0;
}

TEST(SweepTests, ALandingAimedJumpWithNothingInTheWayHasNoStopsAndSamplesTo90Degrees) {
    const std::vector<ConstraintRow> rows{row(ConstraintMode::x, Comparison::greater_equal, -10),
                                          row(ConstraintMode::x, Comparison::less_equal, 20),
                                          row(ConstraintMode::z, Comparison::greater_equal, -10),
                                          row(ConstraintMode::z, Comparison::less_equal, 20)};
    const Sweep swept = frame::sweep(kStart, coefficients(), kTarget, rows, pillars({}));
    EXPECT_EQ(1., swept.aimed.fit);
    for (const frame::SweepSide* side : {&swept.left, &swept.right}) {
        EXPECT_TRUE(side->stops.empty());
        ASSERT_EQ(18u, side->samples.size());
        for (const SweepOption& s : side->samples) EXPECT_LE(std::fabs(s.turn), M_PI / 2 + 1e-12);
    }
    EXPECT_NEAR(M_PI / 2, swept.left.samples.back().turn, 1e-12);
    EXPECT_NEAR(-M_PI / 2, swept.right.samples.back().turn, 1e-12);
}

// The aimed landing passes the region's +Z edge: turning right lands, turning left never does.
TEST(SweepTests, ASidewaysOvershootLandsOnOneSideAndOffersTheBestFitOnTheOther) {
    const std::vector<ConstraintRow> rows{row(ConstraintMode::z, Comparison::less_equal, 2.5)};
    const Sweep swept = frame::sweep(kStart, coefficients(), kTarget, rows, pillars({}));
    ASSERT_LT(swept.aimed.fit, 1.);
    ASSERT_EQ(1u, swept.right.stops.size());
    const SweepStop& landing = swept.right.stops[0];
    EXPECT_EQ(SweepTrigger::landing, landing.trigger);
    EXPECT_EQ(1., landing.option.fit);
    const double turn = landing.option.turn;
    // Refined to an eighth of a step: a little nearer the aim, it does not land.
    EXPECT_LT(turned(swept, turn + kStep / 8, rows).fit, 1.);
    EXPECT_EQ(landing.corner, turned(swept, turn, rows).positions[6]);

    ASSERT_EQ(1u, swept.left.stops.size());
    const SweepStop& best = swept.left.stops[0];
    EXPECT_EQ(SweepTrigger::best_fit, best.trigger);
    double most = 0.;
    for (const SweepOption& s : swept.left.samples) most = std::max(most, s.fit);
    EXPECT_EQ(most, best.option.fit);
}

TEST(SweepTests, APillarOnTheAimedLineIsClearedOnBothSidesAtItsCorners) {
    const Sweep swept = frame::sweep(kStart, coefficients(), kTarget, {}, pillars({kOnTheLine}));
    ASSERT_TRUE(swept.aimed.hit);
    EXPECT_TRUE(starts_with(swept.aimed.hit->face, "p7"));
    for (const auto& [side, sign, z] :
         {std::tuple{&swept.left, 1., kOnTheLine.z1}, std::tuple{&swept.right, -1., kOnTheLine.z0}}) {
        ASSERT_EQ(1u, side->stops.size()) << sign;
        const SweepStop& stop = side->stops[0];
        EXPECT_EQ(SweepTrigger::obstacle, stop.trigger);
        EXPECT_FALSE(stop.option.hit);
        EXPECT_TRUE(starts_with(stop.cleared, "p7"));
        // Refined to an eighth of a step: a little nearer the aim, it hits.
        EXPECT_TRUE(pillars({kOnTheLine})(turned(swept, stop.option.turn - sign * kStep / 8, {})));
        ASSERT_TRUE(stop.corner);
        EXPECT_EQ(z, (*stop.corner)[1]) << sign;
        EXPECT_TRUE(std::find(stop.touched->begin(), stop.touched->end(), *stop.corner) != stop.touched->end()) << sign;
    }
}

// Cleared flush along a face, the path touches both of its ends.
TEST(SweepTests, APathFlushAlongAFaceTouchesBothItsEnds) {
    const Sweep swept = frame::sweep(kStart, coefficients(), kTarget, {}, pillars({kAlongside}));
    ASSERT_EQ(1u, swept.right.stops.size());
    const SweepStop& stop = swept.right.stops[0];
    EXPECT_TRUE(starts_with(stop.cleared, "p10"));
    EXPECT_EQ((std::vector<Point>{{kAlongside.x0, kAlongside.z0}, {kAlongside.x1, kAlongside.z0}}), *stop.touched);
}

// A region past the second pillar: the path that clears the first pillar does not land yet, so the walk goes on and
// clears the second too.
TEST(SweepTests, SuccessivePillarsGiveObstacleStopsInTurnOrder) {
    const std::vector<ConstraintRow> rows{row(ConstraintMode::z, Comparison::greater_equal, 3.3)};
    const Sweep swept = frame::sweep(kStart, coefficients(), kTarget, rows, pillars({kOnTheLine, kUpLeft}));
    ASSERT_EQ(2u, swept.left.stops.size());
    const SweepStop &first = swept.left.stops[0], &second = swept.left.stops[1];
    EXPECT_EQ(SweepTrigger::obstacle, first.trigger);
    EXPECT_TRUE(starts_with(first.cleared, "p7"));
    EXPECT_LT(first.option.fit, 1.);
    EXPECT_EQ(SweepTrigger::obstacle, second.trigger);
    EXPECT_TRUE(starts_with(second.cleared, "p8"));
    EXPECT_EQ(1., second.option.fit);
    EXPECT_LT(first.option.turn, second.option.turn);
}

// The walk ends at the first clear landing: a pillar further round on that side is sampled but gives no stop.
TEST(SweepTests, TheWalkEndsAtTheFirstClearLanding) {
    const std::vector<ConstraintRow> rows{row(ConstraintMode::z, Comparison::less_equal, 2.5)};
    const Sweep swept = frame::sweep(kStart, coefficients(), kTarget, rows, pillars({kDownRight}));
    ASSERT_EQ(1u, swept.right.stops.size());
    EXPECT_EQ(SweepTrigger::landing, swept.right.stops[0].trigger);
    bool sampled_hit = false;
    for (const SweepOption& s : swept.right.samples) sampled_hit = sampled_hit || s.hit;
    EXPECT_TRUE(sampled_hit);
}

}  // namespace
}  // namespace pkc
