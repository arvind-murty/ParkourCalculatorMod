#include "pkc/frame/sweep.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/frame/natural_jump.hpp"
#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::number;

// natural_jump_test's flat sprint jump: from (1.5, 2.5) moving +X with a drift toward -Z, aimed at (4, 2.5); its aimed
// path runs at about z 2.5 and lands near (4.32, 2.58), and turning left (counterclockwise) moves it toward +Z.
Value coefficients() {
    return json(R"({"magnitude": [0.3274, 0.026, 0.026, 0.026, 0.026, 0.026],
                    "friction": [0.91, 0.91, 0.91, 0.91, 0.91, 0.91]})");
}
Value start() { return json(R"({"position": [1.5, 2.5], "velocity": [0.2, -0.08]})"); }
Value target() { return json("[4.0, 2.5]"); }

constexpr double kStep = M_PI / 36;

struct Pillar {
    std::int64_t id;
    double x0, z0, x1, z1;
};

// Whether the segment a..b enters the open box (the slab test), as a scene check sweeps each move.
bool crosses(const Array& a, const Array& b, const Pillar& p) {
    double from = 0., to = 1.;
    for (const auto& [axis, lo, hi] : {std::tuple{0, p.x0, p.x1}, std::tuple{1, p.z0, p.z1}}) {
        const double start = number(a[axis]), step = number(b[axis]) - start;
        if (step == 0.) {
            if (start <= lo || start >= hi) return false;
            continue;
        }
        const double t1 = (lo - start) / step, t2 = (hi - start) / step;
        from = std::max(from, std::min(t1, t2));
        to = std::min(to, std::max(t1, t2));
    }
    return from < to;
}

// A scene check over pillars: the first move entering one hits it.
std::function<Value(const Value&)> pillars(std::vector<Pillar> all) {
    return [all](const Value& jump) -> Value {
        const Array& positions = items(key(jump, "positions"));
        for (std::size_t t = 1; t < positions.size(); ++t) {
            for (const Pillar& p : all)
                if (crosses(items(positions[t - 1]), items(positions[t]), p))
                    return object({{"solid", integer_value(p.id)},
                                   {"tick", integer_value(static_cast<std::int64_t>(t) - 1)},
                                   {"axis", integer_value(0)},
                                   {"reason", text("scene_collision")},
                                   {"corners", array({array({real(p.x0), real(p.z0)}), array({real(p.x0), real(p.z1)}),
                                                      array({real(p.x1), real(p.z0)}), array({real(p.x1), real(p.z1)})})}});
        }
        return kNull;
    };
}

const Pillar kOnTheLine{7, 2.8, 2.3, 3.2, 2.7};  // the aimed path and up to 10 degrees either way hit it
const Pillar kUpLeft{8, 3.0, 3.0, 3.3, 3.25};    // the paths 25 to 35 degrees left hit it
const Pillar kDownRight{9, 3.2, 1.5, 3.6, 1.8};  // the path 40 degrees right hits it
const Pillar kAlongside{10, 2.4, 2.52, 3.4, 3.0};  // its -z face lies along the aimed path, which clips it

// The jump held at `turn` off the aimed heading.
Value turned(const Value& swept, double turn, const Value& rows) {
    return frame::natural_jump_at(start(), coefficients(), number(key(key(swept, "aimed"), "heading")) + turn, target(),
                                  rows);
}

const Array& stops(const Value& swept, const char* side) { return items(key(key(swept, side), "stops")); }
const Array& samples(const Value& swept, const char* side) { return items(key(key(swept, side), "samples")); }

TEST(SweepTests, ALandingAimedJumpWithNothingInTheWayHasNoStopsAndSamplesTo90Degrees) {
    const Value rows = json(R"([{"mode": "X", "t1": 6, "cmp": "GE", "rhs": -10}, {"mode": "X", "t1": 6, "cmp": "LE", "rhs": 20},
                                {"mode": "Z", "t1": 6, "cmp": "GE", "rhs": -10}, {"mode": "Z", "t1": 6, "cmp": "LE", "rhs": 20}])");
    const Value swept = frame::sweep(start(), coefficients(), target(), rows, pillars({}));
    EXPECT_EQ(1., number(key(key(swept, "aimed"), "fit")));
    for (const char* side : {"left", "right"}) {
        EXPECT_TRUE(stops(swept, side).empty());
        ASSERT_EQ(18u, samples(swept, side).size());
        for (const Value& s : samples(swept, side)) EXPECT_LE(std::fabs(number(key(s, "turn"))), M_PI / 2 + 1e-12);
    }
    EXPECT_NEAR(M_PI / 2, number(key(samples(swept, "left").back(), "turn")), 1e-12);
    EXPECT_NEAR(-M_PI / 2, number(key(samples(swept, "right").back(), "turn")), 1e-12);
}

// The aimed landing passes the region's +Z edge: turning right lands, turning left never does.
TEST(SweepTests, ASidewaysOvershootLandsOnOneSideAndOffersTheBestFitOnTheOther) {
    const Value rows = json(R"([{"mode": "Z", "t1": 6, "cmp": "LE", "rhs": 2.5}])");
    const Value swept = frame::sweep(start(), coefficients(), target(), rows, pillars({}));
    ASSERT_LT(number(key(key(swept, "aimed"), "fit")), 1.);
    ASSERT_EQ(1u, stops(swept, "right").size());
    const Value& landing = stops(swept, "right")[0];
    EXPECT_EQ("landing", as_text(key(landing, "trigger")));
    EXPECT_EQ(1., number(key(landing, "fit")));
    const double turn = number(key(landing, "turn"));
    // Refined to an eighth of a step: a little nearer the aim, it does not land.
    EXPECT_LT(number(key(turned(swept, turn + kStep / 8, rows), "fit")), 1.);
    EXPECT_TRUE(json_equal(key(landing, "corner"), items(key(turned(swept, turn, rows), "positions"))[6]));

    ASSERT_EQ(1u, stops(swept, "left").size());
    const Value& best = stops(swept, "left")[0];
    EXPECT_EQ("best_fit", as_text(key(best, "trigger")));
    double most = 0.;
    for (const Value& s : samples(swept, "left")) most = std::max(most, number(key(s, "fit")));
    EXPECT_EQ(most, number(key(best, "fit")));
}

TEST(SweepTests, APillarOnTheAimedLineIsClearedOnBothSidesAtItsCorners) {
    const Value swept = frame::sweep(start(), coefficients(), target(), json("[]"), pillars({kOnTheLine}));
    EXPECT_EQ(7, as_int(key(key(key(swept, "aimed"), "hit"), "solid")));
    for (const auto& [side, sign, z] : {std::tuple{"left", 1., kOnTheLine.z1}, std::tuple{"right", -1., kOnTheLine.z0}}) {
        ASSERT_EQ(1u, stops(swept, side).size()) << side;
        const Value& stop = stops(swept, side)[0];
        EXPECT_EQ("obstacle", as_text(key(stop, "trigger")));
        EXPECT_TRUE(is_null(key(stop, "hit")));
        EXPECT_EQ(7, as_int(key(stop, "cleared")));
        // Refined to an eighth of a step: a little nearer the aim, it hits.
        EXPECT_FALSE(is_null(pillars({kOnTheLine})(turned(swept, number(key(stop, "turn")) - sign * kStep / 8, json("[]")))));
        EXPECT_EQ(z, number(items(key(stop, "corner"))[1])) << side;
        const Array& touched = items(key(stop, "touched"));
        EXPECT_TRUE(std::any_of(touched.begin(), touched.end(), [&](const Value& c) { return json_equal(c, key(stop, "corner")); }))
            << side;
    }
}

// Cleared flush along a face, the path touches both of its ends.
TEST(SweepTests, APathFlushAlongAFaceTouchesBothItsEnds) {
    const Value swept = frame::sweep(start(), coefficients(), target(), json("[]"), pillars({kAlongside}));
    ASSERT_EQ(1u, stops(swept, "right").size());
    const Value& stop = stops(swept, "right")[0];
    EXPECT_EQ(10, as_int(key(stop, "cleared")));
    EXPECT_TRUE(json_equal(array({array({real(kAlongside.x0), real(kAlongside.z0)}), array({real(kAlongside.x1), real(kAlongside.z0)})}),
                           key(stop, "touched")))
        << dumps(key(stop, "touched"), false, true);
}

// A region past the second pillar: the path that clears the first pillar does not land yet, so the walk goes on and
// clears the second too.
TEST(SweepTests, SuccessivePillarsGiveObstacleStopsInTurnOrder) {
    const Value rows = json(R"([{"mode": "Z", "t1": 6, "cmp": "GE", "rhs": 3.3}])");
    const Value swept = frame::sweep(start(), coefficients(), target(), rows, pillars({kOnTheLine, kUpLeft}));
    ASSERT_EQ(2u, stops(swept, "left").size());
    const Value &first = stops(swept, "left")[0], &second = stops(swept, "left")[1];
    EXPECT_EQ("obstacle", as_text(key(first, "trigger")));
    EXPECT_EQ(7, as_int(key(first, "cleared")));
    EXPECT_LT(number(key(first, "fit")), 1.);
    EXPECT_EQ("obstacle", as_text(key(second, "trigger")));
    EXPECT_EQ(8, as_int(key(second, "cleared")));
    EXPECT_EQ(1., number(key(second, "fit")));
    EXPECT_LT(number(key(first, "turn")), number(key(second, "turn")));
}

// The walk ends at the first clear landing: a pillar further round on that side is sampled but gives no stop.
TEST(SweepTests, TheWalkEndsAtTheFirstClearLanding) {
    const Value rows = json(R"([{"mode": "Z", "t1": 6, "cmp": "LE", "rhs": 2.5}])");
    const Value swept = frame::sweep(start(), coefficients(), target(), rows, pillars({kDownRight}));
    ASSERT_EQ(1u, stops(swept, "right").size());
    EXPECT_EQ("landing", as_text(key(stops(swept, "right")[0], "trigger")));
    bool sampled_hit = false;
    for (const Value& s : samples(swept, "right")) sampled_hit = sampled_hit || !is_null(key(s, "hit"));
    EXPECT_TRUE(sampled_hit);
}

}  // namespace
}  // namespace pkc
