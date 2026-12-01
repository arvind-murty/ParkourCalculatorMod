#include "pkc/search/bounds/remaining.hpp"

#include <gtest/gtest.h>

#include "search/anchors/guide_records.hpp"
#include "support/search.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

Value guide() {
    return json(R"({"anchors": ["s", "e", "n"], "points": [[0, 1, 0], [8, 1, 0], [14, 1, 0]],
                    "covers": {"s": [[0, 1, 0, 2, 1, 2]], "e": [[6, 1, 0, 10, 1, 2]], "n": [[12, 1, 0, 16, 1, 2]]}})");
}

Program program(const std::string& support, bool ground = true) {
    Program p;
    p.terminal_support.value = support;
    p.profile.duration = 8;
    p.profile.grounded = {ground};
    return p;
}

Value bound(const Value& guides, std::int64_t span, const Program& p, const Value& motion) {
    return codec::encode(remaining_bound(test::guide_plan(guides), span, p, test::motion(motion), {}, kNull));
}

TEST(AnchorTimeBoundTests, WideRegionsRelaxGuidesAndKeepMomentumSpeed) {
    const Value b = bound(guide(), 0, program("s"), json(R"({"movementAfterSupportCheck": 3.0})"));
    EXPECT_TRUE(json_eq(json("6.0"), key(b, "distanceLowerBound")));
    EXPECT_TRUE(json_eq(json("2"), key(b, "remainingTicks")));
    EXPECT_TRUE(json_eq(json("14.0"), key(b, "guideDistanceEstimate")));
}

TEST(AnchorTimeBoundTests, CompletedAnchorExcludesItsApproachAndFinalIsZero) {
    const Value g = guide(), m = json(R"({"movementAfterSupportCheck": 1.0})");
    EXPECT_TRUE(json_eq(json("2"), key(bound(g, 0, program("e"), m), "remainingTicks")));
    EXPECT_TRUE(json_eq(json("0"), key(bound(g, 1, program("n"), m), "remainingTicks")));
}

TEST(AnchorTimeBoundTests, AirborneEndpointIsNotPinnedToPreviousSupport) {
    const Value b = bound(guide(), 0, program("s", false), json(R"({"movementAfterSupportCheck": 1.0})"));
    EXPECT_TRUE(json_eq(json("2"), key(b, "remainingTicks")));
    Array sources;
    for (const Value& s : items(key(b, "segments"))) sources.push_back(key(s, "source"));
    EXPECT_TRUE(json_eq(json(R"(["e"])"), array(sources)));
}

TEST(AnchorTimeBoundTests, UnknownMotionFallsBackToZero) {
    EXPECT_TRUE(json_eq(json("0"), key(bound(guide(), 0, program("s"), json("{}")), "remainingTicks")));
}

TEST(AnchorTimeBoundTests, DiagonalAndTranslatedRegions) {
    const Value g = json(R"({"anchors": ["s", "e", "n"], "points": [[0, 1, 0], [8, 1, 0], [14, 1, 0]],
                             "covers": {"s": [[100, 1, 100, 101, 1, 101]], "e": [[104, 1, 105, 105, 1, 106]],
                                        "n": [[104, 1, 105, 105, 1, 106]]}})");
    const Value b = bound(g, 0, program("s"), json(R"({"movementAfterSupportCheck": 1.0})"));
    EXPECT_TRUE(json_eq(json("5.0"), key(b, "distanceLowerBound")));
    EXPECT_TRUE(json_eq(json("5"), key(b, "remainingTicks")));
}

}  // namespace
}  // namespace pkc
