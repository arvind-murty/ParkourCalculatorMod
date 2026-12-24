#include "pkc/spatial/cells.hpp"

#include <array>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

namespace pkc {
namespace {

TEST(NearestTests, NearestPreservesDisconnectedCoverAndStableTies) {
    const std::vector<NumBox> boxes{{0., 1., 0., 1., 1., 1.},
                                    {3., 1., 0., 4., 1., 1.}};
    const std::array<double, 3> point{2., 1., .5};
    EXPECT_EQ((std::array<double, 3>{1., 1., .5}), nearest(boxes, point));
    EXPECT_EQ((std::array<double, 3>{1., 1., .5}), nearest({boxes.rbegin(), boxes.rend()}, point));
}

TEST(NearestTests, NearestSetIsTheOverlapOrTheNearestEndAndKeepsTies) {
    const NumBox edge{0., 1., 5., 2., 1., 5.};  // x 0..2 at z 5
    // Overlapping along the edge: the overlap, at the box's z nearest it.
    EXPECT_EQ((std::vector<NumBox>{{1., 1., 3., 2., 1., 3.}}), nearest_set({{1., 1., 0., 4., 1., 3.}}, {edge}));
    // Not overlapping: the box's corner nearest the edge.
    EXPECT_EQ((std::vector<NumBox>{{3., 1., 3., 3., 1., 3.}}), nearest_set({{3., 1., 0., 4., 1., 3.}}, {edge}));
    // Two overlapping rectangles give one piece.
    EXPECT_EQ((std::vector<NumBox>{{0., 1., 3., 2., 1., 3.}}),
              nearest_set({{0., 1., 0., 1.5, 1., 3.}, {.5, 1., 1., 2., 1., 3.}}, {edge}));
    // Two disjoint pieces at one distance both stay.
    EXPECT_EQ((std::vector<NumBox>{{-1., 1., 3., -1., 1., 3.}, {3., 1., 3., 3., 1., 3.}}),
              nearest_set({{-2., 1., 0., -1., 1., 3.}, {3., 1., 0., 4., 1., 3.}}, {edge}));
    // A region unbounded in height takes the target's height.
    constexpr double inf = std::numeric_limits<double>::infinity();
    EXPECT_EQ((std::vector<NumBox>{{1., 1., 3., 2., 1., 3.}}), nearest_set({{1., -inf, 0., 4., inf, 3.}}, {edge}));
}

}  // namespace
}  // namespace pkc
