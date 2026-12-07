#include "pkc/spatial/regions.hpp"

#include <array>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/spatial/cells.hpp"
#include "schema.hpp"
#include "support/spatial.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::json_eq;

using test::boxes_of;
using test::value_of;

Value cover_value(const std::vector<NumBox>& cover) {
    Array out;
    for (const NumBox& b : cover) out.push_back(value_of(b));
    return array(out);
}

Value cover(const Value& boxes) { return cover_value(canonical_cover(boxes_of(boxes))); }

using test::contains_point;

bool any_contains(const std::vector<NumBox>& cover, const std::array<double, 3>& point) {
    for (const NumBox& box : cover)
        if (contains_point(box, point)) return true;
    return false;
}

TEST(CanonicalCoverTests, CanonicalUnionDiscardsEncodingSeamsButKeepsHoleAndConcavity) {
    const Value whole = json("[[0, 1, 0, 2, 1, 1]]"), split = json("[[0, 1, 0, 1.3, 1, 1], [1, 1, 0, 2, 1, 1]]");
    EXPECT_TRUE(json_eq(cover(whole), cover(split)));
    const Value lshape = json("[[0, 1, 0, 1, 1, 3], [1, 1, 0, 3, 1, 1]]");
    const Value l_cover = cover(lshape);
    EXPECT_FALSE(any_contains(boxes_of(l_cover), {2, 1, 2}));
    const Value ring = json("[[0, 1, 0, 3, 1, 1], [0, 1, 2, 3, 1, 3], [0, 1, 1, 1, 1, 2], [2, 1, 1, 3, 1, 2]]");
    EXPECT_FALSE(any_contains(boxes_of(cover(ring)), {1.5, 1, 1.5}));
    const Value reversed = array(Array(items(lshape).rbegin(), items(lshape).rend()));
    EXPECT_TRUE(json_eq(l_cover, cover(reversed)));
}

TEST(CanonicalCoverTests, LinesPointsAndSliversAreDroppedButExactDoublesKept) {
    const Value boxes = array({json("[0, 1, 0, 1, 1, 1]"), json("[1, 1, 0, 2, 1, 0]"), json("[3, 1, 0, 3, 1, 0]"),
                               array({integer_value(5), integer_value(1), integer_value(0), real(5 + 1e-15),
                                      integer_value(1), integer_value(1)})});
    const Value c = cover(boxes);
    EXPECT_TRUE(json_eq(json("[[0, 1, 0, 1, 1, 1]]"), c));
    EXPECT_TRUE(json_eq(c, cover(c)));
    EXPECT_FALSE(json_eq(cover(json("[[0, 1, 0, 1, 1, 1]]")),
                       cover(array({array({integer_value(0), integer_value(1), integer_value(0),
                                           real(1.000000000000001), integer_value(1), integer_value(1)})}))));
}

}  // namespace
}  // namespace pkc
