#include "pkc/scene/ladders.hpp"

#include <string>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

// ---- LadderGeometryTests (tests/unit/movement/test_ladder_bridge.py)

TEST(LadderGeometryTests, ColumnsPreserveHolesAndSignedFrontSideChannels) {
    const Value columns = ladder_columns(json("[[0, 0, 0], [0, 1, 0], [0, 3, 0], [1, 1, 0]]"));
    Array heights;
    for (const Value& c : items(columns)) heights.push_back(array({key(c, "minY"), key(c, "maxY")}));
    EXPECT_TRUE(py_eq(json("[[0, 2], [3, 4], [1, 2]]"), array(heights)));
    const Value walls = climb_walls(items(columns).at(0), json("[[1, 0, 0, 2, 4, 1]]"));
    EXPECT_EQ(1u, items(walls).size());
    const Value channels = entry_channels(items(columns).at(0), items(walls).at(0));
    Array labels;
    for (const Value& c : items(channels)) labels.push_back(array({key(c, "family"), key(c, "axis"), key(c, "direction")}));
    EXPECT_TRUE(py_eq(json(R"([["front", "X", -1], ["side", "Z", -1], ["side", "Z", 1]])"), array(labels)));
}

}  // namespace
}  // namespace pkc
