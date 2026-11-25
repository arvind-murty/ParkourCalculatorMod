#include "pkc/search/application.hpp"

#include <gtest/gtest.h>

#include "support/values.hpp"

namespace pkc {
namespace {

using test::golden;
using test::identical;
using test::key;

// transfer_bounds over a fresh native gate equals the Python on two ceiling scenes (a ceiling the launch can reach,
// and one it cannot) and the archived Real11 anchor contexts.
TEST(SolveEntryTests, TransferBoundsMatchPythonOnCeilingScenesAndReal11) {
    const Value g = golden("native_core/transfers");
    for (const Value& row : items(key(g, "cases")))
        EXPECT_TRUE(identical(key(row, "expected"), transfer_bounds(key(row, "scene"), key(row, "guides"), key(row, "motion"), kNull)));
    EXPECT_EQ(3u, items(key(g, "cases")).size());
}

}  // namespace
}  // namespace pkc
