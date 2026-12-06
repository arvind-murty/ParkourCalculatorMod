#include "pkc/envelopes.hpp"

#include <set>
#include <string>

#include <gtest/gtest.h>

#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::expected;
using test::identical;
using test::key;

// reachable_envelopes reproduces the recorded envelopes on the Real11 analyses, their widened initial intervals and
// their blocked walls.
TEST(EnvelopeTests, Real11AnalysesBuildAsRecorded) {
    const Value g = expected("envelopes");
    std::set<std::string> reasons;
    for (const Value& row : items(key(g, "cases"))) {
        const Value& parent = key(row, "parentTicks");
        const std::optional<std::int64_t> parent_ticks =
            is_null(parent) ? std::nullopt : std::optional<std::int64_t>(std::get<std::int64_t>(parent.data));
        const Value& y = key(row, "y");
        const std::optional<std::vector<double>> heights = is_null(y) ? std::nullopt : std::optional(nums(y));
        const Value actual =
            to_value(reachable_envelopes(model_from_value(key(row, "problem")), heights, parent_ticks));
        EXPECT_TRUE(identical(key(row, "expected"), actual));
        const Value& contradiction = key(key(row, "expected"), "contradiction");
        reasons.insert(is_null(contradiction) ? "" : as_text(key(contradiction, "reason")));
    }
    EXPECT_TRUE(reasons.count(""));
    EXPECT_TRUE(reasons.count("interval_reach_contradiction"));
}

}  // namespace
}  // namespace pkc
