#include "pkc/envelopes.hpp"

#include <set>
#include <string>

#include <gtest/gtest.h>

#include "support/values.hpp"

namespace pkc {
namespace {

using test::golden;
using test::identical;
using test::key;

// Native reachable_envelopes must equal the Python function's result (without its aliased `model`) on the Real11
// analyses, their widened initial intervals and their blocked walls.
TEST(EnvelopeTests, Real11AnalysesBuildLikePython) {
    const Value g = golden("native_core/envelopes");
    std::set<std::string> reasons;
    for (const Value& row : items(key(g, "cases"))) {
        const Value& parent = key(row, "parentTicks");
        const std::optional<std::int64_t> parent_ticks =
            is_null(parent) ? std::nullopt : std::optional<std::int64_t>(std::get<std::int64_t>(parent.data));
        const Value actual = reachable_envelopes(key(row, "problem"), key(row, "y"), parent_ticks);
        EXPECT_TRUE(identical(key(row, "expected"), actual));
        const Value& contradiction = key(key(row, "expected"), "contradiction");
        reasons.insert(is_null(contradiction) ? "" : as_text(key(contradiction, "reason")));
    }
    EXPECT_TRUE(reasons.count(""));
    EXPECT_TRUE(reasons.count("interval_reach_contradiction"));
}

}  // namespace
}  // namespace pkc
