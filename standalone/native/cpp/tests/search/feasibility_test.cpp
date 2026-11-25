// search/feasibility's solve_due, from tests/unit/search/test_anchor_dfs.py (AnchorDFSTests).
#include "pkc/search/feasibility.hpp"

#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

TEST(AnchorDFSTests, CompletedDecisionCadenceAndForcedAnchorOrTerminal) {
    for (const auto& [interval, expected] : {std::pair<std::int64_t, std::vector<std::int64_t>>{1, {1, 2, 3, 4}},
                                             std::pair<std::int64_t, std::vector<std::int64_t>>{2, {2, 4}},
                                             std::pair<std::int64_t, std::vector<std::int64_t>>{4, {4}}}) {
        std::vector<std::int64_t> solved;
        std::int64_t last = 0;
        for (std::int64_t depth : {1, 2, 3, 4}) {
            const Value p = object({{"decisionDepth", integer_value(depth)}, {"lastSolvedDepth", integer_value(last)}});
            if (solve_due(p, interval)) {
                solved.push_back(depth);
                last = depth;
            }
        }
        EXPECT_EQ(expected, solved);
    }
    // solve_due(..., forced=True) is not ported: the native solve_due has no `forced` (its callers decide that).
    EXPECT_FALSE(solve_due(json(R"({"decisionDepth": 1, "lastSolvedDepth": 1})"), 1));
}

}  // namespace
}  // namespace pkc
