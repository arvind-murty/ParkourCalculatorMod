// Solve outcomes and when a decision solve is due (search/feasibility.hpp).
#include "pkc/search/feasibility.hpp"

#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/search/repair.hpp"
#include "search/result_records.hpp"
#include "support/repair.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

TEST(FeasibilityTests, AnUnresolvedBranchIsAnInfeasibleCompletion) {
    const SolvePolicy policy = policy_spec(json(R"({"oracleRejection": true})"), false);
    const Value unknown = to_value(RepairBranch{{}, {}, {}, {}, BranchCause::uncertain_interactions, {}});
    const Value rejected = json(R"({"branch": "another branch", "oracleRejected": true})");
    const Object repair{
        {"unresolved", array({unknown})},
        {"completed", array({object({{"branch", text(branch_key({}))}, {"oracleRejected", boolean(false)}}),
                              rejected})},
        {"pending", json("[]")},
        {"constraintGeneration", json(R"({"exhausted": true})")}};
    const auto status = [&](const Object& r) {
        return codec::encode(outcome(test::solve_result(object({{"repairState", object(r)}})), "m", policy).status);
    };
    EXPECT_TRUE(json_eq(text("oracle_rejected"), status(repair)));
    EXPECT_TRUE(json_eq(text("oracle_rejected"), status(with(repair, "completed", json("[]")))));
    // A branch with other runnable work left is not decided yet.
    EXPECT_TRUE(json_eq(text("suspended"), status(with(repair, "pending", json("[{}]")))));
}

TEST(FeasibilityTests, CompletedDecisionCadenceAndForcedAnchorOrTerminal) {
    for (const auto& [interval, expected] : {std::pair<std::int64_t, std::vector<std::int64_t>>{1, {1, 2, 3, 4}},
                                             std::pair<std::int64_t, std::vector<std::int64_t>>{2, {2, 4}},
                                             std::pair<std::int64_t, std::vector<std::int64_t>>{4, {4}}}) {
        std::vector<std::int64_t> solved;
        std::int64_t last = 0;
        for (std::int64_t depth : {1, 2, 3, 4}) {
            SearchNotes notes;
            notes.decision_depth = depth;
            notes.last_solved_depth = last;
            if (solve_due(notes, interval)) {
                solved.push_back(depth);
                last = depth;
            }
        }
        EXPECT_EQ(expected, solved);
    }
    SearchNotes solved_here;
    solved_here.decision_depth = solved_here.last_solved_depth = 1;
    EXPECT_FALSE(solve_due(solved_here, 1));
}

}  // namespace
}  // namespace pkc
