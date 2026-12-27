#include "pkc/search/comparison.hpp"

#include <optional>
#include <string>
#include <tuple>

#include <gtest/gtest.h>

#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;

using Head = std::tuple<std::int64_t, std::int64_t, std::int64_t>;

Head head(const PriorityKey& key) { return {std::get<0>(key), std::get<1>(key), std::get<2>(key)}; }

Program profile_only(const Value& profile) {
    Program p;
    const Object& f = fields(profile);
    p.profile.duration = std::get<std::int64_t>(at(f, "duration").data);
    if (const Value* g = get(f, "grounded"))
        for (const Value& v : items(*g)) p.profile.grounded.push_back(std::get<bool>(v.data));
    if (const Value* j = get(f, "jump"))
        for (const Value& v : items(*j)) p.profile.jump.push_back(std::get<bool>(v.data));
    return p;
}

TEST(CandidateComparisonTests, AFinishThatCanStillTieTheBestIsNotExcluded) {
    EXPECT_EQ(std::nullopt, finish_bound(21, 43, 64));
    EXPECT_EQ(ExclusionReason::optimistic_remaining_time_exceeds_incumbent, finish_bound(21, 43, 63));
    EXPECT_EQ(std::nullopt, finish_bound(21, 0, 21));
    EXPECT_EQ(ExclusionReason::elapsed_inputs_exceed_incumbent_finish, finish_bound(21, 0, 20));
    EXPECT_EQ(ExclusionReason::elapsed_inputs_exceed_incumbent_finish, finish_bound(21, 43, 20));
}

TEST(CandidateComparisonTests, IntervalCountsCancelledGroundImpulsesAndIgnoredAirPresses) {
    const Program program = profile_only(json(R"({"duration": 5, "grounded": [true, true, false, false, true, true],
                                                  "jump": [false, true, true, false, true]})"));
    ComparisonLabel c = comparison_label(program, 1, std::nullopt, "", ComparisonMode::turnaround);
    using Counts = std::tuple<std::int64_t, std::optional<std::int64_t>, std::optional<std::int64_t>,
                              std::optional<std::int64_t>, std::int64_t>;
    EXPECT_EQ((Counts{5, 2, 0, 2, 1}), (Counts{c.T, c.J, c.R, c.A, c.start}));
    EXPECT_EQ((Head{5, -2, 2}), head(priority_key(c)));
    c = comparison_label(program, 1, 4, "", ComparisonMode::ordinary);
    EXPECT_EQ((Counts{4, 1, 0, 2, 1}), (Counts{c.T, c.J, c.R, c.A, c.start}));
    EXPECT_EQ((Head{4, -1, 0}), head(priority_key(c)));
}

TEST(CandidateComparisonTests, MissingCountsAreNotZero) {
    const ComparisonLabel missing =
        comparison_label(profile_only(json(R"({"duration": 21})")), 0, std::nullopt, "", ComparisonMode::ordinary);
    EXPECT_FALSE(missing.J);
    EXPECT_FALSE(missing.R);
    EXPECT_FALSE(missing.A);
}

}  // namespace
}  // namespace pkc
