#include "pkc/search/comparison.hpp"

#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;

ComparisonLabel label(std::int64_t t, std::int64_t j, std::int64_t r, const std::string& mode = "ordinary",
                      const std::string& identity = "candidate", const std::string& context = "span") {
    ComparisonLabel l;
    l.id = identity;
    l.T = t;
    l.mode = mode;
    l.J.value = j;
    l.R.value = r;
    l.A.value = t - j - r;
    l.tick_cost.value = mode == "turnaround" ? t - j - r : r;
    l.comparison_context = context;
    l.basis = "anchor_arrival";
    l.validated = true;
    return l;
}

ComparisonContext context() { return {"automatic_anchor", true, true, {std::string("span")}}; }

ComparisonDecision compare(const ComparisonLabel& candidate, const ComparisonLabel* peer = nullptr,
                           const ComparisonContext& c = context(),
                           std::optional<std::int64_t> incumbent = std::nullopt) {
    return compare_candidates(candidate, peer, c, incumbent);
}

ComparisonDecision compare(const ComparisonLabel& candidate, const ComparisonLabel& peer,
                           const ComparisonContext& c = context()) {
    return compare_candidates(candidate, &peer, c, std::nullopt);
}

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

using Strings = std::vector<std::string>;

TEST(CandidateComparisonTests, LaterReal11PreparationIsProtectedWithoutFeasibilityFallback) {
    const ComparisonLabel fast = label(17, 1, 8, "ordinary", "initial8");
    const ComparisonLabel chained = label(21, 2, 0, "ordinary", "initial0");
    const ComparisonDecision verdict = compare(chained, fast);
    EXPECT_EQ("keep_protected", verdict.action);
    const std::set<std::string> reasons(verdict.protection_reasons.begin(), verdict.protection_reasons.end());
    EXPECT_EQ((std::set<std::string>{"more_jump_inputs", "fewer_run_inputs"}), reasons);
    EXPECT_EQ((Head{17, -1, 8}), head(priority_key(fast)));
    EXPECT_EQ((Head{21, -2, 0}), head(priority_key(chained)));
}

TEST(CandidateComparisonTests, EachStructuralGuardIsIndependent) {
    const ComparisonLabel peer = label(20, 1, 8);
    EXPECT_EQ(Strings{"more_jump_inputs"}, compare(label(21, 2, 9), peer).protection_reasons);
    EXPECT_EQ(Strings{"fewer_run_inputs"}, compare(label(21, 1, 7), peer).protection_reasons);
}

TEST(CandidateComparisonTests, MoreAirAloneDoesNotProtectAnOrdinaryCandidate) {
    EXPECT_EQ("defer_preparation", compare(label(21, 1, 0), label(20, 1, 0)).action);
}

TEST(CandidateComparisonTests, TurnaroundProtectsFewerAirNotRawMoreRun) {
    const ComparisonLabel peer = label(20, 1, 10, "turnaround");
    const ComparisonLabel better_air = label(21, 1, 12, "turnaround"), extra_run = label(21, 1, 11, "turnaround");
    EXPECT_EQ(Strings{"fewer_air_inputs"}, compare(better_air, peer).protection_reasons);
    EXPECT_EQ("defer_preparation", compare(extra_run, peer).action);
    EXPECT_EQ((Head{21, -1, 8}), head(priority_key(better_air)));
}

TEST(CandidateComparisonTests, EqualTimeAndIncompatibleModesOrIncomingHistoriesStayLive) {
    const ComparisonLabel peer = label(20, 2, 0);
    EXPECT_EQ("keep_equal_time", compare(label(20, 1, 1), peer).action);
    EXPECT_EQ("keep_incomparable", compare(label(21, 1, 1, "ordinary", "candidate", "other"), peer).action);
    EXPECT_EQ("keep_incomparable", compare(label(21, 1, 1, "turnaround"), peer).action);
}

TEST(CandidateComparisonTests, UnlatchedAndDisabledContextsSkipPeerWorkButStillCheckFinish) {
    for (bool ComparisonContext::* field :
         {&ComparisonContext::hard_latched, &ComparisonContext::local_deferral_enabled}) {
        ComparisonContext c = context();
        c.*field = false;
        const ComparisonDecision decision = compare(label(21, 1, 1), label(20, 1, 1), c);
        EXPECT_EQ("keep", decision.action);
        EXPECT_FALSE(decision.peer_lookup_allowed);
        EXPECT_EQ("exclude_bound", compare(label(21, 1, 1), nullptr, c, 20).action);
    }
}

TEST(CandidateComparisonTests, FinishBoundOverridesLocalProtectionAndKeepsEquality) {
    ComparisonLabel candidate = label(21, 2, 0);
    candidate.remaining_finish_bound = RemainingFinishBound{43, {"flight"}};
    const ComparisonLabel peer = label(17, 1, 8);
    EXPECT_EQ("exclude_bound", compare(candidate, &peer, context(), 63).action);
    EXPECT_EQ("keep_protected", compare(candidate, &peer, context(), 64).action);
    candidate.remaining_finish_bound = RemainingFinishBound{0, {}};
    EXPECT_NE("exclude_bound", compare(candidate, nullptr, context(), 21).action);
}

TEST(CandidateComparisonTests, PartialPrefixCannotBeDeferredAgainstACompleteArrival) {
    ComparisonLabel candidate = label(25, 1, 9);
    candidate.basis = "open_prefix";
    EXPECT_EQ("keep_incomparable", compare(candidate, label(17, 1, 8)).action);
    EXPECT_EQ("exclude_bound", compare(candidate, nullptr, context(), 24).action);
}

TEST(CandidateComparisonTests, UnvalidatedPeerDoesNotCreateNewExclusions) {
    ComparisonLabel peer = label(20, 1, 8);
    peer.validated = false;
    EXPECT_EQ("keep_incomparable", compare(label(21, 1, 9), peer).action);
}

TEST(CandidateComparisonTests, IntervalCountsCancelledGroundImpulsesAndIgnoredAirPresses) {
    const Program program = profile_only(json(R"({"duration": 5, "grounded": [true, true, false, false, true, true],
                                                  "jump": [false, true, true, false, true]})"));
    ComparisonLabel c = comparison_label(program, 1, std::nullopt, "", "turnaround");
    using Counts = std::tuple<std::int64_t, std::optional<std::int64_t>, std::optional<std::int64_t>,
                              std::optional<std::int64_t>, std::int64_t>;
    EXPECT_EQ((Counts{5, 2, 0, 2, 1}), (Counts{c.T, c.J.value, c.R.value, c.A.value, c.start}));
    EXPECT_EQ((Head{5, -2, 2}), head(priority_key(c)));
    c = comparison_label(program, 1, 4, "", "ordinary");
    EXPECT_EQ((Counts{4, 1, 0, 2, 1}), (Counts{c.T, c.J.value, c.R.value, c.A.value, c.start}));
}

TEST(CandidateComparisonTests, MissingCountMetadataIsNotZeroForPeerPruning) {
    const ComparisonLabel missing =
        comparison_label(profile_only(json(R"({"duration": 21})")), 0, std::nullopt, "", "ordinary");
    EXPECT_FALSE(missing.J.value);
    EXPECT_EQ("keep_incomparable", compare(missing, label(17, 1, 8)).action);
    EXPECT_EQ("exclude_bound", compare(missing, nullptr, context(), 20).action);
}

}  // namespace
}  // namespace pkc
