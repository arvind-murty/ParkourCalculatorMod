#include "pkc/search/comparison.hpp"

#include <set>
#include <string>

#include <gtest/gtest.h>

#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

Value label(std::int64_t t, std::int64_t j, std::int64_t r, const std::string& mode = "ordinary",
            const std::string& identity = "candidate", const std::string& context = "span") {
    return object({{"id", text(identity)}, {"T", integer_value(t)}, {"start", integer_value(0)}, {"J", integer_value(j)},
                   {"R", integer_value(r)}, {"A", integer_value(t - j - r)}, {"mode", text(mode)},
                   {"tickCost", integer_value(mode == "turnaround" ? t - j - r : r)},
                   {"comparisonContext", text(context)}, {"basis", text("anchor_arrival")}, {"validated", boolean(true)}});
}

Value with_field(const Value& row, const std::string& name, Value value) { return object(with(fields(row), name, value)); }

const Object& context() {
    static const Object c = fields(json(R"({"purpose": "hard_anchor", "backend": "automatic_anchor", "hardLatched": true,
                                           "localDeferralEnabled": true, "comparisonContextId": "span"})"));
    return c;
}

Value compare(const Value& candidate, const Value& peer = kNull, const Object& c = context(),
              const Value& incumbent = kNull) {
    return compare_candidates(candidate, peer, c, incumbent);
}

std::string action(const Value& verdict) { return as_text(key(verdict, "action")); }

Value head(const Value& key_value, std::size_t n = 3) {
    const Array& all = items(key_value);
    return array(Array(all.begin(), all.begin() + static_cast<std::ptrdiff_t>(n)));
}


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

Value counts(const Value& c, std::initializer_list<const char*> names) {
    Object out;
    for (const char* name : names) out.emplace_back(name, key(c, name));
    return object(out);
}

TEST(CandidateComparisonTests, LaterReal11PreparationIsProtectedWithoutFeasibilityFallback) {
    const Value fast = label(17, 1, 8, "ordinary", "initial8"), chained = label(21, 2, 0, "ordinary", "initial0");
    const Value verdict = compare(chained, fast);
    EXPECT_EQ("keep_protected", action(verdict));
    std::set<std::string> reasons;
    for (const Value& r : items(key(verdict, "protectionReasons"))) reasons.insert(as_text(r));
    EXPECT_EQ((std::set<std::string>{"more_jump_inputs", "fewer_run_inputs"}), reasons);
    EXPECT_TRUE(py_eq(json("[17, -1, 8]"), head(priority_key(fast))));
    EXPECT_TRUE(py_eq(json("[21, -2, 0]"), head(priority_key(chained))));
}

TEST(CandidateComparisonTests, EachStructuralGuardIsIndependent) {
    const Value peer = label(20, 1, 8);
    EXPECT_TRUE(py_eq(json(R"(["more_jump_inputs"])"), key(compare(label(21, 2, 9), peer), "protectionReasons")));
    EXPECT_TRUE(py_eq(json(R"(["fewer_run_inputs"])"), key(compare(label(21, 1, 7), peer), "protectionReasons")));
}

TEST(CandidateComparisonTests, MoreAirAloneDoesNotProtectAnOrdinaryCandidate) {
    EXPECT_EQ("defer_preparation", action(compare(label(21, 1, 0), label(20, 1, 0))));
}

TEST(CandidateComparisonTests, TurnaroundProtectsFewerAirNotRawMoreRun) {
    const Value peer = label(20, 1, 10, "turnaround");
    const Value better_air = label(21, 1, 12, "turnaround"), extra_run = label(21, 1, 11, "turnaround");
    EXPECT_TRUE(py_eq(json(R"(["fewer_air_inputs"])"), key(compare(better_air, peer), "protectionReasons")));
    EXPECT_EQ("defer_preparation", action(compare(extra_run, peer)));
    EXPECT_TRUE(py_eq(json("[21, -1, 8]"), head(priority_key(better_air))));
}

TEST(CandidateComparisonTests, EqualTimeAndIncompatibleModesOrIncomingHistoriesStayLive) {
    const Value peer = label(20, 2, 0);
    EXPECT_EQ("keep_equal_time", action(compare(label(20, 1, 1), peer)));
    EXPECT_EQ("keep_incomparable", action(compare(label(21, 1, 1, "ordinary", "candidate", "other"), peer)));
    EXPECT_EQ("keep_incomparable", action(compare(label(21, 1, 1, "turnaround"), peer)));
}

TEST(CandidateComparisonTests, UnlatchedAndDisabledContextsSkipPeerWorkButStillCheckFinish) {
    for (const char* field : {"hardLatched", "localDeferralEnabled"}) {
        const Object c = with(context(), field, boolean(false));
        const Value decision = compare(label(21, 1, 1), label(20, 1, 1), c);
        EXPECT_EQ("keep", action(decision));
        EXPECT_FALSE(py_truthy(key(decision, "peerLookupAllowed")));
        EXPECT_EQ("exclude_bound", action(compare(label(21, 1, 1), kNull, c, json(R"({"T": 20})"))));
    }
}

TEST(CandidateComparisonTests, FinishBoundOverridesLocalProtectionAndKeepsEquality) {
    Value candidate = with_field(label(21, 2, 0), "remainingFinishBound", json(R"({"ticks": 43, "proofIds": ["flight"]})"));
    EXPECT_EQ("exclude_bound", action(compare(candidate, label(17, 1, 8), context(), json(R"({"T": 63})"))));
    EXPECT_EQ("keep_protected", action(compare(candidate, label(17, 1, 8), context(), json(R"({"T": 64})"))));
    candidate = with_field(candidate, "remainingFinishBound", json(R"({"ticks": 0})"));
    EXPECT_NE("exclude_bound", action(compare(candidate, kNull, context(), json(R"({"T": 21})"))));
}

TEST(CandidateComparisonTests, PartialPrefixCannotBeDeferredAgainstACompleteArrival) {
    const Value candidate = with_field(label(25, 1, 9), "basis", text("open_prefix"));
    EXPECT_EQ("keep_incomparable", action(compare(candidate, label(17, 1, 8))));
    EXPECT_EQ("exclude_bound", action(compare(candidate, kNull, context(), json(R"({"T": 24})"))));
}

TEST(CandidateComparisonTests, UnvalidatedPeerDoesNotCreateNewExclusions) {
    const Value candidate = label(21, 1, 9);
    EXPECT_EQ("keep_incomparable", action(compare(candidate, with_field(label(20, 1, 8), "validated", boolean(false)))));
}

TEST(CandidateComparisonTests, IntervalCountsCancelledGroundImpulsesAndIgnoredAirPresses) {
    const Program program = profile_only(json(R"({"duration": 5, "grounded": [true, true, false, false, true, true],
                                                  "jump": [false, true, true, false, true]})"));
    Value c = comparison_label(program, 1, std::nullopt, "", "turnaround", {}, {});
    EXPECT_TRUE(py_eq(json(R"({"T": 5, "J": 2, "R": 0, "A": 2, "start": 1})"), counts(c, {"T", "J", "R", "A", "start"})));
    EXPECT_TRUE(py_eq(json("[5, -2, 2]"), head(priority_key(c))));
    c = comparison_label(program, 1, 4, "", "ordinary", {}, {});
    EXPECT_TRUE(py_eq(json(R"({"T": 4, "J": 1, "R": 0, "A": 2})"), counts(c, {"T", "J", "R", "A"})));
}

TEST(CandidateComparisonTests, MissingCountMetadataIsNotZeroForPeerPruning) {
    const Value missing = comparison_label(profile_only(json(R"({"duration": 21})")), 0, std::nullopt, "", "ordinary", {}, {});
    EXPECT_TRUE(is_null(key(missing, "J")));
    EXPECT_EQ("keep_incomparable", action(compare(missing, label(17, 1, 8))));
    EXPECT_EQ("exclude_bound", action(compare(missing, kNull, context(), json(R"({"T": 20})"))));
}

}  // namespace
}  // namespace pkc
