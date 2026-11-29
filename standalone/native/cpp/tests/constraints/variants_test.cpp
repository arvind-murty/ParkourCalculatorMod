#include "pkc/constraints/variants.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <regex>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "constraints/variant_state.hpp"
#include "pkc/canonical.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/work.hpp"
#include "search/application_internal.hpp"
#include "support/values.hpp"
#include "support/variants.hpp"

namespace pkc {
namespace {

using test::envelopes;
using test::json;
using test::key;
using test::option_source;
using test::py_eq;
using test::reals;

using test::drain;
using test::list_of;

Value round_trip(const Value& v) { return json(dumps(v, false, false)); }  // json.loads(json.dumps(v, allow_nan=False))

using test::expect_invalid;

TEST(OptionKeyTests, SignedZeroAndNonpreferredExactTimingsRemainDistinct) {
    auto owner = option_source();
    const Value row = json(R"({"mode": "Z", "offset": 1, "cmp": "GE", "rhs": -0.0})");
    EXPECT_NE(owner->effective_key({row}), owner->effective_key({object(with(fields(row), "rhs", real(0.)))}));
    const std::vector<Value> options = drain(*owner);
    EXPECT_GT(options.size(), 1u);
    std::set<std::string> keys;
    for (const Value& o : options) keys.insert(owner->effective_key(items(key(o, "rows"))));
    EXPECT_EQ(options.size(), keys.size());
}

// The analyze calls an owner has made so far: each one counts an analysis hit or miss right after its check().
std::int64_t analyses(ConstraintVariants& owner) {
    std::int64_t total = 0;
    for (const auto& [name, count] : owner.mutable_state().metrics)
        if (name == "analysisHits" || name == "analysisMisses") total += count;
    return total;
}

// The Python replaces owner.analyze to raise on its second call. analyze begins with check() and counts its
// analysis before any other check, so a dry run that records the completed analyses at each check finds the check
// call that opens the second analyze: the one right before the first check that sees two.
TEST(OptionKeyTests, InterruptedAnalysisKeepsSelectedUnprocessedChild) {
    ConstraintVariants* watched = nullptr;
    std::vector<std::int64_t> seen;
    auto dry = option_source(4, kNull, [&] { seen.push_back(watched ? analyses(*watched) : 0); });
    watched = dry.get();
    drain(*dry);
    const auto second = std::find_if(seen.begin(), seen.end(), [](std::int64_t n) { return n >= 2; });
    ASSERT_NE(seen.end(), second);
    ASSERT_NE(seen.begin(), second);
    ASSERT_EQ(1, *(second - 1));
    const std::size_t interrupted_call = static_cast<std::size_t>(second - seen.begin());  // 1-based index of that check
    std::size_t calls = 0;
    auto owner = option_source(4, kNull, [&] {
        if (++calls == interrupted_call) throw Timeout("analysis interrupted");
    });
    EXPECT_THROW(owner->next(), Timeout);
    const Value state = owner->state();
    ASSERT_FALSE(items(key(state, "pending")).empty());
    EXPECT_NE(nullptr, get(fields(items(key(state, "pending")).back()), "selected"));
    const Value saved = round_trip(state);
    EXPECT_TRUE(py_eq(list_of(drain(*option_source(4, saved))), list_of(drain(*option_source()))));
}

TEST(OptionKeyTests, EveryBudgetBoundaryRestoresIdenticalUnfinishedAlternatives) {
    const std::vector<Value> expected = drain(*option_source());
    for (int allowance : {1, 5, 18, 40, 90, 180}) {
        SCOPED_TRACE(allowance);
        int calls = 0;
        auto owner = option_source(4, kNull, [&] {
            if (++calls > allowance) throw Timeout("global budget");
        });
        std::vector<Value> actual;
        try {
            while (auto v = owner->next()) actual.push_back(*v);
        } catch (const Timeout&) {
        }
        for (const Value& v : drain(*option_source(4, round_trip(owner->state())))) actual.push_back(v);
        EXPECT_TRUE(py_eq(list_of(expected), list_of(actual)));
    }
}

TEST(OptionKeyTests, OldRawFaceCursorsAreExplicitlyRejected) {
    const Value saved = object(with(fields(option_source()->state()), "version", integer_value(2)));
    expect_invalid([&] { option_source(4, saved); }, "Incompatible constraint-generation");
}

// GlobalBudgetTests: find_route is RepairOptions::route_search, `work` the SolveHooks work hooks over a SearchWork.
TEST(GlobalBudgetTests, MoreThan128AlternativesRunAndResumeUnderOnlyTheGlobalCallBudget) {
    std::unique_ptr<ConstraintVariants> generated = option_source(8);
    std::vector<std::string> requests;
    const auto invoke = [&](ConstraintVariants* variants, std::int64_t count, const Value& state) {
        auto work = std::make_shared<SearchWork>(count);
        SolveHooks hooks;
        hooks.work_check = [work] { work->check(); };
        hooks.work_accepted = [work](const Value&) { work->accepted(); };
        RepairOptions o;
        o.seconds = 30;
        o.candidate_seconds = .1;
        o.retries = 0;
        o.resume_state = state;
        o.oracle_rejection = true;
        o.route_search = [&](const Value& request, const SolveHooks&, const RouteSearch&, bool) {
            work->before_solve();
            requests.push_back(dumps(key(request, "constraints"), true, false));
            return json(R"({"status": "unknown", "best": null, "termination": "done", "attempts": [{"diagnostics": [{
                "status": "unknown", "termination": "worker_finished", "workerStatus": "Infeasible_Problem_Detected"}]}]})");
        };
        // tests/support/repair_resume.route().
        const Value route = json(R"({"constraints": [], "passages": [], "hitEvents": [], "maxTotalRunTicks": 0,
            "initial": {"position": [0.5, 1, 0.5], "velocity": [0, 0, 0]}, "objective": {"axis": "X", "sense": "MAX"}})");
        return solve_contact_branches(route, json("[]"), json("[]"), hooks, o, variants);
    };
    const Value first = invoke(generated.get(), 140, kNull);
    EXPECT_EQ(140u, requests.size());
    EXPECT_TRUE(py_eq(text("numerical_call_limit"), key(first, "termination")));
    const Value state = round_trip(key(first, "repairState"));
    std::unique_ptr<ConstraintVariants> resumed = option_source(8, key(state, "constraintGeneration"));
    const Value second = invoke(resumed.get(), 5, state);
    EXPECT_EQ(145u, requests.size());
    EXPECT_EQ(145u, std::set<std::string>(requests.begin(), requests.end()).size());
    EXPECT_TRUE(py_eq(text("numerical_call_limit"), key(second, "termination")));
    EXPECT_EQ(145u, items(key(key(second, "repairState"), "completed")).size());
}

// test_interaction_normalization.context()['envelopes'].
Value context_envelopes() {
    return envelopes(json(R"({"ticks": 3, "position": [0.0, 0.0], "velocity": [0.0, 0.0], "magnitude": [1.0, 1.0, 1.0],
                              "friction": [0.9, 0.9, 0.9], "walls": []})"),
                     reals({1., 1., 1., 1.}));
}

// test_interaction_normalization.source(state); `check` is the Python's current.check replacement, `observe_option`
// sees the items a patch.object(owner, 'option', side_effect=...) would.
std::unique_ptr<ConstraintVariants> normalization_source(const Value& state = kNull, std::function<void()> check = {},
                                                         std::function<void(const Value&)> observe_option = {}) {
    VariantInputs inputs;
    inputs.route = json(R"({"passageCaps": {"horizontal": 2, "vertical": 2, "total": 3}})");
    inputs.profile = object({{"position", reals({1., 1., 1., 1.})}});
    inputs.geometry = json(R"({"solids": [[1.0, 0.0, -0.2, 2.0, 3.0, 0.2]]})");
    inputs.envelopes = context_envelopes();
    inputs.scope = json(R"({"through": 3, "solidIndices": [0]})");
    inputs.check = std::move(check);
    inputs.observe_option = std::move(observe_option);
    return std::make_unique<ConstraintVariants>(std::move(inputs), std::nullopt, state);
}

Value ruled_out_flags(const Value& proofs) {
    Array out;
    for (const Value& p : items(proofs)) out.push_back(key(p, "ruledOut"));
    return array(out);
}

// InteractionNormalizationTests.staged(alternatives, suffix) without a state: the source with its items replaced by
// [{rows: alternatives}, {rows: [suffix]}].
std::unique_ptr<ConstraintVariants> staged(const Value& alternatives, const Value& suffix,
                                           std::function<void(const Value&)> observe_option = {}) {
    auto owner = normalization_source(kNull, {}, std::move(observe_option));
    owner->mutable_state().items = {object({{"rows", alternatives}}), object({{"rows", array({suffix})}})};
    return owner;
}

// leg 0, offset `offset`, `axis` GE `value`: the Python tests' row(axis, value).
Value ge_row(const char* axis, std::int64_t offset, double value) {
    return object({{"leg", integer_value(0)}, {"offset", integer_value(offset)}, {"mode", text(axis)},
                   {"cmp", text("GE")}, {"rhs", real(value)}});
}

// set(actual) == set(expected) under Python ==.
bool same_set(const Array& expected, const Array& actual) {
    const auto within = [](const Value& v, const Array& among) {
        return std::any_of(among.begin(), among.end(), [&](const Value& o) { return py_equal(v, o); });
    };
    return std::all_of(expected.begin(), expected.end(), [&](const Value& v) { return within(v, actual); }) &&
           std::all_of(actual.begin(), actual.end(), [&](const Value& v) { return within(v, expected); });
}

TEST(InteractionNormalizationTests, ImpossiblePrefixIsRejectedBeforeEnumeratingNextObstacle) {
    const Value bad = array({ge_row("X", 1, .8), ge_row("Z", 1, .8)});
    const Value good = array({ge_row("X", 1, -.1)});
    const Value suffix = array({ge_row("Z", 1, .2)});
    const Value downstream_rows = array({suffix});  // owner.items[1]['rows']
    int downstream = 0;
    auto owner = staged(array({bad, good}), suffix, [&](const Value& item) {
        const Value* rows = get(fields(item), "rows");
        if (rows && py_equal(*rows, downstream_rows)) ++downstream;
    });
    ASSERT_TRUE(py_eq(downstream_rows, key(owner->mutable_state().items.at(1), "rows")));
    const std::vector<Value> result = drain(*owner);
    ASSERT_EQ(1u, result.size());
    EXPECT_EQ(2, downstream);  // One option, then exhaustion; never the bad prefix.
    Array seen;
    for (const Value& r : items(key(result[0], "rows"))) seen.push_back(array({key(r, "mode"), key(r, "offset"), key(r, "rhs")}));
    const Array expected = items(json(R"([["X", 1, -0.1], ["Z", 1, 0.2]])"));
    EXPECT_TRUE(same_set(expected, seen)) << canonical_json(array(seen));
    const Value state = owner->state();
    const Value exclusions = key(state, "screenExclusions");
    EXPECT_TRUE(std::any_of(items(exclusions).begin(), items(exclusions).end(), [](const Value& x) {
        return py_equal(key(key(x, "proof"), "reason"), text("norm_reach_contradiction"));
    }));
}

// staged([rows], suffix, saved) sets the source's state to a copy of the staged source's own state with a legacy
// pending node {item: 1, rows, passages: [], cursor: {index: 0}} (no remaining, no choices); the typed state takes that
// node directly, as the Python assigns the state without the constructor.
TEST(InteractionNormalizationTests, LegacyPendingPrefixIsScreenedBeforeResumingNextObstacle) {
    const Value rows = array({ge_row("X", 1, .8), ge_row("Z", 1, .8)});
    const Value suffix = array({ge_row("Z", 2, .1)});
    int expanded = 0;
    auto restored = staged(array({rows}), suffix, [&](const Value&) { ++expanded; });
    ASSERT_TRUE(py_eq(array({object({{"rows", array({rows})}}), object({{"rows", array({suffix})}})}),
                      array(restored->mutable_state().items)));
    VariantNode legacy;
    legacy.item = 1;
    legacy.rows = items(rows);
    legacy.cursor.emplace();
    legacy.cursor->index = 0;
    restored->mutable_state().pending = {legacy};
    EXPECT_TRUE(py_eq(json("[]"), list_of(drain(*restored))));
    EXPECT_EQ(0, expanded) << "Expanded rejected legacy prefix";
    // Derived from ConstraintVariants::excluded: one call for the ruled-out pending node (screened, not skipped).
    EXPECT_EQ(1u, restored->mutable_state().screen_exclusions.size());
}

TEST(InteractionNormalizationTests, TopContactBoundaryDoesNotShareInteriorAbsenceProof) {
    const Value context = object({{"envelopes", context_envelopes()}});
    const Value request = json(R"({"box": [-0.5, 0.0, -0.5, 0.5, 1.0, 0.5], "role": "unwanted_contact",
                                   "windows": [{"tick": 0, "phase": "Y"}]})");
    EXPECT_TRUE(py_eq(json(R"("absent")"), key(query_interaction(request, context), "status")));
    const Value contact = query_interaction(object(with(fields(request), "role", text("required_contact"))), context);
    EXPECT_TRUE(py_eq(json(R"("not_ruled_out")"), key(contact, "status")));
}

TEST(InteractionNormalizationTests, BatchesPreserveCompleteProofsAndObserveLaterBoundMutations) {
    Value envelope = context_envelopes();
    const Value queries = json(R"([{"regions": [{"tick": 0, "phase": "X", "bounds": [1.0, 50.0, 0.0, 2.0, 51.0, 1.0]}]},
                                   [{"mode": "X", "t1": 0, "cmp": "GE", "rhs": 100.0}], {}])");
    const Value before = array({envelope, queries});  // copy.deepcopy: Values are immutable
    auto singly = [&](const Value& e) {
        Array out;
        for (const Value& q : items(queries)) out.push_back(interaction_reachability(e, q));
        return array(out);
    };
    const Value first = interaction_reachability_many(envelope, queries);
    EXPECT_TRUE(py_eq(singly(envelope), first));
    EXPECT_TRUE(py_eq(json("[true, true, false]"), ruled_out_flags(first)));
    EXPECT_TRUE(py_eq(before, array({envelope, queries})));
    // envelope['phases'][0]['X']['X'] = [-1000., 1000.]; ...['Y'] = [-inf, inf], on a copy since Values are immutable.
    Array phases = items(key(envelope, "phases"));
    const Value x = object(with(with(fields(key(phases[0], "X")), "X", reals({-1000., 1000.})), "Y",
                                reals({-INFINITY, INFINITY})));
    phases[0] = object(with(fields(phases[0]), "X", x));
    envelope = object(with(fields(envelope), "phases", array(phases)));
    const Value second = interaction_reachability_many(envelope, queries);
    EXPECT_TRUE(py_eq(singly(envelope), second));
    EXPECT_TRUE(py_eq(json("[false, true, false]"), ruled_out_flags(second)));
    EXPECT_TRUE(py_eq(json("[]"), interaction_reachability_many(envelope, json("[]"))));
}

// The context envelopes with phase 0's X window widened: ['phases'][0]['X']['X'] = [-1000., 1000.] and its 'Y'
// [-inf, inf], on a copy since Values are immutable.
Value widened(const Value& envelope) {
    Array phases = items(key(envelope, "phases"));
    const Value x = object(with(with(fields(key(phases[0], "X")), "X", reals({-1000., 1000.})), "Y",
                                reals({-INFINITY, INFINITY})));
    phases[0] = object(with(fields(phases[0]), "X", x));
    return object(with(fields(envelope), "phases", array(phases)));
}

TEST(InteractionNormalizationTests, ContextAndProbeUncertaintyInvalidateProofs) {
    const Value request = json(R"({"box": [1.0, 50.0, 0.0, 2.0, 51.0, 1.0], "role": "approach_prerequisite",
                                   "windows": [{"tick": 0, "phase": "X"}]})");
    const Value a = query_interaction(request, object({{"envelopes", context_envelopes()}}));
    const Value b = query_interaction(request, object({{"envelopes", widened(context_envelopes())}}));
    EXPECT_FALSE(py_equal(key(a, "context"), key(b, "context")));
    EXPECT_TRUE(py_eq(json(R"("not_ruled_out")"), key(b, "status")));
}

TEST(InteractionNormalizationTests, InterruptedPhaseCoverPreparationResumesExactly) {
    const std::vector<Value> expected = drain(*normalization_source(), 12);
    EXPECT_FALSE(expected.empty());
    for (int allowance : {2, 12, 40, 80}) {
        SCOPED_TRACE(allowance);
        int counter = 0;
        auto current = normalization_source(kNull, [&] {
            if (++counter > allowance) throw Timeout("allocation");
        });
        std::vector<Value> actual;
        try {
            for (int i = 0; i < 12; ++i) {
                auto v = current->next();
                if (!v) throw std::logic_error("StopIteration");  // next() on an exhausted generator
                actual.push_back(*v);
            }
        } catch (const Timeout&) {
        }
        auto restored = normalization_source(round_trip(current->state()));
        for (const Value& v : drain(*restored, 12 - actual.size())) actual.push_back(v);
        EXPECT_TRUE(py_eq(list_of(expected), list_of(actual)));
    }
}

TEST(InteractionNormalizationTests, OldOrChangedConstraintStateIsExplicitlyRejected) {
    const Value saved = object(with(fields(normalization_source()->state()), "version", integer_value(1)));
    expect_invalid([&] { normalization_source(saved); }, "Incompatible constraint");
}

}  // namespace
}  // namespace pkc
