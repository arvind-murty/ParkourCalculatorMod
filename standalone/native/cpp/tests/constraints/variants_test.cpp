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
#include "search/application_records.hpp"
#include "support/repair.hpp"
#include "support/values.hpp"
#include "support/variants.hpp"

namespace pkc {
namespace {

using test::envelopes;
using test::json;
using test::key;
using test::option_source;
using test::json_eq;
using test::reals;

using test::drain;
using test::list_of;

Value round_trip(const Value& v) { return json(dumps(v, false, false)); }

using test::expect_invalid;

TEST(OptionKeyTests, SignedZeroAndNonpreferredExactTimingsRemainDistinct) {
    auto owner = option_source();
    const ConstraintRow row{Comparison::greater_equal, ConstraintMode::z, {}, -0.0, 1};
    ConstraintRow positive = row;
    positive.rhs = 0.;
    EXPECT_NE(owner->effective_key({row}), owner->effective_key({positive}));
    const std::vector<Value> options = drain(*owner);
    EXPECT_GT(options.size(), 1u);
    std::set<std::string> keys;
    for (const Value& o : options) keys.insert(owner->effective_key(constraint_rows_from_value(key(o, "rows"))));
    EXPECT_EQ(options.size(), keys.size());
}

// The analyze calls an owner has made so far: each one counts an analysis hit or miss right after its check().
std::int64_t analyses(ConstraintVariants& owner) {
    std::int64_t total = 0;
    for (const auto& [name, count] : owner.mutable_state().metrics.items)
        if (name == "analysisHits" || name == "analysisMisses") total += count;
    return total;
}

// The check interrupts the owner's second analyze. analyze begins with check() and counts its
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
        if (++calls == interrupted_call) throw Timeout(Termination::deadline);
    });
    EXPECT_THROW(owner->next(), Timeout);
    const Value state = codec::encode(owner->state());
    ASSERT_FALSE(items(key(state, "pending")).empty());
    EXPECT_NE(nullptr, get(fields(items(key(state, "pending")).back()), "selected"));
    const Value saved = round_trip(state);
    EXPECT_TRUE(json_eq(list_of(drain(*option_source(4, saved))), list_of(drain(*option_source()))));
}

TEST(OptionKeyTests, EveryBudgetBoundaryRestoresIdenticalUnfinishedAlternatives) {
    const std::vector<Value> expected = drain(*option_source());
    for (int allowance : {1, 5, 18, 40, 90, 180}) {
        SCOPED_TRACE(allowance);
        int calls = 0;
        auto owner = option_source(4, kNull, [&] {
            if (++calls > allowance) throw Timeout(Termination::deadline);
        });
        std::vector<Value> actual;
        try {
            while (auto v = owner->next()) actual.push_back(codec::encode(*v));
        } catch (const Timeout&) {
        }
        for (const Value& v : drain(*option_source(4, round_trip(codec::encode(owner->state()))))) actual.push_back(v);
        EXPECT_TRUE(json_eq(list_of(expected), list_of(actual)));
    }
}

TEST(OptionKeyTests, OldRawFaceCursorsAreExplicitlyRejected) {
    const Value saved = object(with(fields(codec::encode(option_source()->state())), "version", integer_value(2)));
    expect_invalid([&] { option_source(4, saved); }, "Incompatible constraint-generation");
}

// GlobalBudgetTests: find_route is RepairOptions::route_search, `work` the SolveHooks work hooks over a SearchWork.
TEST(GlobalBudgetTests, MoreThan128AlternativesRunAndResumeUnderOnlyTheGlobalCallBudget) {
    std::unique_ptr<ConstraintVariants> generated = test::front_faces(2, 8);  // over 145 alternatives
    std::vector<std::string> requests;
    const auto invoke = [&](ConstraintVariants* variants, std::int64_t count, const Value& state) {
        auto work = std::make_shared<SearchWork>(count);
        SolveHooks hooks;
        hooks.work_check = [work] { work->check(); };
        hooks.work_accepted = [work] { work->accepted(); };
        RepairOptions o;
        o.seconds = 30;
        o.candidate_seconds = .1;
        o.retries = 0;
        o.resume_state = test::repair_state(state);
        o.oracle_rejection = true;
        o.route_search = [&](const Route& request_route, const SolveHooks&, const RouteSearch&, bool) {
            const Value request = to_value(request_route);
            work->before_solve();
            requests.push_back(dumps(key(request, "constraints"), true, false));
            return test::solve_result(json(R"({"status": "unknown", "best": null, "termination": "search_exhausted",
                "attempts": [{
                "diagnostics": [{"status": "unknown", "termination": "worker_finished",
                                 "workerStatus": "Infeasible_Problem_Detected"}]}]})"));
        };
        const Value route = json(R"({"constraints": [],
            "initial": {"position": [0.5, 1, 0.5], "velocity": [0, 0, 0]}, "objective": {"axis": "X", "sense": "MAX"}})");
        return to_value(solve_contact_branches(test::repair_route(route), RouteProfile{}, hooks, o, variants));
    };
    const Value first = invoke(generated.get(), 140, kNull);
    EXPECT_EQ(140u, requests.size());
    EXPECT_TRUE(json_eq(text("numerical_call_limit"), key(first, "termination")));
    const Value state = round_trip(key(first, "repairState"));
    std::unique_ptr<ConstraintVariants> resumed = test::front_faces(2, 8, key(state, "constraintGeneration"));
    const Value second = invoke(resumed.get(), 5, state);
    EXPECT_EQ(145u, requests.size());
    EXPECT_EQ(145u, std::set<std::string>(requests.begin(), requests.end()).size());
    EXPECT_TRUE(json_eq(text("numerical_call_limit"), key(second, "termination")));
    EXPECT_EQ(145u, items(key(key(second, "repairState"), "completed")).size());
}

// The normalization context's envelopes.
Envelopes context_envelopes() {
    return envelopes(json(R"({"ticks": 3, "position": [0.0, 0.0], "velocity": [0.0, 0.0], "magnitude": [1.0, 1.0, 1.0],
                              "friction": [0.9, 0.9, 0.9], "walls": []})"),
                     reals({1., 1., 1., 1.}));
}

// A variant source from `state`; `check` replaces the owner's check, `observe_option` sees each item the owner asks
// for an option.
std::unique_ptr<ConstraintVariants> normalization_source(const Value& state = kNull, std::function<void()> check = {},
                                                         std::function<void(const Value&)> observe_option = {}) {
    VariantInputs inputs;
    inputs.geometry = std::make_shared<const SceneGeometry>(
        codec::from_value<std::vector<Box>>(json("[[1.0, 0.0, -0.2, 2.0, 3.0, 0.2]]"), "solids"),
        std::vector<std::string>{"w0"});
    inputs.envelopes = context_envelopes();
    inputs.through = 3;
    inputs.check = std::move(check);
    if (observe_option)
        inputs.observe_option = [observe = std::move(observe_option)](const VariantItem& item) {
            observe(to_value(item));
        };
    return std::make_unique<ConstraintVariants>(std::move(inputs), Obstacles{{0, "w0 X-"}},
                                                variant_state_from_value(state));
}

// The envelopes with phase 0's X window widened: X [-1000., 1000.] and Y [-inf, inf].
Envelopes widened(Envelopes envelope) {
    SpaceBox& x = envelope.phases.at(0).x;
    x.x = {-1000., 1000.};
    x.y = {-INFINITY, INFINITY};
    return envelope;
}

// query_interaction in the envelopes' own context, as the transfer bound asks it.
InteractionProof query(const InteractionQuery& request, const Envelopes& envelopes) {
    return query_interaction(request, envelopes, interaction_context_key(envelopes));
}

Value ruled_out_flags(const Value& proofs) {
    Array out;
    for (const Value& p : items(proofs)) out.push_back(key(p, "ruledOut"));
    return array(out);
}

// A contact-region item on start at input 1 with fixed row options `rows`: an item that only chooses among its rows.
Value fixed_item(const Value& rows) {
    return object(
        {{"rows", rows}, {"role", text("contact_region")}, {"face", text("start")}, {"offset", integer_value(1)}});
}

// InteractionNormalizationTests.staged(alternatives, suffix) without a state: the source with its items replaced by
// [fixed_item(alternatives), fixed_item([suffix])].
std::unique_ptr<ConstraintVariants> staged(const Value& alternatives, const Value& suffix,
                                           std::function<void(const Value&)> observe_option = {}) {
    auto owner = normalization_source(kNull, {}, std::move(observe_option));
    owner->mutable_state().items = codec::from_value<std::vector<VariantItem>>(
        array({fixed_item(alternatives), fixed_item(array({suffix}))}), "items");
    return owner;
}

// A row on leg 0 at `offset`: `axis` GE `value`.
Value ge_row(const char* axis, std::int64_t offset, double value) {
    return object({{"t1", integer_value(offset)}, {"mode", text(axis)},
                   {"cmp", text("GE")}, {"rhs", real(value)}});
}

// The same items, ignoring order and repeats, under value equality.
bool same_set(const Array& expected, const Array& actual) {
    const auto within = [](const Value& v, const Array& among) {
        return std::any_of(among.begin(), among.end(), [&](const Value& o) { return json_equal(v, o); });
    };
    return std::all_of(expected.begin(), expected.end(), [&](const Value& v) { return within(v, actual); }) &&
           std::all_of(actual.begin(), actual.end(), [&](const Value& v) { return within(v, expected); });
}

TEST(InteractionNormalizationTests, ImpossiblePrefixIsRejectedBeforeEnumeratingNextObstacle) {
    const Value bad = array({ge_row("X", 1, .8), ge_row("Z", 1, .8)});
    const Value good = array({ge_row("X", 1, -.1)});
    const Value suffix = array({ge_row("Z", 1, .2)});
    const Value downstream_rows = array({suffix});  // the second item's rows
    int downstream = 0;
    auto owner = staged(array({bad, good}), suffix, [&](const Value& item) {
        const Value* rows = get(fields(item), "rows");
        if (rows && json_equal(*rows, downstream_rows)) ++downstream;
    });
    ASSERT_TRUE(json_eq(downstream_rows, key(to_value(owner->mutable_state().items.at(1)), "rows")));
    const std::vector<Value> result = drain(*owner);
    ASSERT_EQ(1u, result.size());
    EXPECT_EQ(2, downstream);  // One option, then exhaustion; never the bad prefix.
    Array seen;
    for (const Value& r : items(key(result[0], "rows"))) seen.push_back(array({key(r, "mode"), key(r, "t1"), key(r, "rhs")}));
    const Array expected = items(json(R"([["X", 1, -0.1], ["Z", 1, 0.2]])"));
    EXPECT_TRUE(same_set(expected, seen)) << canonical_json(array(seen));
    const Value state = codec::encode(owner->state());
    const Value exclusions = key(state, "screenExclusions");
    EXPECT_TRUE(std::any_of(items(exclusions).begin(), items(exclusions).end(), [](const Value& x) {
        return json_equal(key(key(x, "proof"), "reason"), text("norm_reach_contradiction"));
    }));
}

// staged([rows], suffix, saved) sets the source's state to a copy of the staged source's own state with a legacy
// pending node {item: 1, rows, passages: [], cursor: {index: 0}} (no remaining, no choices); the typed state takes that
// node directly, without the constructor.
TEST(InteractionNormalizationTests, LegacyPendingPrefixIsScreenedBeforeResumingNextObstacle) {
    const Value rows = array({ge_row("X", 1, .8), ge_row("Z", 1, .8)});
    const Value suffix = array({ge_row("Z", 2, .1)});
    int expanded = 0;
    auto restored = staged(array({rows}), suffix, [&](const Value&) { ++expanded; });
    ASSERT_TRUE(json_eq(array({fixed_item(array({rows})), fixed_item(array({suffix}))}),
                        codec::encode(restored->mutable_state().items)));
    VariantNode legacy;
    legacy.item = 1;
    legacy.rows = constraint_rows_from_value(rows);
    legacy.cursor.emplace();
    legacy.cursor->index = 0;
    restored->mutable_state().pending = {legacy};
    EXPECT_TRUE(json_eq(json("[]"), list_of(drain(*restored))));
    EXPECT_EQ(0, expanded) << "Expanded rejected legacy prefix";
    // Derived from ConstraintVariants::excluded: one call for the ruled-out pending node (screened, not skipped).
    EXPECT_EQ(1u, restored->mutable_state().screen_exclusions.size());
}

TEST(InteractionNormalizationTests, TopContactBoundaryDoesNotShareInteriorAbsenceProof) {
    const Envelopes context = context_envelopes();
    InteractionQuery request = codec::from_value<InteractionQuery>(
        json(R"({"box": [-0.5, 0.0, -0.5, 0.5, 1.0, 0.5], "role": "unwanted_contact",
                 "windows": [{"tick": 0, "phase": "Y"}]})"),
        "request");
    EXPECT_EQ(InteractionStatus::absent, query(request, context).status);
    request.role = InteractionRole::required_contact;
    EXPECT_EQ(InteractionStatus::not_ruled_out, query(request, context).status);
}

TEST(InteractionNormalizationTests, BatchesPreserveCompleteProofsAndObserveLaterBoundMutations) {
    Envelopes envelope = context_envelopes();
    const Box far{1., 50., 0., 2., 51., 1.};
    const std::vector<Interaction> queries{
        {{}, {{0, MovementPhase::x, far, false}}, {}},
        {{ConstraintRow{Comparison::greater_equal, ConstraintMode::x, std::nullopt, 100., 0}}, {}, {}},
        {}};
    const Value before = to_value(envelope);
    auto singly = [&](const Envelopes& e) {
        std::vector<ReachVerdict> out;
        for (const Interaction& q : queries) out.push_back(interaction_reachability(e, q));
        return codec::encode(out);
    };
    const Value first = codec::encode(interaction_reachability_many(envelope, queries));
    EXPECT_TRUE(json_eq(singly(envelope), first));
    EXPECT_TRUE(json_eq(json("[true, true, false]"), ruled_out_flags(first)));
    EXPECT_TRUE(json_eq(before, to_value(envelope)));
    envelope = widened(envelope);
    const Value second = codec::encode(interaction_reachability_many(envelope, queries));
    EXPECT_TRUE(json_eq(singly(envelope), second));
    EXPECT_TRUE(json_eq(json("[false, true, false]"), ruled_out_flags(second)));
    EXPECT_TRUE(interaction_reachability_many(envelope, {}).empty());
}


TEST(InteractionNormalizationTests, ContextAndProbeUncertaintyInvalidateProofs) {
    const InteractionQuery request = codec::from_value<InteractionQuery>(
        json(R"({"box": [1.0, 50.0, 0.0, 2.0, 51.0, 1.0], "role": "approach_prerequisite",
                 "windows": [{"tick": 0, "phase": "X"}]})"),
        "request");
    const InteractionProof a = query(request, context_envelopes());
    const InteractionProof b = query(request, widened(context_envelopes()));
    EXPECT_NE(a.context, b.context);
    EXPECT_EQ(InteractionStatus::not_ruled_out, b.status);
}

TEST(InteractionNormalizationTests, InterruptedPhaseCoverPreparationResumesExactly) {
    const std::vector<Value> expected = drain(*normalization_source(), 12);
    EXPECT_FALSE(expected.empty());
    for (int allowance : {2, 12, 40, 80}) {
        SCOPED_TRACE(allowance);
        int counter = 0;
        auto current = normalization_source(kNull, [&] {
            if (++counter > allowance) throw Timeout(Termination::deadline);
        });
        std::vector<Value> actual;
        try {
            for (std::size_t i = 0; i < expected.size(); ++i) {
                auto v = current->next();
                if (!v) throw std::logic_error("not found");  // the owner is exhausted
                actual.push_back(codec::encode(*v));
            }
        } catch (const Timeout&) {
        }
        auto restored = normalization_source(round_trip(codec::encode(current->state())));
        for (const Value& v : drain(*restored, expected.size() - actual.size())) actual.push_back(v);
        EXPECT_TRUE(json_eq(list_of(expected), list_of(actual)));
    }
}

TEST(InteractionNormalizationTests, OldOrChangedConstraintStateIsExplicitlyRejected) {
    const Value current = codec::encode(normalization_source()->state());
    const Value saved = object(with(fields(current), "version", integer_value(1)));
    expect_invalid([&] { normalization_source(saved); }, "Incompatible constraint");
}

}  // namespace
}  // namespace pkc
