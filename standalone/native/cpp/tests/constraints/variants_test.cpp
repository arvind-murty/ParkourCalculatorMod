#include "pkc/constraints/variants.hpp"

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

#include "pkc/canonical.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/work.hpp"
#include "search/application_internal.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

Value reals(const std::vector<double>& values) {
    Array out;
    for (double v : values) out.push_back(real(v));
    return array(out);
}

// reachable_envelopes(model, y) as the Python returns it: with its `model` entry, which the native result leaves out.
Value envelopes(const Value& model, const Value& y) {
    Object e = fields(reachable_envelopes(model, y, std::nullopt));
    e.emplace_back("model", model);
    return object(std::move(e));
}

std::vector<Value> drain(ConstraintVariants& owner, std::size_t limit = SIZE_MAX) {
    std::vector<Value> out;
    while (out.size() < limit)
        if (auto v = owner.next()) out.push_back(*v);
        else break;
    return out;
}

Value list_of(const std::vector<Value>& values) { return array(Array(values.begin(), values.end())); }

Value round_trip(const Value& v) { return json(dumps(v, false, false)); }  // json.loads(json.dumps(v, allow_nan=False))

void expect_invalid(const std::function<void()>& call, const std::string& pattern) {
    try {
        call();
        ADD_FAILURE() << "no std::invalid_argument, expected /" << pattern << "/";
    } catch (const std::invalid_argument& error) {
        EXPECT_TRUE(std::regex_search(error.what(), std::regex(pattern))) << error.what() << " !~ /" << pattern << "/";
    }
}

// test_option_keys.source(n, state); `check` is the Python's owner.check replacement.
std::unique_ptr<ConstraintVariants> option_source(int n = 4, const Value& state = kNull, std::function<void()> check = {}) {
    const Value model = object({{"ticks", integer_value(n)},
                                {"position", reals({-1., 0.})},
                                {"velocity", reals({0., 0.})},
                                {"magnitude", reals(std::vector<double>(n, 1.))},
                                {"friction", reals(std::vector<double>(n, .9))},
                                {"walls", json("[]")}});
    const Value y = reals(std::vector<double>(n + 1, 1.));
    VariantInputs inputs;
    inputs.route = object({});
    inputs.profile = object({{"position", y}});
    inputs.geometry = json(R"({"solids": [[0.0, 0.0, -0.2, 1.0, 3.0, 0.2]]})");
    inputs.envelopes = envelopes(model, y);
    inputs.scope = object({{"through", integer_value(n)}, {"solidIndices", json("[0]")}});
    inputs.check = std::move(check);
    return std::make_unique<ConstraintVariants>(std::move(inputs), std::nullopt, state);
}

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

// test_interaction_normalization.source(state); `check` is the Python's current.check replacement.
std::unique_ptr<ConstraintVariants> normalization_source(const Value& state = kNull, std::function<void()> check = {}) {
    VariantInputs inputs;
    inputs.route = json(R"({"passageCaps": {"horizontal": 2, "vertical": 2, "total": 3}})");
    inputs.profile = object({{"position", reals({1., 1., 1., 1.})}});
    inputs.geometry = json(R"({"solids": [[1.0, 0.0, -0.2, 2.0, 3.0, 0.2]]})");
    inputs.envelopes = context_envelopes();
    inputs.scope = json(R"({"through": 3, "solidIndices": [0]})");
    inputs.check = std::move(check);
    return std::make_unique<ConstraintVariants>(std::move(inputs), std::nullopt, state);
}

Value ruled_out_flags(const Value& proofs) {
    Array out;
    for (const Value& p : items(proofs)) out.push_back(key(p, "ruledOut"));
    return array(out);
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
