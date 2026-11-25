// search/repair: tests/integration/test_repair_resume.py's cases that need no variant source, and the repair cases of
// tests/unit/search/test_search_fixes.py and tests/unit/search/test_anchor_search.py. The Python patches of
// repair.find_route and repair.validate_vertical_schedule are RepairOptions::route_search and vertical_check; the
// Python's `work` keyword is the SolveHooks work hooks over a SearchWork, as solve_case wires them.
#include "pkc/search/repair.hpp"

#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/search/feasibility.hpp"
#include "pkc/work.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

// tests/support/repair_resume.route.
Value route() {
    return json(R"({"constraints": [], "passages": [], "hitEvents": [], "maxTotalRunTicks": 0,
                    "initial": {"position": [0.5, 1, 0.5], "velocity": [0, 0, 0]}, "objective": {"axis": "X", "sense": "MAX"}})");
}

// tests/support/repair_resume.best(value).
Value best(const Value& value) {
    return object({{"allocation", json("[0]")}, {"cost", integer_value(0)}, {"plan", json(R"({"ticks": 2, "events": []})")},
                   {"candidate", object({{"yaw", array({value, value})}, {"positions", json("[[0, 0], [0, 0], [0, 0]]")},
                                         {"objective", value}})}});
}

// tests/support/repair_resume.outcome(value).
Value outcome(const Value& value = integer_value(1)) {
    return object({{"status", text("feasible")}, {"termination", text("done")}, {"attempts", json("[]")}, {"best", best(value)}});
}

// tests/support/repair_resume.VERTICAL.
Value vertical() {
    return json(R"({"feasible": true, "vertical": {}, "y": [1, 1, 1], "vy": [0, 0, 0], "onGround": [true, true, true]})");
}

const char* const kUnknown = R"({"status": "unknown", "termination": "done", "best": null, "attempts": []})";

Value round_trip(const Value& v) { return json(dumps(v, false, false)); }  // json.loads(json.dumps(v))

using Find = std::function<Value(const Value& request, const RouteSearch& search)>;
using Filter = std::function<Value(const Value& plan, const Value& candidate, const Value& vertical)>;

// self.fail(message) inside a patched find_route: an AssertionError that leaves the loop.
Find fail(const std::string& message) {
    return [message](const Value&, const RouteSearch&) -> Value {
        ADD_FAILURE() << message;
        throw std::logic_error(message);
    };
}

Find returns(const Value& result) {
    return [result](const Value&, const RouteSearch&) { return result; };
}

Filter accepts(bool accepted) {
    return [accepted](const Value&, const Value&, const Value&) { return object({{"accepted", boolean(accepted)}}); };
}

// The keyword arguments the tests give RepairHarness.invoke.
struct Extra {
    std::shared_ptr<SearchWork> work;  // None: SearchWork(1)
    Value resume_state, repair_scope;
    std::function<void(const Value&)> on_progress;
    std::function<bool()> cancelled;  // cancel_event
};

Extra resuming(const Value& resume_state, std::shared_ptr<SearchWork> work = nullptr, const Value& repair_scope = kNull) {
    Extra extra;
    extra.work = std::move(work);
    extra.resume_state = resume_state;
    extra.repair_scope = repair_scope;
    return extra;
}

// tests/support/repair_resume.RepairHarness.invoke(request, find, filter_candidate, **kwargs).
Value invoke(const Value& request, const Find& find, const Filter& filter_candidate, Extra extra = {}) {
    const std::shared_ptr<SearchWork> work = extra.work ? extra.work : std::make_shared<SearchWork>(1);
    SolveHooks hooks;
    hooks.work_check = [work] { work->check(); };
    hooks.work_accepted = [work](const Value&) { work->accepted(); };
    hooks.cancelled = extra.cancelled;
    RepairOptions o;
    o.seconds = 1;
    o.candidate_seconds = .1;
    o.retries = 0;
    o.rank_equal_cost = true;
    o.optimize_goal = true;
    o.candidate_filter = filter_candidate;
    o.resume_state = extra.resume_state;
    o.repair_scope = extra.repair_scope;
    o.on_progress = extra.on_progress;
    o.route_search = [&](const Value& r, const SolveHooks&, const RouteSearch& search, bool) {
        work->before_solve();
        return find(r, search);
    };
    o.vertical_check = [](const Value&, const Value&, const Value&) { return vertical(); };
    return solve_contact_branches(request, json("[]"), json("[]"), hooks, o, nullptr);
}

Value rows_x_ge(std::initializer_list<int> values) {
    Array rows;
    for (int v : values)
        rows.push_back(object({{"leg", integer_value(0)}, {"offset", integer_value(1)}, {"mode", text("X")},
                               {"cmp", text("GE")}, {"rhs", integer_value(v)}}));
    return array(rows);
}

// filter_candidate returning dict(accepted=False, alternatives=[[r] for r in rows]).
Filter alternatives(const Value& rows) {
    return [rows](const Value&, const Value&, const Value&) {
        Array alternatives;
        for (const Value& r : items(rows)) alternatives.push_back(array({r}));
        return object({{"accepted", boolean(false)}, {"alternatives", array(alternatives)}});
    };
}

std::size_t length(const Value& list) { return items(list).size(); }

const Value& first_of(const Value& list) {  // list[0], failing on an empty list as Python's IndexError
    if (items(list).empty()) throw std::out_of_range("IndexError: list index out of range");
    return items(list)[0];
}

// ---- RepairResumeTests

TEST(RepairResumeTests, ExhaustedCallBudgetKeepsUnstartedBranchPendingWithoutUnknownRetry) {
    const Value rows = rows_x_ge({1, 2});
    const Filter filter_candidate = alternatives(rows);
    const Value seeded = invoke(route(), returns(outcome()), filter_candidate);
    auto work = std::make_shared<SearchWork>(1);
    work->before_solve();
    const Value first = invoke(route(), fail("Dispatched beyond the run budget"), filter_candidate,
                               resuming(round_trip(key(seeded, "repairState")), work));
    EXPECT_TRUE(py_eq(text("numerical_call_limit"), key(first, "termination")));
    EXPECT_EQ(2u, length(key(key(first, "repairState"), "pending")));
    EXPECT_TRUE(py_eq(json("[]"), key(key(first, "repairState"), "unresolved")));
    EXPECT_TRUE(py_eq(key(key(seeded, "repairState"), "completed"), key(key(first, "repairState"), "completed")));
    Array requests;
    const Find solve = [&](const Value& request, const RouteSearch&) {
        requests.push_back(key(request, "constraints"));
        return outcome();
    };
    const Value resumed = invoke(route(), solve, accepts(true), resuming(round_trip(key(first, "repairState"))));
    EXPECT_TRUE(py_eq(array({array({items(rows)[0]})}), array(requests)));
    EXPECT_TRUE(py_eq(text("feasible"), key(resumed, "status")));
}

TEST(RepairResumeTests, ValidSavedIncumbentDoesNotNeedAnotherNumericalRequest) {
    const Value first = invoke(route(), returns(outcome()), accepts(true));
    const Value second = invoke(route(), fail("Completed request restarted"), accepts(true),
                                resuming(round_trip(key(first, "repairState"))));
    EXPECT_TRUE(py_eq(text("feasible"), key(second, "status")));
    EXPECT_TRUE(py_eq(json("[]"), key(second, "attempts")));
}

TEST(RepairResumeTests, WorkerInterruptionRestoresTheInflightBranch) {
    std::vector<Value> checkpoints;
    const Find interrupted = [](const Value&, const RouteSearch&) -> Value {
        throw std::runtime_error("synthetic interruption");
    };
    Extra extra;
    extra.on_progress = [&](const Value& state) { checkpoints.push_back(round_trip(state)); };
    EXPECT_THROW(invoke(route(), interrupted, accepts(true), extra), std::runtime_error);
    ASSERT_FALSE(checkpoints.empty());
    EXPECT_FALSE(is_null(key(checkpoints.back(), "inFlight")));
    std::vector<bool> called;
    const Find resumed = [&](const Value&, const RouteSearch&) {
        called.push_back(true);
        return outcome();
    };
    const Value second = invoke(route(), resumed, accepts(true), resuming(checkpoints.back()));
    EXPECT_EQ(std::vector<bool>{true}, called);
    EXPECT_TRUE(py_eq(text("feasible"), key(second, "status")));
    EXPECT_TRUE(is_null(key(key(second, "repairState"), "inFlight")));
}

TEST(RepairResumeTests, PendingGuardsAndFacingGuessesResumeWithoutRepeatingRoot) {
    const Value rows = rows_x_ge({1, 2});
    const Filter filter_candidate = alternatives(rows);
    const Value first = invoke(route(), returns(outcome(integer_value(7))), filter_candidate);
    const Value state = round_trip(key(first, "repairState"));
    EXPECT_EQ(2u, length(key(state, "pending")));
    EXPECT_TRUE(py_eq(json("[7, 7]"), key(first_of(key(state, "pending")), "warmYaw")));
    std::vector<Value> requests;
    const Find resumed = [&](const Value& request, const RouteSearch&) {
        requests.push_back(request);
        return json(kUnknown);
    };
    const Value second = invoke(route(), resumed, filter_candidate, resuming(state));
    EXPECT_TRUE(py_truthy(key(key(second, "repairResume"), "exact")));
    ASSERT_FALSE(requests.empty());
    EXPECT_TRUE(py_eq(array({items(rows)[0]}), key(requests[0], "constraints")));
    EXPECT_TRUE(py_eq(json("[7, 7]"), key(requests[0], "warmYaw")));
    const Value& repair = key(second, "repairState");
    EXPECT_TRUE(py_eq(array({items(rows)[1]}), key(first_of(key(repair, "pending")), "rows")));
    EXPECT_TRUE(py_eq(array({items(rows)[0]}), key(first_of(key(repair, "unresolved")), "rows")));
    EXPECT_TRUE(py_eq(key(route(), "initial"), key(requests[0], "initial")));
}

TEST(RepairResumeTests, AnUnknownBranchIsLoggedWithItsCauseAndNeverRetried) {
    const Value request = object(with(fields(route()), "warmYaw", json("[8, 8]")));
    const Value first = invoke(request, returns(json(kUnknown)), accepts(true));
    const Value& unresolved_list = key(key(first, "repairState"), "unresolved");
    ASSERT_EQ(1u, length(unresolved_list));  // (unresolved,) = ...
    const Value& unresolved = items(unresolved_list)[0];
    EXPECT_TRUE(py_eq(json(R"([[8, 8], "done"])"), array({key(unresolved, "warmYaw"), key(unresolved, "cause")})));
    const Value second =
        invoke(request, fail("Unknown branch retried"), accepts(true), resuming(key(first, "repairState")));
    EXPECT_TRUE(py_eq(array({unresolved_list, kNull}), array({key(key(second, "repairState"), "unresolved"), key(second, "best")})));
}

TEST(RepairResumeTests, ACancelledSolveStaysInFlightAndAResumeRepeatsIt) {
    const Value first = invoke(
        route(), returns(json(R"({"status": "cancelled", "termination": "cancelled", "best": null, "attempts": []})")),
        accepts(true));
    const Value& state = key(first, "repairState");
    EXPECT_TRUE(py_eq(json(R"(["cancelled", [], []])"),
                      array({key(first, "status"), key(state, "unresolved"), key(state, "completed")})));
    EXPECT_FALSE(is_null(key(state, "inFlight")));
    std::vector<bool> called;
    const Find resumed = [&](const Value&, const RouteSearch&) {
        called.push_back(true);
        return outcome();
    };
    const Value second = invoke(route(), resumed, accepts(true), resuming(round_trip(state)));
    EXPECT_TRUE(py_eq(json(R"([[true], "feasible"])"),
                      array({array(Array(called.size(), boolean(true))), key(second, "status")})));
}

TEST(RepairResumeTests, ChangedStartOrCorridorDiscardsIncompatibleState) {
    const Value first =
        invoke(route(), returns(json(kUnknown)), accepts(true), resuming(kNull, nullptr, json(R"({"corridor": 1})")));
    for (const std::string change : {"start", "scope"}) {
        SCOPED_TRACE(change);
        Value request = route();
        if (change == "start") {  // request['initial']['velocity'][0] = .1
            const Object initial = with(fields(key(request, "initial")), "velocity", json("[0.1, 0, 0]"));
            request = object(with(fields(request), "initial", object(initial)));
        }
        const Value scope = object({{"corridor", integer_value(change == "scope" ? 2 : 1)}});
        std::vector<Value> seen;
        const Find find = [&](const Value& r, const RouteSearch&) {
            seen.push_back(r);
            return outcome();
        };
        const Value result = invoke(request, find, accepts(true), resuming(key(first, "repairState"), nullptr, scope));
        EXPECT_FALSE(py_truthy(key(key(result, "repairResume"), "compatible")));
        ASSERT_FALSE(seen.empty());
        EXPECT_TRUE(py_eq(json("[]"), key(seen[0], "constraints")));
    }
}

TEST(RepairResumeTests, ChangedConstraintsCannotReusePriorAcceptance) {
    const Value first = invoke(route(), returns(outcome()), accepts(true));
    EXPECT_TRUE(py_eq(text("feasible"), key(first, "status")));
    const Value second = invoke(route(), returns(outcome()), accepts(false), resuming(key(first, "repairState")));
    EXPECT_TRUE(is_null(key(second, "best")));
    EXPECT_TRUE(py_eq(text("unknown"), key(second, "status")));
}

TEST(RepairResumeTests, CancellationKeepsQueueSerializableForResume) {
    Extra extra;
    extra.cancelled = [] { return true; };
    const Value result = invoke(route(), fail("Cancelled search solved a branch"), accepts(true), extra);
    const Value state = round_trip(key(result, "repairState"));
    EXPECT_EQ(1u, length(key(state, "pending")));
}

TEST(RepairResumeTests, NodeAlternativesKeepEachBranchChoiceAndItsCloseTimings) {
    // outcome(value)['best'] is best(value).
    const auto variant = [](const std::string& name, const char* choice, const Value& value) {
        return object({{"branch", text(name)}, {"best", object(with(fields(best(value)), "alternativeBranchKey", text(choice)))}});
    };
    const Value incumbent = json(R"({"rows": [], "passages": [], "hits": []})");
    const Array accepted = {variant(branch_key({}, {}, {}), "a", integer_value(10)), variant("a1", "a", real(9.9)),
                            variant("a2", "a", real(9.8)),  variant("a3", "a", real(9.75)),
                            variant("b0", "b", real(9.95)), variant("b1", "b", real(9.0)),
                            variant("b2", "b", real(9.9)),  variant("c0", "c", real(5.))};
    const Array held = node_alternatives(accepted, incumbent, key(route(), "objective"));
    // Choice a: the incumbent's two close timings; b: its best plus its one timing within 0.3; c: its best.
    Array branches;
    for (const Value& v : held) branches.push_back(key(v, "branch"));
    EXPECT_TRUE(py_eq(json(R"(["b0", "a1", "b2", "a2", "c0"])"), array(branches)));
}

// ---- tests/unit/search/test_search_fixes.py: SearchFixTests

// SearchFixTests.exercise_incumbent: the Python passes no `work`, so no work hook is set.
Value exercise_incumbent(bool valid_seed = true, bool repair = false, bool error = false, bool cancel = false) {
    const Value request = json(R"({"constraints": [], "passages": [], "hitEvents": [], "maxTotalRunTicks": 0,
                                   "objective": {"axis": "X", "sense": "MAX"}})");
    std::vector<Value> calls;
    RepairOptions o;
    o.seconds = 1;
    o.candidate_seconds = .1;
    o.retries = 0;
    o.rank_equal_cost = true;
    o.optimize_goal = true;
    o.route_search = [&](const Value& branch, const SolveHooks&, const RouteSearch& search, bool) {
        calls.push_back(branch);
        if (calls.size() == 1) {
            search.on_candidate(best(integer_value(valid_seed ? 1 : 2)));
            const char* status = error ? "error" : cancel ? "cancelled" : "feasible";
            return object({{"status", text(status)}, {"termination", text(status)}, {"attempts", json("[]")},
                           {"best", error || cancel ? kNull : best(integer_value(2))}});
        }
        return object({{"status", text("feasible")}, {"termination", text("done")}, {"attempts", json("[]")},
                       {"best", best(integer_value(3))}});
    };
    o.vertical_check = [](const Value&, const Value&, const Value&) { return vertical(); };
    o.candidate_filter = [repair](const Value&, const Value& candidate, const Value&) {
        const bool accepted = !py_equal(key(candidate, "objective"), integer_value(2));
        return object({{"accepted", boolean(accepted)},
                       {"alternatives", repair ? json(R"([[{"leg": 0, "offset": 0, "mode": "X", "cmp": "GE", "rhs": 0}]])")
                                               : json("[]")}});
    };
    const Value result = solve_contact_branches(request, json("[]"), json("[]"), SolveHooks{}, o, nullptr);
    if (valid_seed) {
        EXPECT_TRUE(py_eq(integer_value(repair ? 3 : 1), key(key(key(result, "best"), "candidate"), "objective")));
        EXPECT_TRUE(py_eq(text("feasible"), key(result, "status")));
    }
    EXPECT_EQ(repair ? 2u : 1u, calls.size());
    return result;
}

TEST(SearchFixTests, OuterIncumbentSurvivesInvalidPolishAndRepairContinues) { exercise_incumbent(true, true); }

TEST(SearchFixTests, InvalidSeedIsNeverRetained) {
    const Value result = exercise_incumbent(false);
    EXPECT_TRUE(is_null(key(result, "best")));
}

TEST(SearchFixTests, OuterIncumbentSurvivesLaterSolverError) { exercise_incumbent(true, false, true); }

TEST(SearchFixTests, OuterIncumbentSurvivesLaterCancellation) { exercise_incumbent(true, false, false, true); }

// ---- tests/unit/search/test_anchor_search.py: AnchorSearchTests' repair cases

// solve_contact_branches(route(), [], [], object(), seconds=1, candidate_seconds=.1, retries=0, ...) with find_route
// patched; vertical_check is set only where the Python patched validate_vertical_schedule too.
RepairOptions anchor_options(const Find& find, bool patch_vertical) {
    RepairOptions o;
    o.seconds = 1;
    o.candidate_seconds = .1;
    o.retries = 0;
    o.route_search = [find](const Value& r, const SolveHooks&, const RouteSearch& search, bool) { return find(r, search); };
    if (patch_vertical) o.vertical_check = [](const Value&, const Value&, const Value&) { return vertical(); };
    return o;
}

TEST(AnchorSearchTests, StopPolicyKeepsNativeValidationAndCannotReusePolishedContext) {
    Array requested;
    const Find solve = [&](const Value&, const RouteSearch& search) {
        requested.push_back(search.stop_on_feasible ? boolean(*search.stop_on_feasible) : kNull);
        return outcome();
    };
    const auto invoke_with = [&](bool stop_on_feasible, const Value& resume_state) {
        RepairOptions o = anchor_options(solve, true);
        o.optimize_goal = true;
        o.rank_equal_cost = false;
        o.candidate_filter = accepts(true);
        o.stop_on_feasible = stop_on_feasible;
        o.resume_state = resume_state;
        return solve_contact_branches(route(), json("[]"), json("[]"), SolveHooks{}, o, nullptr);
    };
    const Value first = invoke_with(true, kNull);
    const Value second = invoke_with(false, key(first, "repairState"));
    EXPECT_TRUE(py_eq(json("[true, false]"), array(requested)));
    EXPECT_FALSE(py_truthy(key(key(second, "repairResume"), "compatible")));
}

TEST(AnchorSearchTests, ARelaxedRepairStateNeverResumesUnderIpopt) {
    const auto invoke_with = [](const char* backend, const Value& resume_state = kNull) {
        const Value scope = object({{"solvePolicy", policy_spec(object({{"numerical", text(backend)}}), false)}});
        RepairOptions o = anchor_options(returns(outcome()), true);
        o.repair_scope = scope;
        o.candidate_filter = accepts(true);
        o.resume_state = resume_state;
        return solve_contact_branches(route(), json("[]"), json("[]"), SolveHooks{}, o, nullptr);
    };
    const Value relaxed = invoke_with("relaxed");
    EXPECT_TRUE(py_truthy(key(key(invoke_with("relaxed", key(relaxed, "repairState")), "repairResume"), "compatible")));
    EXPECT_FALSE(py_truthy(key(key(invoke_with("ipopt", key(relaxed, "repairState")), "repairResume"), "compatible")));
    EXPECT_FALSE(
        py_truthy(key(key(invoke_with("relaxed_pipeline", key(relaxed, "repairState")), "repairResume"), "compatible")));
    EXPECT_THROW(policy_spec(object({{"numerical", text("gurobi")}}), false), std::invalid_argument);
}

TEST(AnchorSearchTests, CompletedOracleRejectsOnlySelectedModelAndLimitsStayPending) {
    const auto invoke_with = [](const char* worker_status, const char* termination = "worker_finished") {
        const Value diagnostic = object({{"status", text("unknown")}, {"termination", text(termination)},
                                         {"workerStatus", text(worker_status)}});
        const Value response = object({{"status", text("unknown")}, {"best", kNull}, {"termination", text("search_exhausted")},
                                       {"attempts", array({object({{"diagnostics", array({diagnostic})}})})}});
        RepairOptions o = anchor_options(returns(response), false);
        o.oracle_rejection = true;
        return solve_contact_branches(route(), json("[]"), json("[]"), SolveHooks{}, o, nullptr);
    };
    const Value rejected = key(invoke_with("Infeasible_Problem_Detected"), "repairState");
    const Value limited = key(invoke_with("Maximum_CpuTime_Exceeded"), "repairState");
    EXPECT_TRUE(py_truthy(key(first_of(key(rejected, "completed")), "oracleRejected")));
    EXPECT_TRUE(py_eq(json("[]"), key(rejected, "unresolved")));
    EXPECT_FALSE(py_truthy(key(first_of(key(limited, "completed")), "oracleRejected")));
    EXPECT_EQ(1u, length(key(limited, "unresolved")));
    // Every unsolved relaxed request is an infeasible verdict, a primal-infeasible one or not.
    for (const char* status : {"PrimalInfeasible", "NumericalError", "MaxIterations"}) {
        const Value completed = key(key(invoke_with(status, "disk_finished"), "repairState"), "completed");
        EXPECT_TRUE(py_truthy(key(first_of(completed), "oracleRejected"))) << status;
    }
    // So is a relaxed point the scalar validator rejects.
    const Value completed = key(key(invoke_with("Solved", "disk_rejected"), "repairState"), "completed");
    EXPECT_TRUE(py_truthy(key(first_of(completed), "oracleRejected")));
}

TEST(AnchorSearchTests, PreSolveProofsCompleteAnAlternativeWithoutIpopt) {
    const Value certificate = json(R"({"reason": "disk_control_relaxation_infeasible"})");
    const auto invoke_with = [&](const char* termination) {
        const Value response = object({{"status", text("unknown")}, {"best", kNull}, {"termination", text(termination)},
                                       {"attempts", array({object({{"status", text("blocked")}, {"certificate", certificate}})})}});
        RepairOptions o = anchor_options(returns(response), false);
        o.oracle_rejection = true;
        return solve_contact_branches(route(), json("[]"), json("[]"), SolveHooks{}, o, nullptr);
    };
    const Value proven = invoke_with("search_exhausted");
    const Value& completed_list = key(key(proven, "repairState"), "completed");
    ASSERT_EQ(1u, length(completed_list));  // completed, = ...
    const Value& completed = items(completed_list)[0];
    EXPECT_TRUE(py_eq(array({boolean(true), boolean(false), array({certificate})}),
                      array({key(completed, "proven"), key(completed, "oracleRejected"), key(completed, "certificates")})));
    EXPECT_TRUE(py_eq(json("[]"), key(key(proven, "repairState"), "unresolved")));
    const Value policy = policy_spec(json(R"({"purpose": "node", "oracleRejection": true})"), true);
    EXPECT_TRUE(py_eq(text("oracle_rejected"), key(pkc::outcome(proven, "model", policy), "status")));
    const Value interrupted = key(invoke_with("deadline"), "repairState");
    EXPECT_FALSE(py_truthy(key(first_of(key(interrupted, "completed")), "proven")));
    EXPECT_EQ(1u, length(key(interrupted, "unresolved")));
}

}  // namespace
}  // namespace pkc
