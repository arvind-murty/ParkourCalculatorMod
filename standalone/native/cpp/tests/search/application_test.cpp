#include "pkc/search/application.hpp"

#include <algorithm>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/constraints/variants.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/work.hpp"
#include "schema.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc {
namespace {

using test::golden;
using test::identical;
using test::key;

// transfer_bounds over a fresh native gate equals the Python on two ceiling scenes (a ceiling the launch can reach,
// and one it cannot) and the archived Real11 anchor contexts.
TEST(SolveEntryTests, TransferBoundsMatchPythonOnCeilingScenesAndReal11) {
    const Value g = golden("native_core/transfers");
    for (const Value& row : items(key(g, "cases")))
        EXPECT_TRUE(identical(key(row, "expected"), transfer_bounds(key(row, "scene"), key(row, "guides"), key(row, "motion"), kNull)));
    EXPECT_EQ(3u, items(key(g, "cases")).size());
}

// ---- tests.unit.search.test_anchor_search: the whole-run cases (AnchorNativeTests, RelaxedAutomaticSearchTests).
// The Python find_checkpoint_route(scene, compiler, **settings) calls are solve_case fixtures with the same request,
// settings and initial-jump domain; solve_case also replays the incumbent, which the Python search left to the test.

using test::json;
using test::py_eq;

std::string worker() {
    return (std::filesystem::path(executable_path("")).parent_path().parent_path() / "pkc_numerics_worker").string();
}

// The IPOPT worker built beside the tests stands in for PKC_IPOPT_PYTHON: without it the tests skip.
#define REQUIRE_WORKER() \
    if (!std::filesystem::exists(worker())) GTEST_SKIP() << "Set PKC_IPOPT_PYTHON for relaxed automatic search"

// tests/support/checkpoint_guidance.flat_scene(), unprepared.
Object flat_request() {
    return fields(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-10, -5, -10, 20, 12, 10],
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0.25, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "start", "goalBlock": "goal", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]}, {"id": "goal", "boxes": [[5, 0, -1, 6, 1, 1]]}],
        "movementSearch": {"types": ["normal"], "maxInputs": 30, "maxPrefixes": 96, "maxQueuedPrefixes": 128,
                           "maxChoicesPerType": 16}})"));
}

Value flat_scene() { return prepare_scene(object(flat_request())); }

using VariantObserver = std::function<void(const ConstraintVariants& variants)>;

Value run_case(const Value& fixture, const Value& resume_state = kNull, const VariantObserver& observe_variants = {}) {
    SolveCaseOptions options;
    options.worker = worker();
    options.resume_state = resume_state;
    options.observe_variants = observe_variants;
    return solve_case(fixture, options);
}

bool replays(const Value& result) {
    return py_truthy(key(replay_witness(prepare_scene(key(result, "effectiveRequest")), key(result, "best")), "passed"));
}

double number(const Value& v) { return num(v).value; }

TEST(AnchorNativeTests, ColdFiniteLandingWithObservableInternalQueries) {
    const Value fixture = object({{"request", flat_scene()},
                                  {"anchorSearch", json(R"({"anchors": []})")},
                                  {"settings", json(R"({"seconds": 5, "score_seconds": 2, "max_solver_calls": 20,
                                                        "score_call_limit": 4, "max_candidates": 4})")}});
    const Value run = run_case(fixture);
    const Value result = key(run, "result"), validation = key(run, "validation");
    ASSERT_FALSE(is_null(key(result, "best")));
    ASSERT_FALSE(items(validation).empty());
    EXPECT_TRUE(py_truthy(key(items(validation)[0], "passed")));
    const Value best = key(result, "best");
    const Value on_ground = key(key(best, "candidate"), "onGround");
    ASSERT_FALSE(items(on_ground).empty());
    EXPECT_TRUE(py_truthy(items(on_ground).back()));
    EXPECT_TRUE(py_eq(integer_value(8), key(key(key(result, "searchState"), "dfs"), "version")));
    EXPECT_TRUE(py_truthy(key(key(result, "anchorSearch"), "hardLatches")));
    // Interim queries are relaxed; IPOPT runs only for alarm confirmations and frame-end re-solves (counted apart).
    const Value work = key(result, "work");
    EXPECT_TRUE(py_eq(key(work, "confirmationIpoptCalls"), key(work, "workerLaunches")));
    EXPECT_GT(number(key(work, "conicCandidates")), 0);
    EXPECT_GE(number(key(work, "solverCalls")), number(key(work, "conicCandidates")));
    EXPECT_EQ(nullptr, get(fields(key(best, "candidate")), "model"));
    EXPECT_TRUE(py_truthy(key(key(result, "anchorSearch"), "nodes")));
    EXPECT_TRUE(py_eq(json(R"({"axis": "X", "sense": "MAX"})"), key(key(best, "route"), "objective")));
}

// RelaxedAutomaticSearchTests.search(**options): flat_scene with maxInputs 28 and maxPrefixes 64, anchor_search={},
// seconds=12, max_solver_calls=40, program_filter=InitialJumpDomain([0], max_inputs=28).
Value search(const Object& extra_settings = {}, const Value& resume_state = kNull) {
    Object request = fields(flat_scene());
    Object movement = fields(key(object(request), "movementSearch"));
    put(movement, "maxInputs", integer_value(28));
    put(movement, "maxPrefixes", integer_value(64));
    put(request, "movementSearch", object(movement));
    Object settings{{"seconds", integer_value(12)}, {"max_solver_calls", integer_value(40)}};
    for (const auto& [k, v] : extra_settings) put(settings, k, v);
    const Value fixture = object({{"request", object(request)}, {"anchorSearch", json("{}")},
                                  {"initialJumpInputs", json("[0]")}, {"settings", object(settings)}});
    return key(run_case(fixture, resume_state), "result");
}

TEST(RelaxedAutomaticSearchTests, AlarmsAreTheOnlyInterimIpoptAndThePublishedRouteIsPhysical) {
    REQUIRE_WORKER();
    const Value result = search({{"post_alarm", text("ipopt")}});
    const Value work = key(result, "work");
    EXPECT_TRUE(py_eq(key(work, "confirmationIpoptCalls"), key(work, "workerLaunches")));
    EXPECT_GT(number(key(work, "conicCandidates")), 0);
    EXPECT_EQ(nullptr, get(fields(key(key(result, "best"), "candidate")), "model"));
    EXPECT_TRUE(replays(result));
}

TEST(RelaxedAutomaticSearchTests, ThePostAlarmPipelineAnswersAlarmsWithClarabel) {
    REQUIRE_WORKER();
    const Value result = search();
    const Value work = key(result, "work");
    EXPECT_GT(number(key(work, "confirmations")), 0);
    EXPECT_GT(number(key(work, "confirmationClarabelSolves")), 0);
    EXPECT_TRUE(py_eq(json("[0, 0]"), array({key(work, "confirmationIpoptCalls"), key(work, "workerLaunches")})));
    EXPECT_EQ(nullptr, get(fields(key(key(result, "best"), "candidate")), "model"));
    EXPECT_TRUE(replays(result));
    // The answer to alarms is part of the run's identity: a run never resumes under the other one.
    EXPECT_THROW(search({{"post_alarm", text("ipopt")}}, key(result, "searchState")), std::invalid_argument);
    EXPECT_THROW(search({{"post_alarm", text("race")}}), std::invalid_argument);
}

// A past deadline replaces the 1000-s clock jump: work-only settings make both limits unbounded (task_settings), so the
// raced run's outcome must equal the reference while a timed run stops at its first deadline.
TEST(RelaxedAutomaticSearchTests, AWorkOnlyRunDoesNotReadTheClockIntoItsOutcome) {
    REQUIRE_WORKER();
    const Value reference = search({{"work_only", boolean(true)}});
    const Value raced = search({{"work_only", boolean(true)}, {"seconds", real(1e-9)}, {"candidate_seconds", real(1e-9)}});
    const Value timed = search({{"seconds", real(1e-9)}});
    EXPECT_NE(std::string::npos, as_text(key(timed, "termination")).find("deadline"));
    EXPECT_FALSE(is_null(key(reference, "best")));
    EXPECT_TRUE(py_eq(test::timeless(reference), test::timeless(raced)));
    EXPECT_THROW(search({{"work_only", integer_value(1)}}), std::invalid_argument);
}

struct WorkOnly {  // work.work_only(True) for the scope
    WorkOnly() { set_work_only(true); }
    ~WorkOnly() { set_work_only(false); }
};

// Only the work-only half: the timed replay's TimeoutError needs the 5 s compile budget inside replay_witness
// (application.cpp:1253) to expire, which no test can make happen without a clock seam.
TEST(RelaxedAutomaticSearchTests, AWorkOnlyReplayDoesNotReadTheClock) {
    REQUIRE_WORKER();
    const Value result = search({{"work_only", boolean(true)}});
    ASSERT_FALSE(is_null(key(result, "best")));
    const Value scene = prepare_scene(key(result, "effectiveRequest"));
    WorkOnly mode;
    EXPECT_TRUE(py_truthy(key(replay_witness(scene, key(result, "best")), "passed")));
}

// RelaxedAutomaticSearchTests.solve_relaxed(request): find_checkpoint_route(prepare_scene(request), compiler,
// anchor_search={}, seconds=20, max_solver_calls=40) and its checks; the incumbent.
Value solve_relaxed(const Value& request, const VariantObserver& observe_variants = {}) {
    const Value fixture = object({{"request", prepare_scene(request)}, {"anchorSearch", json("{}")},
                                  {"settings", json(R"({"seconds": 20, "max_solver_calls": 40})")}});
    const Value result = key(run_case(fixture, kNull, observe_variants), "result");
    const Value best = key(result, "best");
    EXPECT_FALSE(is_null(best)) << dumps(key(result, "termination"), false, false);
    if (is_null(best)) return best;
    const Value work = key(result, "work");
    EXPECT_GT(number(key(work, "conicCandidates")), 0);
    EXPECT_TRUE(py_eq(key(work, "confirmationIpoptCalls"), key(work, "workerLaunches")));
    EXPECT_GT(number(key(work, "frameEnds")), 0);
    EXPECT_EQ(nullptr, get(fields(key(best, "candidate")), "model"));
    EXPECT_TRUE(replays(result));
    // The solve report reads a feasible node's alternatives from the repair it keeps beside its committed program.
    const Value dfs = key(key(result, "searchState"), "dfs");
    for (const char* list : {"frames", "stack"})
        for (const Value& f : items(key(dfs, list))) {
            const Value generation = key(f, "generation");
            const Value* continuation = get(fields(generation), "continuation");
            if (!continuation) continue;
            const Value* nodes = get(fields(*continuation), "nodes");
            if (!nodes) continue;
            for (const auto& [id, n] : fields(*nodes))
                if (py_equal(key(n, "status"), text("feasible")))
                    EXPECT_TRUE(py_truthy(key(key(n, "repairState"), "completed"))) << id;
        }
    return best;
}

// RelaxedAutomaticSearchTests.boxes(types, **blocks).
Value boxes(const char* types, const char* blocks) {
    Object request = flat_request();
    put(request, "geometryBounds", json("[-10, -6, -10, 20, 12, 10]"));
    put(request, "blocks", json(blocks));
    Object movement = fields(key(object(request), "movementSearch"));
    put(movement, "types", json(types));
    put(request, "movementSearch", object(movement));
    return object(request);
}

TEST(RelaxedAutomaticSearchTests, RelaxedRouteSlabBoostsOntoAStepAndJumpsOn) {
    REQUIRE_WORKER();
    const Value best = solve_relaxed(boxes(R"(["normal", "stepping"])",
                                           R"([{"id": "start", "boxes": [[-2, 0, -2, 1, 1, 2]]},
                                               {"id": "slab", "boxes": [[1, 1, -2, 4, 1.5, 2]]},
                                               {"id": "goal", "boxes": [[6, 0, -1, 7, 1.5, 1]]}])"));
    ASSERT_FALSE(is_null(best));
    const Value contacts = key(key(best, "vertical"), "contacts");
    ASSERT_FALSE(items(contacts).empty());
    EXPECT_TRUE(py_eq(text("slab_boost"), key(items(contacts)[0], "case")));
    std::int64_t jumps = 0;
    for (const Value& j : items(key(key(best, "plan"), "jump"))) jumps += py_truthy(j);
    EXPECT_EQ(2, jumps);
    const Value positions = key(key(best, "candidate"), "positions");
    ASSERT_FALSE(items(positions).empty());
    EXPECT_GE(number(items(items(positions).back()).at(0)), 5.7);
}

TEST(RelaxedAutomaticSearchTests, RelaxedRoutesHitACeilingAndGrindUnderOne) {
    REQUIRE_WORKER();
    Value best = solve_relaxed(boxes(R"(["normal", "ceiling"])",
                                     R"([{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]},
                                         {"id": "roof", "boxes": [[1, 3.5, -2, 4, 4.5, 2]]},
                                         {"id": "goal", "boxes": [[5, 0, -1, 6, 1, 1]]}])"));
    ASSERT_FALSE(is_null(best));
    Array directions;
    for (const Value& c : items(key(key(best, "vertical"), "contacts"))) directions.push_back(key(c, "direction"));
    EXPECT_TRUE(contains(directions, integer_value(1)));
    Object grind = fields(key(test::fixture("movement/stepping/grind.json"), "request"));
    put(grind, "movementSearch", json(R"({"types": ["normal", "ceiling"], "maxInputs": 20})"));
    // The search needs the goal to be a face of its own, so the start floor ends where the goal begins and the goal
    // stands a sixteenth lower.
    const Value replaced = json(R"({"start": [[-4, 0, -3, 0.8, 1, 3]], "goal": [[0.8, 0, -1, 5, 0.9375, 2]]})");
    Array blocks;
    for (const Value& b : items(key(object(grind), "blocks"))) {
        const Value* boxes_of = get(fields(replaced), as_text(key(b, "id")));
        blocks.push_back(object(with(fields(b), "boxes", boxes_of ? *boxes_of : key(b, "boxes"))));
    }
    put(grind, "blocks", array(blocks));
    best = solve_relaxed(object(grind));
    ASSERT_FALSE(is_null(best));
    const Value contacts = key(key(best, "vertical"), "contacts");
    ASSERT_FALSE(items(contacts).empty());
    EXPECT_TRUE(py_eq(text("grind"), key(items(contacts)[0], "case")));
}

TEST(RelaxedAutomaticSearchTests, RelaxedRouteTurnsTowardAGoalOffTheInitialHeading) {
    REQUIRE_WORKER();
    const Value best = solve_relaxed(boxes(R"(["normal"])", R"([{"id": "start", "boxes": [[-2, 0, -2, 2, 1, 2]]},
                                                               {"id": "goal", "boxes": [[-1, 0, 4.5, 1, 1, 6]]}])"));
    ASSERT_FALSE(is_null(best));
    const Array& yaw = items(key(key(best, "candidate"), "yaw"));
    ASSERT_FALSE(yaw.empty());
    double low = number(yaw[0]), high = low;
    for (const Value& y : yaw) {
        low = std::min(low, number(y));
        high = std::max(high, number(y));
    }
    EXPECT_GT(high - low, 30);
    const Value positions = key(key(best, "candidate"), "positions");
    ASSERT_FALSE(items(positions).empty());
    EXPECT_GT(number(items(items(positions).back()).at(1)), 4.2);
}

// The Python test forces Python mode to patch ConstraintVariants.__init__; natively the solve's variant observer sees
// each generator a node solve builds, with its checks (inputs) and items (state).
TEST(RelaxedAutomaticSearchTests, RelaxedRouteRunsOffTheStartAndJumpsFromTheLowerBlock) {
    REQUIRE_WORKER();
    std::vector<std::pair<Array, Value>> built;
    const Value best = solve_relaxed(boxes(R"(["normal"])", R"([{"id": "start", "boxes": [[-2, 0, -2, 1, 1, 2]]},
                                                               {"id": "middle", "boxes": [[1, -1, -2, 4, 0, 2]]},
                                                               {"id": "goal", "boxes": [[6, -1, -1, 7, 0, 1]]}])"),
                                     [&built](const ConstraintVariants& variants) {
                                         built.emplace_back(variants.inputs().checks, key(variants.state(), "items"));
                                     });
    ASSERT_FALSE(is_null(best));
    const Value plan = key(best, "plan");
    const Array& grounded = items(key(plan, "grounded"));
    const Array& jump = items(key(plan, "jump"));
    const auto airborne = std::find_if(grounded.begin(), grounded.end(), [](const Value& g) { return !py_truthy(g); });
    ASSERT_NE(grounded.end(), airborne);  // grounded.index(False)
    const std::int64_t left = airborne - grounded.begin();
    const auto before = jump.begin() + std::min<std::int64_t>(left, static_cast<std::int64_t>(jump.size()));
    EXPECT_FALSE(std::any_of(jump.begin(), before, [](const Value& j) { return py_truthy(j); }));
    std::int64_t jumps = 0;
    for (const Value& j : jump) jumps += py_truthy(j);
    EXPECT_EQ(1, jumps);
    // The run-off's node solve leaves start by the face its screen carried, not by start's floor checks.
    const std::int64_t walk = left - 1;
    std::vector<const Array*> solves;
    for (const auto& [checks, variant_items] : built) {
        bool walked = false;
        for (const Value& i : items(variant_items)) {
            const Value* role = get(fields(i), "role");
            walked = walked || (role && py_equal(*role, text("walk_off")) && py_equal(key(i, "offset"), integer_value(walk)) &&
                                items(key(i, "rows")).size() == 1);
        }
        if (walked) solves.push_back(&checks);
    }
    EXPECT_FALSE(solves.empty());
    Array start_checks;
    for (const Array* checks : solves)
        for (const Value& c : *checks)
            if (py_equal(key(c, "offset"), integer_value(walk)) && py_equal(key(key(c, "block"), "id"), text("start")))
                start_checks.push_back(c);
    EXPECT_TRUE(py_eq(json("[]"), array(start_checks)));
}

// The Python patched RelaxedDispatch.solve and .full_strength and, under the native core, set the request observer;
// natively every leg solve dispatches natively, so SolveCaseOptions::request_observer sees every request.
TEST(RelaxedAutomaticSearchTests, ACancelledFrameEndSolveIsRepeatedOnResumeAndNothingElseIs) {
    REQUIRE_WORKER();
    const Value fixture =
        object({{"request", boxes(R"(["normal"])", R"([{"id": "start", "boxes": [[-2, 0, -2, 1, 1, 2]]},
                                                      {"id": "middle", "boxes": [[1, -1, -2, 4, 0, 2]]},
                                                      {"id": "goal", "boxes": [[6, -1, -1, 7, 0, 1]]}])")},
                {"anchorSearch", json(R"({"anchors": []})")},
                {"settings", json(R"({"seconds": 20, "score_seconds": 4, "max_solver_calls": 40})")}});
    std::vector<std::string> requests, frame_ends;
    std::vector<std::shared_ptr<bool>> cancel_next;
    const auto request_key = [](const Value& problem, double seconds) {
        return fingerprint(prepare_problem(object(with(fields(problem), "seconds", real(seconds)))));
    };
    const auto frame_end_started = [&](const Value& problem, double seconds) {
        frame_ends.push_back(request_key(problem, seconds));
        if (!cancel_next.empty()) {
            *cancel_next.back() = true;
            cancel_next.pop_back();
        }
    };
    const auto observed = [&](const std::string& mode, const Value& problem, double seconds, bool, const Value* result) {
        if (!result && mode == "solve")
            requests.push_back(request_key(problem, seconds));
        else if (!result && mode == "full_strength")
            frame_end_started(problem, seconds);
    };
    const auto session = [&](const Value& saved, bool interrupt = false) {
        auto cancel = std::make_shared<bool>(false);
        if (interrupt) cancel_next.push_back(cancel);
        SolveCaseOptions options;
        options.worker = worker();
        options.resume_state = is_null(saved) ? kNull : json(dumps(saved, false, false));
        options.cancelled = [cancel] { return *cancel; };
        options.request_observer = observed;
        return solve_case(fixture, options);
    };
    const Value interrupted = key(session(kNull, true), "result");
    const Value rerun_run = session(key(interrupted, "searchState"));
    const Value rerun = key(rerun_run, "result"), validation = key(rerun_run, "validation");
    const std::pair<std::size_t, std::size_t> published{requests.size(), frame_ends.size()};
    const Value complete = key(session(key(rerun, "searchState")), "result");
    EXPECT_TRUE(py_eq(json(R"(["cancelled", "cancelled", null])"),
                      array({key(interrupted, "status"), key(interrupted, "termination"), key(interrupted, "best")})));
    EXPECT_TRUE(py_eq(integer_value(0), key(key(interrupted, "work"), "frameEnds")));
    // The cancelled frame-end solve runs again exactly; no other request repeats.
    ASSERT_GE(frame_ends.size(), 2u);
    EXPECT_EQ(frame_ends[0], frame_ends[1]);
    EXPECT_EQ(frame_ends.size() - 1, std::set<std::string>(frame_ends.begin(), frame_ends.end()).size());
    EXPECT_EQ(requests.size(), std::set<std::string>(requests.begin(), requests.end()).size());
    ASSERT_FALSE(items(validation).empty());
    EXPECT_TRUE(py_truthy(key(items(validation)[0], "passed")));
    EXPECT_EQ(nullptr, get(fields(key(key(rerun, "best"), "candidate")), "model"));
    EXPECT_EQ(published, (std::pair<std::size_t, std::size_t>{requests.size(), frame_ends.size()}));
    EXPECT_TRUE(py_eq(key(key(rerun, "best"), "candidate"), key(key(complete, "best"), "candidate")));
}

}  // namespace
}  // namespace pkc
