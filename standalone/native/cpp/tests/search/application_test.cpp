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
#include "pkc/movement/generation.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/work.hpp"
#include "schema.hpp"
#include "search/application_internal.hpp"
#include "support/numerics.hpp"
#include "support/search.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc {
namespace {

using test::expected;
using test::identical;
using test::key;

// transfer_bounds over a fresh gate reproduces the expected bounds on two ceiling scenes (a ceiling the launch can
// reach, and one it cannot) and the archived Real11 anchor contexts.
TEST(SolveEntryTests, TransferBoundsMatchTheRecordedBoundsOnCeilingScenesAndReal11) {
    const Value g = expected("transfers");
    for (const Value& row : items(key(g, "cases")))
        EXPECT_TRUE(identical(key(row, "expected"), transfer_bounds(key(row, "scene"), key(row, "guides"), key(row, "motion"), kNull)));
    EXPECT_EQ(3u, items(key(g, "cases")).size());
}

// ---- whole runs: solve_case on a request, its settings and initial-jump domain; solve_case also replays the
// incumbent.

using test::json;
using test::json_eq;

using test::worker;

// The IPOPT worker built beside the tests: without it the tests skip.
#define REQUIRE_WORKER() \
    if (!std::filesystem::exists(worker())) GTEST_SKIP() << "No pkc_numerics_worker for the relaxed automatic search"

using test::flat_request;
using test::flat_scene;

using VariantObserver = std::function<void(const ConstraintVariants& variants)>;

Value run_case(const Value& fixture, const Value& resume_state = kNull, const VariantObserver& observe_variants = {}) {
    SolveCaseOptions options;
    options.worker = worker();
    options.resume_state = resume_state;
    options.observe_variants = observe_variants;
    return solve_case(fixture, options);
}

bool replays(const Value& result) {
    return is_truthy(key(replay_witness(prepare_scene(key(result, "effectiveRequest")), key(result, "best")), "passed"));
}

using test::number;

TEST(AnchorSolveTests, ColdFiniteLandingWithObservableInternalQueries) {
    const Value fixture = object({{"request", flat_scene()},
                                  {"anchorSearch", json(R"({"anchors": []})")},
                                  {"settings", json(R"({"seconds": 5, "score_seconds": 2, "max_solver_calls": 20,
                                                        "score_call_limit": 4, "max_candidates": 4})")}});
    const Value run = run_case(fixture);
    const Value result = key(run, "result"), validation = key(run, "validation");
    ASSERT_FALSE(is_null(key(result, "best")));
    ASSERT_FALSE(items(validation).empty());
    EXPECT_TRUE(is_truthy(key(items(validation)[0], "passed")));
    const Value best = key(result, "best");
    const Value on_ground = key(key(best, "candidate"), "onGround");
    ASSERT_FALSE(items(on_ground).empty());
    EXPECT_TRUE(is_truthy(items(on_ground).back()));
    EXPECT_TRUE(json_eq(integer_value(8), key(key(key(result, "searchState"), "dfs"), "version")));
    EXPECT_TRUE(is_truthy(key(key(result, "anchorSearch"), "hardLatches")));
    // Interim queries are relaxed; IPOPT runs only for alarm confirmations and frame-end re-solves (counted apart).
    const Value work = key(result, "work");
    EXPECT_TRUE(json_eq(key(work, "confirmationIpoptCalls"), key(work, "workerLaunches")));
    EXPECT_GT(number(key(work, "conicCandidates")), 0);
    EXPECT_GE(number(key(work, "solverCalls")), number(key(work, "conicCandidates")));
    EXPECT_EQ(nullptr, get(fields(key(best, "candidate")), "model"));
    EXPECT_TRUE(is_truthy(key(key(result, "anchorSearch"), "nodes")));
    EXPECT_TRUE(json_eq(json(R"({"axis": "X", "sense": "MAX"})"), key(key(best, "route"), "objective")));
}

// RelaxedAutomaticSearchTests.search(**options): flat_scene with maxInputs 28 and maxPrefixes 64, anchor_search={},
// seconds=12, max_solver_calls=40, program_filter=InitialJumpDomain([0], max_inputs=28).
Value search_fixture(const Object& extra_settings = {}) {
    Object request = fields(flat_scene());
    Object movement = fields(key(object(request), "movementSearch"));
    put(movement, "maxInputs", integer_value(28));
    put(movement, "maxPrefixes", integer_value(64));
    put(request, "movementSearch", object(movement));
    Object settings{{"seconds", integer_value(12)}, {"max_solver_calls", integer_value(40)}};
    for (const auto& [k, v] : extra_settings) put(settings, k, v);
    return object({{"request", object(request)}, {"anchorSearch", json("{}")},
                   {"initialJumpInputs", json("[0]")}, {"settings", object(settings)}});
}

Value search(const Object& extra_settings = {}, const Value& resume_state = kNull) {
    return key(run_case(search_fixture(extra_settings), resume_state), "result");
}

TEST(RelaxedAutomaticSearchTests, AlarmsAreTheOnlyInterimIpoptAndThePublishedRouteIsPhysical) {
    REQUIRE_WORKER();
    const Value result = search({{"post_alarm", text("ipopt")}});
    const Value work = key(result, "work");
    EXPECT_TRUE(json_eq(key(work, "confirmationIpoptCalls"), key(work, "workerLaunches")));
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
    EXPECT_TRUE(json_eq(json("[0, 0]"), array({key(work, "confirmationIpoptCalls"), key(work, "workerLaunches")})));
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
    EXPECT_TRUE(json_eq(test::timeless(reference), test::timeless(raced)));
    EXPECT_THROW(search({{"work_only", integer_value(1)}}), std::invalid_argument);
}

struct WorkOnly {  // work-only mode for the scope
    WorkOnly() { set_work_only(true); }
    ~WorkOnly() { set_work_only(false); }
};

// Only the work-only half: the timed replay's Timeout needs the 5 s compile budget inside replay_witness
// (application.cpp:1253) to expire, which no test can make happen without a clock seam.
TEST(RelaxedAutomaticSearchTests, AWorkOnlyReplayDoesNotReadTheClock) {
    REQUIRE_WORKER();
    const Value result = search({{"work_only", boolean(true)}});
    ASSERT_FALSE(is_null(key(result, "best")));
    const Value scene = prepare_scene(key(result, "effectiveRequest"));
    WorkOnly mode;
    EXPECT_TRUE(is_truthy(key(replay_witness(scene, key(result, "best")), "passed")));
}

// SolveCaseOptions::observe_repair sees each node solve's repair call and alarm_fraction sets the alarm fraction.
TEST(RelaxedAutomaticSearchTests, SearchRunsOnTheRelaxationAndPublishesFrameEndAnswers) {
    REQUIRE_WORKER();
    struct Repair {
        Value route;
        bool variants;
        Value policy, best;
    };
    std::vector<Repair> repairs;
    SolveCaseOptions options;
    options.worker = worker();
    options.observe_repair = [&repairs](const Value& route, bool variants, const Value& policy, const Value& best) {
        repairs.push_back({route, variants, policy, best});
    };
    // Without the alarm every witness stays relaxed until its frame-end re-solve.
    options.alarm_fraction = 1.0;
    const Value result = key(solve_case(search_fixture(), options), "result");
    std::vector<const Repair*> frame_ends;
    std::vector<Value> finishes;
    for (const Repair& r : repairs) {
        const bool full_strength = json_equal(key(r.policy, "numerical"), text("full_strength"));
        if (full_strength)
            frame_ends.push_back(&r);
        else if (json_equal(key(r.policy, "purpose"), text("terminal")) && !is_null(r.best))
            finishes.push_back(r.best);
    }
    const Value work = key(result, "work");
    // A frame-end re-solve repairs its relaxed witness's own branch route.
    EXPECT_TRUE(json_eq(key(work, "frameEnds"), integer_value(static_cast<std::int64_t>(frame_ends.size()))));
    ASSERT_FALSE(frame_ends.empty());
    std::size_t terminal = 0;
    for (const Repair* f : frame_ends) {
        EXPECT_FALSE(f->variants);
        EXPECT_FALSE(is_truthy(key(f->policy, "rankEqualCost")));
        if (!json_equal(key(f->policy, "purpose"), text("terminal"))) continue;
        ++terminal;
        EXPECT_TRUE(std::any_of(finishes.begin(), finishes.end(),
                                [f](const Value& best) { return json_equal(f->route, key(best, "route")); }));
    }
    EXPECT_GT(terminal, 0u);
    ASSERT_FALSE(finishes.empty());
    const Value relaxed = finishes[0];
    EXPECT_TRUE(json_eq(text("relaxed_disk"), key(key(relaxed, "candidate"), "model")));
    const Value best = key(result, "best");
    ASSERT_FALSE(is_null(best));
    EXPECT_EQ(nullptr, get(fields(key(best, "candidate")), "model"));
    EXPECT_TRUE(json_eq(key(best, "candidate"), key(key(key(key(result, "searchState"), "dfs"), "best"), "candidate")));
    EXPECT_TRUE(json_eq(integer_value(0), key(work, "workerLaunches")));
    EXPECT_GT(number(key(work, "conicCandidates")), 0);
    EXPECT_GT(number(key(work, "frameEndIpoptCalls")), 0);
    const Value scene = prepare_scene(key(result, "effectiveRequest"));
    const Value physical = replay_witness(scene, best);
    EXPECT_TRUE(is_truthy(key(physical, "passed")));
    EXPECT_TRUE(is_null(key(physical, "model")));
    const Value checked = replay_witness(scene, relaxed);
    EXPECT_TRUE(is_truthy(key(checked, "passed")));
    EXPECT_TRUE(json_eq(text("relaxed_disk"), key(checked, "model")));
    const Value candidate = key(relaxed, "candidate");
    Array controls = items(key(candidate, "controls"));
    Array row = items(controls.at(3));
    row.at(0) = real(number(row.at(0)) * .9);
    controls.at(3) = array(std::move(row));
    const Value perturbed = object(with(fields(relaxed), "candidate", object(with(fields(candidate), "controls",
                                                                                   array(std::move(controls))))));
    EXPECT_FALSE(is_truthy(key(replay_witness(scene, perturbed), "passed")));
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
    EXPECT_TRUE(json_eq(key(work, "confirmationIpoptCalls"), key(work, "workerLaunches")));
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
                if (json_equal(key(n, "status"), text("feasible")))
                    EXPECT_TRUE(is_truthy(key(key(n, "repairState"), "completed"))) << id;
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
    EXPECT_TRUE(json_eq(text("slab_boost"), key(items(contacts)[0], "case")));
    std::int64_t jumps = 0;
    for (const Value& j : items(key(key(best, "plan"), "jump"))) jumps += is_truthy(j);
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
    EXPECT_TRUE(json_eq(text("grind"), key(items(contacts)[0], "case")));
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

// The solve's variant observer sees each generator a node solve builds, with its checks (inputs) and items (state).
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
    const auto airborne = std::find_if(grounded.begin(), grounded.end(), [](const Value& g) { return !is_truthy(g); });
    ASSERT_NE(grounded.end(), airborne);  // the first airborne tick
    const std::int64_t left = airborne - grounded.begin();
    const auto before = jump.begin() + std::min<std::int64_t>(left, static_cast<std::int64_t>(jump.size()));
    EXPECT_FALSE(std::any_of(jump.begin(), before, [](const Value& j) { return is_truthy(j); }));
    std::int64_t jumps = 0;
    for (const Value& j : jump) jumps += is_truthy(j);
    EXPECT_EQ(1, jumps);
    // The run-off's node solve leaves start by the face its screen carried, not by start's floor checks.
    const std::int64_t walk = left - 1;
    std::vector<const Array*> solves;
    for (const auto& [checks, variant_items] : built) {
        bool walked = false;
        for (const Value& i : items(variant_items)) {
            const Value* role = get(fields(i), "role");
            walked = walked || (role && json_equal(*role, text("walk_off")) && json_equal(key(i, "offset"), integer_value(walk)) &&
                                items(key(i, "rows")).size() == 1);
        }
        if (walked) solves.push_back(&checks);
    }
    EXPECT_FALSE(solves.empty());
    Array start_checks;
    for (const Array* checks : solves)
        for (const Value& c : *checks)
            if (json_equal(key(c, "offset"), integer_value(walk)) && json_equal(key(key(c, "block"), "id"), text("start")))
                start_checks.push_back(c);
    EXPECT_TRUE(json_eq(json("[]"), array(start_checks)));
}

// SolveCaseOptions::request_observer sees every relaxed request a leg solve dispatches.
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
    EXPECT_TRUE(json_eq(json(R"(["cancelled", "cancelled", null])"),
                      array({key(interrupted, "status"), key(interrupted, "termination"), key(interrupted, "best")})));
    EXPECT_TRUE(json_eq(integer_value(0), key(key(interrupted, "work"), "frameEnds")));
    // The cancelled frame-end solve runs again exactly; no other request repeats.
    ASSERT_GE(frame_ends.size(), 2u);
    EXPECT_EQ(frame_ends[0], frame_ends[1]);
    EXPECT_EQ(frame_ends.size() - 1, std::set<std::string>(frame_ends.begin(), frame_ends.end()).size());
    EXPECT_EQ(requests.size(), std::set<std::string>(requests.begin(), requests.end()).size());
    ASSERT_FALSE(items(validation).empty());
    EXPECT_TRUE(is_truthy(key(items(validation)[0], "passed")));
    EXPECT_EQ(nullptr, get(fields(key(key(rerun, "best"), "candidate")), "model"));
    EXPECT_EQ(published, (std::pair<std::size_t, std::size_t>{requests.size(), frame_ends.size()}));
    EXPECT_TRUE(json_eq(key(key(rerun, "best"), "candidate"), key(key(complete, "best"), "candidate")));
}

// solve_program checks one fixed program as the anchor search checks a node: a jump from the start onto a goal a block
// away solves, and its witness passes the independent replay.
TEST(SolveProgramTests, AJumpOntoTheGoalSolvesAndItsWitnessReplays) {
    REQUIRE_WORKER();
    Object request = flat_request();
    // A gap of a block: closer than a player's width, the two tops would merge into one face.
    put(request, "initial", json(R"({"position": [2.5, 1, 0], "velocity": [0.25, -0.0784000015258789, 0], "yaw": -90})"));
    put(request, "blocks", json(R"([{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]},
                                    {"id": "goal", "boxes": [[4, 0, -1, 5, 1, 1]]}])"));
    const Value scene = prepare_scene(object(request));
    const Program start = program_from_value(empty_program(key(scene, "initial"), 0.));
    GenerationContext context;
    context.scene = std::make_shared<const GenerationScene>(scene);
    context.threshold = Num{0., false};
    context.max_inputs = 30;
    context.program = std::make_shared<const Program>(start);
    context.state = boundary_state(start);
    std::optional<Program> program;
    for (const MovementChoice& choice : generate_choices("normal", context))
        if (!program && choice.profile.jump.front() && choice.terminal_support.value == "goal")
            program = append_choice(start, choice);
    ASSERT_TRUE(program);
    SolveCaseOptions options;
    options.worker = worker();
    const Value result = solve_program(
        scene, object(with(with(fields(to_value(*program)), "decisionNode", text("n")), "decisionDepth", integer_value(1))),
        options, 8);
    ASSERT_TRUE(json_eq(text("feasible"), key(result, "status"))) << dumps(key(result, "status"), false, true);
    const Value best = key(key(key(result, "repairState"), "acceptedResult"), "best");
    EXPECT_TRUE(is_truthy(key(replay_witness(scene, best), "passed")));
}

}  // namespace
}  // namespace pkc
