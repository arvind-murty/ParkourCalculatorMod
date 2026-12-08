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
#include "pkc/spatial/surfaces.hpp"
#include "pkc/work.hpp"
#include "constraints/variant_state.hpp"
#include "schema.hpp"
#include "search/application_internal.hpp"
#include "search/anchors/guide_records.hpp"
#include "search/dfs_state_records.hpp"
#include "search/application_records.hpp"
#include "search/result_records.hpp"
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
    for (const Value& row : items(key(g, "cases"))) {
        const TransferBounds bounds = transfer_bounds(scene_from_value(key(row, "scene")),
                                                      test::guide_plan(key(row, "guides")),
                                                      test::motion(key(row, "motion")));
        EXPECT_TRUE(identical(key(row, "expected"), codec::encode(bounds)));
    }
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
    if (!is_null(resume_state)) options.load_resume_state = [resume_state] {
        return codec::from_value<EventSearchState>(resume_state, "state");
    };
    options.observe_variants = observe_variants;
    return solve_case(fixture, options);
}

// The report's incumbent witness.
RouteBest incumbent(const Value& result) { return codec::from_value<Incumbent>(key(result, "best"), "best").witness; }

bool replays(const Value& result) {
    return replay_witness(codec::from_value<SearchTask>(key(result, "task"), "task").scene, incumbent(result)).passed;
}

using test::number;

TEST(AnchorSolveTests, ColdFiniteLandingWithObservableInternalQueries) {
    const Value fixture = object({{"request", to_value(flat_scene())},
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
    Object request = fields(to_value(flat_scene()));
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

TEST(RelaxedAutomaticSearchTests, ExplicitTaskCapsSurviveResumeWithoutAcquiringSceneDefaults) {
    REQUIRE_WORKER();
    Program five_jumps;
    five_jumps.profile.duration = 5;
    five_jumps.profile.grounded.assign(6, true);
    five_jumps.profile.jump.assign(5, true);
    for (bool explicit_cap : {false, true}) {
        SCOPED_TRACE(explicit_cap);
        Object fixture = fields(search_fixture({{"work_only", boolean(true)}}));
        Object request = fields(at(fixture, "request"));
        erase(request, "maxJumps");
        if (explicit_cap) put(request, "maxJumps", integer_value(4));
        put(fixture, "request", object(std::move(request)));
        SolveCaseOptions options;
        options.worker = worker();
        options.max_solver_calls = 1;
        const Value partial = solve_case(object(fixture), options);
        const Value saved = key(key(partial, "result"), "searchState");
        options.load_resume_state = [saved] { return codec::from_value<EventSearchState>(saved, "state"); };
        options.max_solver_calls = 1024;
        const Value resumed = solve_case(object(fixture), options);
        const SearchTask task = codec::from_value<SearchTask>(key(key(resumed, "result"), "task"), "task");
        EXPECT_EQ(4, task.scene.max_jumps);
        EXPECT_EQ(explicit_cap, task.caps.max_jumps.has_value());
        EXPECT_EQ(!explicit_cap, within_caps(task.caps, five_jumps));
        EXPECT_TRUE(identical(codec::encode(task), codec::encode(codec::from_value<SearchTask>(
                                                     codec::encode(task), "task"))));
    }
}

TEST(RelaxedAutomaticSearchTests, ReusingAResumeLoaderKeepsItsRunsIndependent) {
    REQUIRE_WORKER();
    const Value partial = search({{"work_only", boolean(true)}, {"max_solver_calls", integer_value(1)}});
    const Value saved = key(partial, "searchState");
    const Value fixture = search_fixture({{"work_only", boolean(true)}});
    std::vector<std::shared_ptr<Frame>> loaded_frames;
    std::int64_t loads = 0;
    SolveCaseOptions options;
    options.worker = worker();
    options.load_resume_state = [&] {
        ++loads;
        EventSearchState state = codec::from_value<EventSearchState>(saved, "state");
        if (!state.dfs || state.dfs->stack.empty())
            throw std::runtime_error("test requires an interrupted DFS frame");
        loaded_frames.push_back(state.dfs->stack.front());
        return state;
    };
    const Value first = solve_case(fixture, options);
    const Value second = solve_case(fixture, options);
    ASSERT_EQ(2, loads);
    ASSERT_EQ(2u, loaded_frames.size());
    EXPECT_NE(loaded_frames[0], loaded_frames[1]);
    EXPECT_TRUE(test::identical(test::timeless(first), test::timeless(second)));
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

TEST(RelaxedAutomaticSearchTests, ReplayPreservesEveryInitialComponentAndOptionalFlag) {
    REQUIRE_WORKER();
    const Value result = search({{"work_only", boolean(true)}});
    const Scene scene = codec::from_value<SearchTask>(key(result, "task"), "task").scene;
    const RouteBest best = incumbent(result);
    WorkOnly mode;
    const auto rejects_initial_change = [&](const Scene& changed) {
        try {
            replay_witness(changed, best);
            ADD_FAILURE() << "Changed initial state reached physical replay";
        } catch (const std::invalid_argument& error) {
            EXPECT_STREQ("Replay changed the original initial state", error.what());
        }
    };
    for (std::size_t axis = 0; axis < 3; ++axis) {
        SCOPED_TRACE(axis);
        Scene changed = scene;
        changed.initial.position[axis] += 1;
        rejects_initial_change(changed);
        changed = scene;
        changed.initial.velocity[axis] += 1;
        rejects_initial_change(changed);
    }
    Scene changed = scene;
    changed.initial.yaw += 1;
    rejects_initial_change(changed);
    changed = scene;
    changed.initial.on_ground = false;
    rejects_initial_change(changed);
    changed = scene;
    changed.initial.previous_horizontal_collision = false;
    rejects_initial_change(changed);
    changed = scene;
    changed.initial.yaw = scene.initial.yaw;
    EXPECT_TRUE(replay_witness(changed, best).passed);
}

// Timed replay depends on its real compile deadline; this covers the work-only path.
TEST(RelaxedAutomaticSearchTests, AWorkOnlyReplayDoesNotReadTheClock) {
    REQUIRE_WORKER();
    const Value result = search({{"work_only", boolean(true)}});
    ASSERT_FALSE(is_null(key(result, "best")));
    const Scene scene = codec::from_value<SearchTask>(key(result, "task"), "task").scene;
    WorkOnly mode;
    EXPECT_TRUE(replay_witness(scene, incumbent(result)).passed);
}

// SolveCaseOptions::observe_repair sees each node solve's repair call and alarm_fraction sets the alarm fraction.
TEST(RelaxedAutomaticSearchTests, SearchRunsOnTheRelaxationAndPublishesFrameEndAnswers) {
    REQUIRE_WORKER();
    struct Repair {
        Value route;
        bool variants;
        SolvePolicy policy;
        Value best;
    };
    std::vector<Repair> repairs;
    SolveCaseOptions options;
    options.worker = worker();
    options.observe_repair = [&repairs](const Route& route, bool variants, const SolvePolicy& policy,
                                        const std::optional<RouteBest>& best) {
        repairs.push_back({to_value(route), variants, policy, best ? to_value(*best) : kNull});
    };
    // Without the alarm every witness stays relaxed until its frame-end re-solve.
    options.alarm_fraction = 1.0;
    const Value result = key(solve_case(search_fixture(), options), "result");
    std::vector<const Repair*> frame_ends;
    std::vector<Value> finishes;
    for (const Repair& r : repairs) {
        const bool full_strength = r.policy.numerical == NumericalBackend::full_strength;
        if (full_strength)
            frame_ends.push_back(&r);
        else if (r.policy.purpose == PolicyPurpose::terminal && !is_null(r.best))
            finishes.push_back(r.best);
    }
    const Value work = key(result, "work");
    // A frame-end re-solve repairs its relaxed witness's own branch route.
    EXPECT_TRUE(json_eq(key(work, "frameEnds"), integer_value(static_cast<std::int64_t>(frame_ends.size()))));
    ASSERT_FALSE(frame_ends.empty());
    std::size_t terminal = 0;
    for (const Repair* f : frame_ends) {
        EXPECT_FALSE(f->variants);
        EXPECT_FALSE(f->policy.rank_equal_cost);
        if (f->policy.purpose != PolicyPurpose::terminal) continue;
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
    const Scene scene = codec::from_value<SearchTask>(key(result, "task"), "task").scene;
    const WitnessReplay physical = replay_witness(scene, incumbent(result));
    EXPECT_TRUE(physical.passed);
    EXPECT_FALSE(physical.model.has_value());
    RouteBest relaxed_witness = codec::from_value<RouteBest>(relaxed, "relaxed");
    const WitnessReplay checked = replay_witness(scene, relaxed_witness);
    EXPECT_TRUE(checked.passed);
    EXPECT_EQ(std::optional<CandidateModel>(CandidateModel::relaxed_disk), checked.model);
    double& control = relaxed_witness.candidate.controls.value().at(3)[0];
    control = control * .9;
    EXPECT_FALSE(replay_witness(scene, relaxed_witness).passed);
}

// RelaxedAutomaticSearchTests.solve_relaxed(request): find_checkpoint_route(prepare_scene(request), compiler,
// anchor_search={}, seconds=20, max_solver_calls=40) and its checks; the incumbent.
Value solve_relaxed(const Value& request, const VariantObserver& observe_variants = {}) {
    const Value fixture = object({{"request", to_value(prepare_scene(request))}, {"anchorSearch", json("{}")},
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
    std::vector<std::pair<std::vector<ContactCheck>, std::vector<VariantItem>>> built;
    const Value best = solve_relaxed(boxes(R"(["normal"])", R"([{"id": "start", "boxes": [[-2, 0, -2, 1, 1, 2]]},
                                                               {"id": "middle", "boxes": [[1, -1, -2, 4, 0, 2]]},
                                                               {"id": "goal", "boxes": [[6, -1, -1, 7, 0, 1]]}])"),
                                     [&built](const ConstraintVariants& variants) {
                                         built.emplace_back(variants.inputs().checks, variants.state().items);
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
    std::vector<const std::vector<ContactCheck>*> solves;
    for (const auto& [checks, variant_items] : built) {
        bool walked = false;
        for (const VariantItem& i : variant_items)
            walked = walked || (i.role == VariantRole::walk_off && i.offset == walk && i.rows && i.rows->size() == 1);
        if (walked) solves.push_back(&checks);
    }
    EXPECT_FALSE(solves.empty());
    std::size_t start_checks = 0;
    for (const std::vector<ContactCheck>* checks : solves)
        for (const ContactCheck& c : *checks) start_checks += c.offset == walk && c.face == "start";
    EXPECT_EQ(0u, start_checks);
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
    const auto request_key = [](Problem problem, double seconds) {
        problem.seconds = seconds;
        return fingerprint(problem);
    };
    const auto frame_end_started = [&](const Problem& problem, double seconds) {
        frame_ends.push_back(request_key(problem, seconds));
        if (!cancel_next.empty()) {
            *cancel_next.back() = true;
            cancel_next.pop_back();
        }
    };
    const auto observed = [&](const std::string& mode, const Problem& problem, double seconds, bool,
                              const NumericalResult* result) {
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
        if (!is_null(saved)) options.load_resume_state = [encoded = json(dumps(saved, false, false))] {
            return codec::from_value<EventSearchState>(encoded, "state");
        };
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
    const Scene scene = prepare_scene(object(request));
    const std::string goal = scene_geometry(scene).block_top("goal").name;
    const Program start = empty_program(scene.initial, 0.);
    GenerationContext context;
    context.scene = std::make_shared<const GenerationScene>(scene);
    context.threshold = 0.;
    context.max_inputs = 30;
    context.program = std::make_shared<const Program>(start);
    context.state = boundary_state(start);
    std::optional<Program> program;
    for (const MovementChoice& choice : generate_choices(MovementType::normal, context))
        if (!program && choice.profile.jump.front() && choice.terminal_support == goal)
            program = append_choice(start, choice);
    ASSERT_TRUE(program);
    program->notes.decision_node = std::optional<std::string>{"n"};
    program->notes.decision_depth = 1;
    SolveCaseOptions options;
    options.worker = worker();
    const ProgramSolve solved = solve_program(scene, *program, options, 8);
    ASSERT_EQ(solved.evaluation.status, NodeStatus::feasible);
    ASSERT_TRUE(solved.repair_state && solved.repair_state->accepted_result && solved.repair_state->accepted_result->best);
    EXPECT_TRUE(replay_witness(scene, *solved.repair_state->accepted_result->best).passed);
}

}  // namespace
}  // namespace pkc
