#include "pkc/search/application.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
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
#include "pkc/io/search_records.hpp"
#include "pkc/movement/contact_combinations.hpp"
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
#include "support/compiler.hpp"
#include "support/movement.hpp"
#include "support/numerics.hpp"
#include "support/process.hpp"
#include "support/search.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc {
namespace {

using test::expected;
using test::identical;
using test::is;
using test::key;

// Stale: a parity snapshot from the C++ migration (tests/fixtures/expected/transfers.json.gz), not maintained; the
// same inputs are unit-tested in search/bounds/flight_test.cpp.
// transfer_bounds over a fresh gate reproduces the expected bounds on two ceiling scenes (a ceiling the launch can
// reach, and one it cannot) and the archived Real11 anchor contexts.
TEST(SolveEntryTests, DISABLED_TransferBoundsMatchTheRecordedBoundsOnCeilingScenesAndReal11) {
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


using test::flat_request;
using test::flat_scene;
using test::node_solve;

using VariantObserver = std::function<void(const ConstraintVariants& variants)>;

Value run_case(const Value& fixture, const Value& resume_state = kNull, const VariantObserver& observe_variants = {}) {
    SolveCaseOptions options;
    options.worker = worker();
    if (!is_null(resume_state)) options.load_resume_state = [resume_state] {
        return codec::from_value<EventSearchState>(resume_state, "state");
    };
    options.observe_variants = observe_variants;
    return to_value(solve_case(fixture, options));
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
                                  {"settings", json(R"({"seconds": 5, "score_seconds": 2, "max_solver_calls": 20})")}});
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

// flat_scene with no anchors, 12 s, 40 solver calls and a first jump on input 0, with `extra_settings` over them.
Value search_fixture(const Object& extra_settings = {}) {
    Object settings{{"seconds", integer_value(12)}, {"max_solver_calls", integer_value(40)}};
    for (const auto& [k, v] : extra_settings) put(settings, k, v);
    return object({{"request", to_value(flat_scene())}, {"anchorSearch", json("{}")},
                   {"initialJumpInputs", json("[0]")}, {"settings", object(settings)}});
}

Value search(const Object& extra_settings = {}, const Value& resume_state = kNull) {
    return key(run_case(search_fixture(extra_settings), resume_state), "result");
}

// ---- the backward search as the case's search (SolveCaseOptions::search)

// search_fixture's case solved backward, its first jump on any input unless `extra` names some.
Value backward_fixture(const Object& extra = {}, const Object& settings = {}) {
    Object fixture = fields(search_fixture({{"max_solver_calls", integer_value(2000)}}));
    erase(fixture, "initialJumpInputs");
    for (const auto& [k, v] : extra) put(fixture, k, v);
    Object own = fields(key(object(fixture), "settings"));
    for (const auto& [k, v] : settings) put(own, k, v);
    put(fixture, "settings", object(own));
    return object(fixture);
}

SolveCaseOptions backward_options() {
    SolveCaseOptions options;
    options.search = SearchDirection::backward;
    options.worker = worker();
    return options;
}

std::int64_t best_ticks(const Value& result) { return as_int(key(key(key(result, "best"), "plan"), "ticks")); }

TEST(BackwardSolveTests, TheOptionPicksTheSearch) {
    REQUIRE_WORKER();
    const Value run = to_value(solve_case(backward_fixture(), backward_options())), result = key(run, "result");
    EXPECT_TRUE(is(key(result, "status"), "feasible"));
    EXPECT_TRUE(is(key(result, "termination"), "first_feasible"));
    EXPECT_TRUE(is_null(key(result, "searchState")));
    // The answer is where a forward solve has it, and passes the same replay.
    ASSERT_EQ(1u, items(key(run, "validation")).size());
    EXPECT_TRUE(is_truthy(key(items(key(run, "validation"))[0], "passed")));
    EXPECT_TRUE(replays(result));
    const Value search = key(result, "backwardSearch");
    const Array& moves = items(key(search, "route"));
    EXPECT_TRUE(json_eq(integer_value(best_ticks(result)), items(key(moves.back(), "ticks"))[1]));
    EXPECT_TRUE(is(key(key(moves.back(), "to"), "face"), "goal"));
    EXPECT_GT(number(key(key(result, "work"), "solverCalls")), 0);
    EXPECT_GT(number(key(key(result, "work"), "frameEnds")), 0);
    // The full-strength proof has the answer here, so IPOPT isn't asked.
    EXPECT_TRUE(json_eq(integer_value(0), key(key(result, "work"), "frameEndIpoptCalls")));
    EXPECT_TRUE(json_eq(integer_value(0), key(key(result, "work"), "workerLaunches")));
    // The forward search is the default, says nothing of the other one, and is no faster here.
    const Value forward = key(to_value(solve_case(backward_fixture(), [] {
        SolveCaseOptions options;
        options.worker = worker();
        return options;
    }())), "result");
    EXPECT_EQ(nullptr, get(fields(forward), "backwardSearch"));
    ASSERT_FALSE(is_null(key(forward, "best")));
    EXPECT_LE(best_ticks(result), best_ticks(forward));
}

TEST(BackwardSolveTests, TheFirstJumpComesOnAnInputTheCaseAllows) {
    REQUIRE_WORKER();
    const Value result = key(to_value(solve_case(backward_fixture({{"initialJumpInputs", json("[3]")}}), backward_options())), "result");
    ASSERT_FALSE(is_null(key(result, "best")));
    const Array& moves = items(key(key(result, "backwardSearch"), "route"));
    const auto first = std::find_if(moves.begin(), moves.end(), [](const Value& m) { return !is_truthy(key(m, "run")); });
    ASSERT_NE(moves.end(), first);
    EXPECT_TRUE(json_eq(integer_value(3), items(key(*first, "ticks"))[0]));
}

TEST(BackwardSolveTests, AStoppedRunReportsWhatItHad) {
    // Out of solver calls, out of time and cancelled: no route, and never the other search instead. Listing the moves takes no
    // solver calls, but stops for the other two.
    const auto stopped = [](const Object& settings, const std::function<bool()>& cancelled, const char* status, const char* termination,
                            bool listed) {
        SolveCaseOptions options = backward_options();
        options.cancelled = cancelled;
        const Value run = to_value(solve_case(backward_fixture({}, settings), options)), result = key(run, "result");
        EXPECT_TRUE(is(key(result, "status"), status));
        EXPECT_TRUE(is(key(result, "termination"), termination));
        EXPECT_TRUE(is_null(key(result, "best")));
        EXPECT_TRUE(items(key(run, "validation")).empty());
        EXPECT_EQ(listed, number(key(key(result, "backwardSearch"), "moves")) > 0);
    };
    stopped({{"max_solver_calls", integer_value(1)}}, {}, "unknown", "numerical_call_limit", true);
    stopped({{"seconds", real(1e-9)}}, {}, "unknown", "deadline", false);
    stopped({}, [] { return true; }, "cancelled", "cancelled", false);
}

TEST(BackwardSolveTests, NothingLeftEndsWithoutARoute) {
    Object request = flat_request();
    put(request, "blocks", json(R"([{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]}, {"id": "goal", "boxes": [[15, 0, -1, 16, 1, 1]]}])"));
    const Value result = key(to_value(solve_case(backward_fixture({{"request", object(request)}}), backward_options())), "result");
    EXPECT_TRUE(is(key(result, "status"), "unknown"));
    EXPECT_TRUE(is(key(result, "termination"), "search_exhausted"));
    EXPECT_TRUE(is_null(key(result, "best")));
}

TEST(BackwardSolveTests, WhatOnlyTheForwardSearchHasIsRefused) {
    SolveCaseOptions saves = backward_options(), debugs = backward_options(), resumes = backward_options();
    saves.save_progress = true;
    debugs.debug = true;
    resumes.load_resume_state = [] { return EventSearchState{}; };
    for (const SolveCaseOptions* options : {&saves, &debugs, &resumes})
        EXPECT_THROW(solve_case(backward_fixture(), *options), std::invalid_argument);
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

TEST(RelaxedAutomaticSearchTests, ThePostAlarmPipelineAnswersAlarmsWithTheTickSolver) {
    REQUIRE_WORKER();
    const Value result = search();
    const Value work = key(result, "work");
    EXPECT_GT(number(key(work, "confirmations")), 0);
    EXPECT_GT(number(key(work, "confirmationTickSolves")), 0);
    EXPECT_TRUE(json_eq(json("[0, 0]"), array({key(work, "confirmationIpoptCalls"), key(work, "workerLaunches")})));
    EXPECT_EQ(nullptr, get(fields(key(key(result, "best"), "candidate")), "model"));
    EXPECT_TRUE(replays(result));
    // The answer to alarms is part of the run's identity: a run never resumes under the other one.
    EXPECT_THROW(search({{"post_alarm", text("ipopt")}}, key(result, "searchState")), std::invalid_argument);
    EXPECT_THROW(search({{"post_alarm", text("race")}}), std::invalid_argument);
}

TEST(SolveEntryTests, ARunHasNoSolverCallLimitUnlessAskedAndIgnoresRetiredLimits) {
    Object fixture = fields(search_fixture());
    put(fixture, "discoverySettings", json(R"({"version": 1, "maxGraphExpansions": 1})"));
    put(fixture, "settings", json(R"({"seconds": 12, "max_candidates": 1})"));
    const SearchTask task = prepare_search_task(object(fixture));
    SolveCaseOptions options;
    EXPECT_EQ(std::nullopt, prepare_search_settings(object(fixture), options, task).max_solver_calls);
    options.max_solver_calls = 7;
    EXPECT_EQ(std::optional<std::int64_t>(7), prepare_search_settings(object(fixture), options, task).max_solver_calls);
}

TEST(RelaxedAutomaticSearchTests, InitialJumpInputsSurviveAResume) {
    REQUIRE_WORKER();
    Program late_jump;
    late_jump.profile.duration = 2;
    late_jump.profile.grounded.assign(3, true);
    late_jump.profile.jump = {false, true};
    for (bool restricted : {false, true}) {
        SCOPED_TRACE(restricted);
        Object fixture = fields(search_fixture({{"work_only", boolean(true)}}));
        if (!restricted) erase(fixture, "initialJumpInputs");
        SolveCaseOptions options;
        options.worker = worker();
        options.max_solver_calls = 1;
        const Value partial = to_value(solve_case(object(fixture), options));
        const Value saved = key(key(partial, "result"), "searchState");
        options.load_resume_state = [saved] { return codec::from_value<EventSearchState>(saved, "state"); };
        options.max_solver_calls = 1024;
        const Value resumed = to_value(solve_case(object(fixture), options));
        const SearchTask task = codec::from_value<SearchTask>(key(key(resumed, "result"), "task"), "task");
        EXPECT_EQ(restricted, task.caps.initial_jump_inputs.has_value());
        EXPECT_EQ(!restricted, within_caps(task.caps, late_jump));
        EXPECT_TRUE(identical(codec::encode(task), codec::encode(codec::from_value<SearchTask>(
                                                     codec::encode(task), "task"))));
    }
}

// `value` with every solve identity in it replaced.
Value with_solve_identity(const Value& value, const std::string& identity) {
    if (is_object(value)) {
        Object out;
        for (const auto& [name, v] : fields(value))
            out.emplace_back(name, name == "solveIdentity" && !is_null(v) ? text(identity)
                                                                          : with_solve_identity(v, identity));
        return object(std::move(out));
    }
    if (is_list(value)) {
        Array out;
        for (const Value& v : items(value)) out.push_back(with_solve_identity(v, identity));
        return array(std::move(out));
    }
    return value;
}

// The interrupted solve goes on with the variants its generator had left; another solve's generator starts over.
TEST(RelaxedAutomaticSearchTests, OnlyTheSolveThatSavedAGeneratorResumesIt) {
    REQUIRE_WORKER();
    const Value partial = search({{"work_only", boolean(true)}, {"max_solver_calls", integer_value(1)}});
    const Value saved = key(partial, "searchState");
    const auto first_emitted = [&](const Value& state) {
        std::optional<std::int64_t> emitted;
        run_case(search_fixture({{"work_only", boolean(true)}, {"max_solver_calls", integer_value(2)}}), state,
                 [&](const ConstraintVariants& variants) {
                     if (!emitted) emitted = variants.state().emitted;
                 });
        return emitted;
    };
    EXPECT_EQ(std::optional<std::int64_t>(1), first_emitted(saved));
    EXPECT_EQ(std::optional<std::int64_t>(0), first_emitted(with_solve_identity(saved, "another solve")));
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
    const Value first = to_value(solve_case(fixture, options));
    const Value second = to_value(solve_case(fixture, options));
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
    const Value result = key(to_value(solve_case(search_fixture(), options)), "result");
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
    const Value contacts = key(key(key(best, "plan"), "vertical"), "contacts");
    ASSERT_FALSE(items(contacts).empty());
    EXPECT_TRUE(json_eq(text("slab_boost"), key(items(contacts)[0], "case")));
    std::int64_t jumps = 0;
    for (const Value& j : items(key(key(best, "plan"), "jump"))) jumps += is_truthy(j);
    EXPECT_EQ(2, jumps);
    const Value positions = key(key(best, "candidate"), "positions");
    ASSERT_FALSE(items(positions).empty());
    EXPECT_GE(number(items(items(positions).back()).at(0)), 5.7);
}

// A whole run along X by the anchor mid, from rest at (0.5, 1, 0.5), and how often the limit on held hops refused one.
struct HopRun {
    Value result;
    std::int64_t refused = 0;
};
HopRun run_hops(const char* types, const char* blocks) {
    Object request = fields(test::replaced(boxes(types, blocks), {"initial", "velocity", "0"}, real(0.)));
    put(request, "geometryBounds", json("[-60, -10, -60, 60, 20, 60]"));
    put(request, "objective", json(R"({"axis": "X", "sense": "MAX"})"));
    const Value fixture = object({{"request", object(request)}, {"anchorSearch", json(R"({"anchors": ["mid"]})")},
                                  {"settings", json(R"({"seconds": 30, "max_solver_calls": 400})")}});
    const test::TemporaryDirectory directory;
    const std::string path = (directory.path() / "records.jsonl").string();
    HopRun out;
    {
        SolveCaseOptions options;
        options.worker = worker();
        options.records = std::make_shared<SearchRecords>(path, false);
        out.result = key(to_value(solve_case(fixture, options)), "result");
    }
    std::ifstream records(path);
    for (std::string line; std::getline(records, line);)
        out.refused += line.find("\"held_hop_limit\"") != std::string::npos;
    return out;
}

TEST(RelaxedAutomaticSearchTests, AnImpossibleJumpsHopsEndWithoutTheLimitOnThem) {
    // The start is 3 long and the anchor out of reach. Each hop of the first few gains something; the one that only
    // lands where an earlier one can is dropped, which ends the chain.
    REQUIRE_WORKER();
    const HopRun run = run_hops(R"(["normal"])", R"([{"id": "start", "boxes": [[0, 0, 0, 3, 1, 1]]},
                                                     {"id": "mid", "boxes": [[9, 0, 0, 10, 1, 1]]},
                                                     {"id": "goal", "boxes": [[12, 0, 0, 13, 1, 1]]}])");
    EXPECT_TRUE(json_eq(text("exhausted"), key(run.result, "termination")));
    EXPECT_TRUE(is_null(key(run.result, "best")));
    EXPECT_EQ(0, run.refused);
}

TEST(RelaxedAutomaticSearchTests, BlipsPastAHalfBlocksCornerDoNotKeepTheSearchFromTheJumpOntoIt) {
    // The start is as wide as the half block, so every hop on it can also blip past the half block's corner onto a
    // pretend face, each at a new height. Two jumps do it: onto the half block, then onto the goal.
    REQUIRE_WORKER();
    const HopRun run = run_hops(R"(["normal", "stepping"])", R"([{"id": "start", "boxes": [[0, 0, 0, 1, 1, 1]]},
                                                                 {"id": "mid", "boxes": [[1, 0, 0, 1.5, 1.5, 1]]},
                                                                 {"id": "goal", "boxes": [[2.5, 0, 0, 3.5, 1.5, 1]]}])");
    EXPECT_TRUE(json_eq(text("exhausted"), key(run.result, "termination")));
    ASSERT_FALSE(is_null(key(run.result, "best")));
    EXPECT_TRUE(replays(run.result));
    std::int64_t jumps = 0;
    for (const Value& j : items(key(key(key(run.result, "best"), "plan"), "jump"))) jumps += is_truthy(j);
    EXPECT_EQ(2, jumps);
}

TEST(RelaxedAutomaticSearchTests, RelaxedRoutesHitACeilingAndGrindUnderOne) {
    REQUIRE_WORKER();
    Value best = solve_relaxed(boxes(R"(["normal", "ceiling"])",
                                     R"([{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]},
                                         {"id": "roof", "boxes": [[1, 3.5, -2, 4, 4.5, 2]]},
                                         {"id": "goal", "boxes": [[5, 0, -1, 6, 1, 1]]}])"));
    ASSERT_FALSE(is_null(best));
    Array directions;
    for (const Value& c : items(key(key(key(best, "plan"), "vertical"), "contacts"))) directions.push_back(key(c, "direction"));
    EXPECT_TRUE(contains(directions, integer_value(1)));
    Object grind = fields(key(test::fixture("movement/stepping/grind.json"), "request"));
    put(grind, "movementSearch", json(R"({"types": ["normal", "ceiling"]})"));
    // The goal is level with start across a 0.4 gap, which a grind crosses in two ticks, faster than any run or hit.
    const Value replaced = json(R"({"start": [[-4, 0, -3, 0.8, 1, 3]], "goal": [[1.2, 0, -1, 5, 1, 2]]})");
    Array blocks;
    for (const Value& b : items(key(object(grind), "blocks"))) {
        const Value* boxes_of = get(fields(replaced), as_text(key(b, "id")));
        blocks.push_back(object(with(fields(b), "boxes", boxes_of ? *boxes_of : key(b, "boxes"))));
    }
    put(grind, "blocks", array(blocks));
    best = solve_relaxed(object(grind));
    ASSERT_FALSE(is_null(best));
    const Value contacts = key(key(key(best, "plan"), "vertical"), "contacts");
    ASSERT_FALSE(items(contacts).empty());
    EXPECT_TRUE(json_eq(text("grind"), key(items(contacts)[0], "case")));
}

// A stair of `blocks` running +z, entered at `position` with the horizontal `velocity` (x, z).
Value stair(const char* blocks, const char* position, const char* velocity) {
    Object request = fields(boxes(R"(["normal", "stepping"])", blocks));
    put(request, "geometryBounds", json("[720, 0, -1100, 740, 15, -1080]"));
    const Value v = json(velocity);
    put(request, "initial", object({{"position", json(position)},
                                    {"velocity", array({items(v).at(0), real(-0.0784000015258789), items(v).at(1)})},
                                    {"yaw", integer_value(0)}}));
    return object(request);
}

// The cases of a route's planned contacts, in order (null for a landing or ceiling hit).
std::vector<std::string> planned_cases(const Value& best) {
    std::vector<std::string> out;
    for (const Value& c : items(key(key(key(best, "plan"), "vertical"), "contacts")))
        if (const Value* name = get(fields(c), "case"); name && !is_null(*name)) out.push_back(as_text(*name));
    return out;
}

// Real11's b11 and b13a, tops at 6.5 with 0.4 between them in player space over the lower b12: a run tick off b11, then
// a step onto b13a from over b12 with no landing there. Upstream's 1.8.9 simulation stands on b13a after these 2 ticks.
TEST(RelaxedAutomaticSearchTests, AGapBetweenTwoLevelTopsIsCrossedByAStepInTwoTicks) {
    REQUIRE_WORKER();
    const auto solve = [](const std::string& more) {
        const std::string blocks = R"([{"id": "start", "boxes": [[730, 6, -1094, 731, 6.5, -1092]]},
                                       {"id": "b12", "boxes": [[730, 5, -1092, 731, 6, -1091]]}, )" + more + "]";
        return solve_relaxed(stair(blocks.c_str(), "[730.2569, 6.5, -1091.7846]", "[0.0917, 0.2740]"));
    };
    {
        // Under a ceiling with 1.8 of room all along: nothing rises, so it is never met.
        SCOPED_TRACE("ceiling");
        const Value best = solve(R"({"id": "goal", "boxes": [[730, 6, -1091, 731, 6.5, -1090.5]]},
                                    {"id": "lid", "boxes": [[728, 8.3, -1095, 733, 9, -1089]]})");
        ASSERT_FALSE(is_null(best));
        EXPECT_EQ(2, as_int(key(key(best, "plan"), "ticks")));
        EXPECT_EQ(std::vector<std::string>{"normal_step"}, planned_cases(best));
    }
    {
        // In the open, on the way to a goal past it. (Were b13a the goal, the one jump onto it would latch the pair and
        // leave the step out: O1.)
        SCOPED_TRACE("open");
        const Value best = solve(R"({"id": "b13a", "boxes": [[730, 6, -1091, 731, 6.5, -1090.5]]},
                                    {"id": "goal", "boxes": [[730, 6, -1087, 731, 6.5, -1086]]})");
        ASSERT_FALSE(is_null(best));
        EXPECT_EQ(std::vector<std::string>{"normal_step"}, planned_cases(best));
        const Value contacts = key(key(key(best, "plan"), "vertical"), "contacts");
        const auto step = std::find_if(items(contacts).begin(), items(contacts).end(), [](const Value& c) {
            const Value* name = get(fields(c), "case");
            return name && !is_null(*name);
        });
        ASSERT_NE(items(contacts).end(), step);
        EXPECT_EQ(2, as_int(key(*step, "state")));
    }
}

// The same gap onto a face 0.0625 lower: the step ends over it at the start's height, left on the next input by a jump
// from there or, to a goal a quarter block farther, by a walk-off that lands on the lower face, and then a jump.
TEST(RelaxedAutomaticSearchTests, AGapOntoASlightlyLowerTopIsCrossedAtTheOldHeight) {
    REQUIRE_WORKER();
    for (const auto& [goal, input] : {std::pair{"-1087.25", 2}, {"-1087", 3}}) {
        SCOPED_TRACE(goal);
        const std::string blocks = R"([{"id": "start", "boxes": [[730, 6, -1094, 731, 6.5, -1092]]},
                                       {"id": "b12", "boxes": [[730, 5, -1092, 731, 6, -1091]]},
                                       {"id": "mid", "boxes": [[730, 6, -1091, 731, 6.4375, -1090.5]]},
                                       {"id": "goal", "boxes": [[730, 6, )" +
                                   std::string(goal) + ", 731, 6.5, -1086]]}]";
        const Value best = solve_relaxed(stair(blocks.c_str(), "[730.2569, 6.5, -1091.7846]", "[0.0917, 0.2740]"));
        ASSERT_FALSE(is_null(best));
        EXPECT_EQ(std::vector<std::string>{"step_over"}, planned_cases(best));
        const Array& jump = items(key(key(best, "plan"), "jump"));
        const auto first = std::find_if(jump.begin(), jump.end(), [](const Value& j) { return is_truthy(j); });
        EXPECT_EQ(input, first - jump.begin());
        for (const Value& c : items(key(key(key(best, "plan"), "vertical"), "contacts")))
            if (const Value* name = get(fields(c), "case"); name && !is_null(*name))
                EXPECT_EQ(6.5, number(key(c, "plane")));  // the start's height
    }
}

// The blip-up fixture with the higher face as the goal: an arrival above the goal stands on the pretend face over it,
// where the take-off search looks for it after run ticks.
TEST(RelaxedAutomaticSearchTests, ABlipUpOntoTheGoalIsFoundAfterRunTicksToo) {
    REQUIRE_WORKER();
    const Value request = test::replaced(key(test::stepping_fixture("blip_up"), "request"), {"goalBlock"}, text("higher"));
    EXPECT_FALSE(is_null(solve_relaxed(request)));
}

// A U-shaped start, 0.4 of notch between its arms in player space, with the goal past the far arm: the run-up crosses
// the notch by a step between two rectangles of the one face, then jumps.
TEST(RelaxedAutomaticSearchTests, ARunCrossesANotchOfItsFaceByAStep) {
    REQUIRE_WORKER();
    const Value best = solve_relaxed(boxes(R"(["normal", "stepping"])",
                                           R"([{"id": "start", "boxes": [[0, 0, 0, 1, 1, 4]]},
                                               {"id": "bar", "boxes": [[1, 0, 3, 2, 1, 4]]},
                                               {"id": "arm", "boxes": [[2, 0, 0, 3, 1, 4]]},
                                               {"id": "goal", "boxes": [[7, 0, 0, 8, 1, 1]]}])"));
    ASSERT_FALSE(is_null(best));
    EXPECT_EQ(std::vector<std::string>{"normal_step"}, planned_cases(best));
    std::int64_t jumps = 0;
    for (const Value& j : items(key(key(best, "plan"), "jump"))) jumps += is_truthy(j);
    EXPECT_EQ(1, jumps);
}

// Real11's b12, b13a and b13b, tops at 6, 6.5 and 7: a slab boost onto b13a that steps up onto b13b on its landing tick
// there. Upstream's 1.8.9 simulation stands on b13b after these 2 ticks; without that step it takes 3. The goal is past
// the stair, as one jump onto b13b would latch the pair (O1).
TEST(RelaxedAutomaticSearchTests, AStairOfTwoHalfBlocksIsClimbedInTwoTicks) {
    REQUIRE_WORKER();
    const Value best = solve_relaxed(stair(R"([{"id": "start", "boxes": [[730, 5, -1092, 731, 6, -1091]]},
                                               {"id": "b13a", "boxes": [[730, 6, -1091, 731, 6.5, -1090.5]]},
                                               {"id": "b13b", "boxes": [[730, 6, -1090.5, 731, 7, -1090]]},
                                               {"id": "goal", "boxes": [[730, 6.5, -1086.8, 731, 7, -1086]]}])",
                                           "[730.0319, 6, -1091.3192]", "[0.0186, 0.0495]"));
    ASSERT_FALSE(is_null(best));
    EXPECT_EQ((std::vector<std::string>{"slab_boost", "blip"}), planned_cases(best));
    // Boosted on the first input, stepped up on the second, off b13b by a jump on the third.
    const Array& jump = items(key(key(best, "plan"), "jump"));
    ASSERT_LE(3u, jump.size());
    EXPECT_TRUE(is_truthy(jump[0]) && !is_truthy(jump[1]) && is_truthy(jump[2]));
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

// The solve's variant observer sees each generator a node solve builds, with its items (state).
TEST(RelaxedAutomaticSearchTests, RelaxedRouteRunsOffTheStartAndJumpsFromTheLowerBlock) {
    REQUIRE_WORKER();
    const Value best = solve_relaxed(boxes(R"(["normal"])", R"([{"id": "start", "boxes": [[-2, 0, -2, 1, 1, 2]]},
                                                               {"id": "middle", "boxes": [[1, -1, -2, 4, 0, 2]]},
                                                               {"id": "goal", "boxes": [[6, -1, -1, 7, 0, 1]]}])"));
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
    // The run-off leaves start by the side its program was generated with: one row at its walk-off state.
    const std::int64_t walk = left - 1;
    std::int64_t sides = 0;
    for (const Value& row : items(key(plan, "walls")))
        if (const Value* name = get(fields(row), "name"); name && as_text(*name) == "walk_off:start") {
            ++sides;
            EXPECT_EQ(walk, as_int(key(row, "t1")));
        }
    EXPECT_EQ(1, sides);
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
        return to_value(solve_case(fixture, options));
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
    const Program start = empty_program(scene.initial, kVerticalThreshold);
    GenerationContext context;
    context.scene = std::make_shared<const GenerationScene>(scene);
    context.any_start = true;
    context.program = std::make_shared<const Program>(start);
    context.state = boundary_state(start);
    context.launch = AnchorScene(scene).launch_of(start);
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

// ---- unplanned contacts: a contact the program does not plan is the replay's to find and the repair tree's to avoid.
// Each scene puts the face on the path the objective and the start's facing favour, narrow across it so a way past its
// edge stays feasible.

// The face of `block`'s solid whose outward normal points `sign` along `axis`.
const Face& block_face(const Scene& scene, const std::string& block, int axis, std::int64_t sign) {
    const std::vector<std::string> blocks = test::solid_blocks(scene);
    const auto solid = static_cast<std::int64_t>(std::find(blocks.begin(), blocks.end(), block) - blocks.begin());
    for (const Face& f : scene_geometry(scene).faces(axis, sign))
        if (std::binary_search(f.members.begin(), f.members.end(), solid)) return f;
    throw std::out_of_range("no face of " + block);
}

// flat_request with `blocks` beside its start top and the player at `position` on it facing +x.
Scene unplanned_scene(const char* blocks, const char* position = "[2.5, 1, 0]") {
    Object request = flat_request();
    put(request, "initial",
        json(std::string(R"({"velocity": [0.25, -0.0784000015258789, 0], "yaw": -90, "position": )") + position + "}"));
    Array all = items(json(R"([{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]}])"));
    const Value more = json(blocks);
    for (const Value& b : items(more)) all.push_back(b);
    put(request, "blocks", array(all));
    return prepare_scene(object(request));
}

// `parent` with a jump onto `support` that lands on the rectangle holding (x, z): every rectangle of a face is its own
// program, so a test whose contract needs one landing names it.
Program landing_holding(const Scene& scene, const Program& parent, const std::string& support, double x, double z) {
    for (const Program& child : test::children(scene, parent, true, support)) {
        const Profile& f = child.profile;
        const std::optional<Region> r =
            contact_rectangle(f.position_constraints, f.case_events, f.contact_events.back());
        if (r && (*r)[0] <= x && x <= (*r)[2] && (*r)[1] <= z && z <= (*r)[3]) return child;
    }
    throw std::out_of_range("no " + support + " landing holds the point");
}

// The contract for a contact `program` does not plan, on `face`: the first solve the scene check rejects (the replay,
// or the take-off check) is a root branch's that meets it (`reason`, a move in `ticks`, the cover rectangle holding
// the clip), the repair tree keeps that solve as its first hit point, and the accepted solve descends from the hit
// point's repair node and replays clean. With `past`, the hit is at a corner: the hitting solve planned the move's end
// beyond that side face of the same block.
void expect_repaired(const Scene& scene, const Program& program, const ProgramSolve& solved, const Face& face,
                     SceneCheckReason reason, std::pair<std::int64_t, std::int64_t> ticks,
                     const Face* past = nullptr) {
    for (const CaseEvent& e : program.profile.case_events) ASSERT_NE(std::optional<std::string>{face.name}, e.face);
    for (const ContactEvent& e : program.profile.contact_events)
        ASSERT_NE(std::optional<std::string>{face.name}, e.face);
    ASSERT_TRUE(solved.repair_state);
    const RepairState& state = *solved.repair_state;
    // For a failure: the node's status, every attempt's verdict, the hit points and the accepted branch's rows.
    std::string log = "\nnode " + canonical_json(codec::encode(solved.evaluation.status));
    for (const HitPoint& p : state.hit_points) log += "\nhit point " + p.hit.face;
    for (const RepeatedHit& r : state.repeated_hits) log += "\nrepeated hit " + r.hit.face;
    if (state.incumbent)
        for (const ConstraintRow& r : state.incumbent->rows) log += "\naccepted row " + r.name.value_or("");
    for (const CompletedBranch& b : state.completed) {
        log += "\nbranch " + canonical_json(codec::encode(b.status));
        for (const ConstraintRow& r : b.rows) log += " | " + canonical_json(codec::encode(r));
    }
    for (const ContactAttempt& a : state.contact_log)
        log += "\n" + canonical_json(codec::encode(a.status)) + " " + canonical_json(codec::encode(a.termination)) +
               " " + canonical_json(codec::encode(a.reason)) + " " +
               (a.geometry_check ? canonical_json(codec::encode(*a.geometry_check)) : "no check");
    // The first solve the replay rejects is a root branch's, on `face`: nothing else is rejected before it.
    const auto hit = std::find_if(state.contact_log.begin(), state.contact_log.end(), [](const ContactAttempt& a) {
        return a.geometry_check && !a.geometry_check->feasible;
    });
    ASSERT_NE(state.contact_log.end(), hit) << "no replay rejection" << log;
    const SceneCheck& check = *hit->geometry_check;
    ASSERT_EQ(std::optional<std::string>{face.name}, check.face) << log;
    EXPECT_EQ(std::optional<SceneCheckReason>{reason}, check.reason) << log;
    ASSERT_TRUE(check.tick && check.position && check.rectangle);
    EXPECT_LE(ticks.first, *check.tick);
    EXPECT_GE(ticks.second, *check.tick);
    // The clip lies in the cover rectangle the check names (its tangent coordinates, edges included).
    constexpr int kTangent[3][2] = {{1, 2}, {0, 2}, {0, 1}};
    ASSERT_LT(static_cast<std::size_t>(*check.rectangle), face.cover.size());
    const Rect& rect = face.cover[static_cast<std::size_t>(*check.rectangle)];
    const double u = (*check.position)[kTangent[face.axis][0]], v = (*check.position)[kTangent[face.axis][1]];
    EXPECT_TRUE(rect[0] - 1e-9 <= u && u <= rect[2] + 1e-9 && rect[1] - 1e-9 <= v && v <= rect[3] + 1e-9)
        << "clip (" << u << ", " << v << ") outside rectangle " << *check.rectangle;
    ASSERT_FALSE(state.hit_points.empty()) << log;
    const auto point = state.hit_points.begin();
    EXPECT_EQ(face.name, point->hit.face);
    EXPECT_EQ(*check.tick, point->hit.tick);
    EXPECT_TRUE(point->origin.empty());
    EXPECT_EQ(1u, point->path.size());
    if (past) {  // a corner: the hitting solve planned the move's end past that side
        const Face& side = *past;
        const double end = point->positions.at(static_cast<std::size_t>(*check.tick + 1))[side.axis == 0 ? 0 : 1];
        EXPECT_GE(end * static_cast<double>(side.sign), side.plane * static_cast<double>(side.sign));
    }
    ASSERT_EQ(NodeStatus::feasible, solved.evaluation.status) << log;
    ASSERT_TRUE(state.accepted_result && state.accepted_result->best && state.incumbent && state.incumbent->meta);
    const std::vector<HitPathEntry>& path = state.incumbent->meta->path;
    EXPECT_TRUE(std::any_of(path.begin(), path.end(), [&](const HitPathEntry& e) { return e.face == face.name; }))
        << log;
    EXPECT_TRUE(replay_witness(scene, *state.accepted_result->best).passed);
}

// A narrow underside over the path of a jump along +x onto a mid top, L-shaped (a second block touching it in +z
// merges into its face) so its face has more than one cover rectangle.
Scene ceiling_scene() {
    return unplanned_scene(R"([{"id": "mid", "boxes": [[5, 0, -1, 6, 1, 1]]},
                               {"id": "goal", "boxes": [[8, 0, -1, 9, 1, 1]]},
                               {"id": "ceiling", "boxes": [[3.5, 4, -0.5, 4.5, 5, 0.5]]},
                               {"id": "ceiling2", "boxes": [[3.5, 4, 0.5, 5.5, 5, 1.5]]}])");
}

// The jump's rise meets the underside: the replay clips the feet's rise on it. Another jump follows here; the next
// test has the hit in the program's last jump.
TEST(UnplannedContactTests, ACeilingHitIsRepaired) {
    REQUIRE_WORKER();
    const Scene scene = ceiling_scene();
    const std::string mid = scene_geometry(scene).block_top("mid").name;
    const Face& ceiling = block_face(scene, "ceiling", 1, -1);
    ASSERT_LE(2u, ceiling.cover.size());
    const Program first = test::generated(scene, {{true, mid}});
    const Program program = test::generated(scene, {{true, mid}, {true, "goal"}});
    expect_repaired(scene, program, node_solve(scene, program), ceiling, SceneCheckReason::scene_collision,
                    {0, first.profile.duration - 1});
}

// The same hit in the program's only jump is repaired in this solve: a top or underside never waits for the next
// movement (user, 2026-12-23: "we should not defer any vertical repair").
TEST(UnplannedContactTests, ATopOrUndersideHitInTheLastJumpIsRepaired) {
    REQUIRE_WORKER();
    const Scene scene = ceiling_scene();
    const std::string mid = scene_geometry(scene).block_top("mid").name;
    const Face& ceiling = block_face(scene, "ceiling", 1, -1);
    const Program program = test::generated(scene, {{true, mid}});
    expect_repaired(scene, program, node_solve(scene, program), ceiling, SceneCheckReason::scene_collision,
                    {0, program.profile.duration - 1});
}

// A jump along +x into a narrow wall taller than a step: the replay clips the move on the wall's -x side. The wall is
// L-shaped (a low block touching it in +z, below every plane the fall crosses, merges into its face) so its face has
// more than one cover rectangle. A side hit in the program's last jump whose landing lies behind it is repaired in
// this solve.
TEST(UnplannedContactTests, ASideFaceHitIsRepaired) {
    REQUIRE_WORKER();
    const Scene scene = unplanned_scene(R"([{"id": "goal", "boxes": [[6, 0, -2, 9, 1, 2]]},
                                            {"id": "wall", "boxes": [[4.5, 0, -0.2, 5, 4, 0.2]]},
                                            {"id": "wall2", "boxes": [[4.5, 0, 0.2, 5, 0.5, 1.2]]}])");
    const Face& wall = block_face(scene, "wall", 0, -1);
    ASSERT_LE(2u, wall.cover.size());
    const Program program = program_from_value(test::flight(scene, 0));
    const std::int64_t landing = program.profile.duration;
    expect_repaired(scene, program, node_solve(scene, program), wall, SceneCheckReason::scene_collision,
                    {0, landing - 1});
}

// A jump along +x down onto a lower goal whose fall crosses the plane of a narrow ledge's top over it: the replay
// grounds the player there while the plan is airborne. A run follows the landing (a hit in the program's last jump is
// ATopOrUndersideHitInTheLastJumpIsRepaired's).
TEST(UnplannedContactTests, AnEarlierFloorIsRepaired) {
    REQUIRE_WORKER();
    const Scene scene = unplanned_scene(R"([{"id": "goal", "boxes": [[6.5, -1, -2, 10, 0, 2]]},
                                            {"id": "ledge", "boxes": [[4, 1.3, -0.2, 6, 1.5, 0.2]]}])");
    const Program first = test::generated(scene, {{true, "goal"}});
    const Program program = test::generated(scene, {{true, "goal"}, {false, "goal"}});
    expect_repaired(scene, program, node_solve(scene, program), block_face(scene, "ledge", 1, 1),
                    SceneCheckReason::scene_collision, {0, first.profile.duration - 1});
}

// A slab up to a step above the start, just past the start top's +x edge (not clipping it): a jump input near the edge
// meets the slab's -x side and steps onto it, a slab boost the program does not plan. The start sits off the slab's z
// middle so a jump turned aside can still clear the side.
constexpr const char* kSlabBoostScene = R"([{"id": "goal", "boxes": [[5, 0, -2, 8, 1, 2]]},
                                            {"id": "slab", "boxes": [[3.7, 0, -0.2, 4.7, 1.5, 0.2]]}])";

// The jump is the first input: the case the up-front stair checks cover.
TEST(UnplannedContactTests, AnUnplannedSlabBoostAtTheFirstInputIsRepaired) {
    REQUIRE_WORKER();
    const Scene scene = unplanned_scene(kSlabBoostScene, "[3, 1, 0.3]");
    const Program program = test::generated(scene, {{true, "goal"}});
    expect_repaired(scene, program, node_solve(scene, program), block_face(scene, "slab", 0, -1),
                    SceneCheckReason::unplanned_step, {0, 0});
}

// A plain jump whose take-off is just short of a low narrow ceiling (its feet plane between the start top and a jump
// tick's height): the jump tick moves under it, the grind the program does not plan. A run follows the landing.
TEST(UnplannedContactTests, AnUnplannedGrindIsRepaired) {
    REQUIRE_WORKER();
    const Scene scene = unplanned_scene(R"([{"id": "goal", "boxes": [[4, 0, -2, 8, 1, 2]]},
                                            {"id": "ceiling", "boxes": [[2, 2.9, -0.2, 4, 4, 0.2]]}])",
                                        "[1.3, 1, 0.45]");
    const Program program = test::generated(scene, {{true, "goal"}, {false, "goal"}});
    expect_repaired(scene, program, node_solve(scene, program), block_face(scene, "ceiling", 0, -1),
                    SceneCheckReason::unplanned_step, {0, 0});
}

// A low block on the start top, its -x side at x 1.7 and its +z edge at z 0.5.
constexpr const char* kLowBlockScene = R"([{"id": "goal", "boxes": [[5, 0, -2, 8, 1, 4]]},
                                           {"id": "step", "boxes": [[2, 1, -2, 3, 1.4, 0.2]]}])";

// Runs toward +x whose second tick ends over the block: up on it, a step the program does not plan.
TEST(UnplannedContactTests, AnUnplannedStepOnARunTickIsRepaired) {
    REQUIRE_WORKER();
    const Scene scene = unplanned_scene(kLowBlockScene, "[1.2, 1, 0.3]");
    const std::string start = scene_geometry(scene).block_top("start").name;
    const std::int64_t jump = test::generated(scene, {{false, start}, {false, start}}).profile.duration;
    const Program program = test::generated(scene, {{false, start}, {false, start}, {true, "goal"}});
    Objective ahead;
    ahead.custom_yaw = -90.;
    expect_repaired(scene, program, node_solve(scene, program, ahead), block_face(scene, "step", 0, -1),
                    SceneCheckReason::unplanned_step, {0, jump - 1});
}

// Runs toward +x and +z past the block's -x, +z corner: a run's X move meets the side at the previous z, inside the
// block's z span, and its Z move ends past the edge. The player stays on the start top at full speed, so nothing is hit.
TEST(UnplannedContactTests, AWalkPastALowCornerIsNotRepaired) {
    REQUIRE_WORKER();
    const Scene scene = unplanned_scene(kLowBlockScene, "[1.2, 1, 0.3]");
    const std::string start = scene_geometry(scene).block_top("start").name;
    const Program program = test::generated(scene, {{false, start}, {false, start}, {true, "goal"}});
    Objective diagonal;
    diagonal.custom_yaw = -45.;
    const ProgramSolve solved = node_solve(scene, program, diagonal);
    ASSERT_EQ(NodeStatus::feasible, solved.evaluation.status);
    ASSERT_TRUE(solved.repair_state && solved.repair_state->accepted_result && solved.repair_state->accepted_result->best);
    EXPECT_TRUE(solved.repair_state->hit_points.empty());
    const RouteBest& best = *solved.repair_state->accepted_result->best;
    // The case is there: a tick starts beside the block, short of its edge, and ends past both.
    const auto& at = best.candidate.positions;
    EXPECT_TRUE(at[1][0] < 1.7 && at[1][1] < .5 && at[2][0] > 1.7 && at[2][1] > .5);
    EXPECT_TRUE(replay_witness(scene, best).passed);
}

// Runs, then a jump toward +x and +z past the slab's -x, +z corner: the jump tick's end position clears the slab's +z
// edge, but the jump input's X phase moves at the previous z, inside its z span, and meets its -x side, a corner jump
// cancel the program does not plan. The slab clips the goal's top into three rectangles; the jump lands on the one past
// the slab's +z side.
TEST(UnplannedContactTests, AnUnplannedCornerJumpCancelIsRepaired) {
    REQUIRE_WORKER();
    const Scene scene = unplanned_scene(kSlabBoostScene, "[2.6, 1, 0.3]");
    const std::string start = scene_geometry(scene).block_top("start").name;
    const Program runs = test::generated(scene, {{false, start}, {false, start}});
    const std::int64_t jump = runs.profile.duration;
    const Program program = landing_holding(scene, runs, "goal", 4.85, 1.);
    Objective diagonal;
    diagonal.custom_yaw = -45.;
    expect_repaired(scene, program, node_solve(scene, program, diagonal), block_face(scene, "slab", 0, -1),
                    SceneCheckReason::unplanned_step, {jump, jump}, &block_face(scene, "slab", 2, 1));
}

// A jump toward +x and +z down onto a lower goal, landing past the -x, +z corner of a step on it: the grounded tick's
// end position is on the goal face past the step's +z edge, but the landing move's X phase moves at the landing tick's
// z, inside the step's z span, and steps onto it, a blip the program does not plan; with the step lower than the
// landing tick's feet, a blip-up. The step clips the goal's top into three rectangles and the jump lands on the one
// short of its -x side, where the solve's landing tick passes the corner, so its first solve meets it. Another jump
// follows the landing so the hit is not in the last jump; a run would hold the landing tick's end in that rectangle too
// (a run tick keeps the rectangle the player is in), and no move whose two ends share an axis-aligned rectangle that
// excludes the step can meet it.
TEST(UnplannedContactTests, AnUnplannedBlipIsRepaired) {
    REQUIRE_WORKER();
    for (const char* step : {R"([5.8, 0, -2, 6.8, 0.4, 1.35])", R"([5.8, 0, -2, 6.8, 0.05, 1.35])"}) {
        SCOPED_TRACE(step);
        const std::string blocks = std::string(R"([{"id": "goal", "boxes": [[3.5, -1, -2, 8, 0, 4]]},
                                                   {"id": "step", "boxes": [)") + step + "]}]";
        const Scene scene = unplanned_scene(blocks.c_str(), "[2.5, 1, 0]");
        const Program first = landing_holding(scene, empty_program(scene.initial, kVerticalThreshold), "goal", 4., 0.);
        const Program program = landing_holding(scene, first, "goal", 6.3, 3.);  // the rectangle past the step's +z side
        Objective diagonal;
        diagonal.custom_yaw = -45.;
        expect_repaired(scene, program, node_solve(scene, program, diagonal), block_face(scene, "step", 0, -1),
                        SceneCheckReason::unplanned_step, {first.profile.duration - 1, first.profile.duration - 1},
                        &block_face(scene, "step", 2, 1));
    }
}

// The jump follows runs: no up-front check covers it.
TEST(UnplannedContactTests, AnUnplannedSlabBoostAfterRunsIsRepaired) {
    REQUIRE_WORKER();
    const Scene scene = unplanned_scene(kSlabBoostScene, "[2.6, 1, 0.3]");
    const std::string start = scene_geometry(scene).block_top("start").name;
    const std::int64_t jump = test::generated(scene, {{false, start}, {false, start}}).profile.duration;
    const Program program = test::generated(scene, {{false, start}, {false, start}, {true, "goal"}});
    expect_repaired(scene, program, node_solve(scene, program), block_face(scene, "slab", 0, -1),
                    SceneCheckReason::unplanned_step, {jump, jump});
}

// `parent` with its first `kind` stepping choice onto `face` that `wanted` accepts.
Program stepped(const Scene& scene, const Program& parent, MovementCase kind, const std::string& face,
                const std::function<bool(const Program&)>& wanted = [](const Program&) { return true; }) {
    GenerationContext context;
    context.scene = std::make_shared<const GenerationScene>(scene);
    context.any_start = true;
    context.program = std::make_shared<const Program>(parent);
    context.state = boundary_state(parent);
    context.launch = AnchorScene(scene).launch_of(parent);
    context.cases = std::set<MovementCase>{kind};
    for (const MovementChoice& c : generate_choices(MovementType::stepping, context))
        for (const CaseEvent& e : c.profile.case_events)
            if (e.movement_case == kind && e.face == face)
                if (std::optional<Program> child = append_choice(parent, c); child && wanted(*child)) return *child;
    throw std::out_of_range("no " + std::string(codec::enum_name(kind)) + " onto " + face);
}

// A step up +x onto the goal (top 1.5, its X- side at x 2.7 in player space) after a run along +x, under a low narrow
// ceiling over the run's straight line (underside plane 1.2, cover x .2..2.7 by z -.35...35, the goal clipping it at
// its X- side): generation no longer keeps the take-off out from under it, the solve's straight take-off lies under
// it, and the take-off check (not the replay, which blames another face) finds it at the case's input.
// Fragile by construction: nothing in the program puts the take-off under the ceiling (the repair must be free to
// move it out); the first solve's own choice does, from this start (1.4, .05), four run ticks and this ceiling. If
// the solver's take-off lands beside the ceiling, the check never fires and the test fails with "no replay
// rejection": re-tune the scene before suspecting the take-off check or the repair.
TEST(UnplannedContactTests, AStepTakingOffUnderALowCeilingIsRepaired) {
    REQUIRE_WORKER();
    const Scene scene = unplanned_scene(R"([{"id": "goal", "boxes": [[3, 0, -2, 5, 1.5, 2]]},
                                            {"id": "ceiling", "boxes": [[0.5, 3, -0.05, 3, 4, 0.05]]}])",
                                        "[1.4, 1, 0.05]");
    const std::string start = scene_geometry(scene).block_top("start").name;
    const std::string goal = scene_geometry(scene).block_top("goal").name;
    const Face& ceiling = block_face(scene, "ceiling", 1, -1);
    const Program run = test::generated(scene, {{false, start}, {false, start}, {false, start}, {false, start}});
    for (const MovementCase kind : {MovementCase::normal_step, MovementCase::slab_boost}) {
        SCOPED_TRACE(std::string(codec::enum_name(kind)));
        const Program program = stepped(scene, run, kind, goal);
        const std::int64_t input = program.profile.case_events.back().input;
        expect_repaired(scene, program, node_solve(scene, program), ceiling, SceneCheckReason::takeoff_ceiling,
                        {input, input});
    }
}

// A corner jump cancel past a narrow step's +z corner (top 1.5, X- side at x 3.4 over z -.8...8 in player space, a
// gap past the start top's x 3.3 edge so that side stands at the take-off's height) after a run along +x, under a low
// ceiling over the +z end of the strip in front of that side (cover x 2..3.4 by z .55..1.3, off the step's top): its
// take-off near the corner lies under it, and the repair takes it off on the ceiling's -z side, still in front of the
// X- side as the corner's rows hold it, with its rows at the take-off. Two ceiling heights: underside plane 1.2,
// inside the case tick's Y range (take-off height 1 up to the jump's 1.42), so the scan meets it there; and plane
// 1.45, above that range and below the top, so the scan meets it on no move and only the hit's tick places the rows.
// Fragile by construction, as AStepTakingOffUnderALowCeilingIsRepaired: the first solve's own take-off (near the
// corner, z about .73, from this start (2.1, .5) and four run ticks) is what puts it under the ceiling, and the
// ceiling must leave the strip's -z part open for a way to reach. A take-off beside the ceiling fails the test with
// "no replay rejection"; one under a ceiling covering the whole strip fails it with an exhausted node: either way,
// re-tune the scene before suspecting the take-off check or the repair.
TEST(UnplannedContactTests, ACornerJumpCancelTakingOffUnderALowCeilingIsRepaired) {
    REQUIRE_WORKER();
    for (const char* bottom : {"3", "3.25"}) {
        SCOPED_TRACE(bottom);
        // A pit's floor (top -3) lies far below, so the cancel past goal's corner still lands (a start with no landing
        // is no transfer).
        const std::string blocks = std::string(R"([{"id": "goal", "boxes": [[3.7, 0, -0.5, 5.7, 1.5, 0.5]]},
                                                   {"id": "pit", "boxes": [[-6, -4, -6, 9, -3, 6]]},
                                                   {"id": "ceiling", "boxes": [[2.3, )") +
                                   bottom + ", 0.85, 3.1, 4, 1]]}]";
        const Scene scene = unplanned_scene(blocks.c_str(), "[2.1, 1, 0.5]");
        const std::string start = scene_geometry(scene).block_top("start").name;
        const std::string goal = scene_geometry(scene).block_top("goal").name;
        const Face& ceiling = block_face(scene, "ceiling", 1, -1);
        const Program run = test::generated(scene, {{false, start}, {false, start}, {false, start}, {false, start}});
        // The corner entered across the X- side (x <= 3.4 at the take-off) and passed beside the Z+ edge (z >= .8 at
        // J).
        const auto plus_z_corner = [](const Program& p) {
            bool front = false, past = false;
            const std::int64_t L = p.profile.case_events.back().input;
            for (const ConstraintRow& r : p.profile.position_constraints) {
                if (r.name != std::string("case:outside")) continue;
                front = front || (*r.t1 == L && r.mode == ConstraintMode::x && r.cmp == Comparison::less_equal);
                past = past || (*r.t1 == L + 1 && r.mode == ConstraintMode::z && r.cmp == Comparison::greater_equal);
            }
            return front && past;
        };
        const Program program = stepped(scene, run, MovementCase::corner_jump_cancel, goal, plus_z_corner);
        const std::int64_t input = program.profile.case_events.back().input;
        const ProgramSolve solved = node_solve(scene, program);
        expect_repaired(scene, program, solved, ceiling, SceneCheckReason::takeoff_ceiling, {input, input});
        // The accepted branch's rows off the ceiling hold the take-off, the state the corner jump cancel leaves from.
        ASSERT_TRUE(solved.repair_state && solved.repair_state->accepted_result &&
                    solved.repair_state->accepted_result->best);
        const std::optional<std::vector<ConstraintRow>>& rows =
            solved.repair_state->accepted_result->best->alternative_rows;
        ASSERT_TRUE(rows && !rows->empty());
        for (const ConstraintRow& r : *rows)
            EXPECT_EQ(std::optional<std::int64_t>(input), r.t1) << canonical_json(to_value(r));
    }
}

// An L-shaped start top (cover x -.3..5.3 by z -.3..1.3 and x -.3..1.3 by z -.3..5.3) with a goal past it. The program
// runs four ticks on it, held to the box around the L, and jumps.
struct OnAnL {
    Scene scene;
    Program program;
    std::string top;
};
OnAnL on_an_l() {
    Object request = flat_request();
    put(request, "geometryBounds", json("[-10, -5, -10, 20, 12, 20]"));
    put(request, "blocks", json(R"([{"id": "start", "boxes": [[0, 0, 0, 5, 1, 1]]},
                                    {"id": "arm", "boxes": [[0, 0, 1, 1, 1, 5]]},
                                    {"id": "goal", "boxes": [[1, -1, 4, 5, 0, 9]]}])"));
    put(request, "initial", json(R"({"yaw": 0, "position": [1.2, 1, 1.1], "velocity": [0, -0.0784000015258789, 0]})"));
    Scene scene = prepare_scene(object(request));
    const std::string top = scene_geometry(scene).block_top("start").name, goal = scene_geometry(scene).block_top("goal").name;
    Program program = test::generated(scene, {{false, top}, {false, top}, {false, top}, {false, top}, {true, goal}});
    std::vector<ConstraintRow> kept;
    for (const ConstraintRow& r : program.profile.position_constraints)
        if (r.name != std::string("contact:region") || *r.t1 > 4) kept.push_back(r);
    program.profile.position_constraints = kept;
    program.profile.constraint_owners = std::vector<std::int64_t>(kept.size(), program.profile.duration);
    return {std::move(scene), std::move(program), top};
}
Candidate at_positions(std::vector<std::array<double, 2>> positions) {
    Candidate out;
    out.positions = std::move(positions);
    return out;
}

TEST(MissingFloorTests, OnlyWhereAGroundedTickStartsIsFloorNeeded) {
    const OnAnL l = on_an_l();
    const SceneGeometry& geometry = scene_geometry(l.scene);
    // Grounded ticks 0 to 3; the jump is tick 4. Its start may be over the notch.
    EXPECT_FALSE(missing_floor(geometry, l.program.profile, l.top, at_positions({{.9, .9}, {1, 1}, {1.1, 1.1}, {1.2, 1.2}, {1.5, 1.5}})));
    // Round the corner in one tick, over the notch: both ticks start on floor.
    EXPECT_FALSE(missing_floor(geometry, l.program.profile, l.top, at_positions({{.9, .9}, {1.2, 1.4}, {1.4, 1.2}, {1.6, 1.2}, {1.8, 1.2}})));
    // Tick 2 starts over it, out of the arm across x 1.3.
    const std::optional<MissingFloorHit> hit =
        missing_floor(geometry, l.program.profile, l.top, at_positions({{.9, 1.5}, {1.2, 1.6}, {1.5, 1.7}, {1.8, 1.8}, {2, 2}}));
    ASSERT_TRUE(hit);
    EXPECT_EQ(2, hit->state);
    EXPECT_EQ(std::optional<std::int64_t>(1), hit->check.tick);
    EXPECT_EQ(std::optional<std::string>(l.top + " floor X-#1"), hit->check.face);
    EXPECT_NEAR(1.3, (*hit->check.position)[0], 1e-3);
    // Standing there from the first tick on: no edge was crossed.
    const std::optional<MissingFloorHit> there =
        missing_floor(geometry, l.program.profile, l.top, at_positions({{2, 2}, {2, 2}, {2, 2}, {2, 2}, {2, 2}}));
    ASSERT_TRUE(there);
    EXPECT_EQ(std::optional<std::string>(l.top + " floor missing#1"), there->check.face);
    EXPECT_EQ(std::optional<std::int64_t>(0), there->check.tick);
}

// The solver's own ways past an edge of the notch, hit at `at` by tick `tick`.
std::vector<Variant> ways_past(const OnAnL& l, const std::string& edge, std::int64_t tick, std::array<double, 2> at) {
    const auto geometry = std::shared_ptr<const SceneGeometry>(std::shared_ptr<void>(), &scene_geometry(l.scene));
    const Preparation ready = gate_prepare(l.scene, *geometry, l.program, false);
    Model model = analysis_model(ready, compile_coefficients(coefficient_request(ready.route, ready.plan)));
    VariantInputs inputs;
    inputs.route = ready.route;
    inputs.profile = variant_profile(l.program.profile);
    inputs.geometry = geometry;
    inputs.through = l.program.profile.duration;
    inputs.envelopes = reachable_envelopes(model, ready.vertical.y, std::nullopt);
    inputs.envelopes.model = std::move(model);
    inputs.reference = std::vector<std::array<double, 2>>(static_cast<std::size_t>(inputs.through) + 1, at);
    inputs.start_face = l.top;
    ConstraintVariants owner(std::move(inputs), Obstacles{{0, l.top + edge, tick, {at[0], 1., at[1]}}}, nullptr);
    std::vector<Variant> out;
    while (std::optional<Variant> way = owner.next()) out.push_back(std::move(*way));
    return out;
}

// Stay back holds the start of every grounded tick and no later state; go past at tick k is in front of the edge at state
// k and past its end at k + 1, a Z face's corner though this is an X edge.
TEST(MissingFloorTests, AnEdgeIsRepairedLikeALowWall) {
    std::vector<std::int64_t> back;
    std::set<std::int64_t> past;
    for (const Variant& way : ways_past(on_an_l(), " floor X-#1", 1, {1.3, 1.5})) {
        std::map<ConstraintMode, std::vector<std::int64_t>> states;
        for (const ConstraintRow& r : way.rows) {
            states[r.mode].push_back(*r.t1);
            EXPECT_EQ(Comparison::less_equal, r.cmp);
            EXPECT_NEAR(1.3 - kSolverMargin, r.rhs, 1e-6);
        }
        if (!states.count(ConstraintMode::z)) {
            back = states[ConstraintMode::x];
            continue;
        }
        ASSERT_EQ(1u, states[ConstraintMode::x].size());
        ASSERT_EQ(1u, states[ConstraintMode::z].size());
        EXPECT_EQ(states[ConstraintMode::x][0] + 1, states[ConstraintMode::z][0]);
        past.insert(states[ConstraintMode::x][0]);
    }
    for (std::int64_t state : back) EXPECT_LE(state, 3) << "the jump's start needs no floor";
    EXPECT_FALSE(back.empty());
    EXPECT_TRUE(past.count(1));
    for (std::int64_t tick : past) EXPECT_LE(tick, 3);
}

// The last run tick, 3, ends past the Z edge's end at x 1.3, so its Z move, which comes after its X move, can't meet the
// edge. It may still start over the notch, and floor is needed there.
TEST(MissingFloorTests, StayBackHoldsARunTickThatEndsPastTheEdge) {
    OnAnL l = on_an_l();
    ConstraintRow beyond;
    beyond.mode = ConstraintMode::x, beyond.cmp = Comparison::less_equal, beyond.rhs = 1.2, beyond.t1 = 4;
    l.program.profile.position_constraints.push_back(beyond);
    l.program.profile.constraint_owners->push_back(l.program.profile.duration);
    std::vector<std::int64_t> back;
    for (const Variant& way : ways_past(l, " floor Z-#1", 2, {1.4, 1.3}))
        if (std::all_of(way.rows.begin(), way.rows.end(), [](const ConstraintRow& r) { return r.mode == ConstraintMode::z; }))
            for (const ConstraintRow& r : way.rows) back.push_back(*r.t1);
    ASSERT_FALSE(back.empty());
    EXPECT_EQ(3, *std::max_element(back.begin(), back.end()));
}

// `runs` run ticks on the start top, then a jump past the end of a tall wall onto a goal behind it. The wall faces -z at
// z 0.7 and ends at x 0.3; the player starts beside its end, in front of it. The jump's first tick is tick `runs`.
struct PastTheEnd {
    Scene scene;
    Program program;
    std::int64_t runs;
};
PastTheEnd past_the_end(const char* goal, const char* position, const char* velocity, std::int64_t runs = 1) {
    Object request = flat_request();
    put(request, "geometryBounds", json("[-10, -5, -10, 20, 12, 10]"));
    put(request, "blocks", json(std::string(R"([{"id": "start", "boxes": [[-3, 0, -2, 3, 1, 1.4]]},
                                                {"id": "wall", "boxes": [[-3, 1, 1, 0, 3, 1.2]]},
                                                {"id": "goal", "boxes": [)") + goal + "]}]"));
    put(request, "initial",
        json(std::string(R"({"yaw": 0, "position": )") + position + R"(, "velocity": )" + velocity + "}"));
    Scene scene = prepare_scene(object(request));
    const std::string start = scene_geometry(scene).block_top("start").name;
    const std::string top = scene_geometry(scene).block_top("goal").name;
    std::vector<test::GeneratedMove> moves(static_cast<std::size_t>(runs), {false, start});
    moves.push_back({true, top});
    Program program = test::generated(scene, moves);
    return {std::move(scene), std::move(program), runs};
}

// Toward `facing` the program's first path hits the wall in the jump. A way past exists: with the rows of `way` added the
// program solves and replays clean. So the repair must find one too.
void expect_way_found(const PastTheEnd& s, double facing, const std::vector<ConstraintRow>& way) {
    Objective objective;
    objective.custom_yaw = facing;
    const auto replays = [&](const ProgramSolve& solved) {
        return solved.evaluation.status == NodeStatus::feasible &&
               replay_witness(s.scene, *solved.repair_state->accepted_result->best).passed;
    };
    Program shown = s.program;
    Profile& profile = shown.profile;
    profile.position_constraints.insert(profile.position_constraints.end(), way.begin(), way.end());
    if (profile.constraint_owners) profile.constraint_owners->resize(profile.constraint_owners->size() + way.size(), 0);
    ASSERT_TRUE(replays(node_solve(s.scene, shown, objective))) << "the way past does not exist";

    const ProgramSolve solved = node_solve(s.scene, s.program, objective);
    ASSERT_TRUE(solved.repair_state && !solved.repair_state->hit_points.empty());
    const Obstacle& hit = solved.repair_state->hit_points.front().hit;
    EXPECT_EQ(block_face(s.scene, "wall", 2, -1).name, hit.face);
    EXPECT_EQ(s.runs, hit.tick);
    EXPECT_TRUE(replays(solved));
}

// The player is beside the wall's end all through the run and goes past it on the jump's first tick.
TEST(UnplannedContactTests, AWallsEndIsRoundedOnTheJumpsFirstTick) {
    REQUIRE_WORKER();
    const PastTheEnd s = past_the_end("[-1.9, 0, 1.9, -0.9, 1.5, 2.9]", "[0.57, 1, 0.45]",
                                      "[-0.07, -0.0784000015258789, 0.12]");
    expect_way_found(s, 180., {{Comparison::less_equal, ConstraintMode::z, "in front", .7 - kSolverMargin, 1},
                               {Comparison::greater_equal, ConstraintMode::x, "beside", .3 + kSolverMargin, 2}});
}

// The player has to be past the wall before the jump: it goes past the end on the run.
TEST(UnplannedContactTests, AWallsEndIsRoundedOnTheRunBeforeTheJump) {
    REQUIRE_WORKER();
    const PastTheEnd s = past_the_end("[-2, 0, 2.4, -1, 1.5, 3.4]", "[0.69, 1, 0.6]",
                                      "[0, -0.0784000015258789, 0.02]");
    expect_way_found(s, 60., {{Comparison::greater_equal, ConstraintMode::z, "past", .7 + kSolverMargin, 1}});
}

// The same after three run ticks: only the jump's own run ticks could have taken the player past.
TEST(UnplannedContactTests, AWallsEndIsRoundedOnTheLastOfSeveralRunTicks) {
    REQUIRE_WORKER();
    const PastTheEnd s = past_the_end("[-2.21, 0, 2.21, -1.21, 1.5, 3.21]", "[0.85, 1, 0.3]",
                                      "[0.003777, -0.0784000015258789, 0.01964]", 3);
    expect_way_found(s, 60., {{Comparison::greater_equal, ConstraintMode::z, "past", .7 + kSolverMargin, 3}});
}

}  // namespace
}  // namespace pkc
