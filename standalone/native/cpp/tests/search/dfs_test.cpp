// The decision check (search/dfs.hpp) and the anchor DFS (search/dfs_search.hpp). The decision checks call
// evaluate_node directly, and the DFS tests run the real DfsSearch, Frontier and gate on a small physical scene, with
// only the solves stubbed (DfsHooks::solve_override). The tests whose precondition no real scene gives use a faked
// program source (DfsHooks::frame_source) in place of the Frontier.
#include "pkc/search/dfs.hpp"

#include <algorithm>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "codec.hpp"
#include "program_records.hpp"
#include "search/dfs_state_records.hpp"

#include "pkc/canonical.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/ordered_map.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/anchors/adapter.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/application.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/dfs_search.hpp"
#include "pkc/search/dfs_state.hpp"
#include "pkc/search/goals.hpp"
#include "pkc/search/node.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/work.hpp"
#include "movement/settings_records.hpp"
#include "search/application_internal.hpp"
#include "search/application_records.hpp"
#include "search/anchors/guide_records.hpp"
#include "search/result_records.hpp"
#include "support/repair.hpp"
#include "support/movement.hpp"
#include "support/numerics.hpp"
#include "support/search.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

// The anchor policy scene's request.
Value anchor_policy_request() {
    return json(R"({"version": 1, "sceneModel": "collision_boxes", "maxWallHits": 0,
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": 0},
        "geometryBounds": [-5, -5, -5, 12, 10, 10], "startBlock": "start", "goalBlock": "goal",
        "blocks": [{"id": "start", "boxes": [[0, 0, 0, 1, 1, 1]]}, {"id": "mid", "boxes": [[4, 0, 0, 5, 2, 1]]},
                   {"id": "optional", "boxes": [[6, 0, 0, 7, 2, 1]]}, {"id": "goal", "boxes": [[0, 0, 2, 1, 3, 3]]}],
        "objective": {"axis": "Z", "sense": "MAX"}, "movementSearch": {"types": ["normal"]}})");
}

Scene scene() { return prepare_scene(anchor_policy_request()); }

Value filled(const Value& item, std::int64_t n) { return array(Array(static_cast<std::size_t>(n), item)); }

Value solid_of(const Scene& s, const std::string& block) {
    return to_value(s.collision_scene.value().solids.at(support_named(s, block).solid_index.value()));
}

// The empty program on the start block.
Value empty_history(const Scene& s) {
    Object p = fields(to_value(empty_program(s.initial, kVerticalThreshold)));
    Object profile = fields(key(object(p), "profile"));
    put(profile, "duration", integer_value(0));
    put(profile, "position", filled(real(1.), 1));
    put(profile, "velocity", filled(real(0.), 1));
    put(profile, "grounded", filled(boolean(true), 1));
    put(profile, "jump", json("[]"));
    put(profile, "sneak", json("[]"));
    put(profile, "ladderTicks", filled(boolean(false), 1));
    put(profile, "contactEvents", json("[]"));
    put(p, "profile", object(profile));
    put(p, "terminalSupport", text(s.start_block));
    return object(p);
}

// The parent extended by an n-tick program onto `target`.
Value extend(const Scene& s, const Value& parent, const std::string& target, std::int64_t n, bool extra = false) {
    Object p = fields(empty_history(s));
    Object profile = fields(key(object(p), "profile"));
    const std::int64_t start = as_int(key(key(parent, "profile"), "duration"));
    put(profile, "duration", integer_value(n));
    put(profile, "position", filled(real(1.), n + 1));
    put(profile, "velocity", filled(real(0.), n + 1));
    put(profile, "grounded", filled(boolean(true), n + 1));
    Array jump(static_cast<std::size_t>(n), boolean(false));
    const Array& parent_jump = items(key(key(parent, "profile"), "jump"));
    for (std::size_t t = 0; t < parent_jump.size(); ++t) jump.at(t) = parent_jump[t];
    jump.at(static_cast<std::size_t>(start)) = boolean(true);
    if (extra) jump.at(static_cast<std::size_t>(start + 1)) = boolean(true);
    put(profile, "jump", array(jump));
    put(profile, "sneak", filled(boolean(false), n));
    put(profile, "ladderTicks", filled(boolean(false), n + 1));
    Array events = items(key(key(parent, "profile"), "contactEvents"));
    events.push_back(object({{"offset", integer_value(n - 1)}, {"axis", text("Y")}, {"direction", integer_value(-1)},
                             {"boxes", array({solid_of(s, target)})}}));
    put(profile, "contactEvents", array(events));
    // The landing's rectangle rows, as generation writes them: every top here is one rectangle.
    Array rows = items(key(key(parent, "profile"), "positionConstraints"));
    for (const ConstraintRow& r : finite_rows(1, scene_geometry(s).block_top(target).cover.at(0), n - 1))
        rows.push_back(codec::encode(r));
    put(profile, "positionConstraints", array(std::move(rows)));
    put(p, "profile", object(profile));
    put(p, "terminalSupport", text(target));
    const Value* depth = get(fields(parent), "decisionDepth");
    put(p, "decisionDepth", integer_value((depth ? as_int(*depth) : 0) + 1));
    return object(p);
}

// ---- run_tree and run_recovery_tree on the real DfsSearch, Frontier and gate. DfsHooks::solve_override answers the
// solves (legs, frame ends and decision checks), reached after the real gate preparation; the real frontier supplies
// the arrivals unless Tree::frame_source fakes them, and faked programs get a faked preparation.

using test::flat_request;

// Scene F: run_recovery_tree's scene (flat_scene plus the finish block).
Value scene_f(const Value& finish_box = json("[8, 0, 0, 9, 1, 1]")) {
    Object request = flat_request();
    Array blocks = items(at(request, "blocks"));
    blocks.push_back(object({{"id", text("finish")}, {"boxes", array({finish_box})}}));
    put(request, "blocks", array(std::move(blocks)));
    put(request, "goalBlock", text("finish"));
    return object(std::move(request));
}

// Scene F with the player half a block further along start: the frame start's hop back onto start misses its natural
// fit at the state its landing rows bind (O11), so it waits behind the jump onto the anchor, as from x 0.5 it did before
// that fit stopped at the landing rows.
Value scene_f_held() {
    Object request = fields(scene_f());
    put(request, "initial", json(R"({"position": [1, 1, 0.5], "velocity": [0.25, -0.0784000015258789, 0], "yaw": -90})"));
    return object(std::move(request));
}

// Scene F with the player at rest: frame 0 then scores three anchor arrivals (the direct jump, after one hop on start,
// after two hops), and the later two are excluded by the time bound once the direct route's finish is the incumbent.
// Step 0 of the scene search (CR-logs/scene-grid-*.log) found no small variant with equally timed anchor arrivals or
// anchor run reserves: the frontier emits one minimal run-up per structure.
Value scene_rest() {
    Object request = fields(scene_f());
    put(request, "initial", json(R"({"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": -90})"));
    return object(std::move(request));
}

constexpr const char* kAnchor = "goal";   // A: the declared anchor block
constexpr const char* kFinish = "finish";  // G: the task block

std::int64_t duration_of(const Value& program) { return as_int(key(key(program, "profile"), "duration")); }

std::int64_t sneaks(const Value& program) {
    std::int64_t n = 0;
    for (const Value& s : items(key(key(program, "profile"), "sneak"))) n += is_truthy(s);
    return n;
}

std::string support_of(const Value& program) {
    const Value& s = get_or_null(fields(program), "terminalSupport");
    return is_null(s) ? "" : as_text(s);
}

Value round_trip(const Value& v) { return json(dumps(v, false, false)); }

Value set_key(const Value& base, std::string_view name, Value value) { return object(with(fields(base), name, std::move(value))); }

struct Leg {  // one logged node solve
    std::string support;
    std::int64_t ticks;
    Value options, program;
    std::int64_t frame;
    Value policy() const { return is_null(options) ? json(R"({"purpose": "node"})") : key(options, "policy"); }
    std::string candidate() const { return program_key(program_from_value(program)); }
};

struct TreeRun;

struct Tree {
    Value request = scene_f();
    Value anchor_search = json(R"({"anchors": ["goal"], "observability": true, "solveEveryDecisionLevels": 1})");
    std::int64_t calls = 20;
    double seconds = 30;
    MotionBound motion;
    std::int64_t requests_per_evaluation = 1;
    // The stubs leave the player where it started, so every further hop fits the start face and nothing would end the
    // hopping: a program of the real frontier's longer than this has no solution, and its solve is not logged.
    std::int64_t longest = 40;
    std::shared_ptr<double> clock;  // a fake clock; null: the real clock
    double advance = 0;
    std::shared_ptr<bool> cancel = std::make_shared<bool>(false);
    std::function<void(const Value& state)> on_progress;
    std::function<Value(std::int64_t n)> leg_best, node_best;
    bool relaxed = false;
    std::function<Value(const Value& program, const Value& options, const Value& best)> final;
    std::function<double(const Value& program, std::int64_t frame)> objective;  // default -(sneak inputs)
    // run_recovery_tree's evaluate in place of run_tree's
    std::function<Value(std::int64_t frame, const Value& program, const Value& options, bool node, SearchWork& work,
                        TreeRun& out)>
        evaluate;
    std::function<TransferBounds(const TransferBounds& saved)> transfer;  // in place of the public transfer_bounds
    // a faked program source in place of the real frontier
    std::function<DfsHooks::ProgramSource(const Scene& target_scene, const std::vector<Program>& parents,
                                          Generation& generation, const DfsHooks::NodeEvaluator& evaluate_node)>
        frame_source;
};

struct TreeRun {
    Value result;
    std::shared_ptr<SearchWork> work;
    std::vector<Leg> legs, nodes, frame_ends;
    std::string task_face;
    const Value& dfs() const { return key(key(result, "searchState"), "dfs"); }
    std::int64_t counts(const std::string& name) const { return work->counts(name); }
    std::vector<Value> transitions(const std::string& kind) const {
        std::vector<Value> out;
        for (const Value& t : items(key(dfs(), "transitions")))
            if (as_text(key(t, "kind")) == kind) out.push_back(t);
        return out;
    }
};

Value filled_value(const Value& item, std::int64_t n) { return array(Array(static_cast<std::size_t>(n), item)); }

// The faked node solve's best for program `p`: the witness point, plus the hook's walls,
// events, alternatives and positions. `repair` gets the hook's repairState.
Value stub_best(const Value& p, double objective, const std::function<Value(std::int64_t)>& hook, bool relaxed_model,
                Value* repair) {
    const std::int64_t n = duration_of(p);
    Object candidate{{"yaw", filled_value(real(0.), n)},
                     {"positions", filled_value(json("[0.5, 0.5]"), n + 1)},
                     {"velocity", filled_value(json("[0.0, 0.0]"), n + 1)},
                     {"objective", real(objective)}};
    if (relaxed_model) {
        put(candidate, "model", text("relaxed_disk"));
        put(candidate, "controls", filled_value(json("[0.0, 0.0]"), n));
    }
    Object plan{{"ticks", integer_value(n)}, {"walls", array({})}};
    Object alternatives;
    // The repair's rows: the route's own constraints, which a kept node retains.
    Object route = fields(json(R"({"objective": {"axis": "X", "sense": "MAX"}, "constraints": []})"));
    if (hook) {
        const Value extra = hook(n);
        put(plan, "walls", key(extra, "walls"));
        for (const auto& [k, v] : fields(extra)) {
            if (k.rfind("alternative", 0) == 0 || k == "turned") alternatives.emplace_back(k, v);
            if (k == "positions") put(candidate, "positions", v);
            if (k == "repairState" && repair) *repair = v;
            if (k == "constraints") put(route, "constraints", v);
        }
    }
    Object best{{"candidate", object(std::move(candidate))}, {"plan", object(std::move(plan))},
                {"route", object(std::move(route))}};
    for (const auto& [k, v] : alternatives) put(best, k, v);
    return to_value(test::route_best(object(std::move(best))));
}

Value stub_answer(const Value& best, std::int64_t n, std::int64_t requests, const Value& repair) {
    Object result{{"status", text("feasible")}, {"termination", text("search_exhausted")}, {"best", best},
                  {"work", object({{"solverCalls", integer_value(requests)}})},
                  {"nodeFeasibility", object({{"status", text("feasible")}, {"model", text(std::to_string(n))}})}};
    if (!is_null(repair)) put(result, "repairState", repair);
    return object(std::move(result));
}

// A preparation for the faked programs (extend), which the real gate rejects as incomplete.
// A preparation the stubbed solves never read.
std::shared_ptr<const Preparation> faked_preparation() { return std::make_shared<const Preparation>(); }

// The session search_anchor_routes builds for one scene: the scene with its filtered movement types, the task, and the
// guide plan with its encounter groups.
struct Session {
    Scene scene;
    FaceGoal task;
    AnchorPolicy policy;
    GuidePlan guide_plan;
};

Session session_of(const Value& request, const Value& anchor_search) {
    Session s;
    Scene scene = prepare_scene(request);
    s.task = goal_spec(scene, kNull);
    s.policy = anchor_settings(anchor_search, scene);
    s.scene = scene;
    s.scene.movement_search = movement_search(event_movement_settings(scene));
    s.guide_plan = build_guides(s.scene, s.task, s.policy);
    s.guide_plan.groups = encounter_groups(s.guide_plan.anchors, scene_geometry(s.scene));
    return s;
}

TreeRun run_tree(const Tree& t, const Value& resume = kNull) {
    TreeRun out;
    const Session session = session_of(t.request, t.anchor_search);
    const Scene& scene = session.scene;
    auto anchors = std::make_shared<AnchorScene>(scene);
    auto adapter = std::make_shared<AnchorAdapter>(scene, session.task, session.policy, session.guide_plan, anchors);
    auto gate = std::make_shared<InteractionGate>(scene);
    out.task_face = session.task.face;

    // search_goals' fresh state (application.cpp:682-706), or the saved one with the next session.
    Object seed = fields(to_value(empty_program(scene.initial, kVerticalThreshold)));
    put(seed, "terminalSupport", text(gate->geometry().start_face(scene).name));
    Object state;
    if (!is_null(resume)) {
        state = fields(resume);
    } else {
        state = Object{{"version", integer_value(8)},     {"kind", text("ordered_goal_dfs")},
                       {"context", text("")},             {"initialRoots", array({object(std::move(seed))})},
                       {"stack", array({})},              {"suspended", array({})},
                       {"frames", array({})},             {"transitions", array({})},
                       {"windows", array({})},            {"finalAttempts", array({})},
                       {"best", kNull},                   {"cumulativeCalls", integer_value(0)},
                       {"session", integer_value(0)},     {"expanded", integer_value(0)},
                       {"nextFrame", integer_value(0)}};
    }
    get_or_insert(state, "goalQueue", array({}));
    get_or_insert(state, "goalOwners", object({}));
    get_or_insert(state, "discovery", object({}));
    get_or_insert(state, "hardLatches", object({}));
    get_or_insert(state, "latchRevision", integer_value(0));
    get_or_insert(state, "nodeResults", object({}));
    const Value observability = boolean(session.policy.observability);
    get_or_insert(state, "observations", object({{"enabled", observability}, {"decisions", object({})}}));
    put(state, "observations", object(with(fields(at(state, "observations")), "enabled", observability)));
    put(state, "session", integer_value(as_int(at(state, "session")) + 1));
    get_or_insert(state, "timeBoundExclusions", array({}));
    get_or_insert(state, "finishReserves", array({}));
    get_or_insert(state, "landings", array({}));
    const std::int64_t prior_calls = as_int(at(state, "cumulativeCalls"));

    std::shared_ptr<double> clock = t.clock;
    const auto now = [clock] { return clock ? *clock : seconds_now(); };
    const double started = now();
    // A driven clock is the DFS deadline's only clock: the real SearchWork reads the real one.
    auto work = std::make_shared<SearchWork>(t.calls, clock ? std::nullopt : std::optional<double>(started + t.seconds));
    out.work = work;
    const auto stub = [&t, &out, work, clock](std::int64_t frame, const Program& typed, const Value& options,
                                              bool node) -> Value {
        const Value p = to_value(typed);
        const std::int64_t n = duration_of(p);
        if (n > t.longest && !t.frame_source)
            return json(R"({"status": "unknown", "termination": "search_exhausted", "best": null,
                            "work": {"solverCalls": 0},
                            "nodeFeasibility": {"status": "oracle_rejected", "model": "too long"}})");
        if (t.evaluate) return t.evaluate(frame, p, options, node, *work, out);
        const double objective = t.objective ? t.objective(p, frame) : -static_cast<double>(sneaks(p));
        const bool frame_end = !node && !is_null(get_or_null(fields(options), "finalRoute"));
        if (frame_end) {
            const Value best = stub_best(p, objective, node ? t.node_best : t.leg_best, false, nullptr);
            work->count("workerLaunches");
            out.frame_ends.push_back(Leg{support_of(p), n, options, p, frame});
            const Value physical = t.final ? t.final(p, options, best) : best;
            return object({{"status", text(is_null(physical) ? "unknown" : "feasible")},
                           {"termination", text("search_exhausted")},
                           {"best", physical}, {"work", json(R"({"workerLaunches": 1})")}});
        }
        for (std::int64_t i = 0; i < t.requests_per_evaluation; ++i) {
            work->before_solve();
            if (clock) *clock += t.advance;
        }
        (node ? out.nodes : out.legs).push_back(Leg{support_of(p), n, node ? kNull : options, p, frame});
        Value repair;
        const Value best = stub_best(p, objective, node ? t.node_best : t.leg_best,
                                     t.relaxed && support_of(p) == out.task_face, &repair);
        return stub_answer(best, n, t.requests_per_evaluation, repair);
    };
    GateCache gate_cache;
    Compiler compiler(false);
    Gate preparation(gate, gate_cache, compiler, 1);
    DfsHooks h;
    h.monotonic = now;
    h.cancelled = [cancel = t.cancel] { return *cancel; };
    h.progress = static_cast<bool>(t.on_progress);
    if (h.progress) {
        h.publish = [&t](const Snapshot& snapshot) { t.on_progress(snapshot->state); };
        h.begin_repair = [](const Snapshot&) {};
        h.repair_progress = [](const Snapshot&) {};
    }
    h.check = [work] { work->check(); };
    h.solver_calls = [work] { return work->counts("solverCalls"); };
    h.count = [work](const std::string& name, std::int64_t by) { work->count(name, by); };
    h.accepted = [work] { work->accepted(); };
    h.termination = [work] { return work->termination; };
    if (t.frame_source) {
        h.prepare = [](const Program&) { return faked_preparation(); };
        h.prepare_leg = [](const Program&, const std::string&) { return faked_preparation(); };
    } else {
        // A null preparation would end the leg before the stub runs, so the harness insists the real one succeeds.
        auto prepared = [](std::shared_ptr<const Preparation> p) {
            if (!p) ADD_FAILURE() << "real route preparation returned null";
            return p;
        };
        h.prepare = [&preparation, scene, prepared](const Program& program) {
            return prepared(preparation.prepare(program, scene, false));
        };
        h.prepare_leg = [&preparation, scene, prepared](const Program& program, const std::string& landing) {
            Scene leg = scene;
            leg.goal_face = landing;
            return prepared(preparation.prepare(program, leg, true));
        };
    }
    h.solve_override = [stub](std::int64_t frame, const Program& program, const LegArgs* args, bool node) {
        // The stubs read the leg's arguments as JSON; a decision check has none.
        const Value options = args ? object({{"landing", text(args->landing)},
                                             {"policy", codec::encode(args->policy)},
                                             {"guideObjective", args->guide_objective
                                                                    ? to_value(*args->guide_objective)
                                                                    : kNull},
                                             {"finalRoute", args->final_route ? to_value(*args->final_route)
                                                                              : kNull}})
                                   : kNull;
        return test::solve_result(stub(frame, program, options, node));
    };
    h.transfer_bounds = [&t, scene, guide_plan = session.guide_plan](const TransferBounds& saved) {
        return t.transfer ? t.transfer(saved) : transfer_bounds(scene, guide_plan, t.motion, saved);
    };
    h.frame_source = t.frame_source;
    // DfsOptions as search_goals sets them (application.cpp:745-766), with find_checkpoint_route's defaults.
    DfsOptions o;
    o.scene = scene;
    o.cfg = movement_settings(scene);
    o.motion = t.motion;
    o.guide_plan = session.guide_plan;
    o.anchor_policy = session.policy;
    o.faces_id = gate->geometry().table_id();
    for (const Value& r : items(at(state, "initialRoots"))) o.roots.push_back(program_from_value(r));
    o.task_face = out.task_face;
    o.started = started;
    o.deadline = started + t.seconds;
    o.candidate_seconds = 1;
    o.score_seconds = t.seconds;
    o.numerical_backend = NumericalBackend::relaxed_pipeline;
    o.prior_calls = prior_calls;
    o.comparison_policy = 1;
    DfsSearch search(dfs_state_from_value(object(std::move(state))), std::move(o), std::move(h), gate, anchors, adapter);
    const Termination termination = search.run().termination;
    const Value dfs = to_value(search.state());
    const Value& best = key(dfs, "best");
    const std::string status = !is_null(best)                ? "feasible"
                               : termination == Termination::cancelled ? "cancelled"
                               : termination == Termination::error     ? "error"
                                                            : "unknown";
    out.result = object(
        {{"status", text(status)},
         {"termination", codec::encode(termination)},
         {"best", best},
         {"searchState", object({{"dfs", dfs}})},
         {"adapter", object({{"guidePlan", codec::encode(session.guide_plan)}})}});
    return out;
}

TreeRun resume_tree(const Tree& t, const TreeRun& previous) { return run_tree(t, round_trip(previous.dfs())); }

// The logged calls as [support, ticks, program key] rows, for comparing dispatch orders.
Value dispatch_list(const std::vector<Leg>& legs) {
    Array out;
    for (const Leg& l : legs) out.push_back(array({text(l.support), integer_value(l.ticks), text(l.candidate())}));
    return array(std::move(out));
}

std::vector<Leg> concat(std::vector<Leg> a, const std::vector<Leg>& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

std::vector<Leg> legs_to(const std::vector<Leg>& legs, const std::string& support) {
    std::vector<Leg> out;
    for (const Leg& l : legs)
        if (l.support == support) out.push_back(l);
    return out;
}

std::int64_t min_ticks(const std::vector<Leg>& legs) {  // the shortest logged duration; throws when there is none
    if (legs.empty()) throw std::out_of_range("no values");
    std::int64_t out = legs.front().ticks;
    for (const Leg& l : legs) out = std::min(out, l.ticks);
    return out;
}

// Every anchor dispatch precedes the first finish dispatch (the frame scores its whole queue before it descends).
testing::AssertionResult anchors_before_finishes(const std::vector<Leg>& legs) {
    bool finish = false, anchor = false;
    for (const Leg& l : legs) {
        if (l.support == kFinish) finish = true;
        if (l.support == kAnchor) {
            if (finish) return testing::AssertionFailure() << "an anchor dispatch follows a finish dispatch";
            anchor = true;
        }
    }
    if (!anchor || !finish) return testing::AssertionFailure() << "no anchor or no finish dispatch";
    return testing::AssertionSuccess();
}

double objective_of(const Value& best) { return num(key(key(best, "candidate"), "objective")); }

// A fallback variant of `best`: its repair chose one more row, X >= rhs at tick 1, named 'fallback'.
Value fallback_best(const Value& best, double rhs) {
    const Value row = object({{"t1", integer_value(1)}, {"mode", text("X")},
                              {"cmp", text("GE")}, {"rhs", real(rhs)}, {"name", text("fallback")}});
    Array walls = items(key(key(best, "plan"), "walls"));
    walls.push_back(object({{"mode", text("X")}, {"t1", integer_value(1)}, {"cmp", text("GE")}, {"rhs", real(rhs)},
                            {"name", text("fallback")}}));
    Array constraints = items(key(key(best, "route"), "constraints"));
    constraints.push_back(row);
    return object(with(with(fields(best), "plan", set_key(key(best, "plan"), "walls", array(std::move(walls)))), "route",
                       set_key(key(best, "route"), "constraints", array(std::move(constraints)))));
}

// The accepted variant "<n>:<i>" holding fallback_best(best, -100 - i), its path 0.01 blocks further along X per variant:
// siblings that end at one point would be held (O13).
Value fallback_variant(const Value& best, std::int64_t n, int i) {
    const std::string branch = std::to_string(n) + ":" + std::to_string(i);
    const Value fallback = fallback_best(best, -100. - i);
    const Value path = filled_value(array({real(0.5 + 0.01 * (i + 1)), real(0.5)}), n + 1);
    const Value moved = set_key(fallback, "candidate", set_key(key(fallback, "candidate"), "positions", path));
    return to_value(AcceptedVariant{branch, test::route_best(moved), {}, {}, RepairBranch{}, {}});
}

// A node solve's best for `p`: a physical witness with `objective`.
Value physical(const Value& p, double objective) {
    const std::int64_t n = duration_of(p);
    return object({{"candidate", object({{"yaw", filled_value(real(1.), n)},
                                         {"positions", filled_value(json("[0.5, 0.6]"), n + 1)},
                                         {"velocity", filled_value(json("[0.0, 0.0]"), n + 1)},
                                         {"objective", real(objective)}})},
                   {"plan", object({{"ticks", integer_value(n)}, {"walls", array({})}})},
                   {"route", json(R"({"objective": {"axis": "X", "sense": "MAX"}, "constraints": []})")}});
}

// The (kind, depth) of every frame-end transition.
Value frame_end_kinds(const TreeRun& r) {
    Array out;
    for (const Value& t : items(key(r.dfs(), "transitions")))
        if (as_text(key(t, "kind")).rfind("frame_end", 0) == 0) out.push_back(array({key(t, "kind"), key(t, "depth")}));
    return array(std::move(out));
}

// The run_tree objective rule for equally timed finishes (sneaking): in each frame the first finish
// dispatched scores 0 and every other finish -1; anchors score 0.
std::function<double(const Value&, std::int64_t)> first_finish_rule() {
    auto first = std::make_shared<std::map<std::int64_t, std::string>>();
    return [first](const Value& p, std::int64_t frame) {
        if (support_of(p) != kFinish) return 0.;
        const std::string key = program_key(program_from_value(p));
        const auto [it, inserted] = first->emplace(frame, key);
        return inserted || it->second == key ? 0. : -1.;
    };
}

// The frame_best_reached reserves: equally timed finishes the frame held behind its first one.
std::vector<Value> frame_best_reserves(const TreeRun& r) {
    std::vector<Value> out;
    for (const Value& e : items(key(r.dfs(), "finishReserves")))
        if (json_equal(get_or_null(fields(key(e, "proof")), "reason"), text("frame_best_reached"))) out.push_back(e);
    return out;
}

// The precondition of the equally-timed-finish rows: a frame_best_reached reserve already as slow as the frame's best
// finish (a prefix the frame holds back).
bool equally_timed_reserve(const TreeRun& r) {
    for (const Value& e : frame_best_reserves(r)) {
        const Value& proof = key(e, "proof");
        if (json_equal(key(proof, "elapsedInputs"), key(proof, "frameBestTick")))
            return true;
    }
    return false;
}

// A cancel on the first transition of `kind` (and depth, when given) the search publishes.
std::function<void(const Value&)> cancel_on(const std::shared_ptr<bool>& cancel, const std::string& kind,
                                            std::optional<std::int64_t> depth = std::nullopt) {
    return [cancel, kind, depth](const Value& state) {
        const Array& transitions = items(key(state, "transitions"));
        if (transitions.empty()) return;
        const Value& last = transitions.back();
        if (as_text(key(last, "kind")) == kind && (!depth || as_int(key(last, "depth")) == *depth)) *cancel = true;
    };
}

// A setup arrival: on the start block, a hop that lands back on start, then a jump that lands on A, generated with the
// normal choices (no gate).
Value setup_arrival(const Scene& prepared) {
    Scene base = prepared;
    base.goal_face = kAnchor;
    auto scene = std::make_shared<const GenerationScene>(base);
    const auto step = [&scene](const Program& parent, const std::string& support) {
        GenerationContext context;
        context.program = std::make_shared<Program>(parent);
        context.state = boundary_state(parent);
        context.scene = scene;
        context.any_start = true;
        context.launch = AnchorScene(scene->scene).launch_of(parent);
        for (const MovementChoice& c : generate_choices(MovementType::normal, context))
            if (c.terminal_support && *c.terminal_support == support && !c.profile.jump.empty() &&
                c.profile.jump[0]) {
                const std::optional<Program> child = append_choice(parent, c);
                if (!child) throw std::invalid_argument("append_choice returned no program");
                return *child;
            }
        throw std::out_of_range("no " + support + " choice");
    };
    Program parent = empty_program(base.initial, kVerticalThreshold);
    parent.terminal_support = "start";
    parent = step(parent, "start");
    return to_value(step(parent, kAnchor));
}

// run_recovery_tree's node solve: a finish rejected when `reject_first` holds (in the first finish frame
// the stub sees, or with `reject_all` whenever its program has no fallback row), fallbacks on anchor solves.
struct Recovery {
    bool reject_first = true, oracle = true, fallbacks = false, reject_all = false;
};

Tree recovery_tree(const Recovery& rule) {
    Tree t;
    t.anchor_search = json(R"({"anchors": ["goal"]})");
    t.calls = 20;
    auto first_frame = std::make_shared<std::optional<std::int64_t>>();
    t.evaluate = [rule, first_frame](std::int64_t frame, const Value& p, const Value& options, bool node, SearchWork& work,
                                     TreeRun& out) -> Value {
        const std::int64_t n = duration_of(p);
        const bool frame_end = !node && !is_null(get_or_null(fields(options), "finalRoute"));
        if (!frame_end) {
            work.before_solve();
            (node ? out.nodes : out.legs).push_back(Leg{support_of(p), n, node ? kNull : options, p, frame});
        }
        const bool finish = support_of(p) == kFinish;
        if (finish && !*first_frame) *first_frame = frame;
        bool fallback_row = false;
        for (const Value& row : items(key(key(p, "profile"), "positionConstraints")))
            fallback_row = fallback_row || json_equal(get_or_null(fields(row), "name"), text("fallback"));
        const bool rejected = rule.reject_first && finish && (rule.reject_all ? !fallback_row : frame == **first_frame);
        Value best = kNull;
        Object plan{{"ticks", integer_value(n)}, {"walls", key(key(p, "profile"), "positionConstraints")}};
        if (!rejected)
            best = object({{"plan", object(std::move(plan))},
                           {"candidate", object({{"yaw", filled_value(real(0.), n)},
                                                 {"positions", filled_value(json("[0.5, 0.5]"), n + 1)},
                                                 {"velocity", filled_value(json("[0.0, 0.0]"), n + 1)},
                                                 {"objective", real(0.)}})},
                           {"route", json(R"({"objective": {"axis": "X", "sense": "MAX"}, "constraints": []})")}});
        Object repair = fields(json(R"({"pending": [], "unresolved": [], "constraintGeneration": {"exhausted": true}})"));
        // Alternatives on anchor-leg solves only: on a node solve they would be queued as the node's siblings.
        if (rule.fallbacks && support_of(p) == kAnchor && !node) {
            Array alternatives;
            for (int i : {0, 1}) alternatives.push_back(fallback_variant(best, n, i));
            put(repair, "acceptedVariants", array(alternatives));
        }
        const std::string feasibility = rejected ? (rule.oracle ? "oracle_rejected" : "suspended") : "feasible";
        return object({{"status", text(rejected ? "unknown" : "feasible")},
                       {"termination", text("search_exhausted")},
                       {"best", best},
                       {"nodeFeasibility", object({{"status", text(feasibility)}, {"model", text(std::to_string(n))}})},
                       {"work", json(R"({"solverCalls": 1})")},
                       {"repairState", object(std::move(repair))}});
    };
    return t;
}

using test::flight;

// The logged (terminalSupport, duration) of every node solve that is not a frame-end re-solve.
using Calls = std::vector<std::pair<std::string, std::int64_t>>;

std::vector<Value> values_of(const std::vector<Program>& programs) {
    std::vector<Value> out;
    for (const Program& p : programs) out.push_back(to_value(p));
    return out;
}

// A frame source that yields `choices` from the cursor the frame's continuation keeps (`emitted`).
DfsHooks::ProgramSource cursor_source(Generation& generation, std::vector<Value> choices) {
    if (!generation.report) {
        generation.report.emplace();
        generation.report->continuation.expanded = 1;
    }
    return [&generation, choices = std::move(choices)]() -> std::optional<Program> {
        Continuation& saved = generation.report->continuation;
        if (saved.emitted < static_cast<std::int64_t>(choices.size()))
            return program_from_value(choices[static_cast<std::size_t>(saved.emitted++)]);
        saved.exhausted = true;
        return std::nullopt;
    };
}

// run_recovery_tree's arguments.
struct RecoveryRun {
    bool oracle = true, fallbacks = false;
};

// run_recovery_tree with a faked program source and node solve: frame 0 (goal) yields flight(r) for
// r = 0, 1, 2, a finish frame extend(parent, finish, 30, plus one under a restored fallback); a finish of 30 ticks is
// rejected when it jumps at tick 12.
Tree recovery_source_tree(const RecoveryRun& rule, const std::shared_ptr<Calls>& calls) {
    Tree t;
    t.request = scene_f();
    t.anchor_search = json(R"({"anchors": ["goal"]})");
    t.seconds = 3;
    t.calls = 20;
    const Scene s = prepare_scene(t.request);
    t.frame_source = [s](const Scene& target_scene, const std::vector<Program>& typed_parents, Generation& generation,
                         const DfsHooks::NodeEvaluator&) {
        const std::vector<Value> parents = values_of(typed_parents);
        std::vector<Value> choices;
        if (target_scene.goal_face == kAnchor) {
            Scene base = s;
            base.goal_face = kAnchor;
            for (std::int64_t r : {0, 1, 2}) choices.push_back(flight(base, r));
        } else {
            bool restored = false;
            for (const Value& row : items(key(key(parents.at(0), "profile"), "positionConstraints")))
                restored = restored || json_equal(get_or_null(fields(row), "name"), text("fallback"));
            choices.push_back(extend(s, parents.at(0), kFinish, 30 + restored));
        }
        return cursor_source(generation, std::move(choices));
    };
    t.evaluate = [rule, calls](std::int64_t frame, const Value& p, const Value& options, bool node, SearchWork& work,
                               TreeRun& out) -> Value {
        const std::int64_t n = duration_of(p);
        if (node || is_null(get_or_null(fields(options), "finalRoute"))) {
            work.before_solve();
            calls->emplace_back(support_of(p), n);
            (node ? out.nodes : out.legs).push_back(Leg{support_of(p), n, node ? kNull : options, p, frame});
        }
        const bool rejected =
            support_of(p) == kFinish && n == 30 && is_truthy(items(key(key(p, "profile"), "jump")).at(12));
        const Value walls = key(key(p, "profile"), "positionConstraints");
        Value best =
            rejected ? kNull
                     : object({{"plan", object({{"ticks", integer_value(n)}, {"walls", walls}})},
                               {"candidate", object({{"yaw", filled_value(real(0.), n)},
                                                     {"positions", filled_value(json("[0.5, 0.5]"), n + 1)},
                                                     {"velocity", filled_value(json("[0.0, 0.0]"), n + 1)},
                                                     {"objective", real(0.)}})},
                               {"route", json(R"({"objective": {"axis": "X", "sense": "MAX"}, "constraints": []})")}});
        Object repair = fields(json(R"({"pending": [], "unresolved": [], "constraintGeneration": {"exhausted": true}})"));
        if (rule.fallbacks && support_of(p) == kAnchor) {
            Array alternatives;
            for (int i : {0, 1}) alternatives.push_back(fallback_variant(best, n, i));
            put(repair, "acceptedVariants", array(alternatives));
        }
        const std::string feasibility = rejected ? (rule.oracle ? "oracle_rejected" : "suspended") : "feasible";
        return object({{"status", text(rejected ? "unknown" : "feasible")},
                       {"termination", text("search_exhausted")},
                       {"best", best},
                       {"nodeFeasibility", object({{"status", text(feasibility)}, {"model", text(std::to_string(n))}})},
                       {"work", json(R"({"solverCalls": 1})")},
                       {"repairState", object(std::move(repair))}});
    };
    return t;
}

Value call_list(const Calls& calls) {  // [support, ticks] pairs
    Array out;
    for (const auto& [support, ticks] : calls) out.push_back(array({text(support), integer_value(ticks)}));
    return array(std::move(out));
}

// A run whose frame 0 gets `extra` appended to its queue after its first batch: the first run stops at that batch's
// published transition, the injected program joins the saved queue and the run resumes.
std::pair<TreeRun, TreeRun> with_injected(const Tree& t, const Value& extra) {
    Tree first = t;
    first.cancel = std::make_shared<bool>(false);
    first.on_progress = cancel_on(first.cancel, "generated_batch", 0);
    TreeRun stopped = run_tree(first);
    Object saved = fields(round_trip(stopped.dfs()));
    Array stack = items(at(saved, "stack"));
    if (stack.empty()) throw std::out_of_range("no frame on the stack");
    Object root = fields(stack.front());
    Array ready = items(at(root, "ready"));
    ready.push_back(extra);
    put(root, "ready", array(std::move(ready)));
    stack.front() = object(std::move(root));
    put(saved, "stack", array(std::move(stack)));
    Tree rest = t;
    rest.cancel = std::make_shared<bool>(false);
    TreeRun resumed = run_tree(rest, object(std::move(saved)));
    return {std::move(stopped), std::move(resumed)};
}

// The frames (closed and on the stack) whose first parent is supported by `support`.
std::vector<Value> frames_from(const TreeRun& r, const std::string& support) {
    std::vector<Value> out;
    for (const char* group : {"frames", "stack"})
        for (const Value& f : items(key(r.dfs(), group))) {
            const Array& parents = items(key(f, "parents"));
            if (!parents.empty() && support_of(parents.front()) == support) out.push_back(f);
        }
    return out;
}

// The anchor policy scene's guide plan with anchors ["mid"], as run_tree's session builds it.
GuidePlan anchor_policy_guides() {
    return session_of(anchor_policy_request(), json(R"({"anchors": ["mid"]})")).guide_plan;
}

// A decision check's outcome as JSON: {status, program, siblings, sideOutcome?}.
Value evaluation_value(const NodeEvaluation& e) {
    Array siblings;
    for (const Program& a : e.siblings) siblings.push_back(to_value(a));
    Object out{{"status", codec::encode(e.status)}, {"program", to_value(e.program)}, {"siblings", array(siblings)}};
    if (e.side_outcome) out.emplace_back("sideOutcome", codec::encode(*e.side_outcome));
    return object(out);
}

// The decision check with the faked node solve, on faked programs.
struct NodeCheck {
    GuidePlan guide_plan = anchor_policy_guides();
    std::function<Value(std::int64_t n)> node_best;
    OrderedMap<NodeEntry> nodes;

    Value operator()(const Value& p) {
        Scene s = scene();
        s.goal_face = "mid";
        Program program = program_from_value(p);
        NodeHooks h;
        h.prepare = [](const Program&) { return faked_preparation(); };
        h.begin = [] {};
        h.assign = [&program](const NodeHooks::Repair& repair) { program.repair_state = repair; };
        h.settle = [&program](const NodeHooks::Repair& repair) { program.repair_state = repair; };
        h.observe = [](const std::string&, NodeStatus, double, const std::optional<WorkSummary>&) {};
        h.replay = [](const std::vector<std::array<double, 2>>&, const std::string&) {};
        h.store = [this](const std::string& identity, const NodeEntry& record, const NodeResult&,
                         const std::optional<pkc::Recovery>&) {
            nodes[identity] = record;
        };
        h.solve_override = [this](const Program& typed) {
            const Value q = to_value(typed);
            Value repair;
            const Value best = stub_best(q, -static_cast<double>(sneaks(q)), node_best, false, &repair);
            return test::solve_result(stub_answer(best, duration_of(q), 1, repair));
        };
        NodeOptions o;
        if (const NodeEntry* saved = nodes.find(as_text(key(p, "decisionNode")))) o.saved = *saved;
        o.guide_plan = guide_plan;
        o.span = 0;
        o.solve_interval = 1;
        o.numerical = NumericalBackend::relaxed_pipeline;
        o.frame = 0;
        NodeEvaluation checked = evaluate_node(s, program, h, o);
        if (checked.input_program) checked.program = program;
        return evaluation_value(checked);
    }
};

Value rows_of(const Value& program) {  // [{mode, t1, cmp, rhs}] of the program's position constraints
    Array out;
    for (const Value& r : items(key(key(program, "profile"), "positionConstraints")))
        out.push_back(object({{"mode", key(r, "mode")}, {"t1", key(r, "t1")}, {"cmp", key(r, "cmp")}, {"rhs", key(r, "rhs")}}));
    return array(std::move(out));
}

bool contains_value(const Value& list, const Value& item) {
    for (const Value& v : items(list))
        if (json_equal(v, item)) return true;
    return false;
}

using test::worker;

// The IPOPT worker built beside the tests: without it the whole-run parts skip.
#define REQUIRE_WORKER() \
    if (!std::filesystem::exists(worker())) GTEST_SKIP() << "No pkc_numerics_worker for the relaxed automatic search"

TEST(CommitArrivalTests, AWitnessThatDeferredASideHitNamesItsSideFace) {
    // A check deferring nothing and no check name none, clearing the side the program inherited from its decision.
    Program program =
        empty_program(prepare_scene(key(test::fixture("movement/side-variants/corridor-diagonal.json"), "request")).initial,
                      0.);
    program.notes.deferred_side = "inherited";
    RouteBest best;
    best.route = Route{};
    const auto committed = [&](std::optional<SceneCheck> check) {
        best.geometry_check = std::move(check);
        return commit_arrival(program, best, nullptr);
    };
    SceneCheck side;
    side.feasible = true;
    side.face = "b2 Z-";
    side.axis = 2;
    side.deferred = "b1";
    const Program kept = committed(side);
    EXPECT_EQ(std::optional<std::string>("b2 Z-"), kept.notes.deferred_side);
    EXPECT_EQ(kept.notes.deferred_side, program_from_value(to_value(kept)).notes.deferred_side);
    SceneCheck clear;
    clear.feasible = true;
    EXPECT_FALSE(committed(clear).notes.deferred_side.has_value());
    EXPECT_FALSE(committed(std::nullopt).notes.deferred_side.has_value());
}

// The rows a solved node keeps are repair rows, each once: one the program already has (here a variant row the repair's
// route also names) is not added again and keeps its own part.
TEST(CommitArrivalTests, KeptRowsAreRepairRowsAndAKeptRowAlreadyThereKeepsItsPart) {
    Program program =
        empty_program(prepare_scene(key(test::fixture("movement/side-variants/corridor-diagonal.json"), "request")).initial,
                      0.);
    ConstraintRow variant{Comparison::greater_equal, ConstraintMode::x, "walk_off:b1", 1.5, 0};
    variant.part = RowPart::variant;
    program.profile.position_constraints = {variant};
    const ConstraintRow kept{Comparison::less_equal, ConstraintMode::z, "avoid:b2", -0.5, 0};
    ConstraintRow named = variant;
    named.part.reset();
    RouteBest best;
    best.route = Route{};
    best.route->constraints = {kept, named};
    best.plan.walls = {kept, named};
    const Program committed = commit_arrival(program, best, nullptr);
    const std::vector<ConstraintRow>& rows = committed.profile.position_constraints;
    ASSERT_EQ(2u, rows.size());
    EXPECT_TRUE(rows[0] == variant);
    EXPECT_EQ(std::optional<RowPart>(RowPart::variant), rows[0].part);
    EXPECT_TRUE(rows[1] == kept);
    EXPECT_EQ(std::optional<RowPart>(RowPart::repair), rows[1].part);
    const std::vector<std::int64_t> owners(2, 0);  // the variant row's (none given) and the kept row's
    EXPECT_EQ(std::optional<std::vector<std::int64_t>>(owners), committed.profile.constraint_owners);
}

// A repaired copy keeps only the stored chains that still match it: its own resume point when every row it adds ends in
// its last move, never its source's chains for children (the source's first child already computed them). Every key of
// the copy and of its child equals the key hashed from tick 0.
TEST(CommitArrivalTests, ARepairedCopyKeepsOnlyTheChainsThatStillMatch) {
    const Scene scene = test::flat_scene();
    const Program source = test::generated(scene, {{false, "start"}, {false, "start"}});
    ASSERT_TRUE(source.prefix_chain);
    const std::int64_t resume = source.prefix_chain->tick, n = source.profile.duration;
    ASSERT_LT(resume + 1, n);
    InteractionGate gate(scene);
    const std::vector<MovementChoice> choices = generate_choices(MovementType::normal, test::context(source, gate));
    ASSERT_FALSE(choices.empty());
    const std::optional<Program> source_child = append_choice(source, choices[0]);  // fills the source's cache
    ASSERT_TRUE(source_child && source.children_chain);
    const auto repaired = [&](std::int64_t tick) {
        const ConstraintRow kept{Comparison::less_equal, ConstraintMode::z, "avoid:goal", 0.5, tick};
        RouteBest best;
        best.route = Route{};
        best.route->constraints = {kept};
        best.plan.walls = {kept};
        return commit_arrival(source, best, nullptr);
    };
    const Program last_move = repaired(n), first_move = repaired(resume);
    EXPECT_TRUE(last_move.prefix_chain);
    EXPECT_FALSE(first_move.prefix_chain);
    for (const Program* copy : {&last_move, &first_move}) {
        EXPECT_FALSE(copy->children_chain);
        const std::optional<Program> child = append_choice(*copy, choices[0]);
        ASSERT_TRUE(child);
        EXPECT_NE(program_key(*source_child), program_key(*child));
        const std::vector<std::string> disagreements = test::key_disagreements({*copy, *child});
        EXPECT_TRUE(disagreements.empty()) << disagreements.front();
    }
}

Value solve(const Value& fixture, std::optional<double> seconds = std::nullopt, const Value& resume_state = kNull) {
    SolveCaseOptions options;
    options.worker = worker();
    options.seconds = seconds;
    if (!is_null(resume_state)) options.load_resume_state = [resume_state] {
        return codec::from_value<EventSearchState>(resume_state, "state");
    };
    return key(to_value(solve_case(fixture, options)), "result");
}

// Real frontier on Scene F with the finish touching A's +X face, half a block higher: "15 not dispatched" becomes "no
// dispatched finish skips A" and "best duration 20" the shortest dispatched finish through A.
TEST(AnchorDFSTests, TouchingGoalMakesOneGroupWithoutAnAnchorSolve) {
    Tree t;
    t.request = scene_f(json("[6, 0, -1, 7, 1.5, 1]"));
    // Precondition: the frontier generates a finish that skips A. Without anchors the scene's run dispatches one, and
    // the anchored run's frame 0 rejects a proposal (rejected programs are not recorded, only counted).
    Tree free = t;
    free.anchor_search = json(R"({"anchors": []})");
    const TreeRun skipped = run_tree(free);
    const AnchorScene free_anchors(prepare_scene(t.request));
    ASSERT_TRUE(std::any_of(skipped.legs.begin(), skipped.legs.end(), [&](const Leg& l) {
        return l.support == kFinish && free_anchors.audit(program_from_value(l.program), {kAnchor}).reached == 0;
    }));
    const TreeRun r = run_tree(t);
    std::int64_t rejections = 0;
    for (const char* group : {"frames", "stack"})
        for (const Value& f : items(key(r.dfs(), group)))
            if (as_int(key(f, "index")) == 0)
                rejections += as_int(key(key(key(f, "generation"), "continuation"), "policyRejections"));
    ASSERT_GE(rejections, 1);
    Array groups;
    for (const Value& g : items(key(key(key(r.result, "adapter"), "guidePlan"), "groups")))
        groups.push_back(array({key(g, "first"), key(g, "last")}));
    EXPECT_TRUE(json_eq(json("[[0, 1]]"), array(groups)));
    for (const Leg& l : r.legs) EXPECT_NE("anchor", as_text(key(l.policy(), "purpose")));
    const AnchorScene anchors(prepare_scene(t.request));
    const auto through_anchor = [&](const Value& p) {
        return anchors.audit(program_from_value(p), {kAnchor}).reached >= 1;
    };
    const Value best = key(r.result, "best");
    ASSERT_FALSE(is_null(best));
    const Value program = key(best, "movementProgram");
    std::vector<Leg> finishes;
    for (const Leg& l : legs_to(r.legs, kFinish)) {
        EXPECT_TRUE(through_anchor(l.program)) << "a dispatched finish skips the anchor";
        if (through_anchor(l.program)) finishes.push_back(l);
    }
    EXPECT_TRUE(std::any_of(r.legs.begin(), r.legs.end(), [&](const Leg& l) {
        return l.support == kFinish && l.ticks == duration_of(program) && as_text(key(l.policy(), "purpose")) == "terminal";
    }));
    EXPECT_TRUE(through_anchor(program));
    EXPECT_EQ(min_ticks(finishes), duration_of(program));
}

// run_tree's scene: the anchor policy scene plus `extra_blocks`, with the run caps at 60.
Value anchor_tree_request(const Array& extra_blocks = {}) {
    Object request = fields(anchor_policy_request());
    Array blocks = items(at(request, "blocks"));
    blocks.insert(blocks.end(), extra_blocks.begin(), extra_blocks.end());
    put(request, "blocks", array(std::move(blocks)));
    return object(std::move(request));
}

Value mid_anchor_search() { return json(R"({"anchors": ["mid"], "observability": true, "solveEveryDecisionLevels": 1})"); }

// The saved frames (and stacked frames) with index `index`, or every frame without one.
std::vector<Value> saved_frames(const TreeRun& r, std::optional<std::int64_t> index = std::nullopt) {
    std::vector<Value> out;
    for (const char* group : {"frames", "stack"})
        if (const Value* frames = get(fields(r.dfs()), group))
            for (const Value& f : items(*frames))
                if (!index || as_int(key(f, "index")) == *index) out.push_back(f);
    return out;
}

// The root the DFS annotated and handed frame `index`'s frontier (dfs_search.cpp:609-620): its first parent.
Value frame_root(const TreeRun& r, std::int64_t index) {
    const std::vector<Value> frames = saved_frames(r, index);
    if (frames.empty()) throw std::out_of_range("no frame " + std::to_string(index));
    return items(key(frames[0], "parents")).at(0);
}

// The take-off log of the frames with index `index` (every frame without one): the run policy's decisions, saved in
// the generation continuation's takeoffCandidates (frontier.cpp:262-289).
std::vector<Value> takeoff_entries(const TreeRun& r, std::optional<std::int64_t> index = std::nullopt) {
    std::vector<Value> out;
    for (const Value& f : saved_frames(r, index)) {
        const Value generation = get_or_null(fields(f), "generation");
        if (is_null(generation)) continue;
        const Value continuation = get_or_null(fields(generation), "continuation");
        if (is_null(continuation)) continue;
        const Value entries = get_or_null(fields(continuation), "takeoffCandidates");
        if (is_null(entries)) continue;
        for (const Value& e : items(entries)) out.push_back(e);
    }
    return out;
}

std::vector<Value> entries_keyed(const std::vector<Value>& entries, const std::string& entry_key) {
    std::vector<Value> out;
    for (const Value& e : entries)
        if (as_text(key(e, "key")) == entry_key) out.push_back(e);
    return out;
}

bool has_entry_for_node(const std::vector<Value>& entries, const Value& node) {
    return std::any_of(entries.begin(), entries.end(), [&](const Value& e) { return json_equal(key(e, "node"), node); });
}

// The largest bound `bound` (2: x_hi, 3: z_hi) of the regions of the one merged top face named `name`.
double top_face_far_edge(InteractionGate& gate, const std::string& name, std::size_t bound = 2) {
    std::vector<const Face*> found;
    for (const Face* o : gate.top_faces())
        if (o->name == name) found.push_back(o);
    if (found.size() != 1) throw std::runtime_error("" + std::to_string(found.size()) + " faces " + name);
    double edge = -std::numeric_limits<double>::infinity();
    for (const Region& region : found[0]->regions) edge = std::max(edge, region.at(bound));
    return edge;
}

// The witness answer whose positions all sit at `point`: a stub solve that puts the solved decision point there.
std::function<Value(std::int64_t)> best_at(const char* point) {
    return [point](std::int64_t n) {
        return object({{"walls", array({})},
                       {"positions", filled(json(point), n + 1)}});
    };
}

// The run policy is inline in the frontier and expand_type, so `ordinary`, `back` and `fits` are read from the take-off
// log of a real-frontier run, and `next`, `face` and `candidates` are their public parts on the frame root.
TEST(AnchorDFSTests, AnchorFrontierGetsFasterTakeoffsForOrdinaryDecisions) {
    Tree t;
    t.request = anchor_tree_request();
    t.anchor_search = mid_anchor_search();
    const TreeRun a = run_tree(t);
    const Value root = frame_root(a, 0);
    EXPECT_TRUE(json_eq(boolean(false), key(root, "decisionTurnaround")));
    // The take-off search ran for the root's decision.
    const std::vector<Value> frame0 = takeoff_entries(a, 0);
    EXPECT_TRUE(
        has_entry_for_node(entries_keyed(frame0, R"(["face", "mid"])"), get_or_null(fields(root), "decisionNode")));
    // A root with decisionTurnaround is not ordinary: an anchor child frame whose root lies in mid's turnaround
    // gets no take-off search, where run A's frame 1, not a turnaround, does.
    const Value a_child = frame_root(a, 1);
    ASSERT_TRUE(json_eq(boolean(false), key(a_child, "decisionTurnaround")));
    ASSERT_TRUE(boundary_state(program_from_value(a_child)).on_ground);
    EXPECT_TRUE(has_entry_for_node(takeoff_entries(a, 1), get_or_null(fields(a_child), "decisionNode")));
    Tree turning = t;
    turning.leg_best = best_at("[4.5, 0.5]");
    const TreeRun b = run_tree(turning);
    const Value b_child = frame_root(b, 1);
    ASSERT_TRUE(json_eq(boolean(true), key(b_child, "decisionTurnaround")));
    ASSERT_TRUE(boundary_state(program_from_value(b_child)).on_ground);
    // Precondition: run B expanded that root (its frame logged entries for the root's children).
    const std::vector<Value> b_frame1 = takeoff_entries(b, 1);
    ASSERT_FALSE(b_frame1.empty());
    EXPECT_FALSE(has_entry_for_node(b_frame1, get_or_null(fields(b_child), "decisionNode")));

    const Session session = session_of(t.request, t.anchor_search);
    const Scene& s = session.scene;
    const AnchorScene anchors(s);
    InteractionGate gate(s);
    const Program rp = program_from_value(root);
    ASSERT_TRUE(rp.terminal_support.has_value());
    const std::string next = anchors.next_anchor(rp, {"mid"}, "goal");
    const std::string face = *rp.terminal_support;
    const EntryKey mid{EntryKind::face, "mid", std::nullopt};
    EXPECT_EQ("mid", next);
    EXPECT_EQ("start", face);
    const std::vector<MovementType> types = s.movement_search.value().types.value();
    std::vector<EntryKey> candidate_keys;
    for (const TakeoffEntry& e : faster_takeoff_entries(gate, Launch{face, rp.profile.position.back(), true}, types))
        candidate_keys.push_back(e.key);
    EXPECT_NE(candidate_keys.end(), std::find(candidate_keys.begin(), candidate_keys.end(), mid));

    const Value initial_velocity = key(to_value(s.initial), "velocity");
    EXPECT_TRUE(json_eq(array({items(initial_velocity).at(0), items(initial_velocity).at(2)}), key(root, "decisionVelocity")));
    // back(root, hop) and fits(root, hop): the jump back onto start is held, measured against start's top face.
    GenerationContext context;
    context.program = std::make_shared<const Program>(rp);
    context.state = boundary_state(rp);
    context.scene = std::make_shared<const GenerationScene>(s);
    context.any_start = true;
    context.launch = AnchorScene(s).launch_of(rp);
    std::optional<Program> hop;
    for (const MovementChoice& choice : generate_choices(MovementType::normal, context)) {
        auto child = append_choice(rp, choice);
        if (child && child->profile.grounded.back() && child->terminal_support == std::optional<std::string>("start")) {
            hop = std::move(child);
            break;
        }
    }
    ASSERT_TRUE(hop.has_value());
    ASSERT_TRUE(hop->profile.jump.at(0));
    const std::vector<Value> held = entries_keyed(frame0, R"(["same_face", "start"])");
    ASSERT_EQ(1u, held.size());
    EXPECT_EQ("held", as_text(key(held[0], "outcome")));
    EXPECT_TRUE(json_eq(get_or_null(fields(root), "decisionNode"), key(held[0], "node")));
    // The room runs from the decision point to start's point nearest mid's guide set (held_ticks_test), off to the
    // side of straight ahead, so it is longer than the way straight ahead to start's +X edge.
    EXPECT_LT(top_face_far_edge(gate, "start") - num(items(key(root, "decisionPoint")).at(0)), num(key(held[0], "room")));
    EXPECT_LE(num(key(held[0], "room")), kNaturalFitFactor * num(key(held[0], "travel")));
    EXPECT_EQ(hop->profile.duration, as_int(key(held[0], "total")));
    // back with no terminalSupport on either: the face comes from the visited owner.
    Program bare_root = rp, bare_hop = *hop;
    bare_root.terminal_support.reset();
    bare_hop.terminal_support.reset();
    const auto root_launch = anchors.launch(bare_root), hop_launch = anchors.launch(bare_hop);
    ASSERT_TRUE(root_launch.has_value());
    ASSERT_TRUE(hop_launch.has_value());
    EXPECT_EQ("start", root_launch->second);
    EXPECT_EQ("start", hop_launch->second);
    EXPECT_TRUE(root_launch == anchors.launch(rp));
    EXPECT_TRUE(hop_launch == anchors.launch(*hop));
    EXPECT_GT(hop_launch->first, 0);
}

// The decision point comes from the node solves' witness positions instead of by hand. Production only asks `back`
// about jumps (node.cpp:582), so the test asserts the jump back onto pad+rest, not a one-tick walk.
TEST(AnchorDFSTests, AJumpOntoABlockMergedIntoTheLaunchFaceLandsBackOnThatFace) {
    Tree t;
    t.request = anchor_tree_request({json(R"({"id": "pad", "boxes": [[2, 0, 0, 3, 1, 1]]})"),
                                     json(R"({"id": "rest", "boxes": [[3, 0, 0, 4, 1, 1]]})")});
    // pad is the first anchor, so the search stands on pad+rest: from start, mid (no jump-now reaches it) has its own
    // run-up jump, which would reach it past pad+rest.
    t.anchor_search = json(R"({"anchors": ["pad", "mid"], "observability": true, "solveEveryDecisionLevels": 1})");
    t.calls = 1000;
    t.node_best = best_at("[2.5, 0.5]");
    const TreeRun r = run_tree(t);
    const std::vector<Leg> decisions = legs_to(r.nodes, "pad+rest");
    ASSERT_FALSE(decisions.empty());
    const Value decision_node = get_or_null(fields(decisions[0].program), "decisionNode");
    ASSERT_FALSE(is_null(decision_node));
    const std::vector<Value> held = entries_keyed(takeoff_entries(r), R"(["same_face", "pad+rest"])");
    ASSERT_EQ(1u, held.size());
    EXPECT_EQ("held", as_text(key(held[0], "outcome")));
    EXPECT_TRUE(json_eq(decision_node, key(held[0], "node")));
    // The natural fit (held_ticks_test) measures the merged face as the one held face.
    EXPECT_LE(num(key(held[0], "room")), kNaturalFitFactor * num(key(held[0], "travel")));
}

// Literal dispatches become relations over the real arrivals, on Scene R (three anchor arrivals in frame 0); calls 100
// become 1000, a budget the run cannot exhaust. The allocation part (outer-loop behaviour) runs Scene F through
// solve_case with real relaxed solves.
TEST(AnchorDFSTests, AnchorSearchUsesRunBudgetAcrossRoutesAndConstraintRequests) {
    Tree t;
    t.request = scene_rest();
    t.clock = std::make_shared<double>(100.);
    t.advance = .05;
    t.calls = 1000;
    t.seconds = 100;
    t.requests_per_evaluation = 30;
    const TreeRun r = run_tree(t);
    ASSERT_GE(legs_to(r.legs, kAnchor).size(), 2u);
    EXPECT_TRUE(anchors_before_finishes(r.legs));
    EXPECT_EQ(30 * static_cast<std::int64_t>(r.legs.size() + r.nodes.size()), r.counts("solverCalls"));
    ASSERT_FALSE(is_null(key(r.result, "best")));
    EXPECT_EQ(min_ticks(legs_to(r.legs, kFinish)), as_int(key(key(key(r.result, "best"), "plan"), "ticks")));
    REQUIRE_WORKER();
    const Value result = solve(object({{"request", scene_f()},
                                       {"anchorSearch", json(R"({"anchors": ["goal"]})")},
                                       {"settings", json(R"({"seconds": 30, "max_solver_calls": 100})")}}));
    const Array& allocations = items(key(key(result, "searchState"), "allocations"));
    ASSERT_EQ(1u, allocations.size());
    EXPECT_TRUE(json_eq(key(key(result, "work"), "solverCalls"), key(allocations[0], "calls")));
}

// The first run's and the resumed runs' dispatches are compared with an uninterrupted run (the exact-resume oracle)
// instead of a literal list. The driven clock only reaches the DFS deadline between solves, so a solve cut off by a
// Timeout mid-solve and re-run on resume is not covered.
TEST(AnchorDFSTests, GlobalDeadlineStillStopsAnchorSearchAndKeepsContinuation) {
    const TreeRun reference = run_tree(Tree{});
    Tree t;
    t.clock = std::make_shared<double>(100.);
    t.advance = 2.;
    t.seconds = 1;
    const TreeRun first = run_tree(t);
    EXPECT_EQ("deadline", as_text(key(first.result, "termination")));
    ASSERT_FALSE(reference.legs.empty());
    EXPECT_TRUE(json_eq(dispatch_list({reference.legs.front()}), dispatch_list(first.legs)));
    const TreeRun second = resume_tree(Tree{}, first);
    EXPECT_TRUE(json_eq(dispatch_list(reference.legs), dispatch_list(concat(first.legs, second.legs))));
    EXPECT_TRUE(json_eq(key(key(key(reference.result, "best"), "plan"), "ticks"), key(key(key(second.result, "best"), "plan"), "ticks")));
}

// On Scene R; the literal dispatch order becomes "anchors first, each once" (at least two anchor arrivals asserted);
// best ticks become the shortest dispatched finish. The exclusions there come from the time bound, not the latch.
TEST(AnchorDFSTests, GlobalLatchSurvivesAbandonedCertifierAndChangedIncomingPrefix) {
    Tree t;
    t.request = scene_rest();
    const TreeRun r = run_tree(t);
    ASSERT_GE(legs_to(r.legs, kAnchor).size(), 2u);
    EXPECT_TRUE(anchors_before_finishes(r.legs));
    std::set<std::string> anchors;
    for (const Leg& l : legs_to(r.legs, kAnchor)) EXPECT_TRUE(anchors.insert(l.candidate()).second);
    const Value& dfs = r.dfs();
    EXPECT_NE(nullptr, get(fields(key(dfs, "hardLatches")), "goal→finish"));
    EXPECT_NE(nullptr, get(fields(key(dfs, "hardLatches")), "start→goal"));
    EXPECT_GE(r.transitions("backtrack").size(), 2u);
    EXPECT_FALSE(r.transitions("candidate_exclusion").empty());
    ASSERT_FALSE(is_null(key(dfs, "best")));
    EXPECT_EQ(min_ticks(legs_to(r.legs, kFinish)), as_int(key(key(key(dfs, "best"), "plan"), "ticks")));
}

// One to one, on the real arrivals.
TEST(AnchorDFSTests, LoggingDoesNotChangeSolverAllocationAndAnchorsForceQueries) {
    Tree on, off;
    on.anchor_search = json(R"({"anchors": ["goal"], "observability": true, "solveEveryDecisionLevels": 4})");
    off.anchor_search = json(R"({"anchors": ["goal"], "observability": false, "solveEveryDecisionLevels": 4})");
    const TreeRun a = run_tree(on), b = run_tree(off);
    const auto calls = [](const TreeRun& r) {
        Array out;
        for (const Leg& l : r.legs) out.push_back(array({text(l.support), integer_value(l.ticks), l.policy()}));
        return array(std::move(out));
    };
    EXPECT_TRUE(json_eq(calls(a), calls(b)));
    EXPECT_EQ(a.counts("solverCalls"), b.counts("solverCalls"));
    EXPECT_TRUE(json_eq(key(a.dfs(), "hardLatches"), key(b.dfs(), "hardLatches")));
    EXPECT_TRUE(is_truthy(key(key(a.dfs(), "observations"), "decisions")));
    EXPECT_TRUE(json_eq(json("{}"), key(key(b.dfs(), "observations"), "decisions")));
    EXPECT_TRUE(std::all_of(a.legs.begin(), a.legs.end(), [](const Leg& l) {
        const Value p = l.policy();
        return l.support != kAnchor || (as_text(key(p, "purpose")) == "anchor" && !is_truthy(key(p, "stopOnFeasible")) &&
                                        is_truthy(key(p, "rankEqualCost")));
    }));
    EXPECT_TRUE(std::all_of(a.legs.begin(), a.legs.end(), [](const Leg& l) {
        const Value p = l.policy();
        return l.support != kFinish || (as_text(key(p, "purpose")) == "terminal" && !is_truthy(key(p, "stopOnFeasible")));
    }));
}

// The run is cut after the reference run's call count; resumed, its dispatches add up to the uninterrupted run's.
TEST(AnchorDFSTests, LatchResumeKeepsExactParentAndDoesNotRepeatScoredNodes) {
    const TreeRun reference = run_tree(Tree{});
    Tree t;
    t.calls = static_cast<std::int64_t>(reference.legs.size() + reference.nodes.size());
    const TreeRun first = run_tree(t);
    const TreeRun second = resume_tree(Tree{}, first);
    EXPECT_TRUE(json_eq(dispatch_list(reference.legs), dispatch_list(concat(first.legs, second.legs))));
    EXPECT_TRUE(json_eq(key(first.dfs(), "hardLatches"), key(second.dfs(), "hardLatches")));
}

// The event search's resume (solve_case with real relaxed solves) on the ColdFiniteLanding fixture: no dispatch
// transition in a later session.
TEST(AnchorDFSTests, ResumeKeepsNestedIncumbentEvenWithoutTimeForAServiceSlice) {
    REQUIRE_WORKER();
    const Value fixture = object({{"request", to_value(prepare_scene(object(flat_request())))},
                                  {"anchorSearch", json(R"({"anchors": []})")},
                                  {"settings", json(R"({"seconds": 5, "score_seconds": 2, "max_solver_calls": 20})")}});
    const Value first = solve(fixture);
    ASSERT_FALSE(is_null(key(first, "best")));
    const Value saved = object(with(fields(round_trip(key(first, "searchState"))), "best", kNull));
    const Value result = solve(fixture, 1e-6, saved);
    ASSERT_FALSE(is_null(key(result, "best")));
    EXPECT_TRUE(json_eq(key(key(key(first, "best"), "plan"), "ticks"), key(key(key(result, "best"), "plan"), "ticks")));
    std::int64_t session = 0;
    for (const Value& t : items(key(key(key(first, "searchState"), "dfs"), "transitions")))
        session = std::max(session, as_int(key(t, "session")));
    for (const Value& t : items(key(key(key(result, "searchState"), "dfs"), "transitions")))
        EXPECT_FALSE(as_text(key(t, "kind")) == "dispatch" && as_int(key(t, "session")) > session);
}

// A lazy queue on Scene F: the saved state is a real run cancelled at its first incumbent; the queued records clone a
// real anchor record at 1 + its fewest ticks; the faked remaining bound is the
// transfer bound record its vertical term reads.
struct LazyQueue {
    TreeRun result;
    std::int64_t q = 0, bound_calls = 0;
    Value excluded;  // timeBoundExclusions added by the run
};

LazyQueue check_lazy_queue_bound(bool refinement, bool equal) {
    Tree first;
    first.on_progress = cancel_on(first.cancel, "incumbent");
    const TreeRun stopped = run_tree(first);
    LazyQueue out;
    out.q = 1 + min_ticks(legs_to(stopped.legs, kAnchor));
    const std::int64_t T = as_int(key(key(key(stopped.result, "best"), "plan"), "ticks"));
    Object saved = fields(round_trip(stopped.dfs()));
    Array stack = items(at(saved, "stack"));
    Object root = fields(stack.at(0));
    Array records;
    for (const Value& r : items(at(root, "records"))) records.push_back(object(with(fields(r), "tried", boolean(true))));
    const Scene s = prepare_scene(scene_f());
    const Value template_record = items(at(root, "records")).at(0);
    for (std::int64_t n = out.q; n < out.q + 3; ++n) {
        const Value p = extend(s, empty_history(s), kAnchor, n);
        Object record = fields(template_record);
        put(record, "id", text("queued-" + std::to_string(n)));
        put(record, "program", p);
        put(record, "child", p);
        put(record, "arrival", integer_value(n));
        put(record, "ticks", integer_value(n));
        put(record, "tried", boolean(false));
        const Value witness =
            object({{"plan", object({{"ticks", integer_value(n)}, {"walls", array({})}})},
                    {"route", json(R"({"objective": {"axis": "X", "sense": "MAX"}, "constraints": []})")},
                    {"candidate", object({{"yaw", filled_value(real(0.), n)},
                                          {"positions", filled_value(json("[0.5, 0.5]"), n + 1)},
                                          {"velocity", filled_value(json("[0.0, 0.0]"), n + 1)},
                                          {"objective", real(0.)}})}});
        put(record, "witness", to_value(test::route_best(witness)));
        if (refinement) {
            erase(record, "witness");
            const Value unfinished = to_value(*test::repair_state(json(R"({"pending": [{}]})")));
            put(record, "program", set_key(p, "repairState", unfinished));
        }
        records.push_back(object(std::move(record)));
    }
    put(root, "records", array(std::move(records)));
    put(root, "phase", text("select"));
    put(root, "ready", array({}));
    put(root, "sourceExhausted", boolean(true));
    stack.at(0) = object(std::move(root));
    put(saved, "stack", array(std::move(stack)));
    const std::size_t before = items(at(saved, "timeBoundExclusions")).size();
    const std::int64_t remaining = equal ? T - out.q : T - out.q + 4;
    Tree t;
    std::int64_t* calls = &out.bound_calls;
    t.transfer = [calls, remaining](const TransferBounds&) {
        ++*calls;
        TransferBounds bounds;
        TransferBound& bound = bounds["goal→finish"];
        bound.ticks = remaining;
        bound.id = "test";
        return bounds;
    };
    t.on_progress = [cancel = t.cancel](const Value& state) {
        const Value& last = items(key(state, "transitions")).back();
        const std::string kind = as_text(key(last, "kind"));
        if (kind == "candidate_exclusion" || (kind == "open" && as_int(key(last, "depth")) == 1)) *cancel = true;
    };
    out.result = run_tree(t, object(std::move(saved)));
    const Array& exclusions = items(key(out.result.dfs(), "timeBoundExclusions"));
    out.excluded = array(Array(exclusions.begin() + static_cast<std::ptrdiff_t>(before), exclusions.end()));
    EXPECT_EQ(1, out.bound_calls);
    EXPECT_TRUE(out.result.legs.empty());
    const Value root_after = items(key(out.result.dfs(), "stack")).at(0);
    for (const Value& r : items(key(root_after, "records"))) {
        const std::string id = as_text(key(r, "id"));
        if (id != "queued-" + std::to_string(out.q + 1) && id != "queued-" + std::to_string(out.q + 2)) continue;
        EXPECT_FALSE(is_truthy(key(r, "tried")));
        EXPECT_FALSE(is_truthy(get_or_null(fields(r), "timeBoundExclusion")));
        EXPECT_FALSE(is_truthy(get_or_null(fields(r), "refinementTimeExclusion")));
    }
    return out;
}

// checked == [11] becomes one transfer-bound read and queued-q's candidate as the only new time-bound exclusion.
TEST(AnchorDFSTests, TimeBoundChecksOnlySelectedArrivalNotOtherQueuedRecords) {
    const LazyQueue r = check_lazy_queue_bound(false, false);
    const Scene s = prepare_scene(scene_f());
    ASSERT_EQ(1u, items(r.excluded).size());
    EXPECT_EQ(program_key(program_from_value(extend(s, empty_history(s), kAnchor, r.q))),
              as_text(key(items(r.excluded)[0], "id")));
    EXPECT_EQ("candidate_exclusion", as_text(key(items(key(r.result.dfs(), "transitions")).back(), "kind")));
}

// As above; the selected refinement holds the refinement-time exclusion.
TEST(AnchorDFSTests, TimeBoundChecksOnlySelectedRefinementNotOtherPendingRecords) {
    const LazyQueue r = check_lazy_queue_bound(true, false);
    bool held = false;
    for (const Value& record : items(key(items(key(r.result.dfs(), "stack")).at(0), "records")))
        if (as_text(key(record, "id")) == "queued-" + std::to_string(r.q))
            held = is_truthy(get_or_null(fields(record), "refinementTimeExclusion"));
    EXPECT_TRUE(held);
}

// The kept arrival's duration is the real q instead of 11.
TEST(AnchorDFSTests, EqualOptimisticFinishIsKeptWithoutCheckingOtherQueuedRecords) {
    const LazyQueue r = check_lazy_queue_bound(false, true);
    const Array& stack = items(key(r.result.dfs(), "stack"));
    ASSERT_FALSE(stack.empty());
    EXPECT_EQ(r.q, duration_of(items(key(stack.back(), "parents")).at(0)));
}

// The prepared arrival is setup_arrival (a real hop on start, then the jump to A) joined to frame 0's saved queue; its
// transfer jump is the real hop's landing tick instead of 1.
TEST(AnchorDFSTests, GlobalLatchAcceptsSetupAfterCertifierAndBacktracking) {
    const Value setup = setup_arrival(prepare_scene(scene_f_held()));
    std::int64_t transfer = -1;
    const Array &jump = items(key(key(setup, "profile"), "jump")), &grounded = items(key(key(setup, "profile"), "grounded"));
    for (std::size_t t = 0; t < jump.size(); ++t)
        if (is_truthy(jump[t]) && is_truthy(grounded.at(t))) transfer = static_cast<std::int64_t>(t);
    Tree held;
    held.request = scene_f_held();
    const auto [stopped, result] = with_injected(held, setup);
    std::vector<Value> prepared;
    for (const Value& f : items(key(result.dfs(), "frames")))
        if (as_int(key(f, "index")) == 0)
            for (const Value& r : items(key(f, "records"))) {
                const Value& structure = get_or_null(fields(r), "transferStructure");
                if (is_object(structure) && is_truthy(get_or_null(fields(structure), "preparationJumps"))) prepared.push_back(r);
            }
    ASSERT_EQ(1u, prepared.size());
    EXPECT_EQ("feasible", as_text(key(prepared[0], "status")));
    EXPECT_TRUE(json_eq(array({integer_value(transfer)}), key(key(prepared[0], "transferStructure"), "transferJumps")));
    EXPECT_TRUE(json_eq(integer_value(kHardJumpPolicyVersion), key(key(key(result.dfs(), "hardLatches"), "start→goal"), "version")));
    EXPECT_EQ("hard_transfer_without_stepping", as_text(key(key(prepared[0], "transferStructure"), "assumption")));
}

// The context digest search_anchor_routes checks a resumed state against (its `context` digest in application.cpp, with solve_case's
// filter), rebuilt with anchorPolicy.hardJumpPolicyVersion set to `hard_jump_version`.
std::string event_context(const Value& fixture, std::int64_t hard_jump_version) {
    const Scene scene = prepare_scene(key(fixture, "request"));
    const Value* search = get(fields(fixture), "anchorSearch");
    const AnchorPolicy policy = anchor_settings(search && is_truthy(*search) ? *search : object({}), scene);
    const MovementSettings cfg = event_movement_settings(scene);
    Object anchor = fields(semantic_settings(policy));
    put(anchor, "hardJumpPolicyVersion", integer_value(hard_jump_version));
    const Value settings = get_or_null(fields(fixture), "settings");
    const Value* post = is_null(settings) ? nullptr : get(fields(settings), "post_alarm");
    return digest(object({{"policy", integer_value(5)},
                          {"comparisonPolicy", integer_value(kComparisonPolicyVersion)},
                          {"anchorPolicy", object(std::move(anchor))},
                          {"constraintPolicy", integer_value(16)},
                          {"numericalPolicy", integer_value(1)},
                          {"scene", scene_without_search(scene)},
                          {"task", codec::encode(goal_spec(scene, get_or_null(fields(fixture), "terminalGoal")))},
                          {"roots", kNull},
                          {"filter", object({{"initialJumpInputs", kNull}})},
                          {"domain", codec::encode(cfg)},
                          {"postAlarm", text(post ? as_text(*post) : "pipeline")}}));
}

// The saved state's context is the one made at policy version 1, resumed by the current runner. It runs a real
// solve_case (hence REQUIRE_WORKER and 30 s); neither seconds nor max_solver_calls enter the context digest.
TEST(AnchorDFSTests, IncompatibleOldLatchPolicyIsRejectedOnResume) {
    REQUIRE_WORKER();
    const Value fixture =
        object({{"request", anchor_tree_request()},
                {"anchorSearch", mid_anchor_search()},
                {"settings", json(R"({"seconds": 30, "max_solver_calls": 2})")}});
    const Value first = solve(fixture);
    const Value saved = round_trip(key(first, "searchState"));
    const std::string context = as_text(key(saved, "context"));
    ASSERT_EQ(context, event_context(fixture, kHardJumpPolicyVersion));
    ASSERT_NE(context, event_context(fixture, 1));
    try {
        solve(fixture, std::nullopt, set_key(saved, "context", text(event_context(fixture, 1))));
        ADD_FAILURE() << "the resume with an old hard-jump policy version did not raise";
    } catch (const std::invalid_argument& e) {
        EXPECT_NE(std::string::npos, std::string(e.what()).find("Incompatible automatic event"));
    }
}

// The probe's program goes to evaluate_node directly (H-N) instead of through the faked DFS.
TEST(AnchorDFSTests, DecisionCheckKeepsEveryRowItsRepairChose) {
    // t6 is on the jump the node ends in: kept as well.
    const Value early = json(R"({"t1": 3, "mode": "X", "cmp": "GE", "rhs": 0.25, "name": "avoidance"})");
    const Value late = json(R"({"t1": 6, "mode": "Z", "cmp": "GE", "rhs": 0.1, "name": "avoidance"})");
    const Value kept = json(R"({"mode": "Z", "t1": 2, "cmp": "LE", "rhs": 0.75, "name": "route"})");
    // A region row compiled from the program itself, never kept.
    const Value derived = json(R"({"mode": "X", "t1": 2, "cmp": "LE", "rhs": 0.9, "name": "contact:region"})");
    const Value choice = json(R"({"faces": ["w0 X-"], "begin": 0, "end": 5, "sides": [[["X", 1, 0.25]]]})");
    NodeCheck check;
    check.node_best = [&](std::int64_t) {
        return object({{"walls", array({json(R"({"mode": "X", "t1": 3, "cmp": "GE", "rhs": 0.25, "name": "avoidance"})"),
                                        json(R"({"mode": "Z", "t1": 6, "cmp": "GE", "rhs": 0.1, "name": "avoidance"})"), kept,
                                        derived})},
                       {"constraints", array({early, late, json(R"({"t1": 2, "mode": "Z", "cmp": "LE", "rhs": 0.75})")})},
                       {"alternativeRows", array({early, late})},
                       {"alternativeBranchChoices", array({choice})},
                       {"alternativeBranchKey", text("choice:a")},
                       {"turned", json(R"([{"corner": "w0 X-", "face": "w0 Z+"}])")}});
    };
    const Scene s = scene();
    Object p = fields(extend(s, empty_history(s), "mid", 10));
    put(p, "decisionNode", text("node:10"));
    put(p, "turned", json(R"([{"corner": "w0 Z+", "face": "w0 X-"}])"));
    Object profile = fields(at(p, "profile"));
    Array grounded{boolean(true)};
    for (int i = 0; i < 4; ++i) grounded.push_back(boolean(false));
    grounded.push_back(boolean(true));
    for (int i = 0; i < 10 - 5; ++i) grounded.push_back(boolean(false));
    put(profile, "grounded", array(std::move(grounded)));
    put(p, "profile", object(std::move(profile)));
    const Value result = check(object(std::move(p)));
    const Value walls = rows_of(key(result, "program"));
    EXPECT_TRUE(contains_value(walls, json(R"({"mode": "Z", "t1": 2, "cmp": "LE", "rhs": 0.75})")));
    EXPECT_TRUE(contains_value(walls, json(R"({"mode": "X", "t1": 3, "cmp": "GE", "rhs": 0.25})")));
    EXPECT_TRUE(contains_value(walls, json(R"({"mode": "Z", "t1": 6, "cmp": "GE", "rhs": 0.1})")));
    EXPECT_FALSE(contains_value(walls, json(R"({"mode": "X", "t1": 2, "cmp": "LE", "rhs": 0.9})")));
    // The faces its kept corners turn onto join the program's earlier ones.
    EXPECT_TRUE(json_eq(json(R"([{"corner": "w0 Z+", "face": "w0 X-"}, {"corner": "w0 X-", "face": "w0 Z+"}])"),
                        key(key(result, "program"), "turned")));
}

// The probe's program goes to evaluate_node directly (H-N).
// A path along +x at `speed` blocks a tick from (0.5, 0.5), over `n` inputs.
Value straight_path(std::int64_t n, double speed) {
    Array out;
    for (std::int64_t t = 0; t <= n; ++t) out.push_back(array({real(.5 + speed * static_cast<double>(t)), real(.5)}));
    return array(std::move(out));
}

TEST(AnchorDFSTests, ALandingsLastMoveIsMeasuredOnItsOwnPath) {
    // The decision before was solved elsewhere than this landing's path passes at its tick, 4: only the path counts.
    NodeCheck check;
    check.node_best = [](std::int64_t n) {
        return object({{"walls", array({})}, {"positions", straight_path(n, .25)}});
    };
    const Scene s = scene();
    Object p = fields(extend(s, empty_history(s), "mid", 10));
    put(p, "decisionNode", text("node:10"));
    put(p, "decisionPoint", json("[9.0, 9.0]"));
    put(p, "decisionPointTick", integer_value(4));
    EXPECT_TRUE(json_eq(real(.25 * 6), key(key(check(object(p)), "program"), "lastMove")));
}

TEST(AnchorDFSTests, AnArrivalsLastMoveReachesTheNextFrame) {
    // Each arrival is solved along +x; the next frame starts from its exact re-solve, whose program is built again.
    Tree t;
    t.leg_best = [](std::int64_t n) {
        return object({{"walls", array({})}, {"positions", straight_path(n, .1)}});
    };
    const TreeRun r = run_tree(t);
    const std::vector<Value> frames = frames_from(r, kAnchor);
    ASSERT_FALSE(frames.empty());
    const Value arrival = items(key(frames.front(), "parents")).at(0);
    EXPECT_NEAR(.1 * static_cast<double>(duration_of(arrival)), test::number(key(arrival, "lastMove")), 1e-9);
}

TEST(AnchorDFSTests, DecisionCheckQueuesItsOtherTopPointAsASibling) {
    const auto choice = [](std::int64_t n, double rhs, const std::string& branch, double value) {
        const Value row = object({{"t1", integer_value(3)}, {"mode", text("X")},
                                  {"cmp", text("GE")}, {"rhs", real(rhs)}, {"name", text("avoidance")}});
        return to_value(test::route_best(object({{"candidate", object({{"yaw", filled_value(real(0.), n)},
                                             {"positions", filled_value(json("[0.5, 0.5]"), n + 1)},
                                             {"velocity", filled_value(json("[0.0, 0.0]"), n + 1)},
                                             {"objective", real(value)}})},
                       {"plan", object({{"ticks", integer_value(n)},
                                        {"walls", array({row})}})},
                       {"route", object({{"objective", json(R"({"axis": "X", "sense": "MAX"})")},
                                         {"constraints", array({row})}})},
                       {"alternativeRows", array({row})},
                       {"alternativeBranchKey", text(branch)}})));
    };
    const auto accepted = [](const std::string& branch, const Value& best) {
        return to_value(AcceptedVariant{branch, route_best_from_value(best), {}, {}, RepairBranch{}, {}});
    };
    NodeCheck check;
    check.node_best = [&](std::int64_t n) {
        const Value winner = choice(n, .25, "a", 1.), other = choice(n, .5, "b", .8);
        return object({{"walls", key(key(winner, "plan"), "walls")},
                       {"alternativeRows", key(winner, "alternativeRows")},
                       {"alternativeBranchKey", text("a")},
                       {"repairState", object({{"incumbent", to_value(RepairBranch{})},
                                               {"acceptedVariants",
                                                array({accepted(branch_key({}), winner),
                                                       accepted("other", other)})}})}});
    };
    const Scene s = scene();
    const Value result = check(object(with(fields(extend(s, empty_history(s), "mid", 10)), "decisionNode", text("node:10"))));
    // The other point is within 0.3 of the winner: queued at once, nothing held.
    const Array& siblings = items(key(result, "siblings"));
    ASSERT_EQ(1u, siblings.size());
    const Value& sibling = siblings[0];
    const Value rows = rows_of(sibling);
    EXPECT_TRUE(contains_value(rows, json(R"({"mode": "X", "t1": 3, "cmp": "GE", "rhs": 0.5})")));
    EXPECT_FALSE(contains_value(rows, json(R"({"mode": "X", "t1": 3, "cmp": "GE", "rhs": 0.25})")));
    EXPECT_EQ("node:10", as_text(key(sibling, "alternativeOf")));
    const std::string node = as_text(key(sibling, "decisionNode"));
    EXPECT_TRUE(node != "node:10" && node != as_text(key(key(result, "program"), "decisionNode")));
    EXPECT_TRUE(json_eq(get_or_null(fields(key(result, "program")), "decisionParent"),
                        get_or_null(fields(sibling), "decisionParent")));
    EXPECT_EQ(nullptr, get(fields(sibling), "needsNodeSolve"));
    // Two repairs of one move: the same sibling key, two programs.
    const Program solved = program_from_value(key(result, "program")), other = program_from_value(sibling);
    const AnchorScene anchors(s);
    EXPECT_EQ(sibling_key(anchors, solved), sibling_key(anchors, other));
    EXPECT_NE(program_key(solved), program_key(other));
}

// The probe's program goes to evaluate_node directly (H-N).
TEST(AnchorDFSTests, InterruptedNodeClimbIsSuspendedNotDecided) {
    NodeCheck check;
    check.node_best = [](std::int64_t) {
        return object({{"walls", array({})},
                       {"repairState", json(R"({"pending": [{"rows": [], "score": 0.0}], "completed": []})")}});
    };
    const Scene s = scene();
    const Value result = check(object(with(fields(extend(s, empty_history(s), "mid", 10)), "decisionNode", text("node:10"))));
    EXPECT_EQ("suspended", as_text(key(result, "status")));
    EXPECT_TRUE(json_eq(json(R"([{"score": 0.0, "rows": [], "warmYaw": null}])"),
                      key(key(key(result, "program"), "repairState"), "pending")));
}

// The probe's programs go to evaluate_node directly (H-N), with one node table across the checks.
TEST(AnchorDFSTests, AForwardSideVariantReadsItsKeepOutsideRowAtItsTick) {
    NodeCheck check;
    check.node_best = [](std::int64_t n) {
        Array positions(static_cast<std::size_t>(n + 1), json("[0.5, 0.5]"));
        positions.at(4) = json("[0.5, 0.9997]");
        return object({{"walls", array({})},
                       {"positions", array(std::move(positions))}});
    };
    const Scene s = scene();
    const Value p = extend(s, empty_history(s), "mid", 10);
    using Row = std::tuple<std::int64_t, std::string, double>;  // t1, cmp, rhs
    auto crossing = [](const Row& r) {
        const auto& [t1, cmp, rhs] = r;
        return object({{"row", object({{"mode", text("Z")}, {"t1", integer_value(t1)}, {"cmp", text(cmp)},
                                       {"rhs", real(rhs)}, {"name", text("case:outside")}})},
                       {"case", text("normal_step")},
                       {"face", text("mid")},
                       {"side", text(cmp == "LE" ? "Z-" : "Z+")}});
    };
    // A tag judged at each of `rows`, in order.
    const auto variant = [&](const std::string& node, bool forward, const std::vector<Row>& rows) {
        Object q = fields(p);
        put(q, "decisionNode", text(node));
        Array crossings;
        for (const Row& r : rows) crossings.push_back(crossing(r));
        put(q, "sideVariant", object({{"key", text("0123456789abcdef")},
                                      {"forward", boolean(forward)},
                                      {"crossings", array(std::move(crossings))}}));
        return object(std::move(q));
    };
    Object outcomes;
    Value q;
    for (const Row& r : std::vector<Row>{{3, "LE", 1.}, {4, "LE", 1.}, {5, "LE", 1.}, {4, "GE", .9992}}) {
        q = variant("node:" + std::to_string(std::get<0>(r)) + std::get<1>(r), true, {r});
        outcomes.emplace_back(std::to_string(std::get<0>(r)) + std::get<1>(r), key(check(q), "sideOutcome"));
    }
    outcomes.emplace_back("again", key(check(q), "sideOutcome"));
    // Judged at two crossings: tight when either row binds (here the second alone), slack when neither does.
    outcomes.emplace_back("3LE,4LE", key(check(variant("node:two", true, {{3, "LE", 1.}, {4, "LE", 1.}})),
                                         "sideOutcome"));
    outcomes.emplace_back("3LE,5LE", key(check(variant("node:none", true, {{3, "LE", 1.}, {5, "LE", 1.}})),
                                         "sideOutcome"));
    const Value held = check(variant("node:held", false, {{4, "LE", 1.}}));
    EXPECT_TRUE(json_eq(json(R"({"3LE": "slack", "4LE": "tight", "5LE": "slack", "4GE": "tight", "again": "tight",
                                 "3LE,4LE": "tight", "3LE,5LE": "slack"})"),
                        object(outcomes)));
    const NodeEntry* saved = check.nodes.find("node:4GE");
    ASSERT_NE(nullptr, saved);
    EXPECT_EQ(std::optional<SideOutcome>(SideOutcome::tight), saved->side_outcome);
    EXPECT_EQ("feasible", as_text(key(held, "status")));
    EXPECT_EQ(nullptr, get(fields(held), "sideOutcome"));
}

TEST(AnchorDFSTests, AnUnsolvedForwardSideVariantIsTight) {
    const Scene s = scene();
    // The first frame's root (the probe's parent): the empty start program, which the DFS gives no decisionDepth.
    const Value p = extend(s, empty_history(s), "mid", 10);
    Object q = fields(p);
    put(q, "decisionNode", text("node:forward"));
    put(q, "sideVariant", json(R"({"key": "0123456789abcdef", "forward": true, "crossings": [
        {"row": {"mode": "Z", "t1": 4, "cmp": "LE", "rhs": 1.0, "name": "case:outside"},
         "case": "normal_step", "face": "mid", "side": "Z-"}]})"));
    NodeOptions options;
    options.solve_interval = 2;  // run_tree(interval=2): solveEveryDecisionLevels
    Scene mid = s;
    mid.goal_face = "mid";
    const NodeEvaluation checked = evaluate_node(mid, program_from_value(object(q)), NodeHooks{}, options);
    EXPECT_EQ(NodeStatus::untested, checked.status);
    EXPECT_EQ(std::optional<SideOutcome>(SideOutcome::tight), checked.side_outcome);
}


// The best program's real duration n* replaces 20 (row tick n* - 2).
TEST(AnchorDFSTests, GroupEndArrivalKeepsAvoidanceRows) {
    Tree t;
    t.leg_best = [](std::int64_t n) {
        return object({{"walls", array({object({{"mode", text("X")}, {"t1", integer_value(n - 2)}, {"cmp", text("GE")},
                                                {"rhs", real(.25)}, {"name", text("avoidance")}})})},
                       {"constraints", array({object({{"t1", integer_value(n - 2)},
                                                      {"mode", text("X")}, {"cmp", text("GE")}, {"rhs", real(.25)},
                                                      {"name", text("avoidance")}})})}});
    };
    const TreeRun r = run_tree(t);
    ASSERT_FALSE(is_null(key(r.result, "best")));
    const Value program = key(key(r.result, "best"), "movementProgram");
    const std::int64_t n = duration_of(program);
    // Kept by the solved node: a repair row.
    EXPECT_TRUE(contains_value(key(key(program, "profile"), "positionConstraints"),
                               object({{"mode", text("X")}, {"t1", integer_value(n - 2)}, {"cmp", text("GE")},
                                       {"rhs", real(.25)}, {"name", text("avoidance")}, {"part", text("repair")}})));
}

// The frame end re-solves the witness's rows on a fixed branch, whose answer names no corners: the faces the
// witness's corners turn onto are kept from the witness.
TEST(AnchorDFSTests, AFrameEndKeepsTheFacesTheWitnesssCornersTurnOnto) {
    Tree t;
    t.leg_best = [](std::int64_t) {
        return object({{"walls", array({})},
                       {"turned", array({object({{"corner", text("b0 Z-")}, {"face", text("b0 X+")}})})}});
    };
    t.final = [](const Value& p, const Value&, const Value&) { return physical(p, -.5); };
    const TreeRun r = run_tree(t);
    ASSERT_FALSE(is_null(key(r.result, "best")));
    EXPECT_TRUE(json_eq(json(R"([{"corner": "b0 Z-", "face": "b0 X+"}])"),
                        key(key(key(r.result, "best"), "movementProgram"), "turned")));
}

TEST(AnchorDFSTests, SlowerArrivalsAreTriedAfterAFasterOnesFinishFails) {
    // With as many jumps and more run ticks each. All are scored first; the finish below the first one fails, by the
    // oracle or without its verdict, the next one's is accepted, and the last one's can still tie it.
    for (const bool oracle : {true, false}) {
        SCOPED_TRACE(oracle);
        RecoveryRun rule;
        rule.oracle = oracle;
        auto calls = std::make_shared<Calls>();
        const TreeRun r = run_tree(recovery_source_tree(rule, calls));
        EXPECT_TRUE(json_eq(json(R"([["goal", 12], ["goal", 13], ["goal", 14], ["finish", 30], ["finish", 30],
                                     ["finish", 30]])"),
                            call_list(*calls)));
        ASSERT_FALSE(is_null(key(r.result, "best")));
        const Array& jumps = items(key(key(key(key(r.result, "best"), "movementProgram"), "profile"), "jump"));
        EXPECT_TRUE(is_truthy(jumps.at(13)));
        EXPECT_FALSE(is_truthy(jumps.at(12)));
    }
}

// The frame-end supports become: the first two calls are (A, anchor) at depth 0 then (G, terminal) at depth 1, every
// frame end confirmed, N = the frame-end count instead of 3.
TEST(AnchorDFSTests, EveryChosenWitnessGetsAFullStrengthFrameEndSolve) {
    Tree t;
    t.final = [](const Value& p, const Value&, const Value&) { return physical(p, -.5); };
    const TreeRun r = run_tree(t);
    ASSERT_GE(r.frame_ends.size(), 2u);
    EXPECT_EQ(kAnchor, r.frame_ends[0].support);
    EXPECT_EQ("anchor", as_text(key(r.frame_ends[0].policy(), "purpose")));
    EXPECT_EQ(kFinish, r.frame_ends[1].support);
    EXPECT_EQ("terminal", as_text(key(r.frame_ends[1].policy(), "purpose")));
    EXPECT_TRUE(json_eq(json(R"({"version": 1, "purpose": "terminal", "stopOnFeasible": false, "rankEqualCost": false,
                               "oracleRejection": true, "numerical": "full_strength"})"),
                      r.frame_ends[1].policy()));
    const Value witness_route = json(R"({"objective": {"axis": "X", "sense": "MAX"}, "constraints": []})");
    EXPECT_TRUE(json_eq(to_value(test::repair_route(witness_route)), key(r.frame_ends[1].options, "finalRoute")));
    const Value kinds = frame_end_kinds(r);
    ASSERT_EQ(items(kinds).size(), r.frame_ends.size());
    for (std::size_t i = 0; i < r.frame_ends.size(); ++i) {
        EXPECT_EQ("frame_end_confirmed", as_text(items(items(kinds)[i])[0]));
        EXPECT_EQ(as_int(items(items(kinds)[i])[1]) == 0 ? "anchor" : "terminal",
                  as_text(key(r.frame_ends[i].policy(), "purpose")));
    }
    EXPECT_EQ(0, as_int(items(items(kinds)[0])[1]));
    EXPECT_EQ(1, as_int(items(items(kinds)[1])[1]));
    const std::int64_t n = static_cast<std::int64_t>(r.frame_ends.size());
    EXPECT_EQ((std::vector<std::int64_t>{n, 0, n}),
              (std::vector<std::int64_t>{r.counts("frameEnds"), r.counts("frameEndRejections"), r.counts("frameEndIpoptCalls")}));
}

// The best-equals-DFS-best check is dropped: H-D's result best is the DFS best, so it would hold by construction.
TEST(AnchorDFSTests, ARelaxedFinishBecomesTheIncumbentOnlyThroughItsFrameEndAnswer) {
    Tree t;
    t.relaxed = true;
    t.final = [](const Value& p, const Value&, const Value&) { return physical(p, -.5); };
    const TreeRun r = run_tree(t);
    ASSERT_FALSE(is_null(key(r.result, "best")));
    EXPECT_EQ("feasible", as_text(key(r.result, "status")));
    EXPECT_EQ(-.5, objective_of(key(r.result, "best")));
    EXPECT_EQ(nullptr, get(fields(key(key(r.result, "best"), "candidate")), "model"));
    Array incumbents;
    for (const Value& tr : r.transitions("incumbent")) incumbents.push_back(key(tr, "objective"));
    EXPECT_TRUE(json_eq(json("[-0.5]"), array(incumbents)));
}

// The generator's recorded initial programs become the parents of the state's frames.
TEST(AnchorDFSTests, AnAnchorChildFrameStartsFromTheFrameEndAnswer) {
    Tree t;
    t.final = [](const Value& p, const Value&, const Value&) {
        Object answer = fields(physical(p, 0.));
        Object candidate = fields(at(answer, "candidate"));
        Array positions = items(at(candidate, "positions"));
        positions.back() = json("[0.5, 0.7]");
        put(candidate, "positions", array(std::move(positions)));
        put(answer, "candidate", object(std::move(candidate)));
        return object(std::move(answer));
    };
    const TreeRun r = run_tree(t);
    const std::vector<Value> frames = frames_from(r, kAnchor);
    ASSERT_FALSE(frames.empty());
    const Value goal = items(key(frames.front(), "parents")).at(0);
    EXPECT_TRUE(json_eq(json("[0.5, 0.7]"), key(goal, "decisionPoint")));
    EXPECT_TRUE(json_eq(filled_value(real(1.), duration_of(goal)), key(goal, "guideSeedYaw")));
}

// The parent extended by a `ticks`-tick program onto `block`, sneaking on the `sneaks` ticks.
Value sneaking(const Scene& s, const Value& parent, const std::string& block, std::int64_t ticks,
               const std::vector<std::int64_t>& sneaks) {
    const Value p = extend(s, parent, block, ticks);
    Array sneak = items(key(key(p, "profile"), "sneak"));
    for (std::int64_t t : sneaks) sneak.at(static_cast<std::size_t>(t)) = boolean(true);
    return set_key(p, "profile", set_key(key(p, "profile"), "sneak", array(std::move(sneak))));
}

// run_tree with a faked program source: mid frames yield both
// equally timed mid arrivals, goal frames the 20-tick finish.
TEST(AnchorDFSTests, EveryFrameScoresItsWholeQueueThenTakesFewestTicksThenBestObjective) {
    Tree t;
    t.request = anchor_policy_request();
    t.anchor_search = json(R"({"anchors": ["mid"], "observability": true, "solveEveryDecisionLevels": 1})");
    t.seconds = 3;
    const Scene s = scene();
    auto generated = std::make_shared<std::vector<std::vector<Value>>>();
    t.frame_source = [s, generated](const Scene& target_scene, const std::vector<Program>& typed_parents,
                                    Generation& generation,
                                    const DfsHooks::NodeEvaluator&) {
        const std::vector<Value> parents = values_of(typed_parents);
        generated->push_back(parents);
        const Value& parent = parents.at(0);
        std::vector<Value> choices;
        if (target_scene.goal_face == "mid")
            choices = {sneaking(s, parent, "mid", 10, {0}), sneaking(s, parent, "mid", 10, {})};
        else
            choices = {extend(s, parent, "goal", 20, duration_of(parent) == 11)};
        return cursor_source(generation, std::move(choices));
    };
    // The arrival without a sneaked tick ends 0.1 nearer the goal, back toward -X, which arrivals on mid are ranked by.
    t.evaluate = [](std::int64_t frame, const Value& p, const Value& options, bool node, SearchWork&, TreeRun& out) {
        const std::int64_t n = duration_of(p);
        if (node)
            out.nodes.push_back(Leg{support_of(p), n, kNull, p, frame});
        else if (is_null(get_or_null(fields(options), "finalRoute")))
            out.legs.push_back(Leg{support_of(p), n, options, p, frame});
        const double x = sneaks(p) ? 4.5 : 4.4;
        const auto path = [&](std::int64_t) {
            return object({{"positions", filled_value(array({real(x), real(.5)}), n + 1)}, {"walls", array({})}});
        };
        return stub_answer(stub_best(p, 0., path, false, nullptr), n, 1, kNull);
    };
    const TreeRun r = run_tree(t);
    // The faked source makes no node solves.
    ASSERT_TRUE(r.nodes.empty());
    Calls calls;
    for (const Leg& l : r.legs) calls.emplace_back(l.support, l.ticks);
    EXPECT_TRUE(json_eq(json(R"([["mid", 10], ["mid", 10]])"),
                      call_list(Calls(calls.begin(), calls.begin() + std::min<std::size_t>(2, calls.size())))));
    const auto first = std::find_if(generated->begin(), generated->end(),
                                    [](const std::vector<Value>& programs) { return support_of(programs.at(0)) == "mid"; });
    ASSERT_NE(generated->end(), first);
    EXPECT_EQ(0, sneaks(first->at(0)));
}

// The arrivals on the anchor that frame 0 tried, in order, each named by its sneaked tick. All are the same jump. A (0),
// B (1), C (2) and D (3) are siblings and E (4) is not. Ends along X, toward the finish: A and E at 4.5, B 1e-4 behind,
// C 0.1 behind and D 1 behind. A finish is found below the arrivals in `finishing`.
std::vector<int> tried_arrivals(const std::set<int>& finishing) {
    Tree t;
    t.request = scene_f();
    t.anchor_search = json(R"({"anchors": ["goal"]})");
    t.seconds = 10;
    const Scene s = prepare_scene(t.request);
    const auto name = [](const Value& p) {
        const Array& sneak = items(key(key(p, "profile"), "sneak"));
        for (int i = 0; i < 5; ++i)
            if (is_truthy(sneak.at(static_cast<std::size_t>(i)))) return i;
        return -1;
    };
    auto tried = std::make_shared<std::vector<int>>();
    t.frame_source = [=](const Scene& target_scene, const std::vector<Program>& typed_parents, Generation& generation,
                         const DfsHooks::NodeEvaluator&) {
        const Value parent = to_value(typed_parents.at(0));
        std::vector<Value> choices;
        if (target_scene.goal_face == kAnchor) {
            Scene base = s;
            base.goal_face = kAnchor;
            const Value jump = flight(base, 0);
            for (int i = 0; i < 5; ++i) {
                Array sneak = items(key(key(jump, "profile"), "sneak"));
                sneak.at(static_cast<std::size_t>(i)) = boolean(true);
                const Value arrival = set_key(jump, "profile", set_key(key(jump, "profile"), "sneak", array(sneak)));
                choices.push_back(set_key(arrival, "sibling", text(i < 4 ? "one" : "other")));
            }
        } else {
            if (tried->empty() || tried->back() != name(parent)) tried->push_back(name(parent));
            if (finishing.count(name(parent))) choices.push_back(extend(s, parent, kFinish, 30));
        }
        return cursor_source(generation, std::move(choices));
    };
    t.evaluate = [name](std::int64_t, const Value& p, const Value&, bool, SearchWork&, TreeRun&) {
        const std::int64_t n = duration_of(p);
        const int i = name(p);  // -1: a finish, whose end is not compared
        const double x = 4.5 - (i < 0 ? 0. : std::array<double, 5>{0., 1e-4, .1, 1., 0.}.at(static_cast<std::size_t>(i)));
        const auto path = [&](std::int64_t) {
            return object({{"positions", filled_value(array({real(x), real(.5)}), n + 1)}, {"walls", array({})}});
        };
        return stub_answer(stub_best(p, 0., path, false, nullptr), n, 1, kNull);
    };
    const TreeRun r = run_tree(t);
    EXPECT_EQ(finishing.empty(), is_null(key(r.result, "best")));
    return *tried;
}

TEST(AnchorDFSTests, OfSiblingArrivalsOnlyTheCompetitiveOnesThatEndDifferentlyAreTried) {
    // B ends like A and D is more than 0.3 blocks behind it. E ends like A too, but is no sibling.
    const std::vector<int> tried = tried_arrivals({0, 1, 2, 3, 4});
    EXPECT_EQ((std::set<int>{0, 2, 4}), std::set<int>(tried.begin(), tried.end()));
    EXPECT_EQ(3u, tried.size());
}

TEST(AnchorDFSTests, HeldSiblingArrivalsReturnOnceEveryTriedOneFailed) {
    // A and C fail, so B and D return and are ranked again: D is held behind B and returns when that fails too.
    std::vector<int> tried = tried_arrivals({4});
    tried.erase(std::remove(tried.begin(), tried.end(), 4), tried.end());
    EXPECT_EQ((std::vector<int>{0, 2, 1, 3}), tried);
    // One of the tried ones finishing keeps them out for good, the last one tried too.
    const std::vector<int> kept = tried_arrivals({2});
    EXPECT_EQ((std::set<int>{0, 2, 4}), std::set<int>(kept.begin(), kept.end()));
}

// An arrival on the anchor of frame 0, named by its ticks and how many of its inputs sneak: where its solve ends along
// X and how fast. The anchor's top is x 4.7 to 6.3 for the player, and the finish lies further along X.
using ArrivalName = std::pair<std::int64_t, std::int64_t>;
struct Arrival {
    Value program;
    double x = 5.1, speed = 0;  // every jump here can land at 5.1, faster than that
    std::string sibling = "";
    double z = .5, across = 0;  // its speed along Z
};
constexpr double kOutOfReach = 6.25;  // a jump at tick 0 gets to 6.13 (disk_solve), one after a run tick to 6.30

// Scene F with the player nearer the anchor, which a jump at tick 0 reaches.
Value arrival_scene() {
    Object request = fields(scene_f());
    put(request, "initial", json(R"({"position": [2, 1, 0.5], "velocity": [0.25, -0.0784000015258789, 0], "yaw": -90})"));
    return object(std::move(request));
}

ArrivalName arrival_name(const Value& p) { return {duration_of(p), sneaks(p)}; }

Value sneaked(const Value& jump, std::int64_t inputs) {  // its last inputs sneaked
    Array sneak = items(key(key(jump, "profile"), "sneak"));
    for (std::int64_t i = 0; i < inputs; ++i) sneak.at(sneak.size() - 1 - static_cast<std::size_t>(i)) = boolean(true);
    return set_key(jump, "profile", set_key(key(jump, "profile"), "sneak", array(std::move(sneak))));
}

Value jump_after(std::int64_t runs, std::int64_t inputs_sneaked = 0) {  // onto the anchor
    Scene base = prepare_scene(arrival_scene());
    base.goal_face = kAnchor;
    return sneaked(flight(base, runs), inputs_sneaked);
}

// A run whose frame 0 has `arrivals`, solved to where they say and on to nothing; the frames below them are the real
// frontier's. A frame-end re-solve fails for the arrivals in `failing`.
struct ArrivalTree {
    std::vector<Arrival> arrivals;
    std::set<ArrivalName> failing;
    Value request = arrival_scene();
    // Every solve leaves its repair unfinished, so a resumed run solves it again.
    bool unfinished = false;

    Tree tree() const {
        Tree t;
        t.request = request;
        t.anchor_search = json(R"({"anchors": ["goal"]})");
        t.frame_source = [this](const Scene& target_scene, const std::vector<Program>&, Generation& generation,
                                const DfsHooks::NodeEvaluator&) -> DfsHooks::ProgramSource {
            if (target_scene.goal_face != kAnchor) return {};
            std::vector<Value> programs;
            for (const Arrival& a : arrivals)
                programs.push_back(a.sibling.empty() ? a.program : set_key(a.program, "sibling", text(a.sibling)));
            return cursor_source(generation, std::move(programs));
        };
        t.evaluate = [this](std::int64_t frame, const Value& p, const Value& options, bool node, SearchWork&,
                            TreeRun& out) {
            const Value none = json(R"({"status": "unknown", "termination": "search_exhausted", "best": null,
                                        "work": {"solverCalls": 0},
                                        "nodeFeasibility": {"status": "oracle_rejected", "model": "none"}})");
            const std::int64_t n = duration_of(p);
            if (node || support_of(p) != kAnchor) return none;
            const auto arrival = std::find_if(arrivals.begin(), arrivals.end(), [&](const Arrival& a) {
                return arrival_name(a.program) == arrival_name(p);
            });
            const bool frame_end = !is_null(get_or_null(fields(options), "finalRoute"));
            (frame_end ? out.frame_ends : out.legs).push_back(Leg{support_of(p), n, options, p, frame});
            if (frame_end && failing.count(arrival_name(p))) return none;
            const auto path = [&](std::int64_t) {
                return object({{"positions", filled_value(array({real(arrival->x), real(arrival->z)}), n + 1)},
                               {"walls", array({})}});
            };
            const Value best = stub_best(p, 0., path, false, nullptr);
            const Value velocity = filled_value(array({real(arrival->speed), real(arrival->across)}), n + 1);
            return stub_answer(set_key(best, "candidate", set_key(key(best, "candidate"), "velocity", velocity)), n, 1,
                               unfinished ? json(R"({"pending": [], "unresolved": [],
                                                     "constraintGeneration": {"exhausted": false}})")
                                          : kNull);
        };
        return t;
    }
};

struct ArrivalRun {
    std::vector<ArrivalName> tried;     // whose frames ran, in order
    std::set<ArrivalName> dropped;      // that a faster one beat, and what went with those
    std::vector<ArrivalName> resolved;  // solved again at full strength
};
ArrivalRun arrival_run(const TreeRun& r) {
    ArrivalRun out;
    std::map<std::int64_t, ArrivalName> tried;
    for (const Value& f : frames_from(r, kAnchor)) tried[as_int(key(f, "id"))] = arrival_name(items(key(f, "parents")).front());
    for (const auto& [_, name] : tried) out.tried.push_back(name);
    for (const char* group : {"frames", "stack"})
        for (const Value& f : items(key(r.dfs(), group)))
            for (const Value& record : items(key(f, "records")))
                if (!is_null(get_or_null(fields(record), "droppedBy")))
                    out.dropped.insert(arrival_name(key(record, "program")));
    for (const Leg& l : r.frame_ends) out.resolved.push_back(arrival_name(l.program));
    return out;
}

using Names = std::vector<ArrivalName>;
using NameSet = std::set<ArrivalName>;

TEST(BeatenArrivalTests, AnArrivalAFasterTriedOneBeatsIsDropped) {
    // The jump after one run tick ends where the first one can. The one after two ends where only the dropped one could.
    const ArrivalTree t{{{jump_after(0)}, {jump_after(1)}, {jump_after(2), kOutOfReach}}, {}};
    const TreeRun run = run_tree(t.tree());
    const ArrivalRun r = arrival_run(run);
    EXPECT_EQ((Names{{12, 0}, {14, 0}}), r.tried);
    EXPECT_EQ((NameSet{{13, 0}}), r.dropped);
    EXPECT_EQ(r.tried, r.resolved);  // no exact re-solve for it
    EXPECT_EQ(3u, run.legs.size());  // all three were solved: that is where they are compared
}

TEST(BeatenArrivalTests, WhatWaitsOnABeatenArrivalGoesWithIt) {
    // Of three siblings at tick 13, two end level and are kept, and one is behind. Only the first can be beaten: the
    // others are faster than any jump.
    const auto tree = [](std::vector<Arrival> first) {
        first.push_back({jump_after(1, 0), 5.1, 0., "one"});
        first.push_back({jump_after(1, 1), 5.1, 5., "one"});
        first.push_back({jump_after(1, 2), 4.75, 5., "one"});
        return ArrivalTree{std::move(first), {}};
    };
    const ArrivalRun none = arrival_run(run_tree(tree({}).tree()));
    EXPECT_TRUE(none.dropped.empty());
    ASSERT_EQ(3u, none.tried.size());
    EXPECT_EQ((ArrivalName{13, 2}), none.tried[2]);  // once both kept ones failed
    const ArrivalRun r = arrival_run(run_tree(tree({{jump_after(0)}}).tree()));
    EXPECT_EQ((Names{{12, 0}, {13, 1}}), r.tried);
    EXPECT_EQ((NameSet{{13, 0}, {13, 2}}), r.dropped);  // though the other kept one was not beaten
}

TEST(BeatenArrivalTests, AnArrivalItsExactSolveRefusesBeatsNone) {
    const ArrivalTree t{{{jump_after(0)}, {jump_after(1)}}, {{12, 0}}};
    const ArrivalRun r = arrival_run(run_tree(t.tree()));
    EXPECT_EQ((Names{{12, 0}, {13, 0}}), r.resolved);
    EXPECT_EQ((Names{{13, 0}}), r.tried);
    EXPECT_TRUE(r.dropped.empty());
}

TEST(BeatenArrivalTests, AnArrivalTheHardJumpLatchRefusesBeatsNone) {
    // By the pad beside start the anchor is reached at tick 24, by one jump after 13 run ticks at 25.
    Object request = fields(arrival_scene());
    Array blocks = items(at(request, "blocks"));
    blocks.push_back(json(R"({"id": "pad", "boxes": [[2, 0, 2.7, 3, 1, 3.7]]})"));
    put(request, "blocks", array(std::move(blocks)));
    Scene base = prepare_scene(object(request));
    base.goal_face = kAnchor;
    const auto by_pad = [&](std::size_t runs) {
        std::vector<test::GeneratedMove> moves(runs, {false, "start"});
        moves.push_back({true, "pad", 12});
        moves.push_back({true, kAnchor, 12});
        return to_value(test::generated(base, moves));
    };
    const auto run_of = [&](std::vector<Arrival> arrivals) {
        return arrival_run(run_tree(ArrivalTree{std::move(arrivals), {}, object(request)}.tree()));
    };
    const auto tried = [&](const Value& later) {
        // At the anchor's side toward the pad, where the way by it can arrive without speed across.
        return run_of({{by_pad(0), 5.1, 0., "", 1.2}, {later, 5.1, 0., "", 1.2}});
    };
    // It could end where the later one does.
    const ArrivalRun both = tried(by_pad(1));
    EXPECT_EQ((Names{{24, 0}}), both.tried);
    EXPECT_EQ((NameSet{{25, 0}}), both.dropped);
    // The single jump latches, so the way by the pad is refused, and must not have dropped the jump.
    const Value single = to_value(test::generated(base, [] {
        std::vector<test::GeneratedMove> moves(13, {false, "start"});
        moves.push_back({true, kAnchor, 12});
        return moves;
    }()));
    const ArrivalRun latched = tried(single);
    EXPECT_EQ((Names{{25, 0}}), latched.tried);
    EXPECT_TRUE(latched.dropped.empty());
    // Nor does the refused one keep a sibling from another launch out: the single jump, held 0.35 behind it, comes back.
    const ArrivalRun held = run_of({{by_pad(1), 5.1, 0., "one", 1.2}, {sneaked(single, 1), 4.75, 0., "one", 1.2}});
    EXPECT_EQ((Names{{25, 1}}), held.tried);
    EXPECT_EQ(held.tried, held.resolved);  // the one by the pad was refused before its exact solve
    EXPECT_TRUE(held.dropped.empty());
}

TEST(BeatenArrivalTests, AnArrivalAboveTheAnchorIsComparedOnItsPretendFace) {
    // A jump down onto the floor that blips up over the anchor beside it, or onto the anchor that blips up past the
    // corner of the block on it. Both name the anchor, and the next frame starts from the pretend face over it, where
    // the one after a run tick stands too.
    REQUIRE_WORKER();
    struct Case {
        MovementCase kind;
        const char *blocks, *velocity;
    };
    for (const Case& c : {Case{MovementCase::blip_up, R"([{"id": "start", "boxes": [[-2, 1, -1, 1, 2, 1]]},
                                                          {"id": "floor", "boxes": [[-4, 0, -3, 7, 0.25, 3]]},
                                                          {"id": "goal", "boxes": [[3, 0.25, -2, 3.125, 0.375, 2]]},
                                                          {"id": "finish", "boxes": [[9, 0, 0, 10, 0.25, 1]]}])",
                               "[0.25, -0.0784000015258789, 0]"},
                          Case{MovementCase::corner_blip_up, R"([{"id": "start", "boxes": [[-2, 1, -1, 1, 2, 1]]},
                                                                 {"id": "goal", "boxes": [[-4, 0, -3, 7, 1, 3]]},
                                                                 {"id": "post", "boxes": [[3, 1, 0, 3.25, 1.125, 0.55]]},
                                                                 {"id": "finish", "boxes": [[9, 0, 0, 10, 1, 1]]}])",
                               "[0.25, -0.0784000015258789, 0.1]"}}) {
        SCOPED_TRACE(static_cast<int>(c.kind));
        Object request = fields(arrival_scene());
        put(request, "initial",
            object({{"position", json("[0.5, 2, 0.5]")}, {"velocity", json(c.velocity)}, {"yaw", integer_value(-90)}}));
        put(request, "blocks", json(c.blocks));
        put(request, "movementSearch", json(R"({"types": ["normal", "stepping"]})"));
        Scene base = prepare_scene(object(request));
        base.goal_face = kAnchor;
        InteractionGate gate(base);
        const Face& anchor = scene_geometry(base).face(kAnchor);
        const auto above = [&](std::size_t runs) {
            const Program before = test::generated(base, std::vector<test::GeneratedMove>(runs, {false, "start"}));
            GenerationContext context;
            context.program = std::make_shared<const Program>(before);
            context.state = boundary_state(before);
            context.cases = std::set<MovementCase>{c.kind};
            context.scene = std::make_shared<const GenerationScene>(base);
            context.any_start = true;
            context.launch = AnchorScene(base).launch_of(before);
            for (const MovementChoice& choice : generate_choices(MovementType::stepping, context))
                if (std::optional<Program> p = append_choice(before, choice); p && goal_arrival(*p, anchor)) {
                    p->terminal_support = kAnchor;
                    if (!gate.check_program(std::make_shared<const Program>(*p))) return *p;
                }
            throw std::out_of_range("no arrival above the anchor");
        };
        const Program first = above(0), later = above(1);
        ASSERT_LT(anchor.plane, first.profile.position.back());
        // The later one ends where the first one's own solve does.
        const SearchNotes notes =
            test::node_solve(base, first, {Axis::x, ObjectiveSense::maximize, std::nullopt}).evaluation.program.notes;
        const std::vector<double>&at = notes.decision_point.value(), &speed = notes.decision_velocity.value();
        const auto ending = [&](const Program& p) {
            return Arrival{to_value(p), at.at(0), speed.at(0), "", at.at(1), speed.at(1)};
        };
        const ArrivalTree t{{ending(first), ending(later)}, {}, object(request)};
        const ArrivalRun r = arrival_run(run_tree(t.tree()));
        EXPECT_EQ((Names{arrival_name(to_value(first))}), r.resolved);
        EXPECT_EQ((NameSet{arrival_name(to_value(later))}), r.dropped);
    }
}

TEST(BeatenArrivalTests, AStoppedRunDropsTheSameArrivals) {
    const ArrivalTree arrivals{{{jump_after(0)}, {jump_after(1)}, {jump_after(2), kOutOfReach}}, {}, arrival_scene(), true};
    const ArrivalRun whole = arrival_run(run_tree(arrivals.tree()));
    ASSERT_EQ((NameSet{{13, 0}}), whole.dropped);
    bool stopped = true;
    int stops = 0;
    for (; stopped; ++stops) {
        SCOPED_TRACE(stops);
        Tree t = arrivals.tree();
        t.cancel = std::make_shared<bool>(false);
        t.on_progress = [cancel = t.cancel, left = stops](const Value&) mutable {
            if (left-- == 0) *cancel = true;
        };
        const TreeRun first = run_tree(t);
        stopped = test::is(key(first.result, "termination"), "cancelled");
        const bool dropped = !arrival_run(first).dropped.empty();
        *t.cancel = false;
        t.on_progress = nullptr;
        const TreeRun rest = resume_tree(t, first);
        const ArrivalRun r = arrival_run(rest);
        EXPECT_EQ(whole.tried, r.tried);
        EXPECT_EQ(whole.dropped, r.dropped);
        // A dropped arrival's unfinished solve is not taken up again.
        if (dropped) EXPECT_EQ(0u, std::count_if(rest.legs.begin(), rest.legs.end(), [](const Leg& l) { return l.ticks == 13; }));
        ASSERT_LT(stops, 200);
    }
    EXPECT_GT(stops, 3);
}

// The equally timed finishes of each finish frame are the scored one and its frame_best_reached reserve; the first
// dispatched finish scores 0, the reserve -1; frameBestTick 20 is the shortest finish. The confirmed finish retires the
// reserve, so it no longer counts as pending below its node.
TEST(AnchorDFSTests, AConfirmedFinalFinishRetiresAnEquallyTimedReserve) {
    Tree t;
    t.relaxed = true;
    t.objective = first_finish_rule();
    t.final = [](const Value& p, const Value&, const Value& best) {
        return support_of(p) == kFinish && objective_of(best) == 0. ? physical(p, -2.) : best;
    };
    const TreeRun r = run_tree(t);
    ASSERT_TRUE(equally_timed_reserve(r));
    for (const Leg& l : r.frame_ends)
        EXPECT_FALSE(l.support == kFinish && t.objective(l.program, l.frame) == -1.);
    ASSERT_FALSE(is_null(key(r.result, "best")));
    EXPECT_EQ(-2., objective_of(key(r.result, "best")));
    const std::vector<Value> reserves = frame_best_reserves(r);
    EXPECT_FALSE(reserves.empty());
    const std::int64_t best_tick = min_ticks(legs_to(r.legs, kFinish));
    for (const Value& e : reserves) {
        EXPECT_TRUE(json_eq(integer_value(best_tick), key(key(e, "proof"), "frameBestTick")));
        EXPECT_FALSE(is_truthy(get_or_null(fields(e), "restored")));
        EXPECT_TRUE(is_truthy(get_or_null(fields(e), "retired")));
    }
}

// calls 3 (two arrivals and one finish) becomes the reference run's anchor dispatches plus one.
TEST(AnchorDFSTests, TheBudgetEndConfirmsTheBestScoredFinish) {
    Tree t;
    t.request = scene_f_held();
    t.relaxed = true;
    t.objective = first_finish_rule();
    t.final = [](const Value& p, const Value&, const Value& best) {
        return support_of(p) == kFinish ? physical(p, -2.) : best;
    };
    const TreeRun reference = run_tree(t);
    t.objective = first_finish_rule();
    t.calls = static_cast<std::int64_t>(legs_to(reference.legs, kAnchor).size()) + 1;
    const TreeRun r = run_tree(t);
    EXPECT_EQ("numerical_call_limit", as_text(key(r.result, "termination")));
    ASSERT_FALSE(is_null(key(r.result, "best")));
    EXPECT_EQ(-2., objective_of(key(r.result, "best")));
    const Value kind_list = frame_end_kinds(r);
    const Array& kinds = items(kind_list);
    ASSERT_FALSE(kinds.empty());
    EXPECT_TRUE(json_eq(json(R"(["frame_end_confirmed", 1])"), kinds.back()));
}

// The two finishes are the scored finish and its equally timed reserve; the frame-end sequence is
// checked from the first frame end on, later kinds all confirmed.
TEST(AnchorDFSTests, ARejectedFinishFallsBackToTheFramesNextOne) {
    Tree t;
    t.request = scene_f_held();
    t.relaxed = true;
    t.objective = first_finish_rule();
    t.final = [](const Value& p, const Value&, const Value& best) {
        if (support_of(p) != kFinish) return best;
        return objective_of(best) == -1. ? physical(p, -1.5) : kNull;
    };
    const TreeRun r = run_tree(t);
    ASSERT_TRUE(equally_timed_reserve(r));
    const Value kind_list = frame_end_kinds(r);
    const Array& kinds = items(kind_list);
    ASSERT_GE(kinds.size(), 3u);
    EXPECT_TRUE(json_eq(json(R"(["frame_end_confirmed", 0])"), kinds[0]));
    EXPECT_TRUE(json_eq(json(R"(["frame_end_rejected", 1])"), kinds[1]));
    EXPECT_TRUE(json_eq(json(R"(["frame_end_confirmed", 1])"), kinds[2]));
    for (std::size_t i = 3; i < kinds.size(); ++i) EXPECT_EQ("frame_end_confirmed", as_text(items(kinds[i])[0]));
    ASSERT_FALSE(is_null(key(r.result, "best")));
    EXPECT_EQ(-1.5, objective_of(key(r.result, "best")));
    EXPECT_EQ(1, r.counts("frameEndRejections"));
    Array restored;
    for (const Value& tr : r.transitions("restore_run")) restored.push_back(key(tr, "recovery"));
    EXPECT_TRUE(json_eq(json(R"([{"reason": "frame_best_failed"}])"), array(restored)));
}

// frameEndRejections == 2 becomes the number of finish frame ends (the scored finish and its reserve, at least two).
TEST(AnchorDFSTests, WhenEveryFrameEndSolveFailsNoRouteIsPublished) {
    Tree t;
    t.relaxed = true;
    t.objective = first_finish_rule();
    t.final = [](const Value& p, const Value&, const Value& best) { return support_of(p) != kFinish ? best : kNull; };
    const TreeRun r = run_tree(t);
    EXPECT_TRUE(is_null(key(r.result, "best")));
    EXPECT_EQ("unknown", as_text(key(r.result, "status")));
    EXPECT_TRUE(is_null(key(r.dfs(), "best")));
    const std::int64_t finishes = static_cast<std::int64_t>(legs_to(r.frame_ends, kFinish).size());
    EXPECT_GE(finishes, 2);
    EXPECT_EQ(finishes, r.counts("frameEndRejections"));
}

// calls == [mid, goal, goal, mid] becomes: the frame-end log starts [A, G, G] with both G entries the same candidate,
// and every other candidate appears once.
TEST(AnchorDFSTests, ResumeRepeatsAnInterruptedFrameEndSolveAndReusesAConfirmedOne) {
    auto log = std::make_shared<std::vector<std::pair<std::string, std::string>>>();
    Tree t;
    t.relaxed = true;
    t.final = [log, cancel = t.cancel](const Value& p, const Value&, const Value&) -> Value {
        log->emplace_back(support_of(p), program_key(program_from_value(p)));
        const auto finishes = std::count_if(log->begin(), log->end(), [](const auto& e) { return e.first == kFinish; });
        if (support_of(p) == kFinish && finishes == 1) {
            *cancel = true;
            return kNull;
        }
        return physical(p, -.5);
    };
    const TreeRun cancelled = run_tree(t);
    EXPECT_EQ("cancelled", as_text(key(cancelled.result, "status")));
    EXPECT_TRUE(is_null(key(cancelled.result, "best")));
    *t.cancel = false;
    const TreeRun resumed = resume_tree(t, cancelled);
    ASSERT_GE(log->size(), 3u);
    EXPECT_EQ(kAnchor, (*log)[0].first);
    EXPECT_EQ(kFinish, (*log)[1].first);
    EXPECT_EQ(kFinish, (*log)[2].first);
    EXPECT_EQ((*log)[1].second, (*log)[2].second);
    for (std::size_t i = 3; i < log->size(); ++i)
        EXPECT_EQ(1, std::count_if(log->begin(), log->end(), [&](const auto& e) { return e.second == (*log)[i].second; }));
    ASSERT_FALSE(is_null(key(resumed.result, "best")));
    EXPECT_EQ(-.5, objective_of(key(resumed.result, "best")));
    const std::size_t calls = log->size();
    const TreeRun again = resume_tree(t, resumed);
    EXPECT_EQ(calls, log->size());
    ASSERT_FALSE(is_null(key(again.result, "best")));
    EXPECT_TRUE(json_eq(key(key(resumed.result, "best"), "candidate"), key(key(again.result, "best"), "candidate")));
}

// Frame 0 of `r` and the candidates it chose, in order.
std::pair<Value, Array> frame_zero_choices(const TreeRun& r) {
    const Value dfs = r.dfs();
    Value frame = kNull;
    for (const char* group : {"frames", "stack"})
        for (const Value& f : items(key(dfs, group)))
            if (is_null(frame) && as_int(key(f, "index")) == 0) frame = f;
    if (is_null(frame)) throw std::out_of_range("no frame 0");
    Array chosen;
    for (const Value& tr : items(key(dfs, "transitions")))
        if (as_text(key(tr, "kind")) == "choose" && json_equal(key(tr, "frame"), key(frame, "id")))
            chosen.push_back(key(tr, "candidate"));
    return {frame, chosen};
}

// The variantOf of `frame`'s record `id`: the record it was queued beside, null for an original.
Value variant_of(const Value& frame, const Value& id) {
    for (const Value& record : items(key(frame, "records")))
        if (json_equal(key(record, "id"), id)) return get_or_null(fields(record), "variantOf");
    throw std::out_of_range("no record " + as_text(id));
}

// A leg's other top points are queued beside it as records: the frame chooses each once the original's subtree is
// done, though that subtree succeeded.
TEST(AnchorDFSTests, AnAnchorLegQueuesItsOtherTopPointsAndTheFrameChoosesEach) {
    Recovery rule;
    rule.reject_first = false;
    rule.fallbacks = true;
    const TreeRun r = run_tree(recovery_tree(rule));
    const auto [frame, chosen] = frame_zero_choices(r);
    ASSERT_EQ(3u, chosen.size());
    // Which of the three is best is not the point: find the original, and compare its alternatives as sets.
    Value original = kNull;
    Array alternatives;
    for (const Value& c : chosen) {
        if (is_null(variant_of(frame, c))) original = c;
        else alternatives.push_back(c);
    }
    ASSERT_FALSE(is_null(original));
    for (const Value& c : alternatives) EXPECT_TRUE(json_eq(original, variant_of(frame, c)));
    // The alternatives queued beside the chosen original; the frame's other anchor arrivals (after hops on start, which
    // fit) queue their own.
    Array queued;
    for (const Value& tr : r.transitions("queued_alternative"))
        if (json_equal(variant_of(frame, key(tr, "candidate")), original)) queued.push_back(key(tr, "candidate"));
    const auto sorted = [](Array values) {
        std::sort(values.begin(), values.end(),
                  [](const Value& a, const Value& b) { return as_text(a) < as_text(b); });
        return array(std::move(values));
    };
    EXPECT_EQ(2u, queued.size());
    EXPECT_TRUE(json_eq(sorted(std::move(alternatives)), sorted(std::move(queued))));
    std::set<std::int64_t> finish_frames;
    for (const Leg& l : legs_to(r.legs, kFinish)) finish_frames.insert(l.frame);
    EXPECT_EQ(3u, finish_frames.size());
}

// A failed finish takes the leg's queued alternatives (one tick longer under their row) before any slower run.
TEST(AnchorDFSTests, AFailedFinishTakesTheLegsQueuedAlternativesBeforeSlowerRuns) {
    RecoveryRun rule;
    rule.fallbacks = true;
    auto calls = std::make_shared<Calls>();
    const TreeRun r = run_tree(recovery_source_tree(rule, calls));
    // The arrivals, then a finish from the first one and from each of its alternatives, in any order. The slower
    // arrivals' own finishes come after those.
    Array finishes = items(call_list(*calls));
    ASSERT_GE(finishes.size(), 8u);
    EXPECT_TRUE(json_eq(json(R"([["goal", 12], ["goal", 13], ["goal", 14]])"),
                        array(Array(finishes.begin(), finishes.begin() + 3))));
    std::sort(finishes.begin() + 3, finishes.begin() + 6,
              [](const Value& a, const Value& b) { return as_int(items(a)[1]) < as_int(items(b)[1]); });
    EXPECT_TRUE(json_eq(json(R"([["finish", 30], ["finish", 31], ["finish", 31]])"),
                        array(Array(finishes.begin() + 3, finishes.begin() + 6))));
    EXPECT_EQ(6u, r.transitions("queued_alternative").size());
    EXPECT_TRUE(json_eq(integer_value(30), key(key(key(r.result, "best"), "plan"), "ticks")));
}

// The setup arrival joins frame 0's saved queue (with_injected); every finish without the alternatives' row fails, so
// the first leg chosen fails and its queued alternatives still run. Best ticks are the accepted finish's duration
// instead of 51.
TEST(AnchorDFSTests, ALegsQueuedAlternativesRunAfterItsFinishFails) {
    Recovery rule;
    rule.fallbacks = true;
    rule.reject_all = true;
    const auto [stopped, r] = with_injected(recovery_tree(rule), setup_arrival(prepare_scene(scene_f())));
    const auto [frame, chosen] = frame_zero_choices(r);
    ASSERT_FALSE(chosen.empty());
    Value original = kNull;
    for (const Value& c : chosen)
        if (is_null(original)) original = variant_of(frame, c);
    ASSERT_FALSE(is_null(original));
    EXPECT_TRUE(std::any_of(chosen.begin(), chosen.end(), [&](const Value& c) { return json_equal(c, original); }));
    std::int64_t alternatives = 0;
    for (const Value& c : chosen) alternatives += json_equal(variant_of(frame, c), original);
    EXPECT_EQ(2, alternatives);
    ASSERT_FALSE(is_null(key(r.result, "best")));
    const std::vector<Leg> accepted = legs_to(concat(stopped.legs, r.legs), kFinish);
    ASSERT_FALSE(accepted.empty());
    EXPECT_EQ(accepted.back().ticks, as_int(key(key(key(r.result, "best"), "plan"), "ticks")));
}

// ---- side outcomes in node solves

// A faked program source (SolveCaseOptions::frame_source), handed the frame's real node evaluator.
TEST(SideOutcomeNodeSolveTests, TheForwardSlabBoostRowIsSlackAfterThreeRunTicksAndTightAfterSix) {
    REQUIRE_WORKER();
    // corridor-diagonal's measured state: on the start block's X- edge, moving -X+Z, before the target's Z- side.
    const Value raw = test::fixture("movement/side-variants/corridor-diagonal.json");
    const Value solved = key(key(raw, "sideVariant"), "solved");
    Object request = fields(key(raw, "request"));
    put(request, "initial",
        object(with(with(fields(at(request, "initial")), "position", key(solved, "position")), "velocity", key(solved, "velocity"))));
    const Scene s = prepare_scene(object(std::move(request)));
    const auto generation_scene = std::make_shared<const GenerationScene>(s);
    const auto context = [&generation_scene](const Program& p,
                                             const std::optional<std::vector<double>>& decision_point) {
        GenerationContext c;
        c.program = std::make_shared<const Program>(p);
        c.state = boundary_state(p);
        c.scene = generation_scene;
        c.any_start = true;
        c.launch = AnchorScene(generation_scene->scene).launch_of(p);
        c.decision_point = decision_point;
        return c;
    };
    // k same-face run ticks, then the slab boost entering the target's Z- side, as the frontier queues it.
    const auto forward = [&context](const Value& root_value, int k) {
        const Program root = program_from_value(root_value);
        Program p = root;
        for (int i = 0; i < k; ++i) {
            std::vector<Program> next;
            for (const MovementChoice& c : generate_choices(MovementType::normal, context(p, std::nullopt))) {
                if (c.profile.duration != 1 || std::any_of(c.profile.jump.begin(), c.profile.jump.end(), [](bool j) { return j; }))
                    continue;
                auto q = append_choice(p, c);
                if (q && q->terminal_support == std::optional<std::string>("start")) next.push_back(std::move(*q));
            }
            if (next.size() != 1) throw std::runtime_error("" + std::to_string(next.size()) + " run ticks");
            p = std::move(next[0]);
        }
        std::vector<MovementChoice> boosts;
        for (const MovementChoice& c : generate_choices(MovementType::stepping, context(p, root.notes.decision_point)))
            if (!c.profile.case_events.empty() &&
                c.profile.case_events.back().movement_case == MovementCase::slab_boost &&
                c.side_variant && c.side_variant->forward)
                boosts.push_back(c);
        if (boosts.size() != 1) throw std::runtime_error("" + std::to_string(boosts.size()) + " forward slab boosts");
        const auto appended = append_choice(p, boosts[0]);
        if (!appended) throw std::runtime_error("the forward slab boost does not append");
        Object child = fields(to_value(*appended));
        for (const char* f : {"decisionPoint", "decisionVelocity", "decisionPointTick"})
            if (const Value* v = get(fields(root_value), f)) put(child, f, *v);
        SideVariant tag = *boosts[0].side_variant;
        tag.crossings.at(0).row.t1 = p.profile.duration;
        put(child, "decisionNode", text("forward:" + std::to_string(k)));
        put(child, "decisionParent", get_or_null(fields(root_value), "decisionNode"));
        put(child, "decisionDepth", integer_value(1));
        put(child, "lastSolvedDepth", integer_value(0));
        put(child, "needsNodeSolve", boolean(true));
        put(child, "sideVariant", codec::encode(tag));
        return object(std::move(child));
    };
    std::map<int, Value> found;
    SolveCaseOptions options;
    options.worker = worker();
    options.seconds = 60;
    options.frame_source = [&](const Scene&, const std::vector<Program>& parents, Generation& generation,
                               const DfsHooks::NodeEvaluator& evaluate_node) {
        if (found.empty())
            for (int k : {3, 6}) {
                Program program = program_from_value(forward(to_value(parents.at(0)), k));
                OrderedMap<NodeEntry> nodes;
                const NodeEvaluation result = evaluate_node(program, nodes);
                found[k] = array({codec::encode(result.status),
                                  result.side_outcome ? codec::encode(*result.side_outcome) : kNull});
            }
        return cursor_source(generation, {});
    };
    solve_case(object({{"request", to_value(s)}, {"anchorSearch", json(R"({"anchors": []})")}}), options);
    // The row is clear after 3 run ticks and binds after 6 (after 5 it is 0.033 clear: the node objective aims from
    // the slab boost's higher top, which it visits, toward the goal).
    ASSERT_EQ(2u, found.size());
    EXPECT_TRUE(json_eq(json(R"(["feasible", "slack"])"), found.at(3)));
    EXPECT_TRUE(json_eq(json(R"(["feasible", "tight"])"), found.at(6)));
}


// ---- the event search driving the DFS

// Every dispatch is an index-0 mid arrival of the real frontier, the choose transition's arrival among them, within
// 100 solver calls.
TEST(EventSearchTests, DeclaredAnchorGoalsSharePrefixAndPublishActualChildAtomically) {
    Tree t;
    t.request = json(R"({"version": 1, "sceneModel": "collision_boxes", "maxWallHits": 0,
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": 0},
        "startBlock": "start", "goalBlock": "goal", "geometryBounds": [-5, -5, -5, 10, 10, 5], "blocks": [
        {"id": "start", "boxes": [[0, 0, 0, 1, 1, 1]]}, {"id": "mid", "boxes": [[2, 0, 0, 3, 2, 1]]},
        {"id": "goal", "boxes": [[4, 0, 0, 5, 3, 1]]}], "movementSearch": {"types": ["normal"]}})");
    t.anchor_search = json(R"({"anchors": ["mid"]})");
    t.motion = test::motion(json(R"({"movementAfterSupportCheck": 0.5})"));
    t.seconds = 2;
    t.calls = 100;
    t.evaluate = [](std::int64_t frame, const Value& p, const Value& options, bool node, SearchWork& work,
                    TreeRun& out) -> Value {
        const std::int64_t n = duration_of(p);
        if (node || is_null(get_or_null(fields(options), "finalRoute"))) {
            work.before_solve();
            (node ? out.nodes : out.legs).push_back(Leg{support_of(p), n, node ? kNull : options, p, frame});
        }
        Object plan{{"ticks", integer_value(n)}, {"walls", array({})}};
        const Value best = object({{"candidate", object({{"yaw", filled_value(real(0.), n)},
                                                         {"positions", filled_value(json("[0.5, 0.0]"), n + 1)},
                                                         {"velocity", filled_value(json("[0.0, 0.0]"), n + 1)},
                                                         {"objective", real(0.)}})},
                                   {"plan", object(std::move(plan))},
                                   {"route", json(R"({"objective": {"axis": "X", "sense": "MAX"}, "constraints": []})")}});
        return object({{"status", text("feasible")}, {"termination", text("search_exhausted")}, {"best", best},
                       {"work", json(R"({"solverCalls": 1})")}});
    };
    auto published = std::make_shared<std::vector<std::string>>();
    t.on_progress = [published, cancel = t.cancel](const Value& state) {
        Value chosen = kNull;
        for (const Value& tr : items(key(state, "transitions")))
            if (as_text(key(tr, "kind")) == "choose" && as_int(key(tr, "depth")) == 0) chosen = tr;
        if (is_null(chosen)) return;
        for (const auto& [_, d] : fields(key(state, "discovery"))) {
            const Value& parent = key(d, "parent");
            if (!is_null(parent) && json_equal(key(parent, "candidate"), key(chosen, "candidate"))) {
                published->push_back(as_text(key(d, "owner")));
                *cancel = true;
                return;
            }
        }
        throw std::out_of_range("no discovery entry for the chosen arrival");
    };
    const TreeRun r = run_tree(t);
    ASSERT_FALSE(r.legs.empty());
    for (const Leg& l : r.legs) {
        EXPECT_EQ("mid", l.support);
        EXPECT_EQ(0, l.frame);
    }
    for (const Value& tr : r.transitions("dispatch")) EXPECT_NE(1, as_int(key(tr, "depth")));
    ASSERT_FALSE(published->empty());
    const Value& dfs = r.dfs();
    EXPECT_TRUE(json_eq(integer_value(8), key(dfs, "version")));
    const Value child_owner = key(key(dfs, "discovery"), published->front());
    EXPECT_TRUE(json_eq(integer_value(1), key(child_owner, "index")));
    const std::vector<Value> chosen = r.transitions("choose");
    ASSERT_FALSE(chosen.empty());
    EXPECT_TRUE(json_eq(key(chosen.front(), "arrival"), key(key(items(key(child_owner, "parents")).at(0), "profile"), "duration")));
    Value root = kNull;
    for (const auto& [_, d] : fields(key(dfs, "discovery")))
        if (is_null(root) && is_null(key(d, "parent"))) root = d;
    ASSERT_FALSE(is_null(root));
    std::size_t mid = 0;
    for (const char* group : {"stack", "goalQueue"})
        for (const Value& f : items(key(dfs, group)))
            mid += json_equal(key(f, "owner"), key(root, "owner")) && as_text(key(key(f, "goal"), "face")) == "mid";
    EXPECT_EQ(1u, mid);
    EXPECT_NO_THROW(dumps(dfs, false, false));
}

}  // namespace
}  // namespace pkc
