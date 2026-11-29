// search/dfs.evaluate_node and search/dfs_search.DfsSearch: tests/unit/search/test_anchor_dfs.py's AnchorDFSTests and
// SideOutcomeNodeSolveTests.
// The Python tests ran search_goals on a faked movement generator and a patched evaluate_program. Here the decision
// checks call evaluate_node directly, and the DFS tests run the real DfsSearch, Frontier and gate on a small physical
// scene, with only the solves stubbed (DfsHooks::evaluate and ::solve_route). The tests whose precondition no real scene
// gives keep the Python's faked generator as DfsHooks::frame_source in place of the Frontier.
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
#include "pkc/spatial/event_routes.hpp"
#include "pkc/work.hpp"
#include "search/application_internal.hpp"
#include "support/movement.hpp"
#include "support/numerics.hpp"
#include "support/search.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

// tests/support/anchor_policy.scene()'s request.
Value anchor_policy_request() {
    return json(R"({"version": 1, "sceneModel": "collision_boxes", "maxWallHits": 0,
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": 0},
        "geometryBounds": [-5, -5, -5, 12, 10, 10], "startBlock": "start", "goalBlock": "goal",
        "blocks": [{"id": "start", "boxes": [[0, 0, 0, 1, 1, 1]]}, {"id": "mid", "boxes": [[4, 0, 0, 5, 2, 1]]},
                   {"id": "optional", "boxes": [[6, 0, 0, 7, 2, 1]]}, {"id": "goal", "boxes": [[0, 0, 2, 1, 3, 3]]}],
        "objective": {"axis": "Z", "sense": "MAX"}, "movementSearch": {"types": ["normal"], "maxInputs": 60}})");
}

// tests/support/anchor_policy.scene().
Value scene() { return prepare_scene(anchor_policy_request()); }

Value filled(const Value& item, std::int64_t n) { return array(Array(static_cast<std::size_t>(n), item)); }

Value solid_of(const Value& s, const std::string& block) {
    for (const Value& b : items(key(s, "blocks")))
        if (as_text(key(b, "id")) == block)
            return items(key(key(s, "collisionScene"), "solids")).at(static_cast<std::size_t>(as_int(key(b, "solidIndex"))));
    throw std::out_of_range("StopIteration: no block " + block);
}

// tests/support/anchor_policy.history(s, []): the empty program on the start block.
Value empty_history(const Value& s) {
    Object p = fields(empty_program(key(s, "initial"), 0.));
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
    put(p, "terminalSupport", key(s, "startBlock"));
    return object(p);
}

// test_anchor_dfs.extend(s, parent, target, n, extra).
Value extend(const Value& s, const Value& parent, const std::string& target, std::int64_t n, bool extra = false) {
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
    put(p, "profile", object(profile));
    put(p, "terminalSupport", text(target));
    const Value* depth = get(fields(parent), "decisionDepth");
    put(p, "decisionDepth", integer_value((depth ? as_int(*depth) : 0) + 1));
    return object(p);
}

// ---- H-D: test_anchor_dfs.run_tree / run_recovery_tree on the real DfsSearch, Frontier and gate. The patched
// evaluate_program is DfsHooks::evaluate (legs and frame ends) and ::solve_route (decision checks), reached through a
// gate preparation with a hit event; the real frontier's arrivals replace the faked generator's programs unless
// Tree::frame_source keeps them.

using test::flat_request;

// Scene F: run_recovery_tree's scene (flat_scene plus the finish block), with maxInputs 40 for its two-jump finishes.
Value scene_f(const Value& finish_box = json("[8, 0, 0, 9, 1, 1]")) {
    Object request = flat_request();
    Array blocks = items(at(request, "blocks"));
    blocks.push_back(object({{"id", text("finish")}, {"boxes", array({finish_box})}}));
    put(request, "blocks", array(std::move(blocks)));
    put(request, "goalBlock", text("finish"));
    put(request, "maxTotalRunTicks", integer_value(60));
    put(request, "maxRunTicksPerJump", integer_value(60));
    put(request, "movementSearch", object(with(fields(at(request, "movementSearch")), "maxInputs", integer_value(40))));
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

constexpr const char* kAnchor = "goal";   // A: the declared anchor block (Python run_tree's mid)
constexpr const char* kFinish = "finish";  // G: the task block (Python run_tree's goal)

std::int64_t duration_of(const Value& program) { return as_int(key(key(program, "profile"), "duration")); }

std::int64_t sneaks(const Value& program) {
    std::int64_t n = 0;
    for (const Value& s : items(key(key(program, "profile"), "sneak"))) n += py_truthy(s);
    return n;
}

std::string support_of(const Value& program) {
    const Value& s = get_or_null(fields(program), "terminalSupport");
    return is_null(s) ? "" : as_text(s);
}

Value round_trip(const Value& v) { return json(dumps(v, false, false)); }  // json.loads(json.dumps(v))

Value set_key(const Value& base, std::string_view name, Value value) { return object(with(fields(base), name, std::move(value))); }

struct Leg {  // one logged evaluate_program call
    std::string support;
    std::int64_t ticks;
    Value options, program;
    std::int64_t frame;
    Value policy() const { return is_null(options) ? json(R"({"purpose": "node"})") : key(options, "policy"); }
    std::string candidate() const { return candidate_key(program); }
};

struct TreeRun;

struct Tree {
    Value request = scene_f();
    Value anchor_search = json(R"({"anchors": ["goal"], "observability": true, "solveEveryDecisionLevels": 1})");
    std::int64_t calls = 20;
    double seconds = 30;
    bool minimum_run_pruning = false;
    Value motion = json("{}");
    std::int64_t requests_per_evaluation = 1;
    std::shared_ptr<double> clock;  // patch('time.monotonic'); null: the real clock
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
    std::function<Value(const Value& saved)> transfer;  // in place of the public transfer_bounds
    // patch('parkour_solver.search.dfs.iter_movement_programs'): the faked generator in place of the real frontier
    std::function<DfsHooks::ProgramSource(const Value& target_scene, const std::vector<Value>& parents,
                                          Generation& generation, const DfsHooks::NodeEvaluator& evaluate_node)>
        frame_source;
};

struct TreeRun {
    Value result;
    std::shared_ptr<SearchWork> work;
    std::vector<Leg> legs, nodes, frame_ends;
    std::string task_block;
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

// The faked evaluate_program's best for program `p` (test_anchor_dfs.py:68-89): the witness point, plus the hook's walls,
// events, alternatives and positions. `repair` gets the hook's repairState.
Value stub_best(const Value& p, double objective, const std::function<Value(std::int64_t)>& hook, bool node,
                bool relaxed_model, Value* repair) {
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
    // A native decision check reads the plan's events (dfs.cpp:267); the Python stub's node answers always had them.
    if (node && !hook)
        put(plan, "events", array({object({{"jump", integer_value(0)}, {"landed", integer_value(0)},
                                           {"landing", integer_value(n)}, {"runTicks", integer_value(0)}})}));
    Object alternatives;
    if (hook) {
        const Value extra = hook(n);
        put(plan, "walls", key(extra, "walls"));
        put(plan, "events", key(extra, "events"));
        for (const auto& [k, v] : fields(extra)) {
            if (k.rfind("alternative", 0) == 0) alternatives.emplace_back(k, v);
            if (k == "positions") put(candidate, "positions", v);
            if (k == "repairState" && repair) *repair = v;
        }
    }
    Object best{{"candidate", object(std::move(candidate))}, {"plan", object(std::move(plan))}, {"allocation", json("[0]")},
                {"cost", integer_value(0)},
                {"route", json(R"({"source": "relaxed", "objective": {"axis": "X", "sense": "MAX"}})")}};
    for (const auto& [k, v] : alternatives) put(best, k, v);
    return object(std::move(best));
}

Value stub_answer(const Value& best, std::int64_t n, std::int64_t requests, const Value& repair) {
    Object result{{"status", text("feasible")}, {"termination", text("done")}, {"best", best},
                  {"work", object({{"solverCalls", integer_value(requests)}})}, {"fullSceneValidated", boolean(true)},
                  {"nodeFeasibility", object({{"status", text("feasible")}, {"model", text(std::to_string(n))}})}};
    if (!is_null(repair)) put(result, "repairState", repair);
    return object(std::move(result));
}

// The session search_event_routes builds for one scene (application.cpp:877-962): the scene with its filtered movement
// types, the route domain and graph, and the guide plan with its encounter groups.
struct Session {
    Value scene, data, graph, policy, guide_plan;
};

Session session_of(const Value& request, const Value& anchor_search, double seconds) {
    Session s;
    Value scene = prepare_scene(request);
    const Value task = goal_spec(scene, kNull);
    s.policy = anchor_settings(anchor_search, scene);
    Object cfg = fields(movement_settings(scene));
    Array types;
    for (const Value& type : items(at(cfg, "types")))
        if (as_text(type) == "normal" || as_text(type) == "ceiling" || as_text(type) == "stepping") types.push_back(type);
    put(cfg, "types", array(std::move(types)));
    s.scene = object(with(fields(scene), "movementSearch", object(std::move(cfg))));
    s.data = build_route_domain(s.scene, task, seconds, 20000, kMovementTypes);
    s.graph = build_event_graph(s.data);
    Object guides = fields(build_guides(s.data, s.policy));
    const Value& domain_scene = key(s.data, "scene");
    InteractionGate tables(domain_scene);
    std::vector<std::string> names;
    for (const Value& n : items(at(guides, "anchors"))) names.push_back(as_text(n));
    put(guides, "groups", encounter_groups(domain_scene, names, tables, AnchorScene(domain_scene)));
    s.guide_plan = object(std::move(guides));
    return s;
}

TreeRun run_tree(const Tree& t, const Value& resume = kNull) {
    TreeRun out;
    const Session session = session_of(t.request, t.anchor_search, t.seconds);
    const Value& scene = session.scene;
    const Value settings = semantic_settings(session.policy);
    auto anchors = std::make_shared<AnchorScene>(scene);
    auto adapter = std::make_shared<AnchorAdapter>(session.data, session.graph, session.policy, session.guide_plan,
                                                   settings, anchors);
    auto gate = std::make_shared<InteractionGate>(scene);
    out.task_block = as_text(key(key(session.data, "task"), "block"));

    // search_goals' fresh state (application.cpp:682-706), or the saved one with the next session.
    Object seed = fields(empty_program(key(scene, "initial"), 0.));
    put(seed, "terminalSupport", key(scene, "startBlock"));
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
    setdefault(state, "goalQueue", array({}));
    setdefault(state, "goalOwners", object({}));
    setdefault(state, "discovery", object({}));
    setdefault(state, "hardLatches", object({}));
    setdefault(state, "latchRevision", integer_value(0));
    setdefault(state, "nodeResults", object({}));
    const Value observability = key(session.policy, "observability");
    setdefault(state, "observations", object({{"enabled", observability}, {"decisions", object({})}}));
    put(state, "observations", object(with(fields(at(state, "observations")), "enabled", observability)));
    put(state, "session", integer_value(as_int(at(state, "session")) + 1));
    setdefault(state, "timeBoundExclusions", array({}));
    setdefault(state, "minimumRunExclusions", array({}));
    const std::int64_t prior_calls = as_int(at(state, "cumulativeCalls")), initial_expanded = as_int(at(state, "expanded"));

    std::shared_ptr<double> clock = t.clock;
    const auto now = [clock] { return clock ? *clock : seconds_now(); };
    const double started = now();
    // A driven clock is the DFS deadline's only clock: the real SearchWork reads the real one.
    auto work = std::make_shared<SearchWork>(t.calls, clock ? std::nullopt : std::optional<double>(started + t.seconds));
    out.work = work;
    const auto stub = [&t, &out, work, clock](std::int64_t frame, const Value& p, const Value& options, bool node) -> Value {
        if (t.evaluate) return t.evaluate(frame, p, options, node, *work, out);
        const std::int64_t n = duration_of(p);
        const double objective = t.objective ? t.objective(p, frame) : -static_cast<double>(sneaks(p));
        const bool frame_end = !node && !is_null(get_or_null(fields(options), "finalRoute"));
        if (frame_end) {
            const Value best = stub_best(p, objective, node ? t.node_best : t.leg_best, node, false, nullptr);
            work->count("workerLaunches");
            out.frame_ends.push_back(Leg{support_of(p), n, options, p, frame});
            const Value physical = t.final ? t.final(p, options, best) : best;
            return object({{"status", text(is_null(physical) ? "unknown" : "feasible")}, {"termination", text("done")},
                           {"best", physical}, {"work", json(R"({"workerLaunches": 1})")},
                           {"fullSceneValidated", boolean(!is_null(physical))}});
        }
        for (std::int64_t i = 0; i < t.requests_per_evaluation; ++i) {
            work->before_solve();
            if (clock) *clock += t.advance;
        }
        (node ? out.nodes : out.legs).push_back(Leg{support_of(p), n, node ? kNull : options, p, frame});
        Value repair;
        const Value best = stub_best(p, objective, node ? t.node_best : t.leg_best, node,
                                     t.relaxed && support_of(p) == out.task_block, &repair);
        return stub_answer(best, n, t.requests_per_evaluation, repair);
    };
    const Value prepared = json(R"({"route": {"hitEvents": [{}]}})");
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
    h.accepted = [work](const Value&) { work->accepted(); };
    h.termination = [work] { return work->termination ? text(*work->termination) : kNull; };
    h.prepare_leg = [prepared](const Value&, const Value&) { return prepared; };
    h.prepare = [prepared](const Value&) { return prepared; };
    h.evaluate = [stub](std::int64_t frame, const Value&, const Value&, const Value& p, const Value& options) {
        return stub(frame, p, options, false);
    };
    h.solve_route = [stub](std::int64_t frame, const Value&, const Value&, const Value& p,
                           const std::function<void(const Value&)>&) { return stub(frame, p, kNull, true); };
    h.transfer_bounds = [&t, scene, guide_plan = session.guide_plan](const Value& saved) {
        return t.transfer ? t.transfer(saved) : transfer_bounds(scene, guide_plan, t.motion, saved);
    };
    h.frame_source = t.frame_source;
    // DfsOptions as search_goals sets them (application.cpp:745-766), with find_checkpoint_route's defaults.
    DfsOptions o;
    o.scene = scene;
    o.cfg = key(scene, "movementSearch");
    o.motion = t.motion;
    o.guide_plan = session.guide_plan;
    o.anchor_policy = session.policy;
    o.policy_settings = settings;
    o.domain_id = key(session.data, "domainId");
    for (const Value& r : items(at(state, "initialRoots"))) o.roots.push_back(r);
    o.task_block = out.task_block;
    o.initial_jump_inputs = kNull;
    for (const char* name : {"maxJumps", "maxTotalRunTicks", "maxRunTicksPerJump"})
        if (const Value* cap = get(fields(t.request), name)) o.caps.emplace_back(name, *cap);
    o.caps.emplace_back("initialJumpInputs", kNull);
    o.minimum_run_pruning = t.minimum_run_pruning;
    o.started = started;
    o.deadline = started + t.seconds;
    o.candidate_seconds = 1;
    o.score_seconds = t.seconds;
    o.batch_size = 24;
    o.numerical_backend = "relaxed_pipeline";
    o.prior_calls = prior_calls;
    o.initial_expanded = initial_expanded;
    o.comparison_policy = 1;
    DfsSearch search(dfs_state_from_value(object(std::move(state))), std::move(o), std::move(h), gate, anchors, adapter);
    const std::string termination = search.run();
    const Value dfs = search.state();
    const Value& best = key(dfs, "best");
    std::int64_t restorations = 0;
    for (const Value& r : items(key(dfs, "minimumRunExclusions"))) restorations += py_truthy(get_or_null(fields(r), "restored"));
    const std::string status = !is_null(best)                ? "feasible"
                               : termination == "cancelled" ? "cancelled"
                               : termination == "error"     ? "error"
                                                            : "unknown";
    out.result = object(
        {{"status", text(status)},
         {"termination", text(termination)},
         {"best", best},
         {"searchState", object({{"dfs", dfs}})},
         {"adapter", object({{"guidePlan", session.guide_plan}})},
         {"anchorSearch",
          object({{"runDeferrals", integer_value(static_cast<std::int64_t>(items(key(dfs, "minimumRunExclusions")).size()))},
                  {"runRestorations", integer_value(restorations)}})}});
    return out;
}

TreeRun resume_tree(const Tree& t, const TreeRun& previous) { return run_tree(t, round_trip(previous.dfs())); }

// The logged calls as [support, ticks, candidate key] rows, for comparing dispatch orders.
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

std::int64_t min_ticks(const std::vector<Leg>& legs) {  // min() of the logged durations, raising on none
    if (legs.empty()) throw std::out_of_range("ValueError: min() arg is an empty sequence");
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

double objective_of(const Value& best) { return num(key(key(best, "candidate"), "objective")).value; }

// test_anchor_dfs.physical(p, objective).
Value physical(const Value& p, double objective) {
    const std::int64_t n = duration_of(p);
    return object({{"candidate", object({{"yaw", filled_value(real(1.), n)},
                                         {"positions", filled_value(json("[0.5, 0.6]"), n + 1)},
                                         {"velocity", filled_value(json("[0.0, 0.0]"), n + 1)},
                                         {"objective", real(objective)}})},
                   {"plan", object({{"ticks", integer_value(n)}, {"walls", array({})}})},
                   {"allocation", json("[0]")},
                   {"cost", integer_value(0)}});
}

// test_anchor_dfs.frame_ends(result): the (kind, depth) of every frame-end transition.
Value frame_end_kinds(const TreeRun& r) {
    Array out;
    for (const Value& t : items(key(r.dfs(), "transitions")))
        if (as_text(key(t, "kind")).rfind("frame_end", 0) == 0) out.push_back(array({key(t, "kind"), key(t, "depth")}));
    return array(std::move(out));
}

// The run_tree objective rule for equally timed finishes (test_anchor_dfs.sneaking): in each frame the first finish
// dispatched scores 0 and every other finish -1; anchors score 0.
std::function<double(const Value&, std::int64_t)> first_finish_rule() {
    auto first = std::make_shared<std::map<std::int64_t, std::string>>();
    return [first](const Value& p, std::int64_t frame) {
        if (support_of(p) != kFinish) return 0.;
        const std::string key = candidate_key(p);
        const auto [it, inserted] = first->emplace(frame, key);
        return inserted || it->second == key ? 0. : -1.;
    };
}

// The frame_best_reached reserves: equally timed finishes the frame held behind its first one.
std::vector<Value> frame_best_reserves(const TreeRun& r) {
    std::vector<Value> out;
    for (const Value& e : items(key(r.dfs(), "minimumRunExclusions")))
        if (py_equal(get_or_null(fields(key(e, "proof")), "reason"), text("frame_best_reached"))) out.push_back(e);
    return out;
}

// The precondition of the equally-timed-finish rows: a frame_best_reached reserve already as slow as the frame's best
// finish (a prefix the frame holds back; the Python's equally timed second finish).
bool equally_timed_reserve(const TreeRun& r) {
    for (const Value& e : frame_best_reserves(r)) {
        const Value& proof = key(e, "proof");
        if (py_equal(key(proof, "elapsedInputs"), key(proof, "frameBestTick")))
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

// tests/support/minimum_runs-style setup arrival (test_anchor_dfs.py:451-457): on the start block, a hop that lands back
// on start, then a jump that lands on A, generated with movement/normal's choices (interactionGate=None).
Value setup_arrival(const Value& prepared) {
    const Value base = object(with(fields(prepared), "goalBlock", text(kAnchor)));
    auto scene = std::make_shared<const GenerationScene>(base);
    const auto step = [&scene](const Program& parent, const std::string& support) {
        GenerationContext context;
        context.program = std::make_shared<Program>(parent);
        context.state = boundary_state(parent);
        context.max_inputs = 30;
        context.threshold = Num{0., false};
        context.scene = scene;
        for (const MovementChoice& c : generate_choices("normal", context))
            if (c.terminal_support.value && *c.terminal_support.value == support && !c.profile.jump.empty() &&
                c.profile.jump[0]) {
                const std::optional<Program> child = append_choice(parent, c);
                if (!child) throw std::invalid_argument("append_choice returned None");
                return *child;
            }
        throw std::out_of_range("StopIteration: no " + support + " choice");
    };
    Program parent = program_from_value(object(with(fields(empty_program(key(base, "initial"), 0.)), "terminalSupport",
                                                    text("start"))));
    parent = step(parent, "start");
    return to_value(step(parent, kAnchor));
}

// test_anchor_dfs.run_recovery_tree's evaluate: a finish rejected when `reject_first` holds (in the first finish frame
// the stub sees, or with `reject_all` whenever its program has no fallback row), fallbacks on anchor solves.
struct Recovery {
    bool reject_first = true, oracle = true, fallbacks = false, reject_all = false;
};

Tree recovery_tree(const Recovery& rule) {
    Tree t;
    t.minimum_run_pruning = true;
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
            fallback_row = fallback_row || py_equal(get_or_null(fields(row), "name"), text("fallback"));
        const bool rejected = rule.reject_first && finish && (rule.reject_all ? !fallback_row : frame == **first_frame);
        Value best = kNull;
        Object plan{{"ticks", integer_value(n)}, {"walls", key(key(p, "profile"), "positionConstraints")}};
        // A native decision check reads the plan's events (dfs.cpp:267); the Python run never node-solved.
        if (node)
            put(plan, "events", array({object({{"jump", integer_value(0)}, {"landed", integer_value(0)},
                                               {"landing", integer_value(n)}, {"runTicks", integer_value(0)}})}));
        if (!rejected)
            best = object({{"plan", object(std::move(plan))},
                           {"candidate", object({{"yaw", filled_value(real(0.), n)},
                                                 {"positions", filled_value(json("[0.5, 0.5]"), n + 1)},
                                                 {"velocity", filled_value(json("[0.0, 0.0]"), n + 1)},
                                                 {"objective", real(0.)}})},
                           {"allocation", json("[0]")},
                           {"cost", integer_value(0)},
                           {"route", json(R"({"source": "stub", "objective": {"axis": "X", "sense": "MAX"}})")}});
        Object repair = fields(json(R"({"pending": [], "unresolved": [], "constraintGeneration": {"exhausted": true}})"));
        // Fallbacks on anchor-leg solves only: the real frontier's decision checks (which the Python run never made)
        // would otherwise hold fallback-row branches as node alternatives.
        if (rule.fallbacks && support_of(p) == kAnchor && !node) {
            Array alternatives;
            for (int i : {0, 1}) {
                Array walls = items(key(key(best, "plan"), "walls"));
                walls.push_back(object({{"mode", text("X")}, {"t1", integer_value(1)}, {"cmp", text("GE")},
                                        {"rhs", real(-100. - i)}, {"name", text("fallback")}}));
                alternatives.push_back(object(
                    {{"branch", text(std::to_string(n) + ":" + std::to_string(i))},
                     {"best", object(with(fields(best), "plan",
                                          object({{"ticks", integer_value(n)}, {"walls", array(std::move(walls))}})))}}));
            }
            put(repair, "fallbackVariants", array(alternatives));
            put(repair, "acceptedVariants", array(alternatives));
        }
        const std::string feasibility = rejected ? (rule.oracle ? "oracle_rejected" : "suspended") : "feasible";
        return object({{"status", text(rejected ? "unknown" : "feasible")}, {"termination", text("done")}, {"best", best},
                       {"nodeFeasibility", object({{"status", text(feasibility)}, {"model", text(std::to_string(n))}})},
                       {"work", json(R"({"solverCalls": 1})")}, {"fullSceneValidated", boolean(!rejected)},
                       {"repairState", object(std::move(repair))}});
    };
    return t;
}

// tests/support/minimum_runs.flight(scene, runs): `runs` run choices that stay on start, then a jump onto the goal block,
// from movement/normal's choices (interactionGate=None).
Value flight(const Value& base, std::int64_t runs) {
    auto scene = std::make_shared<const GenerationScene>(base);
    const auto step = [&scene](const Program& parent, bool jump, const std::string& support) {
        GenerationContext context;
        context.program = std::make_shared<Program>(parent);
        context.state = boundary_state(parent);
        context.max_inputs = 20;
        context.threshold = Num{0., false};
        context.scene = scene;
        for (const MovementChoice& c : generate_choices("normal", context))
            if (static_cast<bool>(c.profile.jump.at(0)) == jump && c.terminal_support.value &&
                *c.terminal_support.value == support) {
                const std::optional<Program> child = append_choice(parent, c);
                if (!child) throw std::invalid_argument("append_choice returned None");
                return *child;
            }
        throw std::out_of_range("StopIteration: no " + support + " choice");
    };
    Program p = program_from_value(empty_program(key(base, "initial"), 0.));
    for (std::int64_t r = 0; r < runs; ++r) p = step(p, false, "start");
    return to_value(step(p, true, "goal"));
}

// The logged (terminalSupport, duration) of every evaluate_program call that is not a frame-end re-solve.
using Calls = std::vector<std::pair<std::string, std::int64_t>>;

// A frame source that yields `choices` from the cursor the frame's continuation keeps, as the Python generators do with
// their saved dict(expanded=1, cursor=0, exhausted=False); the typed continuation holds the cursor as `emitted`.
DfsHooks::ProgramSource cursor_source(Generation& generation, std::vector<Value> choices) {
    if (!generation.report) {
        generation.report.emplace();
        generation.report->continuation.expanded = 1;
    }
    return [&generation, choices = std::move(choices)]() -> std::optional<Value> {
        Continuation& saved = generation.report->continuation;
        if (saved.emitted < static_cast<std::int64_t>(choices.size())) return choices[static_cast<std::size_t>(saved.emitted++)];
        saved.exhausted = true;
        return std::nullopt;
    };
}

// test_anchor_dfs.run_recovery_tree(...)'s arguments.
struct RecoveryRun {
    bool reject_first = true, oracle = true, include_setup = false;
    std::int64_t finish_tick = 30;
    bool fallbacks = false, reject_all = false;
};

// test_anchor_dfs.run_recovery_tree with its faked generator and evaluate_program: frame 0 (goal) yields flight(r) for
// r = 0, 1, 2 (and the setup arrival), a finish frame extend(parent, finish, finish_tick, plus one under a restored
// fallback); a finish of finish_tick ticks is rejected when reject_first holds and (reject_all or it jumps at tick 12).
Tree recovery_source_tree(const RecoveryRun& rule, const std::shared_ptr<Calls>& calls) {
    Tree t;
    Object request = fields(scene_f());
    const Value search = at(request, "movementSearch");
    const std::int64_t inputs = std::max(as_int(at(fields(at(flat_request(), "movementSearch")), "maxInputs")), rule.finish_tick + 1);
    put(request, "movementSearch", object(with(fields(search), "maxInputs", integer_value(inputs))));
    t.request = object(std::move(request));
    t.anchor_search = json(R"({"anchors": ["goal"]})");
    t.seconds = 3;
    t.calls = 20;
    t.minimum_run_pruning = true;
    const Value s = prepare_scene(t.request);
    t.frame_source = [s, rule](const Value& target_scene, const std::vector<Value>& parents, Generation& generation,
                               const DfsHooks::NodeEvaluator&) {
        std::vector<Value> choices;
        if (as_text(key(target_scene, "goalBlock")) == kAnchor) {
            const Value base = set_key(s, "goalBlock", text(kAnchor));
            for (std::int64_t r : {0, 1, 2}) choices.push_back(flight(base, r));
            if (rule.include_setup) choices.push_back(setup_arrival(s));
        } else {
            bool restored = false;
            for (const Value& row : items(key(key(parents.at(0), "profile"), "positionConstraints")))
                restored = restored || py_equal(get_or_null(fields(row), "name"), text("fallback"));
            choices.push_back(extend(s, parents.at(0), kFinish, rule.finish_tick + restored));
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
        const bool rejected = rule.reject_first && support_of(p) == kFinish && n == rule.finish_tick &&
                              (rule.reject_all || py_truthy(items(key(key(p, "profile"), "jump")).at(12)));
        const Value walls = key(key(p, "profile"), "positionConstraints");
        const Value best =
            rejected ? kNull
                     : object({{"plan", object({{"ticks", integer_value(n)}, {"walls", walls}})},
                               {"candidate", object({{"yaw", filled_value(real(0.), n)},
                                                     {"positions", filled_value(json("[0.5, 0.5]"), n + 1)},
                                                     {"velocity", filled_value(json("[0.0, 0.0]"), n + 1)},
                                                     {"objective", real(0.)}})},
                               {"allocation", json("[0]")},
                               {"cost", integer_value(0)},
                               {"route", json(R"({"source": "stub", "objective": {"axis": "X", "sense": "MAX"}})")}});
        Object repair = fields(json(R"({"pending": [], "unresolved": [], "constraintGeneration": {"exhausted": true}})"));
        if (rule.fallbacks && support_of(p) == kAnchor) {
            Array alternatives;
            for (int i : {0, 1}) {
                Array fallback_walls = items(walls);
                fallback_walls.push_back(object({{"mode", text("X")}, {"t1", integer_value(1)}, {"cmp", text("GE")},
                                                 {"rhs", real(-100. - i)}, {"name", text("fallback")}}));
                alternatives.push_back(object(
                    {{"branch", text(std::to_string(n) + ":" + std::to_string(i))},
                     {"best", object(with(fields(best), "plan",
                                          object({{"ticks", integer_value(n)}, {"walls", array(std::move(fallback_walls))}})))}}));
            }
            put(repair, "fallbackVariants", array(alternatives));
            put(repair, "acceptedVariants", array(alternatives));
        }
        const std::string feasibility = rejected ? (rule.oracle ? "oracle_rejected" : "suspended") : "feasible";
        return object({{"status", text(rejected ? "unknown" : "feasible")}, {"termination", text("done")}, {"best", best},
                       {"nodeFeasibility", object({{"status", text(feasibility)}, {"model", text(std::to_string(n))}})},
                       {"work", json(R"({"solverCalls": 1})")}, {"fullSceneValidated", boolean(!rejected)},
                       {"repairState", object(std::move(repair))}});
    };
    return t;
}

Value call_list(const Calls& calls) {  // Python's (support, ticks) tuples as [support, ticks] arrays
    Array out;
    for (const auto& [support, ticks] : calls) out.push_back(array({text(support), integer_value(ticks)}));
    return array(std::move(out));
}

std::int64_t count_of(const Calls& calls, const std::string& support, std::int64_t ticks) {
    return std::count(calls.begin(), calls.end(), std::make_pair(support, ticks));
}

// A run whose frame 0 gets `extra` appended to its queue after its first batch: the first run stops at that batch's
// published transition, the injected program joins the saved queue and the run resumes (the Python generator yielded it
// from the frame's own choices).
std::pair<TreeRun, TreeRun> with_injected(const Tree& t, const Value& extra) {
    Tree first = t;
    first.cancel = std::make_shared<bool>(false);
    first.on_progress = cancel_on(first.cancel, "generated_batch", 0);
    TreeRun stopped = run_tree(first);
    Object saved = fields(round_trip(stopped.dfs()));
    Array stack = items(at(saved, "stack"));
    if (stack.empty()) throw std::out_of_range("IndexError: no frame on the stack");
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

std::set<std::string> program_keys(const TreeRun& r) {  // the minimumRunExclusions programs' candidate keys
    std::set<std::string> out;
    for (const Value& e : items(key(r.dfs(), "minimumRunExclusions"))) out.insert(candidate_key(key(e, "program")));
    return out;
}

bool dispatched(const std::vector<Leg>& legs, const std::string& candidate) {
    return std::any_of(legs.begin(), legs.end(), [&](const Leg& l) { return l.candidate() == candidate; });
}

// tests/support/anchor_policy.scene()'s guide plan with anchors ["mid"], as the run_tree session builds it.
Value anchor_policy_guides() {
    return session_of(anchor_policy_request(), json(R"({"anchors": ["mid"]})"), 30).guide_plan;
}

// H-N: run_tree(node_probe=...)'s node_evaluator(p, nodes, None) as evaluate_node with the faked node solve.
struct NodeCheck {
    Value guide_plan = anchor_policy_guides();
    std::function<Value(std::int64_t n)> node_best;
    OrderedMap<Value> nodes;

    Value operator()(const Value& p) {
        const Value s = object(with(fields(scene()), "goalBlock", text("mid")));
        Value program = p;
        NodeHooks h;
        h.prepare = [](const Value&) { return json(R"({"route": {"hitEvents": [{}]}})"); };
        h.begin = [] {};
        h.assign = [&program](const Value& repair) { program = set_key(program, "repairState", repair); };
        h.settle = [&program](const Value& repair) { program = set_key(program, "repairState", repair); };
        h.observe = [](const Value&, const std::string&, double, const Value&) {};
        h.replay = [](const Value&, const Value&) {};
        h.store = [this](const std::string& identity, const Value& record, const Value&, const Value&) {
            nodes[identity] = record;
        };
        h.solve_route = [this](const Value& q, const std::function<void(const Value&)>&) {
            Value repair;
            const Value best = stub_best(q, -static_cast<double>(sneaks(q)), node_best, true, false, &repair);
            return stub_answer(best, duration_of(q), 1, repair);
        };
        NodeOptions o;
        const Value* saved = nodes.find(as_text(key(p, "decisionNode")));
        o.saved = saved ? *saved : kNull;
        o.guide_plan = guide_plan;
        o.span = 0;
        o.solve_interval = 1;
        o.numerical = "relaxed_pipeline";
        o.frame = integer_value(0);
        const std::optional<NodeEvaluation> checked = evaluate_node(s, p, h, o);
        if (!checked) throw std::logic_error("evaluate_node left the faked node solve unrun");
        return checked->input_program ? set_key(checked->result, "program", program) : checked->result;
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
        if (py_equal(v, item)) return true;
    return false;
}

using test::worker;

// The IPOPT worker built beside the tests stands in for PKC_IPOPT_PYTHON: without it the whole-run parts skip.
#define REQUIRE_WORKER() \
    if (!std::filesystem::exists(worker())) GTEST_SKIP() << "Set PKC_IPOPT_PYTHON for relaxed automatic search"

Value solve(const Value& fixture, std::optional<double> seconds = std::nullopt, const Value& resume_state = kNull) {
    SolveCaseOptions options;
    options.worker = worker();
    options.seconds = seconds;
    options.resume_state = resume_state;
    return key(solve_case(fixture, options), "result");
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
    EXPECT_TRUE(py_eq(json("[[0, 1]]"), array(groups)));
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

// run_tree's scene: tests/support/anchor_policy.scene(extra=extra_blocks) with the run caps at 60.
Value anchor_tree_request(const Array& extra_blocks = {}) {
    Object request = fields(anchor_policy_request());
    Array blocks = items(at(request, "blocks"));
    blocks.insert(blocks.end(), extra_blocks.begin(), extra_blocks.end());
    put(request, "blocks", array(std::move(blocks)));
    put(request, "maxTotalRunTicks", integer_value(60));
    put(request, "maxRunTicksPerJump", integer_value(60));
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
    if (frames.empty()) throw std::out_of_range("StopIteration: no frame " + std::to_string(index));
    return items(key(frames[0], "parents")).at(0);
}

// The minimum-run log of the frames with index `index` (every frame without one): the run policy's decisions, saved in
// the generation continuation's minimumRunCandidates (frontier.cpp:262-289).
std::vector<Value> minimum_run_entries(const TreeRun& r, std::optional<std::int64_t> index = std::nullopt) {
    std::vector<Value> out;
    for (const Value& f : saved_frames(r, index)) {
        const Value generation = get_or_null(fields(f), "generation");
        if (is_null(generation)) continue;
        const Value continuation = get_or_null(fields(generation), "continuation");
        if (is_null(continuation)) continue;
        const Value entries = get_or_null(fields(continuation), "minimumRunCandidates");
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
    return std::any_of(entries.begin(), entries.end(), [&](const Value& e) { return py_equal(key(e, "node"), node); });
}

// max(r[2] for r in top.regions) of the one merged top face named `name`.
double top_face_far_edge(InteractionGate& gate, const std::string& name) {
    std::vector<const FaceOption*> found;
    for (const FaceOption& o : gate.top_faces())
        if (face_name(o, gate.owners()) == name) found.push_back(&o);
    if (found.size() != 1) throw std::runtime_error("ValueError: " + std::to_string(found.size()) + " faces " + name);
    double edge = -std::numeric_limits<double>::infinity();
    for (const Value& region : found[0]->regions) edge = std::max(edge, num(items(region).at(2)).value);
    return edge;
}

// The witness answer whose positions all sit at `point`: a stub solve that puts the solved decision point there.
std::function<Value(std::int64_t)> best_at(const char* point) {
    return [point](std::int64_t n) {
        return object({{"walls", array({})},
                       {"events", array({object({{"jump", integer_value(0)}, {"landed", integer_value(0)},
                                                 {"landing", integer_value(n)}, {"runTicks", integer_value(0)}})})},
                       {"positions", filled(json(point), n + 1)}});
    };
}

// Python reads the run_policy closures dfs.py passes its frontier; natively they are inline in the frontier and
// expand_type, so `ordinary`, `back` and `fits` are read from the minimum-run log of a real-frontier run, and `targets`,
// `next`, `face` and `candidates` are their public parts on the frame root.
TEST(AnchorDFSTests, AnchorFrontierGetsTheMinimumRunPolicyForOrdinaryDecisions) {
    Tree t;
    t.request = anchor_tree_request();
    t.anchor_search = mid_anchor_search();
    const TreeRun a = run_tree(t);
    const Value root = frame_root(a, 0);
    EXPECT_TRUE(py_eq(boolean(false), key(root, "decisionTurnaround")));
    // ordinary(root): the minimum-run search ran for the root's decision.
    const std::vector<Value> frame0 = minimum_run_entries(a, 0);
    EXPECT_TRUE(has_entry_for_node(entries_keyed(frame0, R"(["anchor", "mid"])"), get_or_null(fields(root), "decisionNode")));
    // ordinary(dict(root, decisionTurnaround=True)) is False: an anchor child frame whose root lies in mid's turnaround
    // gets no minimum-run search, where run A's frame 1, not a turnaround, does.
    const Value a_child = frame_root(a, 1);
    ASSERT_TRUE(py_eq(boolean(false), key(a_child, "decisionTurnaround")));
    ASSERT_TRUE(boundary_state(program_from_value(a_child)).on_ground);
    EXPECT_TRUE(has_entry_for_node(minimum_run_entries(a, 1), get_or_null(fields(a_child), "decisionNode")));
    Tree turning = t;
    turning.leg_best = best_at("[4.5, 0.5]");
    const TreeRun b = run_tree(turning);
    const Value b_child = frame_root(b, 1);
    ASSERT_TRUE(py_eq(boolean(true), key(b_child, "decisionTurnaround")));
    ASSERT_TRUE(boundary_state(program_from_value(b_child)).on_ground);
    // Precondition: run B expanded that root (its frame logged entries for the root's children).
    const std::vector<Value> b_frame1 = minimum_run_entries(b, 1);
    ASSERT_FALSE(b_frame1.empty());
    EXPECT_FALSE(has_entry_for_node(b_frame1, get_or_null(fields(b_child), "decisionNode")));

    const Session session = session_of(t.request, t.anchor_search, t.seconds);
    const Value& s = session.scene;
    const AnchorScene anchors(s);
    InteractionGate gate(s);
    const Program rp = program_from_value(root);
    ASSERT_TRUE(rp.terminal_support.value.has_value());
    const std::string next = anchors.next_anchor(rp, {"mid"}, "goal");
    const std::string face = anchors.support_face(*rp.terminal_support.value);
    using Targets = std::set<std::pair<std::string, std::optional<std::string>>>;
    EXPECT_TRUE((anchors.advantageous_targets(rp, program_from_value(extend(s, root, "mid", 10)), next) ==
                 Targets{{"anchor", std::string("mid")}}));
    EXPECT_TRUE(anchors.advantageous_targets(rp, program_from_value(extend(s, root, "goal", 10)), next).empty());
    EXPECT_EQ("mid", next);
    EXPECT_EQ("start", face);
    std::vector<std::string> types;
    for (const Value& type : items(key(key(s, "movementSearch"), "types"))) types.push_back(as_text(type));
    std::vector<std::string> candidate_keys;
    for (const Value& e : advantageous_candidates(gate, anchors, face, rp.profile.position.back(), next, types, Num{0., false}))
        candidate_keys.push_back(as_text(key(e, "key")));
    EXPECT_NE(candidate_keys.end(), std::find(candidate_keys.begin(), candidate_keys.end(), R"(["anchor", "mid"])"));

    const Value initial_velocity = key(key(s, "initial"), "velocity");
    EXPECT_TRUE(py_eq(array({items(initial_velocity).at(0), items(initial_velocity).at(2)}), key(root, "decisionVelocity")));
    // back(root, hop) and fits(root, hop): the jump back onto start is held, measured against start's top face.
    GenerationContext context;
    context.program = std::make_shared<const Program>(rp);
    context.state = boundary_state(rp);
    context.max_inputs = 20;
    context.threshold = Num{0., false};
    context.scene = std::make_shared<const GenerationScene>(s);
    std::optional<Program> hop;
    for (const MovementChoice& choice : generate_choices("normal", context)) {
        auto child = append_choice(rp, choice, 20);
        if (child && child->profile.grounded.back() && child->terminal_support.value == std::optional<std::string>("start")) {
            hop = std::move(child);
            break;
        }
    }
    ASSERT_TRUE(hop.has_value());
    ASSERT_TRUE(hop->profile.jump.at(0));
    const std::vector<Value> held = entries_keyed(frame0, R"(["same_face", "start"])");
    ASSERT_EQ(1u, held.size());
    EXPECT_EQ("held", as_text(key(held[0], "outcome")));
    EXPECT_TRUE(py_eq(get_or_null(fields(root), "decisionNode"), key(held[0], "node")));
    EXPECT_EQ(top_face_far_edge(gate, "start") - num(items(key(root, "decisionPoint")).at(0)).value, num(key(held[0], "room")).value);
    EXPECT_EQ(hop->profile.duration, as_int(key(held[0], "total")));
    // back with terminalSupport=None on both: the face comes from the visited owner.
    Program bare_root = rp, bare_hop = *hop;
    bare_root.terminal_support.value.reset();
    bare_hop.terminal_support.value.reset();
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
// about jumps (frontier.py:752, node.cpp:582), so the port asserts the jump back onto pad+rest, not a one-tick walk.
TEST(AnchorDFSTests, AJumpOntoABlockMergedIntoTheLaunchFaceLandsBackOnThatFace) {
    Tree t;
    t.request = anchor_tree_request({json(R"({"id": "pad", "boxes": [[2, 0, 0, 3, 1, 1]]})"),
                                     json(R"({"id": "rest", "boxes": [[3, 0, 0, 4, 1, 1]]})")});
    t.anchor_search = mid_anchor_search();
    t.calls = 1000;
    t.node_best = best_at("[2.5, 0.5]");
    const TreeRun r = run_tree(t);
    const std::vector<Leg> decisions = legs_to(r.nodes, "pad+rest");
    ASSERT_FALSE(decisions.empty());
    const Value decision_node = get_or_null(fields(decisions[0].program), "decisionNode");
    ASSERT_FALSE(is_null(decision_node));
    const std::vector<Value> held = entries_keyed(minimum_run_entries(r), R"(["same_face", "pad+rest"])");
    ASSERT_EQ(1u, held.size());
    EXPECT_EQ("held", as_text(key(held[0], "outcome")));
    EXPECT_TRUE(py_eq(decision_node, key(held[0], "node")));
    const double room = num(key(held[0], "room")).value;
    ASSERT_LT(room, kSameFaceFitFactor * num(key(held[0], "jump")).value);
    InteractionGate gate(prepare_scene(t.request));
    EXPECT_EQ(top_face_far_edge(gate, "pad+rest") - 2.5, room);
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
    EXPECT_TRUE(py_eq(key(key(result, "work"), "solverCalls"), key(allocations[0], "calls")));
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
    EXPECT_TRUE(py_eq(dispatch_list({reference.legs.front()}), dispatch_list(first.legs)));
    const TreeRun second = resume_tree(Tree{}, first);
    EXPECT_TRUE(py_eq(dispatch_list(reference.legs), dispatch_list(concat(first.legs, second.legs))));
    EXPECT_TRUE(py_eq(key(key(key(reference.result, "best"), "plan"), "ticks"), key(key(key(second.result, "best"), "plan"), "ticks")));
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
    EXPECT_TRUE(py_eq(calls(a), calls(b)));
    EXPECT_EQ(a.counts("solverCalls"), b.counts("solverCalls"));
    EXPECT_TRUE(py_eq(key(a.dfs(), "hardLatches"), key(b.dfs(), "hardLatches")));
    EXPECT_TRUE(py_truthy(key(key(a.dfs(), "observations"), "decisions")));
    EXPECT_TRUE(py_eq(json("{}"), key(key(b.dfs(), "observations"), "decisions")));
    EXPECT_TRUE(std::all_of(a.legs.begin(), a.legs.end(), [](const Leg& l) {
        const Value p = l.policy();
        return l.support != kAnchor || (as_text(key(p, "purpose")) == "anchor" && !py_truthy(key(p, "stopOnFeasible")) &&
                                        py_truthy(key(p, "rankEqualCost")));
    }));
    EXPECT_TRUE(std::all_of(a.legs.begin(), a.legs.end(), [](const Leg& l) {
        const Value p = l.policy();
        return l.support != kFinish || (as_text(key(p, "purpose")) == "terminal" && !py_truthy(key(p, "stopOnFeasible")));
    }));
}

// calls 3 (Python's dispatch count) becomes the reference run's call count; the literal list becomes the uninterrupted
// run's dispatches.
TEST(AnchorDFSTests, LatchResumeKeepsExactParentAndDoesNotRepeatScoredNodes) {
    const TreeRun reference = run_tree(Tree{});
    Tree t;
    t.calls = static_cast<std::int64_t>(reference.legs.size() + reference.nodes.size());
    const TreeRun first = run_tree(t);
    const TreeRun second = resume_tree(Tree{}, first);
    EXPECT_TRUE(py_eq(dispatch_list(reference.legs), dispatch_list(concat(first.legs, second.legs))));
    EXPECT_TRUE(py_eq(key(first.dfs(), "hardLatches"), key(second.dfs(), "hardLatches")));
}

// The event search's resume (solve_case with real relaxed solves) on the ColdFiniteLanding fixture; "no call" becomes "no
// dispatch transition in a later session"; the caller's-dict check (saved['best'] stays None) is dropped: solve_case
// takes a const Value.
TEST(AnchorDFSTests, ResumeKeepsNestedIncumbentEvenWithoutTimeForAServiceSlice) {
    REQUIRE_WORKER();
    const Value fixture = object({{"request", prepare_scene(object(flat_request()))},
                                  {"anchorSearch", json(R"({"anchors": []})")},
                                  {"settings", json(R"({"seconds": 5, "score_seconds": 2, "max_solver_calls": 20,
                                                        "score_call_limit": 4, "max_candidates": 4})")}});
    const Value first = solve(fixture);
    ASSERT_FALSE(is_null(key(first, "best")));
    const Value saved = object(with(fields(round_trip(key(first, "searchState"))), "best", kNull));
    const Value result = solve(fixture, 1e-6, saved);
    ASSERT_FALSE(is_null(key(result, "best")));
    EXPECT_TRUE(py_eq(key(key(key(first, "best"), "plan"), "ticks"), key(key(key(result, "best"), "plan"), "ticks")));
    std::int64_t session = 0;
    for (const Value& t : items(key(key(key(first, "searchState"), "dfs"), "transitions")))
        session = std::max(session, as_int(key(t, "session")));
    for (const Value& t : items(key(key(key(result, "searchState"), "dfs"), "transitions")))
        EXPECT_FALSE(as_text(key(t, "kind")) == "dispatch" && as_int(key(t, "session")) > session);
}

// test_anchor_dfs.queued_tree and check_lazy_queue_bound on Scene F: the saved state is a real run cancelled at its first
// incumbent; the queued records clone a real anchor record at 1 + its fewest ticks; the patched remaining_bound is the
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
    const Value s = prepare_scene(scene_f());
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
        put(record, "witness", object({{"plan", object({{"ticks", integer_value(n)}, {"walls", array({})}})},
                                       {"allocation", json("[0]")},
                                       {"cost", integer_value(0)},
                                       {"route", json(R"({"source": "relaxed", "objective": {"axis": "X", "sense": "MAX"}})")},
                                       {"candidate", object({{"yaw", filled_value(real(0.), n)},
                                                             {"positions", filled_value(json("[0.5, 0.5]"), n + 1)},
                                                             {"velocity", filled_value(json("[0.0, 0.0]"), n + 1)},
                                                             {"objective", real(0.)}})}}));
        if (refinement) {
            erase(record, "witness");
            put(record, "program", set_key(p, "repairState", json(R"({"pending": [{"branch": "unfinished"}]})")));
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
    t.transfer = [calls, remaining](const Value&) {
        ++*calls;
        return object({{"goal→finish", object({{"ticks", integer_value(remaining)}, {"id", text("test")}})}});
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
        EXPECT_FALSE(py_truthy(key(r, "tried")));
        EXPECT_FALSE(py_truthy(get_or_null(fields(r), "timeBoundExclusion")));
        EXPECT_FALSE(py_truthy(get_or_null(fields(r), "refinementTimeExclusion")));
    }
    return out;
}

// checked == [11] becomes one transfer-bound read and queued-q's candidate as the only new time-bound exclusion.
TEST(AnchorDFSTests, TimeBoundChecksOnlySelectedArrivalNotOtherQueuedRecords) {
    const LazyQueue r = check_lazy_queue_bound(false, false);
    const Value s = prepare_scene(scene_f());
    ASSERT_EQ(1u, items(r.excluded).size());
    EXPECT_EQ(candidate_key(extend(s, empty_history(s), kAnchor, r.q)), as_text(key(items(r.excluded)[0], "id")));
    EXPECT_EQ("candidate_exclusion", as_text(key(items(key(r.result.dfs(), "transitions")).back(), "kind")));
}

// As above; the selected refinement holds the refinement-time exclusion.
TEST(AnchorDFSTests, TimeBoundChecksOnlySelectedRefinementNotOtherPendingRecords) {
    const LazyQueue r = check_lazy_queue_bound(true, false);
    bool held = false;
    for (const Value& record : items(key(items(key(r.result.dfs(), "stack")).at(0), "records")))
        if (as_text(key(record, "id")) == "queued-" + std::to_string(r.q))
            held = py_truthy(get_or_null(fields(record), "refinementTimeExclusion"));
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
    const Value setup = setup_arrival(prepare_scene(scene_f()));
    std::int64_t transfer = -1;
    const Array &jump = items(key(key(setup, "profile"), "jump")), &grounded = items(key(key(setup, "profile"), "grounded"));
    for (std::size_t t = 0; t < jump.size(); ++t)
        if (py_truthy(jump[t]) && py_truthy(grounded.at(t))) transfer = static_cast<std::int64_t>(t);
    const auto [stopped, result] = with_injected(Tree{}, setup);
    std::vector<Value> prepared;
    for (const Value& f : items(key(result.dfs(), "frames")))
        if (as_int(key(f, "index")) == 0)
            for (const Value& r : items(key(f, "records"))) {
                const Value& structure = get_or_null(fields(r), "transferStructure");
                if (is_object(structure) && py_truthy(get_or_null(fields(structure), "preparationJumps"))) prepared.push_back(r);
            }
    ASSERT_EQ(1u, prepared.size());
    EXPECT_EQ("feasible", as_text(key(prepared[0], "status")));
    EXPECT_TRUE(py_eq(array({integer_value(transfer)}), key(key(prepared[0], "transferStructure"), "transferJumps")));
    EXPECT_TRUE(py_eq(integer_value(kHardJumpPolicyVersion), key(key(key(result.dfs(), "hardLatches"), "start→goal"), "version")));
    EXPECT_EQ("hard_transfer_without_stepping", as_text(key(key(prepared[0], "transferStructure"), "assumption")));
}

// The context digest search_event_routes checks a resumed state against (application.cpp:883-917, with solve_case's
// filter), rebuilt with anchorPolicy.hardJumpPolicyVersion set to `hard_jump_version`.
std::string event_context(const Value& fixture, std::int64_t hard_jump_version) {
    const Value scene = prepare_scene(key(fixture, "request"));
    const Value* search = get(fields(fixture), "anchorSearch");
    const Value policy = anchor_settings(search && py_truthy(*search) ? *search : object({}), scene);
    Object cfg = fields(movement_settings(scene));
    Array types;
    for (const Value& type : items(at(cfg, "types")))
        if (as_text(type) == "normal" || as_text(type) == "ceiling" || as_text(type) == "stepping") types.push_back(type);
    put(cfg, "types", array(std::move(types)));
    for (const char* name : {"maxPrefixes", "maxQueuedPrefixes", "maxChoicesPerType", "expansionsPerProposal"}) erase(cfg, name);
    Object anchor = fields(semantic_settings(policy));
    put(anchor, "hardJumpPolicyVersion", integer_value(hard_jump_version));
    const Value settings = get_or_null(fields(fixture), "settings");
    const Value* minimum = is_null(settings) ? nullptr : get(fields(settings), "minimum_run_pruning");
    const Value* post = is_null(settings) ? nullptr : get(fields(settings), "post_alarm");
    return digest(object({{"policy", integer_value(5)},
                          {"comparisonPolicy", integer_value(kComparisonPolicyVersion)},
                          {"anchorPolicy", object(std::move(anchor))},
                          {"constraintPolicy", integer_value(16)},
                          {"numericalPolicy", integer_value(1)},
                          {"scene", without_key(scene, "movementSearch")},
                          {"task", goal_spec(scene, get_or_null(fields(fixture), "terminalGoal"))},
                          {"roots", kNull},
                          {"filter", object({{"initialJumpInputs", kNull},
                                             {"searchHorizon", key(movement_settings(scene), "maxInputs")}})},
                          {"minimumRuns", boolean(minimum ? py_truthy(*minimum) : true)},
                          {"domain", object(std::move(cfg))},
                          {"postAlarm", text(post ? as_text(*post) : "pipeline")}}));
}

// The Python patches the runner to policy version 1 against a state saved at the current one; here the saved state's
// context is the one made at version 1, resumed by the current runner. It runs a real solve_case (hence REQUIRE_WORKER
// and 30 s) where the Python stubbed the solves; neither seconds nor max_solver_calls enter the context digest.
TEST(AnchorDFSTests, IncompatibleOldLatchPolicyIsRejectedOnResume) {
    REQUIRE_WORKER();
    const Value fixture =
        object({{"request", anchor_tree_request()},
                {"anchorSearch", mid_anchor_search()},
                {"settings", json(R"({"seconds": 30, "max_solver_calls": 2, "minimum_run_pruning": false})")}});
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
TEST(AnchorDFSTests, DecisionCheckKeepsSettledRowsAndQueuesSiblingChoice) {
    const Value settled = json(R"({"leg": 0, "offset": 3, "mode": "X", "cmp": "GE", "rhs": 0.25, "name": "avoidance"})");
    const Value unsettled = json(R"({"leg": 0, "offset": 6, "mode": "Z", "cmp": "GE", "rhs": 0.1, "name": "avoidance"})");
    const Value kept = json(R"({"mode": "Z", "t1": 2, "cmp": "LE", "rhs": 0.75, "name": "route:0"})");
    const Value choice = json(R"({"kind": "cluster", "clusterId": 0, "begin": 0, "end": 5, "sides": [[["X", 1, 0.25]]]})");
    NodeCheck check;
    check.node_best = [&](std::int64_t n) {
        return object({{"walls", array({json(R"({"mode": "X", "t1": 3, "cmp": "GE", "rhs": 0.25, "name": "avoidance"})"),
                                        json(R"({"mode": "Z", "t1": 6, "cmp": "GE", "rhs": 0.1, "name": "avoidance"})"), kept})},
                       {"events", array({object({{"jump", integer_value(0)}, {"landed", integer_value(0)},
                                                 {"landing", integer_value(n)}, {"runTicks", integer_value(0)}})})},
                       {"alternativeRows", array({settled, unsettled})},
                       {"alternativeBranchChoices", array({choice})},
                       {"alternativeBranchKey", text("choice:a")}});
    };
    const Value s = scene();
    Object p = fields(extend(s, empty_history(s), "mid", 10));
    put(p, "decisionNode", text("node:10"));
    Object profile = fields(at(p, "profile"));
    Array grounded{boolean(true)};
    for (int i = 0; i < 4; ++i) grounded.push_back(boolean(false));
    grounded.push_back(boolean(true));
    for (int i = 0; i < 10 - 5; ++i) grounded.push_back(boolean(false));
    put(profile, "grounded", array(std::move(grounded)));
    Array region_choices;
    for (int t : {3, 7})
        region_choices.push_back(object({{"surface", text("s")}, {"owner", text("mid")}, {"offset", integer_value(t)},
                                         {"options", json("[[]]")}}));
    put(profile, "regionChoices", array(std::move(region_choices)));
    put(p, "profile", object(std::move(profile)));
    const Value result = check(object(std::move(p)));
    const Value walls = rows_of(key(result, "program"));
    EXPECT_TRUE(contains_value(walls, json(R"({"mode": "Z", "t1": 2, "cmp": "LE", "rhs": 0.75})")));
    EXPECT_TRUE(contains_value(walls, json(R"({"mode": "X", "t1": 3, "cmp": "GE", "rhs": 0.25})")));
    EXPECT_FALSE(contains_value(walls, json(R"({"mode": "Z", "t1": 6, "cmp": "GE", "rhs": 0.1})")));
    EXPECT_TRUE(py_eq(integer_value(5), key(key(result, "program"), "settledThrough")));
    Array offsets;
    for (const Value& c : items(key(key(key(result, "program"), "profile"), "regionChoices"))) offsets.push_back(key(c, "offset"));
    EXPECT_TRUE(py_eq(json("[7]"), array(offsets)));
    EXPECT_TRUE(py_eq(json("[]"), key(result, "alternatives")));
}

// The probe's program goes to evaluate_node directly (H-N).
TEST(AnchorDFSTests, DecisionCheckHoldsOtherBranchChoicesAsAlternatives) {
    const auto choice = [](std::int64_t n, double rhs, const std::string& branch, double value) {
        const Value row = object({{"leg", integer_value(0)}, {"offset", integer_value(3)}, {"mode", text("X")},
                                  {"cmp", text("GE")}, {"rhs", real(rhs)}, {"name", text("avoidance")}});
        return object({{"candidate", object({{"yaw", filled_value(real(0.), n)},
                                             {"positions", filled_value(json("[0.5, 0.5]"), n + 1)},
                                             {"velocity", filled_value(json("[0.0, 0.0]"), n + 1)},
                                             {"objective", real(value)}})},
                       {"plan", object({{"ticks", integer_value(n)},
                                        {"walls", array({object(with(fields(row), "t1", integer_value(3)))})},
                                        {"events", array({object({{"jump", integer_value(0)}, {"landed", integer_value(0)},
                                                                  {"landing", integer_value(n)}, {"runTicks", integer_value(0)}})})}})},
                       {"allocation", json("[0]")},
                       {"cost", integer_value(0)},
                       {"route", json(R"({"objective": {"axis": "X", "sense": "MAX"}})")},
                       {"alternativeRows", array({row})},
                       {"alternativeBranchKey", text(branch)}});
    };
    NodeCheck check;
    check.node_best = [&](std::int64_t n) {
        const Value winner = choice(n, .25, "a", 1.), other = choice(n, .5, "b", .5);
        return object({{"walls", key(key(winner, "plan"), "walls")},
                       {"events", key(key(winner, "plan"), "events")},
                       {"alternativeRows", key(winner, "alternativeRows")},
                       {"alternativeBranchKey", text("a")},
                       {"repairState", object({{"incumbent", json(R"({"rows": [], "passages": [], "hits": []})")},
                                               {"acceptedVariants",
                                                array({object({{"branch", text(branch_key({}, {}, {}))}, {"best", winner}}),
                                                       object({{"branch", text("other")}, {"best", other}})})}})}});
    };
    const Value s = scene();
    const Value result = check(object(with(fields(extend(s, empty_history(s), "mid", 10)), "decisionNode", text("node:10"))));
    const Array& alternatives = items(key(result, "alternatives"));
    ASSERT_EQ(1u, alternatives.size());
    const Value& held = alternatives[0];
    const Value rows = rows_of(held);
    EXPECT_TRUE(contains_value(rows, json(R"({"mode": "X", "t1": 3, "cmp": "GE", "rhs": 0.5})")));
    EXPECT_FALSE(contains_value(rows, json(R"({"mode": "X", "t1": 3, "cmp": "GE", "rhs": 0.25})")));
    EXPECT_EQ("node:10", as_text(key(held, "alternativeOf")));
    const std::string node = as_text(key(held, "decisionNode"));
    EXPECT_TRUE(node != "node:10" && node != as_text(key(key(result, "program"), "decisionNode")));
    EXPECT_TRUE(py_eq(get_or_null(fields(key(result, "program")), "decisionParent"), get_or_null(fields(held), "decisionParent")));
    EXPECT_EQ(nullptr, get(fields(held), "needsNodeSolve"));
}

// The probe's program goes to evaluate_node directly (H-N).
TEST(AnchorDFSTests, InterruptedNodeClimbIsSuspendedNotDecided) {
    NodeCheck check;
    check.node_best = [](std::int64_t n) {
        return object({{"walls", array({})},
                       {"events", array({object({{"jump", integer_value(0)}, {"landed", integer_value(0)},
                                                 {"landing", integer_value(n)}, {"runTicks", integer_value(0)}})})},
                       {"repairState", json(R"({"pending": [{"rows": [], "passages": [], "hits": [], "score": 0.0}], "completed": []})")}});
    };
    const Value s = scene();
    const Value result = check(object(with(fields(extend(s, empty_history(s), "mid", 10)), "decisionNode", text("node:10"))));
    EXPECT_EQ("suspended", as_text(key(result, "status")));
    EXPECT_TRUE(py_eq(json("[]"), key(result, "alternatives")));
    EXPECT_EQ(nullptr, get(fields(key(result, "program")), "settledThrough"));
    EXPECT_TRUE(py_eq(json(R"([{"rows": [], "passages": [], "hits": [], "score": 0.0}])"),
                      key(key(key(result, "program"), "repairState"), "pending")));
}

// The probe's programs go to evaluate_node directly (H-N), with one node table across the checks.
TEST(AnchorDFSTests, AForwardSideVariantReadsItsKeepOutsideRowAtItsTick) {
    NodeCheck check;
    check.node_best = [](std::int64_t n) {
        Array positions(static_cast<std::size_t>(n + 1), json("[0.5, 0.5]"));
        positions.at(4) = json("[0.5, 0.9997]");
        return object({{"walls", array({})},
                       {"events", array({object({{"jump", integer_value(0)}, {"landed", integer_value(0)},
                                                 {"landing", integer_value(n)}, {"runTicks", integer_value(0)}})})},
                       {"positions", array(std::move(positions))}});
    };
    const Value s = scene();
    const Value p = extend(s, empty_history(s), "mid", 10);
    const auto variant = [&](const std::string& node, bool forward, std::int64_t t1, const std::string& cmp, double rhs) {
        Object q = fields(p);
        put(q, "decisionNode", text(node));
        put(q, "sideVariant", object({{"forward", boolean(forward)},
                                      {"row", object({{"mode", text("Z")}, {"t1", integer_value(t1)}, {"cmp", text(cmp)},
                                                      {"rhs", real(rhs)}, {"name", text("case:outside")}})}}));
        return object(std::move(q));
    };
    Object outcomes;
    Value q;
    for (const auto& [t1, cmp, rhs] : std::vector<std::tuple<std::int64_t, std::string, double>>{
             {3, "LE", 1.}, {4, "LE", 1.}, {5, "LE", 1.}, {4, "GE", .9992}}) {
        q = variant("node:" + std::to_string(t1) + cmp, true, t1, cmp, rhs);
        outcomes.emplace_back(std::to_string(t1) + cmp, key(check(q), "sideOutcome"));
    }
    outcomes.emplace_back("again", key(check(q), "sideOutcome"));
    const Value held = check(variant("node:held", false, 4, "LE", 1.));
    EXPECT_TRUE(py_eq(json(R"({"3LE": "slack", "4LE": "tight", "5LE": "slack", "4GE": "tight", "again": "tight"})"),
                      object(outcomes)));
    const Value* saved = check.nodes.find("node:4GE");
    ASSERT_NE(nullptr, saved);
    EXPECT_EQ("tight", as_text(key(*saved, "sideOutcome")));
    EXPECT_EQ("feasible", as_text(key(held, "status")));
    EXPECT_EQ(nullptr, get(fields(held), "sideOutcome"));
}

TEST(AnchorDFSTests, AnUnsolvedForwardSideVariantIsTight) {
    const Value s = scene();
    // The first frame's root (the probe's parent): the empty start program, which the DFS gives no decisionDepth.
    const Value p = extend(s, empty_history(s), "mid", 10);
    Object q = fields(p);
    put(q, "decisionNode", text("node:forward"));
    put(q, "sideVariant", json(R"({"forward": true, "row": {"mode": "Z", "t1": 4, "cmp": "LE", "rhs": 1.0, "name": "case:outside"}})"));
    NodeOptions options;
    options.solve_interval = 2;  // run_tree(interval=2): solveEveryDecisionLevels
    const std::optional<NodeEvaluation> checked =
        evaluate_node(object(with(fields(s), "goalBlock", text("mid"))), object(q), NodeHooks{}, options);
    ASSERT_TRUE(checked.has_value());
    EXPECT_TRUE(py_eq(json(R"(["untested", "tight"])"),
                      array({key(checked->result, "status"), key(checked->result, "sideOutcome")})));
}


// The best program's real duration n* replaces 20 (row tick n* - 2, settled through n*).
TEST(AnchorDFSTests, GroupEndArrivalKeepsAvoidanceRowsAndSettlesThroughArrival) {
    Tree t;
    t.leg_best = [](std::int64_t n) {
        return object({{"walls", array({object({{"mode", text("X")}, {"t1", integer_value(n - 2)}, {"cmp", text("GE")},
                                                {"rhs", real(.25)}, {"name", text("avoidance")}})})},
                       {"events", array({object({{"jump", integer_value(0)}, {"landed", integer_value(0)},
                                                 {"landing", integer_value(n)}, {"runTicks", integer_value(0)}})})}});
    };
    const TreeRun r = run_tree(t);
    ASSERT_FALSE(is_null(key(r.result, "best")));
    const Value program = key(key(r.result, "best"), "movementProgram");
    const std::int64_t n = duration_of(program);
    EXPECT_TRUE(contains_value(key(key(program, "profile"), "positionConstraints"),
                               object({{"mode", text("X")}, {"t1", integer_value(n - 2)}, {"cmp", text("GE")},
                                       {"rhs", real(.25)}, {"name", text("avoidance")}})));
    EXPECT_TRUE(py_eq(integer_value(n), key(program, "settledThrough")));
}

TEST(AnchorDFSTests, FailedFinishRestoresDeferredRunsOnActualParentWithoutRedeferring) {
    auto calls = std::make_shared<Calls>();
    const TreeRun r = run_tree(recovery_source_tree(RecoveryRun{}, calls));
    const Value& dfs = r.dfs();
    EXPECT_TRUE(py_eq(json(R"([["goal", 12], ["finish", 30], ["goal", 13], ["finish", 30]])"),
                      call_list(Calls(calls->begin(), calls->begin() + std::min<std::size_t>(4, calls->size())))));
    EXPECT_TRUE(py_eq(integer_value(2), key(key(r.result, "anchorSearch"), "runDeferrals")));
    EXPECT_TRUE(py_eq(integer_value(1), key(key(r.result, "anchorSearch"), "runRestorations")));
    EXPECT_EQ(1, count_of(*calls, "goal", 13));
    EXPECT_EQ(0, count_of(*calls, "goal", 14));
    EXPECT_FALSE(is_null(key(r.result, "best")));
    for (const Value& e : items(key(dfs, "minimumRunExclusions")))
        EXPECT_EQ("goal", as_text(key(key(e, "program"), "terminalSupport")));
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
    EXPECT_TRUE(py_eq(json(R"({"purpose": "terminal", "stopOnFeasible": false, "rankEqualCost": false,
                               "oracleRejection": true, "numerical": "full_strength"})"),
                      r.frame_ends[1].policy()));
    EXPECT_TRUE(py_eq(json(R"({"source": "relaxed", "objective": {"axis": "X", "sense": "MAX"}})"),
                      key(r.frame_ends[1].options, "finalRoute")));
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
    EXPECT_TRUE(py_eq(json("[-0.5]"), array(incumbents)));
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
    EXPECT_TRUE(py_eq(json("[0.5, 0.7]"), key(goal, "decisionPoint")));
    EXPECT_TRUE(py_eq(filled_value(real(1.), duration_of(goal)), key(goal, "guideSeedYaw")));
}

// test_anchor_dfs.sneaking(s, parent, block, ticks, sneaks).
Value sneaking(const Value& s, const Value& parent, const std::string& block, std::int64_t ticks,
               const std::vector<std::int64_t>& sneaks) {
    const Value p = extend(s, parent, block, ticks);
    Array sneak = items(key(key(p, "profile"), "sneak"));
    for (std::int64_t t : sneaks) sneak.at(static_cast<std::size_t>(t)) = boolean(true);
    return set_key(p, "profile", set_key(key(p, "profile"), "sneak", array(std::move(sneak))));
}

// run_tree(generated=..., mid_choices=...) on the Python's scene with its faked generator: mid frames yield both
// equally timed mid arrivals, goal frames the 20-tick finish.
TEST(AnchorDFSTests, EveryFrameScoresItsWholeQueueThenTakesFewestTicksThenBestObjective) {
    Tree t;
    Object request = fields(anchor_policy_request());
    put(request, "maxTotalRunTicks", integer_value(60));
    put(request, "maxRunTicksPerJump", integer_value(60));
    t.request = object(std::move(request));
    t.anchor_search = json(R"({"anchors": ["mid"], "observability": true, "solveEveryDecisionLevels": 1})");
    t.seconds = 3;
    const Value s = scene();
    auto generated = std::make_shared<std::vector<std::vector<Value>>>();
    t.frame_source = [s, generated](const Value& target_scene, const std::vector<Value>& parents, Generation& generation,
                                    const DfsHooks::NodeEvaluator&) {
        generated->push_back(parents);
        const Value& parent = parents.at(0);
        std::vector<Value> choices;
        if (as_text(key(target_scene, "goalBlock")) == "mid")
            choices = {sneaking(s, parent, "mid", 10, {0}), sneaking(s, parent, "mid", 10, {})};
        else
            choices = {extend(s, parent, "goal", 20, duration_of(parent) == 11)};
        return cursor_source(generation, std::move(choices));
    };
    const TreeRun r = run_tree(t);
    // Python's calls also held node solves; the faked source makes none.
    ASSERT_TRUE(r.nodes.empty());
    Calls calls;
    for (const Leg& l : r.legs) calls.emplace_back(l.support, l.ticks);
    EXPECT_TRUE(py_eq(json(R"([["mid", 10], ["mid", 10]])"),
                      call_list(Calls(calls.begin(), calls.begin() + std::min<std::size_t>(2, calls.size())))));
    const auto first = std::find_if(generated->begin(), generated->end(),
                                    [](const std::vector<Value>& programs) { return support_of(programs.at(0)) == "mid"; });
    ASSERT_NE(generated->end(), first);
    EXPECT_EQ(0, sneaks(first->at(0)));
}

// The equally timed finishes of each finish frame are the scored one and its frame_best_reached reserve; the first
// dispatched finish scores 0 (Python's unsneaking one), the reserve -1; frameBestTick 20 becomes the shortest finish.
TEST(AnchorDFSTests, AConfirmedFinalFinishNeverRestoresAnEquallyTimedReserve) {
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
        EXPECT_TRUE(py_eq(integer_value(best_tick), key(key(e, "proof"), "frameBestTick")));
        EXPECT_FALSE(py_truthy(get_or_null(fields(e), "restored")));
    }
}

// calls 3 (two arrivals and one finish) becomes the reference run's anchor dispatches plus one.
TEST(AnchorDFSTests, TheBudgetEndConfirmsTheBestScoredFinish) {
    Tree t;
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
    EXPECT_TRUE(py_eq(json(R"(["frame_end_confirmed", 1])"), kinds.back()));
}

// Python's two listed finishes become the scored finish and its equally timed reserve; the frame-end sequence is
// checked from the first frame end on, later kinds all confirmed.
TEST(AnchorDFSTests, ARejectedFinishFallsBackToTheFramesNextOne) {
    Tree t;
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
    EXPECT_TRUE(py_eq(json(R"(["frame_end_confirmed", 0])"), kinds[0]));
    EXPECT_TRUE(py_eq(json(R"(["frame_end_rejected", 1])"), kinds[1]));
    EXPECT_TRUE(py_eq(json(R"(["frame_end_confirmed", 1])"), kinds[2]));
    for (std::size_t i = 3; i < kinds.size(); ++i) EXPECT_EQ("frame_end_confirmed", as_text(items(kinds[i])[0]));
    ASSERT_FALSE(is_null(key(r.result, "best")));
    EXPECT_EQ(-1.5, objective_of(key(r.result, "best")));
    EXPECT_EQ(1, r.counts("frameEndRejections"));
    Array restored;
    for (const Value& tr : r.transitions("restore_run")) restored.push_back(key(tr, "recovery"));
    EXPECT_TRUE(py_eq(json(R"([{"reason": "frame_best_failed", "frameBestTick": null}])"), array(restored)));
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
        log->emplace_back(support_of(p), candidate_key(p));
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
    EXPECT_TRUE(py_eq(key(key(resumed.result, "best"), "candidate"), key(key(again.result, "best"), "candidate")));
}

TEST(AnchorDFSTests, MoreJumpHistoryRemainsFirstClassAfterAnEarlierFinishSucceeds) {
    RecoveryRun rule;
    rule.reject_first = false;
    rule.include_setup = true;
    rule.finish_tick = 50;
    auto calls = std::make_shared<Calls>();
    const TreeRun r = run_tree(recovery_source_tree(rule, calls));
    EXPECT_GE(count_of(*calls, "goal", 24), 1);
    EXPECT_EQ(2, count_of(*calls, "finish", 50));
    EXPECT_EQ(0, count_of(*calls, "goal", 13));
    EXPECT_TRUE(py_eq(integer_value(0), key(key(r.result, "anchorSearch"), "runRestorations")));
    bool protected_more_jumps = false;
    for (const auto& [_, d] : fields(key(r.dfs(), "comparisonDecisions"))) {
        const Value reasons = key(d, "protectionReasons");
        protected_more_jumps = protected_more_jumps ||
                               (as_text(key(d, "action")) == "keep_protected" && contains_value(reasons, text("more_jump_inputs")));
    }
    EXPECT_TRUE(protected_more_jumps);
}

TEST(AnchorDFSTests, SuccessfulFinishNeverRestoresExtraHardJumpRuns) {
    RecoveryRun rule;
    rule.reject_first = false;
    auto calls = std::make_shared<Calls>();
    const TreeRun r = run_tree(recovery_source_tree(rule, calls));
    EXPECT_TRUE(py_eq(json(R"([["goal", 12], ["finish", 30]])"), call_list(*calls)));
    EXPECT_TRUE(py_eq(integer_value(0), key(key(r.result, "anchorSearch"), "runRestorations")));
    EXPECT_TRUE(py_eq(integer_value(2), key(key(r.result, "anchorSearch"), "runDeferrals")));
}

TEST(AnchorDFSTests, ADescendantFailingWithoutAnOracleRejectionRestoresDeferredRuns) {
    RecoveryRun rule;
    rule.oracle = false;
    auto calls = std::make_shared<Calls>();
    const TreeRun r = run_tree(recovery_source_tree(rule, calls));
    EXPECT_TRUE(py_eq(json(R"([["goal", 12], ["finish", 30], ["goal", 13], ["finish", 30]])"), call_list(*calls)));
    EXPECT_TRUE(py_eq(integer_value(1), key(key(r.result, "anchorSearch"), "runRestorations")));
}

// One finish frame's finishes, and no reserved program dispatched.
void expect_one_finish_frame(const TreeRun& r) {
    std::set<std::int64_t> finish_frames;
    for (const Leg& l : legs_to(r.legs, kFinish)) finish_frames.insert(l.frame);
    EXPECT_EQ(1u, finish_frames.size());
    for (const std::string& k : program_keys(r)) EXPECT_FALSE(dispatched(r.legs, k));
}

// The literal calls become one finish frame's finishes and no deferred program dispatched.
TEST(AnchorDFSTests, AnchorLegKeepsFallbacksWithoutSiblingRecords) {
    Recovery rule;
    rule.reject_first = false;
    rule.fallbacks = true;
    const TreeRun r = run_tree(recovery_tree(rule));
    expect_one_finish_frame(r);
    for (const char* group : {"frames", "stack"})
        for (const Value& f : items(key(r.dfs(), group)))
            for (const Value& record : items(key(f, "records"))) EXPECT_FALSE(py_truthy(get_or_null(fields(record), "variantOf")));
}

TEST(AnchorDFSTests, FailedFinishRestoresAFallbackBeforeSlowerRuns) {
    RecoveryRun rule;
    rule.fallbacks = true;
    auto calls = std::make_shared<Calls>();
    const TreeRun r = run_tree(recovery_source_tree(rule, calls));
    EXPECT_TRUE(py_eq(json(R"([["goal", 12], ["finish", 30], ["finish", 31]])"), call_list(*calls)));
    EXPECT_TRUE(py_eq(integer_value(0), key(key(r.result, "anchorSearch"), "runRestorations")));
    EXPECT_EQ(1u, r.transitions("restore_alternative").size());
    EXPECT_TRUE(py_eq(integer_value(31), key(key(key(r.result, "best"), "plan"), "ticks")));
}

// The setup arrival joins frame 0's saved queue (with_injected); best ticks are the accepted finish's duration instead of
// 51.
TEST(AnchorDFSTests, EveryFailedRecordKeepsItsFallbacks) {
    Recovery rule;
    rule.fallbacks = true;
    rule.reject_all = true;
    const auto [stopped, r] = with_injected(recovery_tree(rule), setup_arrival(prepare_scene(scene_f())));
    const Value dfs = r.dfs();
    Value frame = kNull;
    for (const char* group : {"frames", "stack"})
        for (const Value& f : items(key(dfs, group)))
            if (is_null(frame) && as_int(key(f, "index")) == 0) frame = f;
    ASSERT_FALSE(is_null(frame));
    Array chosen, restored;
    for (const Value& tr : items(key(dfs, "transitions"))) {
        if (as_text(key(tr, "kind")) == "choose" && py_equal(key(tr, "frame"), key(frame, "id"))) chosen.push_back(key(tr, "candidate"));
        if (as_text(key(tr, "kind")) == "restore_alternative") restored.push_back(key(tr, "candidate"));
    }
    ASSERT_GE(chosen.size(), 2u);
    const Array& failed = items(key(frame, "failedCandidates"));
    ASSERT_GE(failed.size(), 2u);
    EXPECT_TRUE(py_eq(array(Array(chosen.begin(), chosen.begin() + 2)), array(Array(failed.begin(), failed.begin() + 2))));
    ASSERT_FALSE(restored.empty());
    Value variant_of = kNull;
    for (const Value& record : items(key(frame, "records")))
        if (py_equal(key(record, "id"), restored[0])) variant_of = key(record, "variantOf");
    EXPECT_TRUE(py_eq(chosen[0], variant_of));
    ASSERT_FALSE(is_null(key(r.result, "best")));
    const std::vector<Leg> accepted = legs_to(concat(stopped.legs, r.legs), kFinish);
    ASSERT_FALSE(accepted.empty());
    EXPECT_EQ(accepted.back().ticks, as_int(key(key(key(r.result, "best"), "plan"), "ticks")));
}

// Not ported: test_external_resume_is_isolated_from_owned_internal_service pins copy.deepcopy; Values are immutable.

// ---- tests/unit/search/test_anchor_dfs.py's SideOutcomeNodeSolveTests.

// The faked iter_movement_programs is SolveCaseOptions::frame_source, handed the frame's real node evaluator.
TEST(SideOutcomeNodeSolveTests, TheForwardSlabBoostRowIsSlackAfterThreeRunTicksAndTightAfterFive) {
    REQUIRE_WORKER();
    // corridor-diagonal's measured state: on the start block's X- edge, moving -X+Z, before the target's Z- side.
    const Value raw = test::fixture("movement/side-variants/corridor-diagonal.json");
    const Value solved = key(key(raw, "sideVariant"), "solved");
    Object request = fields(key(raw, "request"));
    put(request, "initial",
        object(with(with(fields(at(request, "initial")), "position", key(solved, "position")), "velocity", key(solved, "velocity"))));
    const Value s = prepare_scene(object(std::move(request)));
    const auto generation_scene = std::make_shared<const GenerationScene>(s);
    const auto context = [&generation_scene](const Program& p, const Value& decision_point) {
        GenerationContext c;
        c.program = std::make_shared<const Program>(p);
        c.state = boundary_state(p);
        c.max_inputs = 40;
        c.threshold = Num{0., false};
        c.scene = generation_scene;
        c.decision_point = decision_point;
        return c;
    };
    // k same-face run ticks, then the slab boost entering the target's Z- side, as the frontier queues it.
    const auto forward = [&context](const Value& root_value, int k) {
        const Program root = program_from_value(root_value);
        Program p = root;
        for (int i = 0; i < k; ++i) {
            std::vector<Program> next;
            for (const MovementChoice& c : generate_choices("normal", context(p, kNull))) {
                if (c.profile.duration != 1 || std::any_of(c.profile.jump.begin(), c.profile.jump.end(), [](bool j) { return j; }))
                    continue;
                auto q = append_choice(p, c, 40);
                if (q && q->terminal_support.value == std::optional<std::string>("start")) next.push_back(std::move(*q));
            }
            if (next.size() != 1) throw std::runtime_error("ValueError: " + std::to_string(next.size()) + " run ticks");
            p = std::move(next[0]);
        }
        std::vector<MovementChoice> boosts;
        for (const MovementChoice& c : generate_choices("stepping", context(p, get_or_null(root.annotations, "decisionPoint"))))
            if (!c.profile.case_events.empty() && c.profile.case_events.back().movement_case == "slab_boost" && c.side_variant &&
                py_truthy(get_or_null(fields(*c.side_variant), "forward")))
                boosts.push_back(c);
        if (boosts.size() != 1) throw std::runtime_error("ValueError: " + std::to_string(boosts.size()) + " forward slab boosts");
        const auto appended = append_choice(p, boosts[0], 40);
        if (!appended) throw std::runtime_error("TypeError: the forward slab boost does not append");
        Object child = fields(to_value(*appended));
        for (const char* f : {"decisionPoint", "decisionVelocity", "decisionPointTick"})
            if (const Value* v = get(root.annotations, f)) put(child, f, *v);
        const Object tag = fields(*boosts[0].side_variant);
        put(child, "decisionNode", text("forward:" + std::to_string(k)));
        put(child, "decisionParent", get_or_null(root.annotations, "decisionNode"));
        put(child, "decisionDepth", integer_value(1));
        put(child, "lastSolvedDepth", integer_value(0));
        put(child, "needsNodeSolve", boolean(true));
        put(child, "sideVariant",
            object(with(tag, "row", object(with(fields(at(tag, "row")), "t1", integer_value(p.profile.duration))))));
        return object(std::move(child));
    };
    std::map<int, Value> found;
    SolveCaseOptions options;
    options.worker = worker();
    options.seconds = 60;
    options.frame_source = [&](const Value&, const std::vector<Value>& parents, Generation& generation,
                               const DfsHooks::NodeEvaluator& evaluate_node) {
        if (found.empty())
            for (int k : {3, 5}) {
                Value program = forward(parents.at(0), k);
                OrderedMap<Value> nodes;
                const Value result = evaluate_node(program, nodes);
                found[k] = array({get_or_null(fields(result), "status"), get_or_null(fields(result), "sideOutcome")});
            }
        return cursor_source(generation, {});
    };
    solve_case(object({{"request", s}, {"anchorSearch", json(R"({"anchors": []})")}}), options);
    // Measured in the production search: the row is 0.3309 clear after 3 run ticks and binds after 5.
    ASSERT_EQ(2u, found.size());
    EXPECT_TRUE(py_eq(json(R"(["feasible", "slack"])"), found.at(3)));
    EXPECT_TRUE(py_eq(json(R"(["feasible", "tight"])"), found.at(5)));
}


// ---- tests/unit/search/test_event_search.py's EventSearchTests case that drives the DFS (its other cases test the
// Python-only EventGuideAdapter).

// The real frontier's arrivals replace the faked one: "dispatched == [(mid, 10)]" becomes every dispatch an index-0 mid
// arrival, 10 becomes the choose transition's arrival, and max_solver_calls 2 becomes 100.
TEST(EventSearchTests, DeclaredAnchorGoalsSharePrefixAndPublishActualChildAtomically) {
    Tree t;
    t.request = json(R"({"version": 1, "sceneModel": "collision_boxes", "maxWallHits": 0,
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": 0},
        "startBlock": "start", "goalBlock": "goal", "geometryBounds": [-5, -5, -5, 10, 10, 5], "blocks": [
        {"id": "start", "boxes": [[0, 0, 0, 1, 1, 1]]}, {"id": "mid", "boxes": [[2, 0, 0, 3, 2, 1]]},
        {"id": "goal", "boxes": [[4, 0, 0, 5, 3, 1]]}], "movementSearch": {"types": ["normal"], "maxInputs": 30}})");
    t.anchor_search = json(R"({"anchors": ["mid"]})");
    t.motion = json(R"({"movementAfterSupportCheck": 0.5})");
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
        // A native decision check reads the plan's events (dfs.cpp:267); the Python run never node-solved.
        if (node)
            put(plan, "events", array({object({{"jump", integer_value(0)}, {"landed", integer_value(0)},
                                               {"landing", integer_value(n)}, {"runTicks", integer_value(0)}})}));
        const Value best = object({{"candidate", object({{"yaw", filled_value(real(0.), n)},
                                                         {"positions", filled_value(json("[0.5, 0.0]"), n + 1)},
                                                         {"velocity", filled_value(json("[0.0, 0.0]"), n + 1)},
                                                         {"objective", real(0.)}})},
                                   {"plan", object(std::move(plan))},
                                   {"profiles", array({key(p, "profile")})},
                                   {"allocation", json("[0]")},
                                   {"cost", integer_value(0)},
                                   {"route", json(R"({"source": "stub", "objective": {"axis": "X", "sense": "MAX"}})")}});
        return object({{"status", text("feasible")}, {"termination", text("done")}, {"best", best},
                       {"work", json(R"({"solverCalls": 1})")}, {"fullSceneValidated", boolean(true)}});
    };
    auto published = std::make_shared<std::vector<std::string>>();
    t.on_progress = [published, cancel = t.cancel](const Value& state) {
        Value chosen = kNull;
        for (const Value& tr : items(key(state, "transitions")))
            if (as_text(key(tr, "kind")) == "choose" && as_int(key(tr, "depth")) == 0) chosen = tr;
        if (is_null(chosen)) return;
        for (const auto& [_, d] : fields(key(state, "discovery"))) {
            const Value& parent = key(d, "parent");
            if (!is_null(parent) && py_equal(key(parent, "candidate"), key(chosen, "candidate"))) {
                published->push_back(as_text(key(d, "owner")));
                *cancel = true;
                return;
            }
        }
        throw std::out_of_range("StopIteration: no discovery entry for the chosen arrival");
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
    EXPECT_TRUE(py_eq(integer_value(8), key(dfs, "version")));
    const Value child_owner = key(key(dfs, "discovery"), published->front());
    EXPECT_TRUE(py_eq(integer_value(1), key(child_owner, "index")));
    const std::vector<Value> chosen = r.transitions("choose");
    ASSERT_FALSE(chosen.empty());
    EXPECT_TRUE(py_eq(key(chosen.front(), "arrival"), key(key(items(key(child_owner, "parents")).at(0), "profile"), "duration")));
    Value root = kNull;
    for (const auto& [_, d] : fields(key(dfs, "discovery")))
        if (is_null(root) && is_null(key(d, "parent"))) root = d;
    ASSERT_FALSE(is_null(root));
    std::size_t mid = 0;
    for (const char* group : {"stack", "goalQueue"})
        for (const Value& f : items(key(dfs, group)))
            mid += py_equal(key(f, "owner"), key(root, "owner")) && as_text(key(key(f, "goal"), "block")) == "mid";
    EXPECT_EQ(1u, mid);
    EXPECT_NO_THROW(dumps(dfs, false, false));
}

}  // namespace
}  // namespace pkc
