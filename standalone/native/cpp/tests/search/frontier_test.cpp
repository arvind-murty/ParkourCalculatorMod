// tests/unit/search/test_anchor_search.py: AnchorSearchTests' restore_alternatives cases. The Python state dict
// becomes the typed Continuation with only the fields restore_alternatives reads. The persistent_programs cases run
// the native Frontier with the hooks the Python passes and a NodeSearch whose screen is the Python's (none here).
#include "pkc/search/frontier.hpp"

#include <chrono>
#include <initializer_list>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/dfs_state.hpp"
#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

Value node(const Value& name) { return object({{"decisionNode", name}}); }
Value node(const char* name) { return node(text(name)); }

Value programs(const std::vector<Value>& items) { return array(Array(items.begin(), items.end())); }

HeldAlternative held(std::vector<Value> programs, std::optional<std::vector<Nullable<std::string>>> watch = std::nullopt) {
    HeldAlternative h;
    h.programs = std::move(programs);
    h.watch = std::move(watch);
    return h;
}

Nullable<std::string> named(const char* name) { return Nullable<std::string>{std::string(name)}; }

OrderedMap<Nullable<std::string>> parents(std::initializer_list<std::pair<const char*, const char*>> rows) {
    OrderedMap<Nullable<std::string>> out;
    for (const auto& [child, parent] : rows) out[child] = parent ? named(parent) : Nullable<std::string>{};
    return out;
}

// dict(pending=[], ready=[], expansion=None, nodeInFlight=None, succeededNodes=[], decisionParents=..., alternatives=...).
Continuation state(OrderedMap<Nullable<std::string>> decision_parents, OrderedMap<HeldAlternative> alternatives) {
    Continuation s;
    s.succeeded_nodes.emplace();
    s.decision_parents = std::move(decision_parents);
    s.alternatives = std::move(alternatives);
    return s;
}

bool restore(Continuation& s, const std::vector<Value>& extra_live = {}) { return restore_alternatives(s, extra_live, {}); }

Value value_of(const HeldAlternative& h) {
    Array restored;
    for (const std::string& r : h.restored) restored.push_back(text(r));
    Object out{{"programs", programs(h.programs)}, {"restored", array(restored)}, {"next", integer_value(h.next)}};
    if (h.watch) {
        Array watch;
        for (const auto& w : *h.watch) watch.push_back(w.value ? text(*w.value) : kNull);
        out.emplace_back("watch", array(watch));
    }
    if (h.side) {
        Array side;
        for (const std::string& s : *h.side) side.push_back(text(s));
        out.emplace_back("side", array(side));
    }
    return object(out);
}

// json.loads(json.dumps(state)): the continuation saved and read back inside a DfsState (frames -> generation ->
// report -> continuation), the only codec the headers expose, through JSON text.
Continuation saved_and_resumed(const Continuation& continuation) {
    DfsState state;
    auto frame = std::make_shared<Frame>();
    frame->generation.report.emplace();
    frame->generation.report->continuation = continuation;
    state.frames.push_back(frame);
    const DfsState resumed = dfs_state_from_value(loads(dumps(to_value(state), false, true)));
    return resumed.frames.at(0)->generation.report.value().continuation;
}

TEST(AnchorSearchTests, HeldAlternativesRestoreOneAtATimeWhenTheirBranchDies) {
    const auto fresh = [] {
        OrderedMap<HeldAlternative> alternatives;
        alternatives["N"] = held({node("a0"), node("a1")});
        return state(parents({{"N", "P"}, {"c", "N"}, {"g", "c"}, {"a0", "P"}, {"a1", "P"}, {"x", "a0"}}),
                     std::move(alternatives));
    };
    Continuation s = fresh();
    s.pending = {node("g")};
    EXPECT_FALSE(restore(s));
    Continuation other = fresh();
    EXPECT_FALSE(restore(other, {node("c")}));
    other = fresh();
    other.succeeded_nodes = std::vector<std::string>{"N"};
    EXPECT_FALSE(restore(other));
    s.pending.clear();
    EXPECT_TRUE(restore(s));
    EXPECT_TRUE(py_eq(programs({node("a0")}), programs(s.pending)));
    // The restored alternative's own subtree keeps the next one held, also across a saved resume.
    s = saved_and_resumed(s);
    s.pending = {node("x")};
    EXPECT_FALSE(restore(s));
    s.pending.clear();
    EXPECT_TRUE(restore(s));
    EXPECT_TRUE(py_eq(programs({node("a1")}), programs(s.pending)));
    s.pending.clear();
    EXPECT_FALSE(restore(s));
    const HeldAlternative* n = s.alternatives->find("N");
    ASSERT_NE(nullptr, n);
    EXPECT_TRUE(py_eq(object({{"programs", programs({node("a0"), node("a1")})}, {"restored", json(R"(["a0", "a1"])")},
                              {"next", integer_value(2)}}),
                      value_of(*n)));
}

TEST(AnchorSearchTests, WatchedAlternativesWaitForEveryWatchedBranch) {
    const auto fresh = [] {
        OrderedMap<HeldAlternative> alternatives;
        alternatives["R"] = held({node("R")}, std::vector<Nullable<std::string>>{named("o1"), named("o2")});
        return state(parents({{"R", "P"}, {"o1", "P"}, {"o2", "P"}, {"c", "o2"}}), std::move(alternatives));
    };
    Continuation s = fresh();
    s.pending = {node("o1")};
    EXPECT_FALSE(restore(s));
    s = fresh();
    s.ready = {node("c")};
    EXPECT_FALSE(restore(s));
    s = fresh();
    s.succeeded_nodes = std::vector<std::string>{"o2", "P"};
    EXPECT_FALSE(restore(s));
    // The parent P staying alive through other children does not hold the reserve back.
    s = fresh();
    s.pending = {node("P")};
    EXPECT_TRUE(restore(s));
    EXPECT_TRUE(py_eq(programs({node("P"), node("R")}), programs(s.pending)));
}

TEST(AnchorSearchTests, AnUnreleasedReserveKeepsItsNodeFromBeingExhausted) {
    // The search passes its reserves as markers at the node that reserved them (user, 2026-11-24).
    const auto fresh = [] {
        OrderedMap<HeldAlternative> alternatives;
        alternatives["hop"] = held({node("hop")}, std::vector<Nullable<std::string>>{named("N")});
        return state(parents({{"N", "P"}, {"c", "N"}}), std::move(alternatives));
    };
    Continuation s = fresh();
    EXPECT_FALSE(restore(s, {node("N")}));
    s = fresh();
    EXPECT_FALSE(restore(s, {node("c")}));
    s = fresh();
    EXPECT_TRUE(restore(s, {node("P")}));
    EXPECT_TRUE(py_eq(programs({node("hop")}), programs(s.pending)));
}

TEST(AnchorSearchTests, AlternativesHeldOnOneNodeComeBackInQueuePriorityOrder) {
    const auto timed = [](const char* name, std::int64_t T) {
        return object({{"decisionNode", text(name)}, {"T", integer_value(T)}});
    };
    OrderedMap<HeldAlternative> alternatives;
    alternatives["long"] = held({timed("long", 12)}, std::vector<Nullable<std::string>>{named("P")});
    alternatives["short"] = held({timed("short", 2)}, std::vector<Nullable<std::string>>{named("P")});
    Continuation s = state(parents({{"long", "P"}, {"short", "P"}}), std::move(alternatives));
    EXPECT_TRUE(restore_alternatives(s, {}, [](const Value& p, const std::string& identity) {
        return array({key(p, "T"), text(identity)});
    }));
    EXPECT_TRUE(py_eq(programs({timed("short", 2)}), programs(s.pending)));
}

TEST(AnchorSearchTests, AnAlternativeHeldAtTheFrameStartWaitsForTheWholeFrame) {
    const auto fresh = [] {
        OrderedMap<HeldAlternative> alternatives;
        alternatives["hop"] = held({node("hop")}, std::vector<Nullable<std::string>>{named(kFrameStart)});
        return state(parents({{"c", nullptr}}), std::move(alternatives));
    };
    Continuation s = fresh();
    s.pending = {node("c")};
    EXPECT_FALSE(restore(s));
    s = fresh();
    s.pending = {node(kNull)};
    EXPECT_FALSE(restore(s));
    s = fresh();
    EXPECT_FALSE(restore(s, {node(kFrameStart)}));
    s = fresh();
    s.succeeded_nodes = std::vector<std::string>{kFrameStart};
    EXPECT_FALSE(restore(s));
    s = fresh();
    EXPECT_TRUE(restore(s));
    EXPECT_TRUE(py_eq(programs({node("hop")}), programs(s.pending)));
}


// tests/support/checkpoint_guidance.flat_scene().
Value flat_scene() {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-10, -5, -10, 20, 12, 10],
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0.25, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "start", "goalBlock": "goal", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]}, {"id": "goal", "boxes": [[5, 0, -1, 6, 1, 1]]}],
        "movementSearch": {"types": ["normal"], "maxInputs": 30, "maxPrefixes": 96, "maxQueuedPrefixes": 128,
                           "maxChoicesPerType": 16}})"));
}

// movement/program.empty_program(initial, threshold=0.) for a scene's vector initial state, as the Python's dict (the
// native one is private to search/application.cpp).
Object empty_program(const Value& initial) {
    const Object& i = fields(initial);
    const Value* ground = get(i, "onGround");
    const Value* hit = get(i, "previousHorizontalCollision");
    const Value scalar = object({{"position", items(at(i, "position")).at(1)},
                                 {"velocity", items(at(i, "velocity")).at(1)},
                                 {"onGround", ground ? *ground : boolean(true)},
                                 {"previousHorizontalCollision", hit ? *hit : boolean(false)}});
    const Object& s = fields(scalar);
    Object profile = fields(json(R"({"duration": 0, "jump": [], "sneak": [], "ladderTicks": [false], "contacts": [],
        "contactEvents": [], "caseEvents": [], "positionConstraints": [], "generatedUnits": [],
        "composition": "movement_program", "landingPhase": "post"})"));
    put(profile, "position", array({at(s, "position")}));
    put(profile, "velocity", array({at(s, "velocity")}));
    put(profile, "grounded", array({at(s, "onGround")}));
    Object program = fields(json(R"({"ladderEvents": [], "movementUnits": [], "terminal": "open",
        "terminalSupport": null, "interactions": 0, "trace": null, "threshold": 0.0})"));
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program;
}

// persistent_programs(scene, settings, report, initial_programs, threshold=0., node_evaluator, policy_context,
// deadline) with no screen, program filter, run policy or context adapter: the native Frontier's hooks are those
// defaults (every program eligible, no live programs, no ordinary decision, no DFS state changes) and its NodeSearch
// has a neutral frame (no incumbent, latch, anchor or guide leg) whose screen passes every proposal.
struct FrontierRun {
    Value scene;
    InteractionGate gate;
    AnchorScene anchors;
    std::function<std::vector<MovementChoice>(const std::string&, const GenerationContext&)> choices;
    std::function<Value(Value& program, OrderedMap<Value>& nodes)> evaluate;
    double seconds = 2;

    explicit FrontierRun(const Value& s) : scene(s), gate(s), anchors(s) {}

    NodeSearch node_search() {
        NodeSearch search;
        NodeFrame& f = search.frame;
        f.scene = scene;
        f.goal_block = as_text(key(scene, "goalBlock"));
        f.goal_blocks = {f.goal_block};
        f.task_block = f.goal_block;
        f.hard_latches = json("{}");
        f.transfers = json("{}");
        f.guide_plan = json(R"({"anchors": ["start", "goal"], "points": []})");  // hard_bound names the start→goal pair
        f.max_inputs = as_int(key(movement_settings(scene), "maxInputs"));
        for (const Value& t : items(key(movement_settings(scene), "types"))) f.types.push_back(as_text(t));
        f.policy_context = json(R"({"version": 1})");
        search.gate = &gate;
        search.anchors = &anchors;
        search.choices_fn = choices;
        search.screen_fn = [](Program&, NodeEffects&) { return Value{nullptr}; };
        return search;
    }

    Frontier frontier(Generation& generation, const Value& settings, std::vector<Value> initial) {
        FrontierOptions options;
        options.scene = scene;
        options.settings = settings;
        options.initial_programs = std::move(initial);
        options.policy_context = json(R"({"version": 1})");
        options.threshold = 0.;
        options.comparison_policy = kComparisonPolicyVersion;
        FrontierHooks hooks;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
        hooks.budget = [deadline] {
            if (std::chrono::steady_clock::now() >= deadline) throw Timeout("deadline");
        };
        hooks.priority = [](const Value& p, const std::string& identity) {  // processing_key
            return priority_key(comparison_label(program_from_value(p), 0, std::nullopt, identity, "ordinary", {}, {}));
        };
        hooks.eligible = [](Value&) { return true; };
        hooks.live_programs = [] { return std::vector<Value>{}; };
        hooks.evaluate_node = evaluate;
        hooks.node_search = [this](Value&) { return node_search(); };
        hooks.apply = [](const NodeEffects&, const Value&) {};
        hooks.ordinary = [](const Value&) { return false; };
        hooks.termination = [] { return Value{nullptr}; };
        return Frontier(generation, std::move(options), std::move(hooks));
    }
};

TEST(AnchorSearchTests, ActualLandingClockBindsBeforeUnusedSuffixAndDropsOwnedFutureRows) {
    const Value s = flat_scene();
    Object root = empty_program(key(s, "initial"));
    put(root, "terminalSupport", text("start"));
    Value goal{nullptr};
    for (const Value& b : items(key(s, "blocks")))
        if (as_text(key(b, "id")) == "goal") {
            goal = b;
            break;
        }
    ASSERT_FALSE(is_null(goal));  // next(...) raises StopIteration
    const Value solids = key(key(s, "collisionScene"), "solids");
    const Array& box = items(items(solids).at(static_cast<std::size_t>(as_int(key(goal, "solidIndex")))));
    Box typed;
    for (std::size_t i = 0; i < 6; ++i) typed[i] = num(box.at(i));
    const Value expanded = expanded_face(box, 1, Num{1e-6, false});
    const Array& face = items(expanded);
    Region region;
    for (std::size_t i = 0; i < 4; ++i) region[i] = num(face.at(i));
    GenerationContext threshold;
    threshold.threshold = Num{0., false};
    ChoiceParts parts;
    parts.vertical = {VerticalContact{12, -1, Num{1., false}, std::nullopt, std::nullopt, std::nullopt, std::nullopt}};
    ContactEvent finite;
    finite.offset = 11;
    finite.axis = "Y";
    finite.direction = -1;
    finite.boxes = std::vector<Box>{typed};
    finite.surface = Nullable<std::string>{};
    finite.regions = std::vector<Region>{region};
    parts.finite = {finite};
    parts.constraints = {PositionConstraint{"GE", "X", std::string("future-owned"), Num{100., false}, 13, std::nullopt}};
    std::optional<MovementChoice> choice =
        event_choice(threshold, "normal", boundary_state(program_from_value(object(root))), 13, true, parts);
    ASSERT_TRUE(choice.has_value());
    // The future row belongs to a later event, not the achieved landing.
    choice->profile.constraint_owners = std::vector<std::int64_t>{13};
    FrontierRun run(s);
    bool generated = false;  // patch(generate_choices, return_value=iter([choice])): one iterator for every call
    run.choices = [&](const std::string&, const GenerationContext&) {
        if (generated) return std::vector<MovementChoice>{};
        generated = true;
        return std::vector<MovementChoice>{*choice};
    };
    run.evaluate = [](Value&, OrderedMap<Value>&) -> Value {
        ADD_FAILURE() << "Arrival should use mandatory anchor solve";
        throw std::runtime_error("Arrival should use mandatory anchor solve");
    };
    Generation generation;
    Frontier source = run.frontier(generation, movement_settings(s), {object(root)});
    const std::optional<Value> p = source.next();
    source.close();
    ASSERT_TRUE(p.has_value());  // next(source) raises StopIteration
    EXPECT_TRUE(py_eq(integer_value(12), key(key(*p, "profile"), "duration")));
    EXPECT_TRUE(py_eq(text("goal"), key(*p, "terminalSupport")));
    EXPECT_TRUE(py_eq(json("[]"), key(key(*p, "profile"), "positionConstraints")));
}
}  // namespace
}  // namespace pkc
