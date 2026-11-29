// tests/unit/search/test_anchor_search.py: AnchorSearchTests and SideVariantFrontierTests. The Python state dict
// becomes the typed Continuation with only the fields restore_alternatives reads. The persistent_programs cases run
// the native Frontier with the hooks the Python passes and a NodeSearch whose screen is the Python's. Where the Python
// generates without a gate (interactionGate=None), the native frontier runs the real gate, which prunes choices the
// gate-free generation proposes; those tests move a block or the start state so the move they test exists.
#include "pkc/search/frontier.hpp"

#include <algorithm>
#include <chrono>
#include <functional>
#include <initializer_list>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/dfs_state.hpp"
#include "schema.hpp"
#include "search/application_internal.hpp"
#include "support/search.hpp"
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

using test::saved_and_resumed;

// take_first(items, key) is the frontier's take with `key` as its priority hook; nothing else of the frontier runs.
Frontier taking(Generation& generation, std::function<Value(const Value& program, const std::string& identity)> priority) {
    FrontierOptions options;
    options.scene = test::flat_scene();
    options.settings = movement_settings(options.scene);
    FrontierHooks hooks;
    hooks.priority = std::move(priority);
    return Frontier(generation, std::move(options), std::move(hooks));
}

TEST(AnchorSearchTests, TakePopsTheSmallestKeyWithListOrderBreakingTies) {
    Generation generation;
    Frontier frontier = taking(generation, [](const Value& p, const std::string& identity) {
        return array({key(p, "T"), integer_value(-std::get<std::int64_t>(key(p, "J").data)), text(identity)});
    });
    const std::vector<std::pair<Value, Value>> cases{
        {json(R"([{"T": 3, "J": 1, "id": "a"}, {"T": 2, "J": 1, "id": "z"}, {"T": 2, "J": 2, "id": "y"},
                  {"T": 2, "J": 2, "id": "b"}])"),
         text("y")},
        {json(R"([{"T": 5, "J": 0, "id": "q"}, {"T": 4, "J": 0, "id": "p"}])"), text("p")},
        {json(R"([{"T": 1, "J": 0, "id": "same"}, {"T": 1, "J": 0, "id": "same", "copy": true}])"), kNull}};
    for (const auto& [listed, expected] : cases) {
        const Array& all = items(listed);
        std::vector<Value> queue(all.begin(), all.end());
        const Value taken = frontier.take(queue);
        std::optional<std::size_t> wanted;
        for (std::size_t i = 0; i < all.size() && !wanted; ++i)
            if (is_null(expected) ? i == 0 : py_equal(key(all[i], "id"), expected)) wanted = i;
        ASSERT_TRUE(wanted.has_value());
        // assertIs: Values have no identity, so the item is matched by value, which no other item in its list shares.
        for (std::size_t i = 0; i < all.size(); ++i)
            if (i != *wanted) ASSERT_FALSE(py_equal(all[i], all[*wanted]));
        EXPECT_TRUE(py_eq(all[*wanted], taken));
        EXPECT_EQ(all.size() - 1, queue.size());
    }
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


using test::flat_scene;

using test::FrontierRun;

using test::local_counts;
using test::number;

// persistent_programs' default seed: empty_program(scene['initial']) on the start block.
Value root(const Value& scene) {
    Object r = fields(empty_program(key(scene, "initial"), 0.));
    put(r, "terminalSupport", key(scene, "startBlock"));
    return object(r);
}

// AnchorSearchTests.frontier: flat_scene with maxPrefixes=limit, maxInputs=60, policy context {version 1, span 0} and
// a 3 s deadline. The program_filter (at most two run ticks, then the start→goal transfer check once latched) is the
// frame's maxTotalRunTicks cap and hard latch, which NodeSearch::eligible applies when a child is proposed and, wired
// as the DFS wires it, when it is taken. The Python drops the gate (interactionGate=None); here the real gate runs.
struct AnchorFrontier {
    FrontierRun run;
    Generation generation;
    std::optional<Frontier> source;

    AnchorFrontier(std::function<Value(Value&, OrderedMap<Value>&)> evaluate,
                   const std::optional<Continuation>& continuation = std::nullopt, std::int64_t limit = 15,
                   bool latched = false)
        : run(flat_scene()) {
        run.evaluate = std::move(evaluate);
        run.caps = fields(json(R"({"maxTotalRunTicks": 2})"));
        run.latched = latched;
        run.eligible = [this](Value& p) { return run.node_eligible(p); };
        run.policy_context = json(R"({"version": 1, "span": 0})");
        run.seconds = 3;
        if (continuation) generation.report.emplace().continuation = *continuation;
        Object cfg = fields(movement_settings(run.scene));
        put(cfg, "maxPrefixes", integer_value(limit));
        put(cfg, "maxInputs", integer_value(60));
        source.emplace(run.frontier(generation, object(cfg), {root(run.scene)}));
    }

    std::vector<Value> list() {  // try: list(source) finally: source.close()
        std::vector<Value> out;
        while (std::optional<Value> p = source->next()) out.push_back(*p);
        source->close();
        return out;
    }

    const Continuation& state() const { return generation.report.value().continuation; }  // report['continuation']
};

Value feasible(Value& p) { return object({{"status", text("feasible")}, {"program", p}}); }

TEST(AnchorSearchTests, FrontierRestoresAHeldAlternativeAfterTheWinnerSubtreeIsRejected) {
    std::vector<Value> calls;
    AnchorFrontier source(
        [&calls](Value& p, OrderedMap<Value>&) -> Value {
            calls.push_back(key(p, "decisionParent"));
            if (calls.size() == 1) {
                Object held = fields(p);
                erase(held, "needsNodeSolve");
                // A held alternative differs from the winner in its retained rows.
                Object profile = fields(key(p, "profile"));
                Array rows = items(key(key(p, "profile"), "positionConstraints"));
                rows.push_back(json(R"({"mode": "X", "t1": 1, "cmp": "GE", "rhs": -1e6, "name": "held"})"));
                put(profile, "positionConstraints", array(rows));
                if (const Value* owners = get(profile, "constraintOwners")) {
                    Array o = items(*owners);
                    o.push_back(integer_value(0));
                    put(profile, "constraintOwners", array(o));
                }
                put(held, "profile", object(profile));
                put(held, "decisionNode", text("held:0"));
                put(held, "alternativeOf", key(p, "decisionNode"));
                return object({{"status", text("feasible")}, {"program", p}, {"alternatives", array({object(held)})}});
            }
            return object({{"status", text(test::is(key(p, "decisionParent"), "held:0") ? "feasible" : "oracle_rejected")},
                           {"program", p}});
        },
        std::nullopt, 30);
    source.list();
    ASSERT_GE(calls.size(), 2u);  // the first evaluation returned the alternative and the search went on
    ASSERT_TRUE(source.state().alternatives.has_value());
    const OrderedMap<HeldAlternative>& held = *source.state().alternatives;
    ASSERT_EQ(1u, held.items.size());  // winner, = held
    const HeldAlternative& winner = held.items.front().second;
    EXPECT_EQ((std::vector<std::string>{"held:0"}), winner.restored);
    bool restored = false;
    for (const Value& c : calls) restored = restored || test::is(c, "held:0");
    EXPECT_TRUE(restored);
}

TEST(AnchorSearchTests, MultipleSameBlockJumpsGeneratedAndNoSolveForRunTicks) {
    std::vector<Value> calls;
    AnchorFrontier source(
        [&calls](Value& p, OrderedMap<Value>&) {
            calls.push_back(p);
            return feasible(p);
        },
        std::nullopt, 30);
    const std::vector<Value> programs = source.list();
    ASSERT_FALSE(calls.empty());
    bool hop = false;
    for (const Value& p : calls) hop = hop || local_counts(p).J >= 2;
    EXPECT_TRUE(hop);
    EXPECT_FALSE(programs.empty());
    // Run ticks can construct longer preparations but never dispatch by themselves.
    for (const Value& p : calls) EXPECT_GE(local_counts(p).J, 1);
    for (const Value& p : calls) EXPECT_GE(as_int(key(p, "decisionDepth")), 1);
}

TEST(AnchorSearchTests, EveryPrunedChildNamesTheNodeWhoseExpansionGeneratedIt) {
    std::set<std::string> expanded{dumps(kNull, false, true)};
    AnchorFrontier source(
        [&expanded](Value& p, OrderedMap<Value>&) {
            expanded.insert(dumps(key(p, "decisionNode"), false, true));
            return feasible(p);
        },
        std::nullopt, 30);
    source.list();
    const Continuation& state = source.state();
    std::vector<Value> rejected;
    for (const Value& x : state.exclusions)
        if (test::is(key(key(x, "proof"), "reason"), "search_policy")) rejected.push_back(x);
    // A fixed filter (at most two run ticks) rejects children only as they are generated; the root has no decision node.
    EXPECT_EQ(static_cast<std::int64_t>(rejected.size()), state.policy_rejections);
    EXPECT_FALSE(rejected.empty());
    for (const Value& x : state.exclusions) EXPECT_TRUE(expanded.count(dumps(key(x, "node"), false, true))) << dumps(x, false, true);
}

TEST(AnchorSearchTests, RejectedChildPreservesParentAndOtherChildren) {
    std::vector<Value> queried;
    AnchorFrontier source(
        [&queried](Value& p, OrderedMap<Value>&) {
            queried.push_back(array({key(p, "decisionNode"), key(p, "decisionParent")}));
            return object({{"status", text("oracle_rejected")}, {"program", p}});
        },
        std::nullopt, 4);
    const std::vector<Value> programs = source.list();
    EXPECT_GT(queried.size(), 1u);
    EXPECT_FALSE(programs.empty()) << "Rejected local-hop child swallowed the direct goal sibling";
    const std::vector<Value>& pending = source.state().pending;
    if (!pending.empty()) EXPECT_EQ(nullptr, get(fields(pending[0]), "status"));
}

TEST(AnchorSearchTests, LearnedLatchAndResumeKeepSourceSetupHopsInTheActualSource) {
    std::vector<Value> calls;
    const auto evaluate = [&calls](Value& p, OrderedMap<Value>&) {
        calls.push_back(p);
        return feasible(p);
    };
    Continuation saved;
    std::int64_t first_rejections = 0;
    {
        AnchorFrontier source(evaluate);
        const std::optional<Value> first = source.source->next();
        source.source->close();
        ASSERT_TRUE(first.has_value());  // next(source) raises StopIteration
        EXPECT_EQ(1, local_counts(*first).J);
        saved = test::saved_and_resumed(source.state());
        first_rejections = source.state().policy_rejections;
    }
    AnchorFrontier resumed(evaluate, saved, 30, true);
    // The resumed run applies the latch: its frame holds it and its filter rejects more children.
    ASSERT_NE(nullptr, get(fields(resumed.run.node_search().frame.hard_latches), "start→goal"));
    const std::vector<Value> programs = resumed.list();
    EXPECT_GT(resumed.state().policy_rejections, first_rejections);
    bool hop = false;
    for (const Value& p : programs) hop = hop || local_counts(p).J >= 2;
    EXPECT_TRUE(hop);
    bool start_hop = false;
    for (const Value& p : calls) start_hop = start_hop || (test::is(key(p, "terminalSupport"), "start") && local_counts(p).J >= 1);
    EXPECT_TRUE(start_hop);
}

TEST(AnchorSearchTests, SuspendedExactChildResumesSameChoiceBeforeSiblings) {
    std::vector<Value> calls;
    AnchorFrontier source([&calls](Value& p, OrderedMap<Value>&) {
        calls.push_back(key(p, "decisionNode"));
        p = object(with(fields(p), "repairState", json(R"({"marker": "unfinished"})")));
        return object({{"status", text("suspended")}, {"program", p}});
    });
    source.list();
    const Continuation saved = test::saved_and_resumed(source.state());
    ASSERT_TRUE(saved.node_in_flight.has_value());  // saved['nodeInFlight'] raises KeyError
    EXPECT_TRUE(py_eq(text("unfinished"), key(key(*saved.node_in_flight, "repairState"), "marker")));
    ASSERT_FALSE(calls.empty());  // calls[0] raises IndexError
    std::size_t resumed_calls = 0;
    AnchorFrontier resumed(
        [&calls, &resumed_calls](Value& p, OrderedMap<Value>&) {
            ++resumed_calls;
            EXPECT_TRUE(py_eq(calls[0], key(p, "decisionNode")));
            EXPECT_TRUE(py_eq(text("unfinished"), key(key(p, "repairState"), "marker")));
            return object({{"status", text("suspended")}, {"program", p}});
        },
        saved);
    resumed.list();
    EXPECT_GE(resumed_calls, 1u);  // the resumed run evaluates the node in flight first
}

TEST(AnchorSearchTests, ActualLandingClockBindsBeforeUnusedSuffixAndDropsOwnedFutureRows) {
    const Value s = flat_scene();
    Object root = fields(empty_program(key(s, "initial"), 0.));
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

// SideVariantFrontierTests.side: the side a step or slab boost enters by, its last keep-outside row (None: empty).
std::optional<std::string> side(const Program& p) {
    const PositionConstraint* last = nullptr;
    for (const PositionConstraint& r : p.profile.position_constraints)
        if (r.name == std::string("case:outside")) last = &r;
    if (!last) return std::nullopt;
    return last->mode + (last->cmp == "LE" ? "-" : "+");
}
std::optional<std::string> side(const Value& p) { return side(program_from_value(p)); }

// SideVariantFrontierTests.held: the sides of the held side alternatives not yet restored, sorted.
Value held_sides(const Continuation& state) {
    std::vector<std::string> out;
    for (const auto& [node, h] : state.alternatives.value().items)
        if (h.side && !h.next) out.push_back(as_text(key(key(h.programs.at(0), "sideVariant"), "side")));
    std::sort(out.begin(), out.end());
    Array list;
    for (const std::string& s : out) list.push_back(text(s));
    return array(list);
}

Value sorted_texts(const Array& values) {  // sorted(values) of str values
    std::vector<std::string> out;
    for (const Value& v : values) out.push_back(as_text(v));
    std::sort(out.begin(), out.end());
    Array list;
    for (const std::string& s : out) list.push_back(text(s));
    return array(list);
}

Value slice(const Array& values, std::size_t from, std::size_t to) {  // values[from:to]
    from = std::min(from, values.size());
    to = std::min(to, values.size());
    return array(Array(values.begin() + static_cast<std::ptrdiff_t>(from), values.begin() + static_cast<std::ptrdiff_t>(std::max(from, to))));
}

enum class Live { none, forwards, alternatives };  // live=False, True, 'alternative'

struct SideOptions {  // SideVariantFrontierTests.frontier's arguments
    std::string name;
    std::map<std::string, std::string> outcomes;
    std::string movement_case = "slab_boost";
    Live live = Live::none;
    std::function<Value(const Program&)> screen;
    std::optional<std::string> drop;
    std::optional<Continuation> continuation;
    bool alternative = false;
    std::int64_t max_prefixes = 100;
};

struct SideRun {
    Array log;
    Continuation state;
    std::vector<Value> emitted;
    std::string termination;
};

// The fixture's request with the decision start state moved: from the fixture's own start the real gate drops the
// gate-free one-tick children the Python harness (interactionGate=None) expands, so no side is generated there.
Value moved_request(const std::string& name, const Value& request) {
    if (name == "corridor-long") return test::replaced(request, {"initial", "position", "2"}, real(3.2));
    if (name == "two-forward-plus-side")
        return test::replaced(test::replaced(request, {"initial", "position", "0"}, real(.5)), {"initial", "position", "2"},
                              real(3.3));
    if (name == "forward-goal") return test::replaced(request, {"initial", "position", "2"}, real(3.4));
    return request;
}

// SideVariantFrontierTests.frontier: the root decision is the null-gate one-tick non-jump child on the start block with
// the start as its decision point, and only its one-tick step or slab boost children are kept. The Python's
// context_adapter forward (the fixture leg's moves, margin .3) is expansion_context's forward from a guide leg along
// that leg; its program_filter `keep` is the NodeSearch screen when a child is proposed and `eligible` when taken.
SideRun side_frontier(const SideOptions& o) {
    const Value raw = test::fixture("movement/side-variants/" + o.name + ".json");
    const Value s = prepare_scene(moved_request(o.name, key(raw, "request")));
    const std::string start_block = as_text(key(s, "startBlock"));
    Object start_value = fields(empty_program(key(s, "initial"), 0.));
    put(start_value, "terminalSupport", text(start_block));
    const Program start = program_from_value(object(start_value));
    GenerationContext context;
    context.program = std::make_shared<const Program>(start);
    context.state = boundary_state(start);
    context.max_inputs = 40;
    context.threshold = Num{0., false};
    context.scene = std::make_shared<const GenerationScene>(s);
    std::optional<Program> root;
    for (const MovementChoice& choice : generate_choices("normal", context)) {
        if (choice.profile.duration != 1 || std::find(choice.profile.jump.begin(), choice.profile.jump.end(), true) != choice.profile.jump.end())
            continue;
        std::optional<Program> child = append_choice(start, choice, 40);
        if (child && child->terminal_support.value == start_block) {
            root = std::move(child);
            break;
        }
    }
    if (!root) throw std::runtime_error("StopIteration: no one-tick root child");
    const Array& position = items(key(key(s, "initial"), "position"));
    Object root_value = fields(to_value(*root));
    put(root_value, "decisionPoint", array({position.at(0), position.at(2)}));
    std::map<std::string, int> taken;
    const auto keep = [&o, &taken](const Program& p) {
        std::vector<std::string> cases;
        for (const CaseEvent& e : p.profile.case_events) cases.push_back(e.movement_case);
        const bool ok = (p.profile.duration == 1 && cases.empty()) ||
                        (p.profile.duration == 2 && cases == std::vector<std::string>{o.movement_case});
        if (ok && o.drop && side(p) == o.drop) {
            // Accepted when generated, dropped when taken from the queue.
            return ++taken[*o.drop] == 1;
        }
        return ok;
    };
    SideRun out;
    Array forwards, alternatives;
    FrontierRun run(s);
    run.screen = [&o, &keep](Program& p) -> Value {
        if (o.screen) {
            Value proof = o.screen(p);
            if (!is_null(proof)) return proof;
        }
        return keep(p) ? Value{nullptr} : object({{"reason", text("search_policy")}});
    };
    run.eligible = [&keep](Value& p) { return keep(program_from_value(p)); };
    run.evaluate = [&](Value& p, OrderedMap<Value>&) -> Value {
        const Value* given = get(fields(p), "sideVariant");
        const Value tag = given ? *given : json("{}");
        const Value* alternative_of = get(fields(p), "alternativeOf");
        const bool alternative = alternative_of && py_truthy(*alternative_of);
        const Value tag_side = get_or_null(fields(tag), "side");
        out.log.push_back(alternative ? text("alternative") : tag_side);
        // The evaluated program comes back without its tag, as branch_program returns it.
        Object stripped = fields(p);
        erase(stripped, "sideVariant");
        const Value program = object(stripped);
        if (alternative) alternatives.push_back(program);
        std::string status = "slack";
        if (!is_null(tag_side))
            if (auto found = o.outcomes.find(as_text(tag_side)); found != o.outcomes.end()) status = found->second;
        const bool forward = py_truthy(get_or_null(fields(tag), "forward"));
        if (forward) {
            // The tag carries the forward's own keep-outside row, shifted onto the child's take-off.
            Array first_rows;
            for (const Value& r : items(key(key(p, "profile"), "positionConstraints")))
                if (py_eq(integer_value(1), key(r, "t1"))) first_rows.push_back(r);
            bool found = false;
            for (const Value& r : first_rows) found = found || py_eq(key(tag, "row"), r);
            EXPECT_TRUE(found) << dumps(key(tag, "row"), false, true);
            forwards.push_back(program);
        }
        if (status != "slack" && status != "tight") return object({{"status", text(status)}, {"program", program}});
        Array held;
        if (o.alternative && forward) {
            Object h = fields(program);
            put(h, "decisionNode", text(digest(array({key(p, "decisionNode"), text("alternative"), integer_value(0)}))));
            put(h, "alternativeOf", key(p, "decisionNode"));
            put(h, "needsNodeSolve", boolean(true));
            held.push_back(object(h));
        }
        Object result{{"status", text("feasible")}, {"program", program}, {"alternatives", array(held)}};
        if (forward) result.emplace_back("sideOutcome", text(status));
        return object(result);
    };
    run.live = [&o, &forwards, &alternatives] {
        if (o.live == Live::alternatives) return std::vector<Value>(alternatives.begin(), alternatives.end());
        if (o.live == Live::forwards) return std::vector<Value>(forwards.begin(), forwards.end());
        return std::vector<Value>{};
    };
    const Array& leg = items(key(key(raw, "sideVariant"), "leg"));
    const double x = number(position.at(0)), y = number(position.at(1)), z = number(position.at(2));
    run.guide_points = {array({real(x), real(y), real(z)}),
                        array({real(x + number(leg.at(0))), real(y), real(z + number(leg.at(1)))})};
    run.policy_context = json(R"({"version": 1, "span": 0})");
    run.seconds = 20;
    Object cfg = fields(movement_settings(s));
    put(cfg, "maxPrefixes", integer_value(o.max_prefixes));
    Generation generation;
    if (o.continuation) generation.report.emplace().continuation = *o.continuation;
    Frontier source = run.frontier(generation, object(cfg), {object(root_value)});
    while (std::optional<Value> p = source.next()) out.emitted.push_back(*p);
    source.close();
    out.state = generation.report.value().continuation;
    out.termination = generation.report.value().termination;
    return out;
}

SideOptions corridor_long() {
    SideOptions o;
    o.name = "corridor-long";
    return o;
}

TEST(SideVariantFrontierTests, ASlackForwardHoldsItsSidesUntilItsBranchDies) {
    // corridor-long: the decision point faces the target's Z- side; X- and X+ only gain distance.
    SideOptions o = corridor_long();
    o.live = Live::forwards;
    SideRun r = side_frontier(o);
    EXPECT_TRUE(py_eq(json(R"([["Z-"], ["X+", "X-"]])"), array({array(r.log), held_sides(r.state)})));
    ASSERT_TRUE(r.state.side_variants.has_value());  // state['sideVariants'] raises KeyError
    std::map<std::string, Value> record;
    for (const Value& v : *r.state.side_variants) record[as_text(key(v, "side"))] = v;
    Array names;
    for (const auto& [name, v] : record) names.push_back(text(name));
    EXPECT_TRUE(py_eq(json(R"(["X+", "X-"])"), array(names)));
    ASSERT_TRUE(record.count("X-"));  // record['X-'] raises KeyError
    const Value minus = record.at("X-");
    const Value forwards = key(minus, "forwards");
    ASSERT_EQ(1u, items(forwards).size());  // (forward, side), = ...
    const Value pair = items(forwards).at(0);
    ASSERT_EQ(2u, items(pair).size());
    const Value forward = items(pair).at(0), forward_side = items(pair).at(1);
    EXPECT_TRUE(py_eq(array({text("Z-"), object({{as_text(forward), text("slack")}}), text("slab_boost"), text("target")}),
                      array({forward_side, key(minus, "outcomes"), key(minus, "case"), key(minus, "face")})));
    // Once the forward's branch died, both are restored.
    r = side_frontier(corridor_long());
    ASSERT_FALSE(r.log.empty());  // log[0] raises IndexError
    EXPECT_TRUE(py_eq(json(R"(["Z-", ["X+", "X-"], []])"),
                      array({r.log.at(0), sorted_texts(items(slice(r.log, 1, r.log.size()))), held_sides(r.state)})));
    ASSERT_TRUE(r.state.side_reserves.has_value());  // state['sideReserves'] raises KeyError
    EXPECT_TRUE(r.state.side_reserves->empty());
}

TEST(SideVariantFrontierTests, ATightFailedOrDroppedForwardPromotesItsSides) {
    for (const char* outcome : {"tight", "oracle_rejected", "exhausted"}) {
        SCOPED_TRACE(outcome);
        SideOptions o = corridor_long();
        o.outcomes = {{"Z-", outcome}};
        o.live = Live::forwards;
        const SideRun r = side_frontier(o);
        ASSERT_FALSE(r.log.empty());  // log[0] raises IndexError
        EXPECT_TRUE(py_eq(json(R"(["Z-", ["X+", "X-"], []])"),
                          array({r.log.at(0), sorted_texts(items(slice(r.log, 1, r.log.size()))), held_sides(r.state)})));
        std::set<std::string> outcomes;
        for (const Value& v : r.state.side_variants.value())
            for (const auto& [node, o2] : fields(key(v, "outcomes"))) outcomes.insert(as_text(o2));
        EXPECT_EQ(std::set<std::string>{std::string(outcome) == "tight" ? "tight" : "failed"}, outcomes);
    }
    // Dropped by the search policy when taken from the queue: never solved, it failed.
    SideOptions o = corridor_long();
    o.drop = "Z-";
    o.live = Live::forwards;
    EXPECT_TRUE(py_eq(json(R"(["X+", "X-"])"), sorted_texts(side_frontier(o).log)));
}

TEST(SideVariantFrontierTests, AHeldSideWaitsForTheForwardNodeAlternatives) {
    // The forward's held alternative sits beside it under the decision, not below it.
    SideOptions o = corridor_long();
    o.alternative = true;
    o.live = Live::alternatives;
    SideRun r = side_frontier(o);
    EXPECT_TRUE(py_eq(json(R"([["Z-", "alternative"], ["X+", "X-"]])"), array({array(r.log), held_sides(r.state)})));
    o.live = Live::none;
    r = side_frontier(o);
    EXPECT_TRUE(py_eq(json(R"([["Z-", "alternative"], ["X+", "X-"]])"),
                      array({slice(r.log, 0, 2), sorted_texts(items(slice(r.log, 2, r.log.size())))})));
}

TEST(SideVariantFrontierTests, TwoForwardsHoldTheirSideWhileEitherIsSlack) {
    // two-forward-plus-side: the decision point is outside the target's X- and Z- sides.
    SideOptions o;
    o.name = "two-forward-plus-side";
    o.outcomes = {{"Z-", "tight"}};
    o.live = Live::forwards;
    SideRun r = side_frontier(o);
    EXPECT_TRUE(py_eq(json(R"([["X-", "Z-"], ["X+"]])"), array({sorted_texts(r.log), held_sides(r.state)})));
    o.outcomes = {{"X-", "tight"}, {"Z-", "exhausted"}};
    r = side_frontier(o);
    EXPECT_TRUE(py_eq(json(R"(["X+", "X-", "Z-"])"), sorted_texts(r.log)));
}

TEST(SideVariantFrontierTests, AHeldSideSurvivesAResumeAndNeverRestoresBelowASuccess) {
    SideOptions o = corridor_long();
    o.live = Live::forwards;
    const SideRun first = side_frontier(o);
    Continuation saved = test::saved_and_resumed(first.state);
    SideOptions again = corridor_long();
    again.continuation = saved;
    EXPECT_TRUE(py_eq(json(R"(["X+", "X-"])"), sorted_texts(side_frontier(again).log)));
    std::set<std::string> nodes;
    for (const Value& v : saved.side_variants.value())
        for (const Value& f : items(key(v, "forwards"))) {
            if (items(f).size() != 2) throw std::invalid_argument("ValueError: expected [node, side]");
            nodes.insert(as_text(items(f).at(0)));
        }
    ASSERT_EQ(1u, nodes.size());  // forward, = {...}
    ASSERT_TRUE(saved.succeeded_nodes.has_value());  // saved['succeededNodes'] raises KeyError
    saved.succeeded_nodes->push_back(*nodes.begin());
    again.continuation = saved;
    const SideRun r = side_frontier(again);
    EXPECT_TRUE(py_eq(json(R"([[], ["X+", "X-"]])"), array({array(r.log), held_sides(r.state)})));
}

TEST(SideVariantFrontierTests, ASideHeldMidExpansionSurvivesAResume) {
    bool stopped = false;
    const auto interrupt = [&stopped](const Program& p) -> Value {
        // The X sides of the slab boost are generated before its Z- forward: stop the expansion there once.
        if (side(p) == std::optional<std::string>("Z-")) {
            if (p.profile.case_events.empty()) throw std::out_of_range("IndexError: list index out of range");
            if (p.profile.case_events.back().movement_case == "slab_boost" && !stopped) {
                stopped = true;
                throw Timeout("deadline");
            }
        }
        return Value{nullptr};
    };
    SideOptions o = corridor_long();
    o.screen = interrupt;
    o.live = Live::forwards;
    SideRun r = side_frontier(o);
    ASSERT_TRUE(stopped);  // the screen interrupted the expansion
    EXPECT_EQ("deadline", r.termination);
    EXPECT_TRUE(py_eq(json("[]"), array(r.log)));
    // Python's expansion holds the X sides queued before the interruption; natively the stepping batch commits
    // nothing when its screen throws, so the expansion stays at the stepping type's cursor 0 with no sides.
    ASSERT_TRUE(r.state.expansion.value.has_value());
    EXPECT_EQ(1, r.state.expansion.value->kind);
    EXPECT_EQ(0, r.state.expansion.value->cursor);
    EXPECT_FALSE(r.state.expansion.value->sides.has_value());
    o.continuation = test::saved_and_resumed(r.state);
    r = side_frontier(o);
    EXPECT_TRUE(py_eq(json(R"([["Z-"], ["X+", "X-"]])"), array({array(r.log), held_sides(r.state)})));
}

Value sides(const std::vector<Value>& programs) {  // sorted(side(p) for p in programs if side(p))
    Array out;
    for (const Value& p : programs)
        if (std::optional<std::string> s = side(p)) out.push_back(text(*s));
    return sorted_texts(out);
}

TEST(SideVariantFrontierTests, SidesAreQueuedAtOnceWithoutAForwardToWaitFor) {
    // Python's first check (without node solves nothing is held, node_evaluator=None) is not ported: the native
    // frontier always evaluates its decision nodes.
    // With them, the root's expansion reserves its sides behind the queued forward.
    SideOptions o = corridor_long();
    o.max_prefixes = 1;
    SideRun r = side_frontier(o);
    ASSERT_TRUE(r.state.side_reserves.has_value());
    ASSERT_EQ(1u, r.state.side_reserves->size());  // (reserve,) = state['sideReserves']
    const SideReserve& reserve = r.state.side_reserves->at(0);
    Object outcomes;
    for (const auto& [node, v] : reserve.outcomes.items) outcomes.emplace_back(node, v);
    EXPECT_TRUE(py_eq(json(R"([["Z-"], ["X+", "X-"], {}])"), array({sides(r.state.pending), sides(reserve.programs), object(outcomes)})));
    // A screened forward leaves its sides queued.
    o = corridor_long();
    o.live = Live::forwards;
    o.screen = [](const Program& p) { return side(p) == std::optional<std::string>("Z-") ? json(R"({"reason": "off"})") : Value{nullptr}; };
    EXPECT_TRUE(py_eq(json(R"(["X+", "X-"])"), sorted_texts(side_frontier(o).log)));
    // forward-goal: a normal step onto the goal is complete, has no node solve, and is emitted with its sides.
    o = SideOptions();
    o.name = "forward-goal";
    o.movement_case = "normal_step";
    o.live = Live::forwards;
    r = side_frontier(o);
    ASSERT_TRUE(r.state.side_reserves.has_value());
    // (log, sides(emitted), state['sideReserves']) == ([], ['X+', 'X-', 'Z-'], []), the typed reserves checked apart.
    EXPECT_TRUE(py_eq(json(R"([[], ["X+", "X-", "Z-"]])"), array({array(r.log), sides(r.emitted)})));
    EXPECT_TRUE(r.state.side_reserves->empty());
}

Value decision(const char* node, const char* parent) {
    return object({{"decisionNode", text(node)}, {"decisionParent", text(parent)}});
}

// Decision P kept a forward and its side after k run ticks and reserved run count k + 1 ('run'); the side was then
// held behind the slack forward ('held').
Continuation side_state() {
    OrderedMap<HeldAlternative> alternatives;
    alternatives["run"] = held({decision("run", "P")}, std::vector<Nullable<std::string>>{named("forward"), named("side")});
    HeldAlternative side_held = held({decision("side", "P")}, std::vector<Nullable<std::string>>{named("forward")});
    side_held.side = std::vector<std::string>{"forward"};
    alternatives["held"] = std::move(side_held);
    Continuation s = state(parents({{"forward", "P"}, {"side", "P"}, {"run", "P"}, {"child", "forward"}}), std::move(alternatives));
    s.side_reserves.emplace();
    return s;
}

Value decision_nodes(const std::vector<Value>& programs) {
    Array out;
    for (const Value& p : programs) out.push_back(key(p, "decisionNode"));
    return array(out);
}

TEST(SideVariantFrontierTests, AHeldSideKeepsARunTickReserveWatchingItWaiting) {
    Continuation s = side_state();
    s.pending = {decision("child", "forward")};
    EXPECT_FALSE(restore(s));
    // The forward's branch died: the side is restored and the reserve waits for it, then for its branch.
    s = side_state();
    EXPECT_TRUE(restore(s));
    EXPECT_TRUE(py_eq(json(R"(["side"])"), decision_nodes(s.pending)));
    EXPECT_FALSE(restore(s));
    s.pending.clear();
    EXPECT_TRUE(restore(s));
    EXPECT_TRUE(py_eq(json(R"(["run"])"), decision_nodes(s.pending)));
    // A side still waiting for its forward's outcome is held too.
    s = side_state();
    SideReserve reserve;
    reserve.programs = {decision("side", "P")};
    reserve.forwards = {json(R"(["forward", "Z-"])")};
    s.side_reserves = std::vector<SideReserve>{reserve};
    std::vector<std::pair<std::string, HeldAlternative>>& entries = s.alternatives->items;
    entries.erase(std::remove_if(entries.begin(), entries.end(), [](const auto& e) { return e.first == "held"; }), entries.end());
    EXPECT_FALSE(restore(s));
}
}  // namespace
}  // namespace pkc
