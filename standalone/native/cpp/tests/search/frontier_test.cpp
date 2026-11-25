// tests/unit/search/test_anchor_search.py: AnchorSearchTests' restore_alternatives cases. The Python state dict
// becomes the typed Continuation with only the fields restore_alternatives reads.
#include "pkc/search/frontier.hpp"

#include <initializer_list>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/search/dfs_state.hpp"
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

}  // namespace
}  // namespace pkc
