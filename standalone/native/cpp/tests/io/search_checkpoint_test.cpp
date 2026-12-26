// The search checkpoint saver (io/search_checkpoint.hpp). A state names the repair's program and extra targets as
// explicit paths (RepairTargets), so each test passes every path at which they occur. During repair progress the
// saver's `saves` counter stays put while `patches` counts the publication.
#include "pkc/io/search_checkpoint.hpp"

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/io/store.hpp"
#include "pkc/search/application.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/work.hpp"
#include "support/generation.hpp"
#include "support/process.hpp"
#include "support/numerics.hpp"
#include "support/repair.hpp"
#include "support/search.hpp"
#include "support/values.hpp"
#include "codec.hpp"
#include "io/state_pieces.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

using test::StoreCase;
using test::flat_scene;
using test::worker;

using SearchCheckpointTests = StoreCase;

CheckpointPath path_of(const char* literal) { return codec::from_value<CheckpointPath>(json(literal), "path"); }

Value nested_dfs(const Value& repair, std::int64_t calls) {
    const Value program = object({{"repairState", repair}});
    const Value entry = object({{"status", text("suspended")}, {"repairState", repair}});
    const Value frame = object({{"inFlight", kNull},
                                {"generation", object({{"nodeInFlight", program}, {"nodes", object({{"node", entry}})}})}});
    return object({{"stack", array({frame})}, {"windows", json("[]")}, {"cumulativeCalls", integer_value(calls)}});
}

Value nested_outer(const Value& dfs) {
    return object({{"kind", text("event_route_search")}, {"dfs", dfs}, {"best", kNull}});
}

TEST_F(SearchCheckpointTests, NestedInternalNodeRepairPatchesProgramCacheAndCalls) {
    auto store = std::make_shared<CheckpointStore>(path.string());
    SearchSaver writer(store, json("{}"), EventSearchSnapshot{nested_outer(kNull)}, {});
    // begin_repair(outer, program, (entry,)): a full save naming the program and the node entry.
    RepairTargets repair;
    repair.token = 1;
    repair.program = {path_of(R"(["stack", 0, "generation", "nodeInFlight"])")};
    repair.targets = {{path_of(R"(["stack", 0, "generation", "nodes", "node"])")}};
    Value dfs = nested_dfs(kNull, 0);
    writer.save(DfsSnapshot{dfs, repair});
    repair.patch = true;
    for (std::int64_t i = 0; i < 2; ++i) {
        const Value state = object({{"pending", array({integer_value(i)})}, {"attemptLog", array({integer_value(i)})}});
        dfs = nested_dfs(state, i + 1);
        writer.progress(DfsSnapshot{dfs, repair});
        EXPECT_EQ(1, writer.saves);
        EXPECT_EQ(i + 1, writer.patches);
        EXPECT_TRUE(json_eq(nested_outer(dfs), key(read_report(path.string()), "searchState")));
    }
    const Value result = object({{"searchState", nested_outer(dfs)}, {"windows", json("[]")}, {"best", kNull}});
    writer.finish(result, nullptr, json("[]"), true);
    EXPECT_TRUE(json_eq(result, key(read_report(path.string()), "result")));
}

// SearchCheckpointTests.state with the shared program's repairState: the frame sits in `stack` and `frames`, and the
// program in its inFlight and its record, so all four places hold the one program.
Value aliased_state(const Value& repair, std::int64_t calls) {
    const Value program = object({{"repairState", repair}});
    const Value frame = object({{"id", integer_value(3)}, {"inFlight", object({{"program", program}})},
                                {"records", array({object({{"program", program}})})}});
    return object({{"stack", array({frame})}, {"frames", array({frame})},
                   {"windows", json(R"([{"candidates": [{"id": "past"}]}])")}, {"cumulativeCalls", integer_value(calls)},
                   {"transitions", json(R"([{"kind": "dispatch"}])")}});
}

TEST_F(SearchCheckpointTests, RepairPatchIsFullStateEquivalentIncludingAliases) {
    Value state = aliased_state(json(R"({"pending": [1], "seen": [], "attemptLog": [], "contactLog": []})"), 1);
    const Value metadata = json(R"({"source": "test", "fixture": {}})");
    auto store = std::make_shared<CheckpointStore>(path.string());
    SearchSaver writer(store, metadata, EventSearchSnapshot{}, {});
    // The active anchor-leg program, at every path where it occurs.
    RepairTargets repair;
    repair.token = 1;
    repair.program = {path_of(R"(["stack", 0, "inFlight", "program"])"), path_of(R"(["stack", 0, "records", 0, "program"])"),
                      path_of(R"(["frames", 0, "inFlight", "program"])"), path_of(R"(["frames", 0, "records", 0, "program"])")};
    writer.save(DfsSnapshot{state, repair});
    repair.patch = true;
    for (std::int64_t i = 0; i < 3; ++i) {
        state = aliased_state(object({{"pending", array({integer_value(2 + i)})}, {"completed", array({integer_value(i)})},
                                      {"attemptLog", array({integer_value(i)})}}),
                              2 + i);
        // A repair publication must not walk/archive the outer tree.
        writer.progress(DfsSnapshot{state, repair});
        EXPECT_EQ(1, writer.saves);
        EXPECT_EQ(i + 1, writer.patches);
        EXPECT_TRUE(json_eq(state, key(read_report(path.string()), "searchState")));
    }
    const Value result = object({{"searchState", state}, {"windows", key(state, "windows")}, {"finalAttempts", json("[]")},
                                 {"best", kNull}});
    writer.finish(result, nullptr, json(R"([{"passed": true}])"), true);
    const Value restored = read_report(path.string());
    EXPECT_TRUE(json_eq(result, key(restored, "result")));
    EXPECT_TRUE(json_eq(key(state, "windows"), key(restored, "windows")));
    EXPECT_TRUE(json_eq(json(R"([{"passed": true}])"), key(restored, "validation")));
}

TEST_F(SearchCheckpointTests, TheFinalSaveLeavesNoUnusedObjects) {
    const auto result = [](char fill) {
        return object({{"searchState", kNull}, {"windows", json("[]")}, {"best", object({{"log", array({text(std::string(4000, fill))})}})}});
    };
    // A new store, then the same path again: the first report's objects are superseded.
    for (const char fill : {'a', 'b'}) {
        auto store = std::make_shared<CheckpointStore>(path.string());
        SearchSaver(store, json("{}"), EventSearchSnapshot{}, {}).finish(result(fill), nullptr, json("[]"), true);
        EXPECT_TRUE(json_eq(result(fill), key(read_report(path.string()), "result")));
        const std::size_t kept = store->size();
        store->compact();
        EXPECT_EQ(kept, store->size()) << fill;
    }
}

// ---- tests/support/repair_resume: RepairHarness and its builders (support/repair.hpp).

using test::repair_resume::route;
using test::repair_resume::outcome;

using Find = std::function<Value(const Value& request)>;

// The repair harness on `request` with every candidate accepted.
Value invoke(const Value& request, const Find& find, const Value& resume_state = kNull,
             const std::function<void(const Value&)>& on_progress = {}) {
    test::repair_resume::Extra extra;
    extra.resume_state = resume_state;
    extra.on_progress = on_progress;
    return test::repair_resume::invoke(request, [&find](const Value& r, const RouteSearch&) { return find(r); },
                                       test::repair_resume::accepts(true), extra);
}

// writer(state) on SearchCheckpointTests.state(): the program at every path where it occurs.
RepairTargets state_targets() {
    RepairTargets repair;
    repair.token = 1;
    repair.program = {path_of(R"(["stack", 0, "inFlight", "program"])"), path_of(R"(["stack", 0, "records", 0, "program"])"),
                      path_of(R"(["frames", 0, "inFlight", "program"])"), path_of(R"(["frames", 0, "records", 0, "program"])")};
    return repair;
}

const Value& stack_repair(const Value& search_state) {  // the stack top's in-flight program's repairState
    const Array& stack = items(key(search_state, "stack"));
    if (stack.empty()) throw std::out_of_range("empty list");
    return key(key(key(stack.back(), "inFlight"), "program"), "repairState");
}

TEST_F(SearchCheckpointTests, CompletedRepairIsNotResolvedAfterPersistentResume) {
    const Value first = invoke(route(), [](const Value&) { return outcome(); });
    const Value initial = json(R"({"pending": [1], "seen": [], "attemptLog": [], "contactLog": []})");
    {
        auto store = std::make_shared<CheckpointStore>(path.string());
        SearchSaver writer(store, json("{}"), EventSearchSnapshot{}, {});
        RepairTargets repair = state_targets();
        writer.save(DfsSnapshot{aliased_state(initial, 1), repair});
        repair.patch = true;
        writer.progress(DfsSnapshot{aliased_state(key(first, "repairState"), 1), repair});
    }
    const Value restored = stack_repair(key(read_report(path.string()), "searchState"));
    const Value second = invoke(
        route(),
        [](const Value&) -> Value {
            ADD_FAILURE() << "Completed request restarted";
            throw std::logic_error("Completed request restarted");
        },
        restored);
    EXPECT_TRUE(json_eq(text("feasible"), key(second, "status")));
    EXPECT_TRUE(json_eq(json("[]"), key(second, "attempts")));
}

TEST_F(SearchCheckpointTests, InterruptedRepairKeepsPendingBranchAndAudit) {
    Value state = aliased_state(json(R"({"pending": [1], "seen": [], "attemptLog": [], "contactLog": []})"), 1);
    {
        auto store = std::make_shared<CheckpointStore>(path.string());
        SearchSaver writer(store, json("{}"), EventSearchSnapshot{}, {});
        RepairTargets repair = state_targets();
        writer.save(DfsSnapshot{state, repair});
        repair.patch = true;
        const auto progress = [&](const Value& repair_state) {
            state = aliased_state(repair_state, 1);
            writer.progress(DfsSnapshot{state, repair});
        };
        try {
            invoke(route(), [](const Value&) -> Value { throw std::runtime_error("interrupted worker"); }, kNull,
                   progress);
            ADD_FAILURE() << "no std::runtime_error";
        } catch (const std::runtime_error& error) {
            EXPECT_TRUE(std::regex_search(error.what(), std::regex("interrupted worker"))) << error.what();
        }
    }
    const Value restored = key(read_report(path.string()), "searchState");
    EXPECT_TRUE(json_eq(state, restored));
    const Value repair = stack_repair(restored);
    EXPECT_FALSE(is_null(key(repair, "inFlight")));
    const Value second = invoke(route(), [](const Value&) { return outcome(); }, repair);
    EXPECT_TRUE(json_eq(text("feasible"), key(second, "status")));
}

// solve_case on flat_scene (maxInputs 28, maxPrefixes 64, an empty anchor search, 8 s, 20 solver calls, initial jump
// inputs [0]), saving progress into the store. SolveCaseOptions::observe_publication sees each publication of the
// search's saver, and every one is read back here.
using SolveCheckpointTests = StoreCase;

TEST_F(SolveCheckpointTests, NestedAnchorAndInternalNodeRepairPublicationsMatchLiveState) {
    if (!std::filesystem::exists(worker())) GTEST_SKIP() << "No pkc_numerics_worker for the persistence checks";
    Object request = fields(to_value(flat_scene()));
    Object movement = fields(key(object(request), "movementSearch"));
    put(movement, "maxInputs", integer_value(28));
    put(movement, "maxPrefixes", integer_value(64));
    put(request, "movementSearch", object(movement));
    const Value fixture = object({{"request", object(request)}, {"anchorSearch", json("{}")},
                                  {"initialJumpInputs", json("[0]")},
                                  {"settings", json(R"({"seconds": 8, "max_solver_calls": 20})")}});
    std::int64_t checked = 0;
    std::vector<bool> owners;
    std::vector<std::string> hooks;
    SolveCaseOptions options;
    options.worker = worker();
    const Value metadata = json(R"({"fixture": {"name": "checkpoint-publications"}, "bridge": {"bridge": "native"}})");
    options.make_saver = search_saver_factory(std::make_shared<CheckpointStore>(path.string()), metadata);
    options.save_progress = true;
    options.observe_publication = [&](const std::string& hook, const EventSearchSnapshot& outer,
                                      const DfsSnapshot& snapshot) {
        hooks.push_back(hook);
        if (hook == "begin_repair") owners.push_back(!snapshot.repair.targets.empty());  // the decision check's entry
        const Value live = object(with(fields(outer.state), "dfs", snapshot.state));
        EXPECT_TRUE(json_eq(live, key(read_report(path.string()), "searchState"))) << hook << " " << hooks.size();
        if (hook == "repair_progress") ++checked;
    };
    const Value run = to_value(solve_case(fixture, options));
    EXPECT_TRUE(json_eq(key(metadata, "fixture"), key(read_report(path.string()), "fixture")));
    EXPECT_TRUE(json_eq(key(metadata, "bridge"), key(read_report(path.string()), "bridge")));
    EXPECT_TRUE(json_eq(key(run, "result"), key(read_report(path.string()), "result")));
    EXPECT_GT(checked, 0);
    EXPECT_NE(owners.end(), std::find(owners.begin(), owners.end(), true)) << "No internal-node checkpoint was exercised";
    EXPECT_NE(hooks.end(), std::find(hooks.begin(), hooks.end(), "repair_progress"));
}

// The state encoded from its whole JSON tree, as a progress save encodes it.
std::string whole(CheckpointEncoder& e, const EventSearchState& state, const std::vector<std::string>& windows) {
    std::vector<std::pair<std::string, std::string>> entries;
    const Value json = codec::encode(state);
    for (const auto& [name, value] : fields(json))
        entries.emplace_back(name, name == "dfs" ? e.encode_replacing(value, "windows", windows) : e.encode(value));
    return e.entries(entries);
}

TEST_F(SolveCheckpointTests, TheStateInPiecesIsStoredAsItsWholeTreeIs) {
    if (!std::filesystem::exists(worker())) GTEST_SKIP() << "No pkc_numerics_worker for the persistence checks";
    SolveCaseOptions options;
    options.worker = worker();
    options.max_solver_calls = 60;
    const SolvedCase solved = solve_case(test::standalone_json("cases/real11/physical-anchors.json"), options);
    SearchSaver(std::make_shared<CheckpointStore>(path.string()), json("{}"), EventSearchSnapshot{}, {})
        .finish(solved.result, &solved.state.value(), solved.validation, true);
    EXPECT_TRUE(json_eq(key(to_value(solved), "result"), key(read_report(path.string()), "result")));
    EventSearchState state = solved.state.value();
    ASSERT_FALSE(state.dfs->windows.empty());
    int stores = 0;
    const auto expect_same = [&](const char* what) {
        SCOPED_TRACE(what);
        CheckpointStore pieces((directory.path() / ("pieces" + std::to_string(++stores))).string());
        CheckpointStore tree((directory.path() / ("tree" + std::to_string(stores))).string());
        for (const std::vector<std::string>& windows : {std::vector<std::string>{}, {std::string(64, 'a')}}) {
            const std::string root =
                pieces.archive([&](CheckpointEncoder& e) { return StatePieces(e, windows, true).encode(state); }).root;
            EXPECT_EQ(tree.archive([&](CheckpointEncoder& e) { return whole(e, state, windows); }).root, root);
            EXPECT_EQ(tree.size(), pieces.size());
        }
    };
    expect_same("as the search left it");
    // A list of records is one JSON text while every record is flat, whatever its length.
    const RouteAllocation allocation = state.allocations.at(0);
    for (const std::size_t count : {0u, 1u, 16u, 17u}) {
        state.allocations.assign(count, allocation);
        expect_same(("allocations " + std::to_string(count)).c_str());
    }
    // Stopped in a node solve, with nothing else waiting.
    Frame* running = nullptr;
    for (const auto* group : {&state.dfs->stack, &state.dfs->frames})
        for (const std::shared_ptr<Frame>& frame : *group)
            if (frame->generation.report) running = frame.get();
    ASSERT_NE(nullptr, running);
    Continuation& continuation = *running->generation.continuation();
    continuation.pending = test::queue_of({running->parents.at(0), running->parents.at(0)});
    expect_same("programs waiting");
    continuation.node_in_flight = running->parents.at(0);
    continuation.pending.clear();
    continuation.nodes->items.clear();
    expect_same("a node solve in flight");
    const Program& waiting = running->parents.at(0);
    continuation.group = SiblingGroup{"sibling", {waiting}, {{waiting, "solved"}}, {{waiting, "kept"}}};
    expect_same("a sibling group open");
    running->generation.report.reset();
    expect_same("a generation not started");
}

// A saved continuation as a report that cannot be resumed keeps it.
Value reported(const Value& continuation) {
    Value out = continuation;
    const auto put_field = [&](const char* name, Value value) { out = object(with(fields(out), name, std::move(value))); };
    const auto nodes_of = [](const Value& program) {
        Object nodes;
        for (const char* name : {"decisionParent", "decisionNode", "needsNodeSolve"})
            if (const Value* node = get(fields(program), name)) nodes.emplace_back(name, *node);
        return object(std::move(nodes));
    };
    for (const char* queue : {"pending", "ready"}) {
        Array waiting;
        for (const Value& entry : items(key(continuation, queue)))
            waiting.push_back(array({kNull, nodes_of(items(entry)[1])}));
        put_field(queue, array(std::move(waiting)));
    }
    if (const Value* group = get(fields(continuation), "group")) {
        Value reduced = *group;
        Array members;
        for (const Value& program : items(key(*group, "members"))) members.push_back(nodes_of(program));
        reduced = object(with(fields(reduced), "members", array(std::move(members))));
        for (const char* solved : {"solutions", "kept"}) {
            Array siblings;
            for (const Value& s : items(key(*group, solved)))
                siblings.push_back(object(with(fields(s), "program", nodes_of(key(s, "program")))));
            reduced = object(with(fields(reduced), solved, array(std::move(siblings))));
        }
        put_field("group", reduced);
    }
    put_field("seen", array({}));
    if (get(fields(continuation), "sideReserves")) put_field("sideReserves", array({}));
    if (const Value* alternatives = get(fields(continuation), "alternatives")) {
        Object kept;
        for (const auto& [name, held] : fields(*alternatives)) {
            const Value* backward = get(fields(held), "backward");
            kept.emplace_back(name, backward && is_truthy(*backward) ? held
                                                                     : object(with(fields(held), "programs", array({}))));
        }
        put_field("alternatives", object(std::move(kept)));
    }
    return out;
}

TEST_F(SolveCheckpointTests, AReportThatCannotBeResumedKeepsOnlyTheNodesOfWaitingPrograms) {
    if (!std::filesystem::exists(worker())) GTEST_SKIP() << "No pkc_numerics_worker for the persistence checks";
    SolveCaseOptions options;
    options.worker = worker();
    options.max_solver_calls = 60;
    SolvedCase solved = solve_case(test::standalone_json("cases/real11/physical-anchors.json"), options);
    DfsState& dfs = *solved.state.value().dfs;
    Frame* running = nullptr;
    for (const auto* group : {&dfs.stack, &dfs.frames})
        for (const std::shared_ptr<Frame>& frame : *group)
            if (frame->generation.report) running = frame.get();
    ASSERT_NE(nullptr, running);
    Continuation& continuation = *running->generation.continuation();
    Program solving = running->parents.at(0), waiting = solving;
    solving.notes.decision_parent = "parent";
    solving.notes.needs_node_solve = true;
    waiting.notes.decision_node = "node";
    continuation.pending = test::queue_of({solving, waiting});
    continuation.group = SiblingGroup{"sibling", {solving}, {{waiting, "solved"}}, {{waiting, "kept"}}};
    continuation.mixed_guides = {MixedGuides{"sibling", {{"node", "goal"}}}};
    continuation.seen = {"program"};
    HeldAlternative held;
    held.programs = {waiting};
    held.restored = {"restored"};
    held.next = 1;
    held.watch = {{"watched"}};
    held.behind = {{"behind"}};
    held.depth = 2;
    held.backward = false;
    HeldAlternative backward = held;
    backward.backward = true;
    continuation.alternatives.emplace();
    continuation.alternatives->items.emplace_back("held", held);
    continuation.alternatives->items.emplace_back("backward", backward);
    continuation.side_reserves = {SideReserve{{waiting}, {}, {}}};

    SearchSaver(std::make_shared<CheckpointStore>(path.string()), json("{}"), EventSearchSnapshot{}, {})
        .finish(solved.result, &*solved.state, solved.validation, false);

    const Value whole_result = key(to_value(solved), "result");
    Object expected = fields(key(key(whole_result, "searchState"), "dfs"));
    int continuations = 0;
    for (auto& [name, group] : expected) {
        if (!is_list(group) || name == "windows") continue;  // the audit windows are stored whole
        Array frames = items(group);
        for (Value& frame : frames) {
            const Value* generation = is_object(frame) ? get(fields(frame), "generation") : nullptr;
            const Value* saved = generation && is_object(*generation) ? get(fields(*generation), "continuation") : nullptr;
            if (!saved) continue;
            ++continuations;
            frame = object(with(fields(frame), "generation",
                                object(with(fields(*generation), "continuation", reported(*saved)))));
        }
        group = array(std::move(frames));
    }
    EXPECT_GT(continuations, 0);
    const Value report = read_report(path.string());
    EXPECT_TRUE(json_eq(object(with(fields(whole_result), "searchState",
                                    object(with(fields(key(whole_result, "searchState")), "dfs", object(expected))))),
                        key(report, "result")));
    EXPECT_TRUE(json_eq(boolean(false), key(report, "resumable")));
}

}  // namespace
}  // namespace pkc
