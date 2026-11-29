// tests/unit/io/test_checkpoint_store.py's SearchCheckpointTests on the native saver (io/search_checkpoint.hpp). The
// Python saver finds the repair's program and extra targets by object identity; a native state names them as explicit
// paths (RepairTargets), so each test passes every path at which the Python object occurs. Python's
// patch.object(SearchCheckpoint, '__call__', side_effect=AssertionError) (no full save during repair progress) is
// the saver's `saves` counter staying put while `patches` counts the publication.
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
#include "support/process.hpp"
#include "support/numerics.hpp"
#include "support/repair.hpp"
#include "support/search.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

using test::StoreCase;
using test::flat_scene;
using test::worker;

using SearchCheckpointTests = StoreCase;

Array path_of(const char* literal) { return items(json(literal)); }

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
    SearchSaver writer(store, json("{}"), nested_outer(kNull), {});
    // begin_repair(outer, program, (entry,)): a full save naming the program and the node entry.
    RepairTargets repair;
    repair.token = 1;
    repair.program = {path_of(R"(["stack", 0, "generation", "nodeInFlight"])")};
    repair.targets = {{path_of(R"(["stack", 0, "generation", "nodes", "node"])")}};
    Value dfs = nested_dfs(kNull, 0);
    writer.save(dfs, repair);
    repair.patch = true;
    for (std::int64_t i = 0; i < 2; ++i) {
        const Value state = object({{"pending", array({integer_value(i)})}, {"attemptLog", array({integer_value(i)})}});
        dfs = nested_dfs(state, i + 1);
        writer.progress(dfs, repair);
        EXPECT_EQ(1, writer.saves);
        EXPECT_EQ(i + 1, writer.patches);
        EXPECT_TRUE(py_eq(nested_outer(dfs), key(read_report(path.string()), "searchState")));
    }
    const Value result = object({{"searchState", nested_outer(dfs)}, {"windows", json("[]")}, {"best", kNull}});
    writer.finish(result, json("[]"));
    EXPECT_TRUE(py_eq(result, key(read_report(path.string()), "result")));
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
    SearchSaver writer(store, metadata, kNull, {});
    // writer(state): the active anchor-leg program, at every path where it occurs.
    RepairTargets repair;
    repair.token = 1;
    repair.program = {path_of(R"(["stack", 0, "inFlight", "program"])"), path_of(R"(["stack", 0, "records", 0, "program"])"),
                      path_of(R"(["frames", 0, "inFlight", "program"])"), path_of(R"(["frames", 0, "records", 0, "program"])")};
    writer.save(state, repair);
    repair.patch = true;
    for (std::int64_t i = 0; i < 3; ++i) {
        state = aliased_state(object({{"pending", array({integer_value(2 + i)})}, {"completed", array({integer_value(i)})},
                                      {"attemptLog", array({integer_value(i)})}}),
                              2 + i);
        // A repair publication must not walk/archive the outer tree.
        writer.progress(state, repair);
        EXPECT_EQ(1, writer.saves);
        EXPECT_EQ(i + 1, writer.patches);
        EXPECT_TRUE(py_eq(state, key(read_report(path.string()), "searchState")));
    }
    const Value result = object({{"searchState", state}, {"windows", key(state, "windows")}, {"finalAttempts", json("[]")},
                                 {"best", kNull}});
    writer.finish(result, json(R"([{"passed": true}])"));
    const Value restored = read_report(path.string());
    EXPECT_TRUE(py_eq(result, key(restored, "result")));
    EXPECT_TRUE(py_eq(key(state, "windows"), key(restored, "windows")));
    EXPECT_TRUE(py_eq(json(R"([{"passed": true}])"), key(restored, "validation")));
}

// ---- tests/support/repair_resume: RepairHarness and its builders (support/repair.hpp).

using test::repair_resume::route;
using test::repair_resume::outcome;

using Find = std::function<Value(const Value& request)>;

// RepairHarness.invoke(request, find, lambda *a: dict(accepted=True), resume_state=..., on_progress=...).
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

const Value& stack_repair(const Value& search_state) {  // searchState['stack'][-1]['inFlight']['program']['repairState']
    const Array& stack = items(key(search_state, "stack"));
    if (stack.empty()) throw std::out_of_range("IndexError: list index out of range");
    return key(key(key(stack.back(), "inFlight"), "program"), "repairState");
}

TEST_F(SearchCheckpointTests, CompletedRepairIsNotResolvedAfterPersistentResume) {
    const Value first = invoke(route(), [](const Value&) { return outcome(); });
    const Value initial = json(R"({"pending": [1], "seen": [], "attemptLog": [], "contactLog": []})");
    {
        auto store = std::make_shared<CheckpointStore>(path.string());
        SearchSaver writer(store, json("{}"), kNull, {});
        RepairTargets repair = state_targets();
        writer.save(aliased_state(initial, 1), repair);
        repair.patch = true;
        writer.progress(aliased_state(key(first, "repairState"), 1), repair);
    }
    const Value restored = stack_repair(key(read_report(path.string()), "searchState"));
    const Value second = invoke(
        route(),
        [](const Value&) -> Value {
            ADD_FAILURE() << "Completed request restarted";
            throw std::logic_error("Completed request restarted");
        },
        restored);
    EXPECT_TRUE(py_eq(text("feasible"), key(second, "status")));
    EXPECT_TRUE(py_eq(json("[]"), key(second, "attempts")));
}

TEST_F(SearchCheckpointTests, InterruptedRepairKeepsPendingBranchAndAudit) {
    Value state = aliased_state(json(R"({"pending": [1], "seen": [], "attemptLog": [], "contactLog": []})"), 1);
    {
        auto store = std::make_shared<CheckpointStore>(path.string());
        SearchSaver writer(store, json("{}"), kNull, {});
        RepairTargets repair = state_targets();
        writer.save(state, repair);
        repair.patch = true;
        const auto progress = [&](const Value& repair_state) {
            state = aliased_state(repair_state, 1);
            writer.progress(state, repair);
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
    EXPECT_TRUE(py_eq(state, restored));
    const Value repair = stack_repair(restored);
    EXPECT_FALSE(is_null(key(repair, "inFlight")));
    const Value second = invoke(route(), [](const Value&) { return outcome(); }, repair);
    EXPECT_TRUE(py_eq(text("feasible"), key(second, "status")));
}

// NativeCheckpointTests: find_checkpoint_route(scene, compiler, anchor_search={}, seconds=8, max_solver_calls=20,
// program_filter=InitialJumpDomain([0], max_inputs=28)) on flat_scene with maxInputs 28 and maxPrefixes 64 is solve_case
// on that fixture, saving progress into the store. Python's CheckedWriter reads the store back after each repair
// publication; SolveCaseOptions::observe_publication sees each publication of the search's saver, and every one is
// read back here. The Python test's mirror half (the native saver against the Python one) goes with Python.
using NativeCheckpointTests = StoreCase;

TEST_F(NativeCheckpointTests, NestedAnchorAndInternalNodeRepairPublicationsMatchLiveState) {
    if (!std::filesystem::exists(worker())) GTEST_SKIP() << "Set PKC_IPOPT_PYTHON for native persistence checks";
    Object request = fields(flat_scene());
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
    options.store = std::make_shared<CheckpointStore>(path.string());
    options.metadata = json("{}");
    options.save_progress = true;
    options.observe_publication = [&](const std::string& hook, const Value& outer, const DfsSnapshot& snapshot) {
        hooks.push_back(hook);
        if (hook == "begin_repair") owners.push_back(!snapshot.repair.targets.empty());  // the decision check's entry
        const Value live = object(with(fields(outer), "dfs", snapshot.state));
        EXPECT_TRUE(py_eq(live, key(read_report(path.string()), "searchState"))) << hook << " " << hooks.size();
        if (hook == "repair_progress") ++checked;
    };
    const Value run = solve_case(fixture, options);
    EXPECT_TRUE(py_eq(key(run, "result"), key(read_report(path.string()), "result")));
    EXPECT_GT(checked, 0);
    EXPECT_NE(owners.end(), std::find(owners.begin(), owners.end(), true)) << "No internal-node checkpoint was exercised";
    EXPECT_NE(hooks.end(), std::find(hooks.begin(), hooks.end(), "repair_progress"));
}

}  // namespace
}  // namespace pkc
