// tests/unit/io/test_checkpoint_store.py's SearchCheckpointTests on the native saver (io/search_checkpoint.hpp). The
// Python saver finds the repair's program and extra targets by object identity; a native state names them as explicit
// paths (RepairTargets), so each test passes every path at which the Python object occurs. Python's
// patch.object(SearchCheckpoint, '__call__', side_effect=AssertionError) (no full save during repair progress) is
// the saver's `saves` counter staying put while `patches` counts the publication.
#include "pkc/io/search_checkpoint.hpp"

#include <filesystem>
#include <memory>
#include <string>

#include <gtest/gtest.h>

#include "pkc/io/store.hpp"
#include "support/process.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

class StoreCase : public testing::Test {
protected:
    test::TemporaryDirectory directory;
    std::filesystem::path path = directory.path() / "report.json.gz";
};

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

}  // namespace
}  // namespace pkc
