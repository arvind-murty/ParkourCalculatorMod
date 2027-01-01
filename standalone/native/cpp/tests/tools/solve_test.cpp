// pkc_solve end to end on Real11 physical-anchors, work-only so no outcome reads the clock: it solves to a validated
// route, --debug only adds records, every side-face encounter's run holds its hit, and a resumed run reaches the
// uninterrupted run's best.
#include <fstream>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "pkc/search/application.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "schema.hpp"
#include "support/backward.hpp"
#include "support/process.hpp"
#include "support/search.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::identical;
using test::key;
using test::timeless;

const std::string kCases = std::string(PKC_TEST_FIXTURES) + "/../../cases/real11/";

void write(const std::filesystem::path& path, const Value& value) { std::ofstream(path) << dumps(value, false, false); }

Value with_settings(const Value& fixture, const std::string& name, Value value) {
    return object(with(fields(fixture), "settings", object(with(fields(key(fixture, "settings")), name, value))));
}

// physical-anchors, work-only and capped at `calls` solver calls when given, written into `directory` as `name`.
std::string work_only_case(const std::filesystem::path& directory, const std::string& name,
                           std::optional<std::int64_t> calls = std::nullopt) {
    Value fixture = with_settings(read_json(kCases + "physical-anchors.json"), "work_only", boolean(true));
    if (calls) fixture = with_settings(fixture, "max_solver_calls", integer_value(*calls));
    const std::filesystem::path path = directory / name;
    write(path, fixture);
    return path.string();
}

// The report of a pkc_solve run that must succeed.
Value solved(const std::vector<std::string>& arguments, const std::string& report) {
    const test::Completed run = test::run(PKC_SOLVE_BINARY, arguments);
    EXPECT_EQ(0, run.code) << run.err;
    return read_report(report);
}

TEST(SolveToolTests, SolvesToAValidatedRoute) {
#ifndef PKC_NUMERICS_WORKER
    GTEST_FAIL() << "pkc_numerics_worker is not built (PKC_CASADI_ROOT)";
#endif
    test::TemporaryDirectory directory;
    const std::string report = (directory.path() / "report.json.gz").string();
    const Value native = solved({"--input", work_only_case(directory.path(), "case.json"), "--output", report}, report);
    EXPECT_FALSE(is_null(key(key(native, "result"), "best")));
    const Array& validation = items(key(native, "validation"));
    ASSERT_FALSE(validation.empty());
    for (const Value& check : validation) EXPECT_TRUE(is_truthy(key(check, "passed"))) << canonical_json(check);
}

// `value` with every feasible node's repair state reduced to its log; `kept` counts the ones that held a result.
Value without_node_results(const Value& value, int& kept) {
    if (is_list(value)) {
        Array out;
        for (const Value& item : items(value)) out.push_back(without_node_results(item, kept));
        return array(std::move(out));
    }
    if (!is_object(value)) return value;
    Object out;
    const Value* status = get(fields(value), "status");
    const bool feasible = status && identical(*status, text("feasible"));
    for (const auto& [name, item] : fields(value)) {
        Value reduced = without_node_results(item, kept);
        if (feasible && name == "repairState") {
            kept += !is_null(key(reduced, "acceptedResult"));
            reduced = object(with(fields(reduced), "acceptedResult", kNull));
            reduced = object(with(fields(reduced), "acceptedVariants", array({})));
            reduced = object(with(fields(reduced), "context", kNull));
        }
        out.emplace_back(name, std::move(reduced));
    }
    return object(std::move(out));
}

TEST(SolveToolTests, DebugEventsOnlyAddRecords) {
#ifndef PKC_NUMERICS_WORKER
    GTEST_FAIL() << "pkc_numerics_worker is not built (PKC_CASADI_ROOT)";
#endif
    // With --debug the report is the plain run's with its feasible nodes' accepted results, and the records are the
    // plain run's with debug events between them.
    test::TemporaryDirectory directory;
    const std::string case_path = work_only_case(directory.path(), "case.json");
    const auto lines = [](const std::filesystem::path& path, bool debug) {
        std::vector<std::string> out;
        std::ifstream in(path);
        for (std::string line; std::getline(in, line);)
            if ((line.find(R"("event": "debug")") != std::string::npos) == debug) out.push_back(line);
        return out;
    };
    std::vector<std::string> plain;
    Value plain_report;
    for (const bool debug : {false, true}) {
        SCOPED_TRACE(debug);
        const std::string report = (directory.path() / (debug ? "debug.json.gz" : "plain.json.gz")).string();
        const auto records = directory.path() / (debug ? "debug.jsonl" : "plain.jsonl");
        std::vector<std::string> args{"--input", case_path, "--output", report, "--records", records.string()};
        if (debug) args.push_back("--debug");
        const Value native = timeless(solved(args, report));
        if (!debug) {
            int kept = 0;
            plain_report = without_node_results(native, kept);
            EXPECT_EQ(0, kept);
            EXPECT_TRUE(identical(plain_report, native));  // nor a context or a variant
            plain = lines(records, false);
            EXPECT_TRUE(lines(records, true).empty());
        } else {
            int kept = 0;
            EXPECT_TRUE(identical(plain_report, without_node_results(native, kept)));
            EXPECT_LT(0, kept);
            EXPECT_EQ(plain, lines(records, false));
            EXPECT_FALSE(lines(records, true).empty());
        }
    }
    const test::Completed refused = test::run(
        PKC_SOLVE_BINARY, {"--input", case_path, "--output", (directory.path() / "r.json.gz").string(), "--debug"});
    EXPECT_EQ(2, refused.code);
    EXPECT_NE(std::string::npos, refused.err.find("--debug")) << refused.err;
}

TEST(SolveToolTests, EverySideFaceEncountersRunHoldsItsHit) {
#ifndef PKC_NUMERICS_WORKER
    GTEST_FAIL() << "pkc_numerics_worker is not built (PKC_CASADI_ROOT)";
#endif
    // The hit's move (along the face's axis) lies in stay back's run: the hitting path is inside the envelope, so a
    // miss means the encounter lost it.
    test::TemporaryDirectory directory;
    const std::string case_path = work_only_case(directory.path(), "case.json");
    const std::string report = (directory.path() / "report.json.gz").string();
    const auto records = directory.path() / "records.jsonl";
    solved({"--input", case_path, "--output", report, "--records", records.string(), "--debug"}, report);
    const SearchTask task = prepare_search_task(read_json(case_path));
    const SceneGeometry& geometry = scene_geometry(task.scene);
    std::int64_t checked = 0;
    std::ifstream in(records);
    for (std::string line; std::getline(in, line);) {
        if (line.find(R"("kind": "encounter")") == std::string::npos) continue;
        const Value event = test::json(line);
        const Face& face = geometry.face(as_text(items(key(event, "faces"))[0]));
        if (face.axis == 1) continue;
        const std::int64_t hit = 3 * as_int(key(event, "hitTick")) + (face.axis == 0 ? 1 : 2);
        const Value* run = get(fields(event), "run");
        ASSERT_NE(nullptr, run) << line;
        EXPECT_LE(as_int(items(*run)[0]), hit) << line;
        EXPECT_GE(as_int(items(*run)[1]), hit) << line;
        ++checked;
    }
    EXPECT_GT(checked, 0);
}

TEST(SolveToolTests, AResumedRunReachesTheUninterruptedBest) {
#ifndef PKC_NUMERICS_WORKER
    GTEST_FAIL() << "pkc_numerics_worker is not built (PKC_CASADI_ROOT)";
#endif
    test::TemporaryDirectory directory;
    const std::string case_path = work_only_case(directory.path(), "case.json");
    const std::string full = (directory.path() / "full.json.gz").string(),
                      saved = (directory.path() / "saved.json.gz").string(),
                      resumed = (directory.path() / "resumed.json.gz").string();
    const Value uninterrupted = solved({"--input", case_path, "--output", full}, full);
    // Cut mid-search, saved and resumed to the end.
    solved({"--input", work_only_case(directory.path(), "cut.json", 20), "--output", saved, "--save-progress"}, saved);
    const Value report = solved({"--input", case_path, "--output", resumed, "--resume", saved}, resumed);
    EXPECT_TRUE(identical(test::json(R"({"exact": true, "session": 2})"), key(key(report, "result"), "resume")));
    EXPECT_FALSE(is_null(key(key(report, "result"), "best")));
    EXPECT_TRUE(identical(key(key(uninterrupted, "result"), "best"), key(key(report, "result"), "best")));
    const test::Completed other = test::run(PKC_SOLVE_BINARY, {"--input", kCases + "extended-anchors.json", "--output",
                                                               (directory.path() / "other.json.gz").string(), "--resume",
                                                               saved});
    EXPECT_EQ(1, other.code);
    EXPECT_NE(std::string::npos, other.err.find("Incompatible automatic event continuation")) << other.err;
    // A run that saved no progress leaves a report that cannot be resumed.
    const test::Completed refused = test::run(PKC_SOLVE_BINARY, {"--input", case_path, "--output",
                                                                 (directory.path() / "refused.json.gz").string(),
                                                                 "--resume", full});
    EXPECT_EQ(2, refused.code);
    EXPECT_NE(std::string::npos, refused.err.find("saved without --save-progress and cannot be resumed")) << refused.err;
}

TEST(SolveToolTests, SearchBackwardSavesAReport) {
#ifndef PKC_NUMERICS_WORKER
    GTEST_FAIL() << "pkc_numerics_worker is not built (PKC_CASADI_ROOT)";
#endif
    test::TemporaryDirectory directory;
    const std::string case_path = (directory.path() / "case.json").string(), report = (directory.path() / "report.json.gz").string();
    write(case_path, object({{"request", object(test::flat_request())}, {"anchorSearch", test::json("{}")},
                             {"settings", test::json(R"({"work_only": true})")}}));
    const Value native = solved({"--search", "backward", "--input", case_path, "--output", report}, report);
    EXPECT_FALSE(is_null(key(key(native, "result"), "best")));
    EXPECT_FALSE(is_null(key(key(native, "result"), "backwardSearch")));
    EXPECT_TRUE(is_truthy(key(items(key(native, "validation")).at(0), "passed")));
    for (const std::vector<std::string>& more : {std::vector<std::string>{"--save-progress"}, {"--records", "r.jsonl"}, {"--resume", report}, {"--search", "sideways"}}) {
        std::vector<std::string> arguments{"--search", "backward", "--input", case_path, "--output", (directory.path() / "other.json.gz").string()};
        arguments.insert(arguments.end(), more.begin(), more.end());
        EXPECT_EQ(2, test::run(PKC_SOLVE_BINARY, arguments).code) << more.front();
    }
    // A course whose fastest route needs both (BackwardSearchTests.AWallHitSavesATickWhereNoPressDoes).
    write(case_path, object({{"request", test::course_request({{"start", {0, .5, 0, 1, 1, 1}}, {"up", {-1, 1.5, -1, 0, 2, 0}}, {"post", {-1, 0, 3, 0, 3, 4}}, {"goal", {-1, 3, 5, 0, 4, 6}}},
                                                              {.37895709083340556, .2097405621869166}, {.15415975626610223, -.03703329234935535})},
                             {"anchorSearch", test::json("{}")},
                             {"settings", test::json(R"({"work_only": true})")}}));
    const auto ticks = [&](std::vector<std::string> more) {
        more.insert(more.end(), {"--search", "backward", "--input", case_path, "--output", report});
        return as_int(key(key(key(solved(more, report), "result"), "backwardSearch"), "totalTicks"));
    };
    EXPECT_EQ(27, ticks({}));
    for (const char* flag : {"--no-wall-hits", "--no-weaker-presses"}) {
        EXPECT_EQ(28, ticks({flag})) << flag;
        // The forward search has neither.
        EXPECT_EQ(2, test::run(PKC_SOLVE_BINARY, {flag, "--input", case_path, "--output", report}).code) << flag;
    }
}

}  // namespace
}  // namespace pkc
