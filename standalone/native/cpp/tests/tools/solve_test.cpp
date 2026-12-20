// pkc_solve end to end on Real11 physical-anchors, work-only so no outcome reads the clock: it solves to a validated
// route, --debug only adds records, and a resumed run reaches the uninterrupted run's best.
#include <fstream>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "support/process.hpp"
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

TEST(SolveToolTests, DebugEventsOnlyAddRecords) {
#ifndef PKC_NUMERICS_WORKER
    GTEST_FAIL() << "pkc_numerics_worker is not built (PKC_CASADI_ROOT)";
#endif
    // With --debug the report is the plain run's and the records are the plain run's with debug events between them.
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
            plain_report = native;
            plain = lines(records, false);
            EXPECT_TRUE(lines(records, true).empty());
        } else {
            EXPECT_TRUE(identical(plain_report, native));
            EXPECT_EQ(plain, lines(records, false));
            EXPECT_FALSE(lines(records, true).empty());
        }
    }
    const test::Completed refused = test::run(
        PKC_SOLVE_BINARY, {"--input", case_path, "--output", (directory.path() / "r.json.gz").string(), "--debug"});
    EXPECT_EQ(2, refused.code);
    EXPECT_NE(std::string::npos, refused.err.find("--debug")) << refused.err;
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
}

}  // namespace
}  // namespace pkc
