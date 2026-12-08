// pkc_solve against its expected reports (the solve fixture), timed, work-only, with debug records and resumed.
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "support/process.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::expected;
using test::identical;
using test::key;
using test::timeless;

const std::string kCases = std::string(PKC_TEST_FIXTURES) + "/../../cases/real11/";
constexpr std::size_t kDigested = 64 * 1024;

// The comparable part of a report: result and validation without wall-clock fields, a result field over kDigested
// bytes of canonical JSON kept as its digest.
Value comparable_report(const Value& report) {
    const Value stripped = timeless(key(report, "result"));
    Object result;
    for (const auto& [name, v] : fields(stripped))
        result.emplace_back(name, canonical_json(v).size() > kDigested ? object({{"$digest", text(digest(v))}}) : v);
    return object({{"result", object(std::move(result))}, {"validation", timeless(key(report, "validation"))}});
}

void write(const std::filesystem::path& path, const Value& value) { std::ofstream(path) << dumps(value, false, false); }

Value with_settings(const Value& fixture, const std::string& name, Value value) {
    return object(with(fields(fixture), "settings", object(with(fields(key(fixture, "settings")), name, value))));
}

TEST(SolveToolTests, ReportsMatchTheExpectedReports) {
#ifndef PKC_NUMERICS_WORKER
    GTEST_FAIL() << "pkc_numerics_worker is not built (PKC_CASADI_ROOT)";
#endif
    const Value g = expected("solve");
    const Value fixture = read_json(kCases + "physical-anchors.json");
    for (const bool work_only : {false, true}) {
        SCOPED_TRACE(work_only);
        test::TemporaryDirectory directory;
        const auto case_path = directory.path() / "case.json", report = directory.path() / "native.json.gz";
        write(case_path, with_settings(fixture, "work_only", boolean(work_only)));
        const test::Completed solved = test::run(PKC_SOLVE_BINARY, {"--input", case_path.string(), "--output", report.string()});
        ASSERT_EQ(0, solved.code) << solved.err;
        const Value native = read_report(report.string());
        EXPECT_FALSE(is_null(key(key(native, "result"), "best")));
        EXPECT_TRUE(identical(key(key(g, "reports"), work_only ? "workOnly" : "timed"), comparable_report(native)));
    }
}

TEST(SolveToolTests, DebugEventsOnlyAddRecords) {
#ifndef PKC_NUMERICS_WORKER
    GTEST_FAIL() << "pkc_numerics_worker is not built (PKC_CASADI_ROOT)";
#endif
    // With --debug the report is the expected one and the records are the plain run's with debug events between them.
    const Value g = expected("solve");
    const std::string case_path = kCases + "physical-anchors.json";
    test::TemporaryDirectory directory;
    const auto lines = [](const std::filesystem::path& path, bool debug) {
        std::vector<std::string> out;
        std::ifstream in(path);
        for (std::string line; std::getline(in, line);)
            if ((line.find(R"("event": "debug")") != std::string::npos) == debug) out.push_back(line);
        return out;
    };
    std::vector<std::string> plain;
    for (const bool debug : {false, true}) {
        SCOPED_TRACE(debug);
        const auto report = directory.path() / (debug ? "debug.json.gz" : "plain.json.gz");
        const auto records = directory.path() / (debug ? "debug.jsonl" : "plain.jsonl");
        std::vector<std::string> args{"--input", case_path, "--output", report.string(), "--records", records.string()};
        if (debug) args.push_back("--debug");
        const test::Completed solved = test::run(PKC_SOLVE_BINARY, args);
        ASSERT_EQ(0, solved.code) << solved.err;
        EXPECT_TRUE(identical(key(key(g, "reports"), "timed"), comparable_report(read_report(report.string()))));
        if (!debug) {
            plain = lines(records, false);
            EXPECT_TRUE(lines(records, true).empty());
        } else {
            EXPECT_EQ(plain, lines(records, false));
            EXPECT_FALSE(lines(records, true).empty());
        }
    }
    const test::Completed refused = test::run(
        PKC_SOLVE_BINARY, {"--input", case_path, "--output", (directory.path() / "r.json.gz").string(), "--debug"});
    EXPECT_EQ(2, refused.code);
    EXPECT_NE(std::string::npos, refused.err.find("--debug")) << refused.err;
}

TEST(SolveToolTests, ResumeMatchesTheExpectedReport) {
#ifndef PKC_NUMERICS_WORKER
    GTEST_FAIL() << "pkc_numerics_worker is not built (PKC_CASADI_ROOT)";
#endif
    const Value g = expected("solve");
    const std::string case_path = kCases + "physical-anchors.json";
    test::TemporaryDirectory directory;
    // Cut short after it has an incumbent, so the resume also replays the saved best.
    const auto cut = directory.path() / "cut.json", saved = directory.path() / "saved.json.gz",
               resumed = directory.path() / "resumed.json.gz";
    write(cut, with_settings(read_json(case_path), "max_solver_calls", integer_value(10)));
    ASSERT_EQ(0, test::run(PKC_SOLVE_BINARY, {"--input", cut.string(), "--output", saved.string(), "--save-progress"}).code);
    ASSERT_EQ(0, test::run(PKC_SOLVE_BINARY, {"--input", case_path, "--output", resumed.string(), "--resume", saved.string()}).code);
    const Value report = read_report(resumed.string());
    EXPECT_TRUE(identical(test::json(R"({"exact": true, "session": 2})"), key(key(report, "result"), "resume")));
    EXPECT_FALSE(is_null(key(key(report, "result"), "best")));
    EXPECT_TRUE(identical(key(key(g, "reports"), "resumed"), comparable_report(report)));
    const test::Completed other = test::run(PKC_SOLVE_BINARY, {"--input", kCases + "extended-anchors.json", "--output",
                                                               (directory.path() / "other.json.gz").string(), "--resume",
                                                               saved.string()});
    EXPECT_EQ(1, other.code);
    EXPECT_NE(std::string::npos, other.err.find("Incompatible automatic event continuation")) << other.err;
}

}  // namespace
}  // namespace pkc
