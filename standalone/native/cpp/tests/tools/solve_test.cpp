// pkc_solve against its expected reports (the solve fixture), work-only so machine load cannot change them: a whole
// run and a resumed one.
#include <fstream>
#include <string>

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
    test::TemporaryDirectory directory;
    const auto case_path = directory.path() / "case.json", report = directory.path() / "native.json.gz";
    write(case_path, with_settings(read_json(kCases + "physical-anchors.json"), "work_only", boolean(true)));
    const test::Completed solved = test::run(PKC_SOLVE_BINARY, {"--input", case_path.string(), "--output", report.string()});
    ASSERT_EQ(0, solved.code) << solved.err;
    const Value native = read_report(report.string());
    EXPECT_FALSE(is_null(key(key(native, "result"), "best")));
    EXPECT_TRUE(identical(key(key(g, "reports"), "workOnly"), comparable_report(native)));
}

TEST(SolveToolTests, ResumeMatchesTheExpectedReport) {
#ifndef PKC_NUMERICS_WORKER
    GTEST_FAIL() << "pkc_numerics_worker is not built (PKC_CASADI_ROOT)";
#endif
    const Value g = expected("solve");
    test::TemporaryDirectory directory;
    const Value fixture = with_settings(read_json(kCases + "physical-anchors.json"), "work_only", boolean(true));
    // Cut short after it has an incumbent, so the resume also replays the saved best.
    const auto case_path = directory.path() / "case.json", cut = directory.path() / "cut.json",
               saved = directory.path() / "saved.json.gz", resumed = directory.path() / "resumed.json.gz";
    write(case_path, fixture);
    write(cut, with_settings(fixture, "max_solver_calls", integer_value(10)));
    ASSERT_EQ(0, test::run(PKC_SOLVE_BINARY, {"--input", cut.string(), "--output", saved.string(), "--save-progress"}).code);
    ASSERT_EQ(0, test::run(PKC_SOLVE_BINARY, {"--input", case_path.string(), "--output", resumed.string(), "--resume",
                                              saved.string()}).code);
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
