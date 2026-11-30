// pkc_report against read_report, on a solve's checkpoint store and on a plain JSON report.
#include <filesystem>
#include <fstream>
#include <string>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "support/process.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::identical;

const std::string kCases = std::string(PKC_TEST_FIXTURES) + "/../../cases/real11/";

TEST(ReportToolTests, PrintsASolveStoreAsItsJson) {
#ifndef PKC_NUMERICS_WORKER
    GTEST_FAIL() << "pkc_numerics_worker is not built (PKC_CASADI_ROOT)";
#endif
    test::TemporaryDirectory directory;
    const auto report = directory.path() / "report.json.gz", json = directory.path() / "report.json";
    ASSERT_EQ(0, test::run(PKC_SOLVE_BINARY, {"--input", kCases + "physical-anchors.json", "--output", report.string(),
                                              "--max-solver-calls", "1"})
                     .code);
    const test::Completed printed = test::run(PKC_REPORT_BINARY, {report.string(), "--output", json.string()});
    ASSERT_EQ(0, printed.code) << printed.err;
    EXPECT_TRUE(identical(read_report(report.string()), read_json(json.string())));
}

TEST(ReportToolTests, PrintsAPlainReportToStdout) {
    test::TemporaryDirectory directory;
    const auto report = directory.path() / "plain.json";
    const Value value = test::json(R"({"result": {"best": null, "work": 3}, "validation": [1.5, "x"]})");
    std::ofstream(report) << dumps(value, false, true);
    const test::Completed printed = test::run(PKC_REPORT_BINARY, {report.string()});
    ASSERT_EQ(0, printed.code) << printed.err;
    EXPECT_TRUE(identical(value, loads(printed.out)));
    EXPECT_EQ(2, test::run(PKC_REPORT_BINARY, {}).code);
}

}  // namespace
}  // namespace pkc
