// pkc_ipopt against the Python CLI's recorded runs (tools/goldens.py's ipopt set): a ladder capture, a warm
// feasibility-only start from the Python run's solution, and a misuse.
#include <algorithm>
#include <filesystem>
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

using test::golden;
using test::identical;
using test::key;
using test::timeless;

const std::string kData = std::string(PKC_TEST_FIXTURES) + "/numerics/";

TEST(SolveEntryTests, PkcIpoptReportsWhatThePythonCliReports) {
#ifndef PKC_NUMERICS_WORKER
    GTEST_FAIL() << "pkc_numerics_worker is not built (PKC_CASADI_ROOT)";
#endif
    const Value g = golden("native_core/ipopt");
    test::TemporaryDirectory directory;
    const std::string initial = (directory.path() / "ladder-python.json").string();
    std::ofstream(initial) << dumps(key(g, "initialSolution"), false, false);
    const std::vector<std::string> ladder = {"--input", kData + "real11-200.json.gz", "--seconds", "10", "--ladder-capture",
                                             kData + "real11-ladder-evidence.json.gz"};
    std::vector<std::string> warm = ladder;
    for (const char* extra : {"--feasibility-only", "--initial-solution"}) warm.push_back(extra);
    warm.push_back(initial);
    const std::vector<std::pair<std::string, std::vector<std::string>>> runs = {
        {"ladder", ladder}, {"warm", warm}, {"misuse", {"--input", kData + "real11-200.json.gz", "--capture-start", "3"}}};
    for (const auto& [name, arguments] : runs) {
        SCOPED_TRACE(name);
        const std::string output = (directory.path() / (name + "-native.json")).string();
        std::vector<std::string> all = arguments;
        all.push_back("--output");
        all.push_back(output);
        const test::Completed completed = test::run(PKC_IPOPT_BINARY, all);
        const Value native = object({{"code", integer_value(completed.code)}, {"stdout", loads(completed.out)},
                                     {"output", timeless(read_json(output))}});
        EXPECT_TRUE(identical(key(key(g, "runs"), name), native)) << completed.err;
    }
}

// ---- tests.unit.numerics.test_solver: python -m parkour_solver.cli.numerical is pkc_ipopt.

TEST(ProcessTests, CliWritesStructuredErrorAtomically) {
    test::TemporaryDirectory directory;
    const std::filesystem::path source = directory.path() / "bad.json", target = directory.path() / "result.json";
    std::ofstream(source) << "{}";
    std::vector<std::string> command = {"--input", source.string(), "--output", target.string()};
    test::Completed completed = test::run(PKC_IPOPT_BINARY, command, 5);
    EXPECT_EQ(3, completed.code);
    EXPECT_TRUE(test::py_eq(text("error"), key(read_json(target.string()), "status")));
    std::vector<std::string> names;
    for (const auto& p : std::filesystem::directory_iterator(directory.path())) names.push_back(p.path().filename().string());
    std::sort(names.begin(), names.end());
    EXPECT_EQ((std::vector<std::string>{"bad.json", "result.json"}), names);
    command.back() = (source / "unwritable.json").string();
    completed = test::run(PKC_IPOPT_BINARY, command, 5);
    EXPECT_EQ(3, completed.code);
    EXPECT_NE(std::string::npos, as_text(key(loads(completed.out), "error")).find("Could not write result"));
}

}  // namespace
}  // namespace pkc
