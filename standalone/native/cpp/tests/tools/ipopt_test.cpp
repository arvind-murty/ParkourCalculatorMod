// pkc_ipopt against its expected runs (the ipopt fixture): a ladder capture, a warm feasibility-only start from that
// run's solution, and a misuse.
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
#include "value_ops.hpp"

namespace pkc {
namespace {

using test::expected;
using test::identical;
using test::key;
using test::timeless;

const std::string kData = std::string(PKC_TEST_FIXTURES) + "/numerics/";

// The run without its output's problem hash: the Python solver that wrote the expected runs hashed the problem's JSON.
Value unhashed(const Value& run) {
    Object output = fields(key(run, "output"));
    erase(output, "problemHash");
    return object(with(fields(run), "output", object(std::move(output))));
}

TEST(IpoptToolTests, ResultsMatchTheExpectedResults) {
#ifndef PKC_NUMERICS_WORKER
    GTEST_FAIL() << "pkc_numerics_worker is not built (PKC_CASADI_ROOT)";
#endif
    const Value g = expected("ipopt");
    test::TemporaryDirectory directory;
    const std::string initial = (directory.path() / "ladder-initial.json").string();
    std::ofstream(initial) << dumps(key(g, "initialSolution"), false, false);
    const std::vector<std::string> ladder = {"--input", kData + "real11-200.json.gz", "--seconds", "10", "--ladder-capture",
                                             kData + "real11-ladder-evidence.json.gz"};
    std::vector<std::string> warm = ladder;
    for (const char* extra : {"--feasibility-only", "--initial-solution"}) warm.push_back(extra);
    warm.push_back(initial);
    const std::vector<std::pair<std::string, std::vector<std::string>>> runs = {
        {"ladder", ladder}, {"warm", warm}, {"misuse", {"--input", kData + "real11-200.json.gz", "--capture-start", "3"}}};
    std::vector<std::string> hashes;
    for (const auto& [name, arguments] : runs) {
        SCOPED_TRACE(name);
        const std::string output = (directory.path() / (name + "-native.json")).string();
        std::vector<std::string> all = arguments;
        all.push_back("--output");
        all.push_back(output);
        const test::Completed completed = test::run(PKC_IPOPT_BINARY, all);
        const Value native = object({{"code", integer_value(completed.code)}, {"stdout", loads(completed.out)},
                                     {"output", timeless(read_json(output))}});
        EXPECT_TRUE(identical(unhashed(key(key(g, "runs"), name)), unhashed(native))) << completed.err;
        if (const Value* hash = get(fields(key(native, "output")), "problemHash")) hashes.push_back(as_text(*hash));
    }
    // The warm run differs only in its run settings.
    ASSERT_EQ(2u, hashes.size());
    EXPECT_EQ(hashes[0], hashes[1]);
}

// ---- pkc_ipopt's process behavior

TEST(IpoptToolTests, CliWritesStructuredErrorAtomically) {
    test::TemporaryDirectory directory;
    const std::filesystem::path source = directory.path() / "bad.json", target = directory.path() / "result.json";
    std::ofstream(source) << "{}";
    std::vector<std::string> command = {"--input", source.string(), "--output", target.string()};
    test::Completed completed = test::run(PKC_IPOPT_BINARY, command, 5);
    EXPECT_EQ(3, completed.code);
    EXPECT_TRUE(test::json_eq(text("error"), key(read_json(target.string()), "status")));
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
