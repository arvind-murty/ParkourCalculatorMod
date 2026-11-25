// search/repair: tests/integration/test_repair_resume.py's node_alternatives case.
#include "pkc/search/repair.hpp"

#include <string>

#include <gtest/gtest.h>

#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

// tests/support/repair_resume.route.
Value route() {
    return json(R"({"constraints": [], "passages": [], "hitEvents": [], "maxTotalRunTicks": 0,
                    "initial": {"position": [0.5, 1, 0.5], "velocity": [0, 0, 0]}, "objective": {"axis": "X", "sense": "MAX"}})");
}

// tests/support/repair_resume.best(value).
Value best(const Value& value) {
    return object({{"allocation", json("[0]")}, {"cost", integer_value(0)}, {"plan", json(R"({"ticks": 2, "events": []})")},
                   {"candidate", object({{"yaw", array({value, value})}, {"positions", json("[[0, 0], [0, 0], [0, 0]]")},
                                         {"objective", value}})}});
}

TEST(RepairResumeTests, NodeAlternativesKeepEachBranchChoiceAndItsCloseTimings) {
    // outcome(value)['best'] is best(value).
    const auto variant = [](const std::string& name, const char* choice, const Value& value) {
        return object({{"branch", text(name)}, {"best", object(with(fields(best(value)), "alternativeBranchKey", text(choice)))}});
    };
    const Value incumbent = json(R"({"rows": [], "passages": [], "hits": []})");
    const Array accepted = {variant(branch_key({}, {}, {}), "a", integer_value(10)), variant("a1", "a", real(9.9)),
                            variant("a2", "a", real(9.8)),  variant("a3", "a", real(9.75)),
                            variant("b0", "b", real(9.95)), variant("b1", "b", real(9.0)),
                            variant("b2", "b", real(9.9)),  variant("c0", "c", real(5.))};
    const Array held = node_alternatives(accepted, incumbent, key(route(), "objective"));
    // Choice a: the incumbent's two close timings; b: its best plus its one timing within 0.3; c: its best.
    Array branches;
    for (const Value& v : held) branches.push_back(key(v, "branch"));
    EXPECT_TRUE(py_eq(json(R"(["b0", "a1", "b2", "a2", "c0"])"), array(branches)));
}

}  // namespace
}  // namespace pkc
