#include "pkc/search/dfs_state.hpp"

#include <gtest/gtest.h>

#include "pkc/search/application.hpp"
#include "support/compiler.hpp"
#include "support/generation.hpp"
#include "support/numerics.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::identical;
using test::key;

bool any_record_with_frame_end(const Value& state) {
    for (const char* list : {"frames", "stack"})
        for (const Value& frame : items(key(state, list)))
            for (const Value& record : items(key(frame, "records")))
                if (is_truthy(get_or_null(fields(record), "frameEnd"))) return true;
    return false;
}

// The state a real search publishes round-trips through the typed state. A work-only Real11 physical-anchors search
// capped at 60 solver calls holds frame-end records and frontier generations, and its frames carry their programs.
TEST(DfsStateTests, APublishedDfsStateRoundTrips) {
    REQUIRE_WORKER();
    const Value fixture = test::standalone_json("cases/real11/physical-anchors.json");
    SolveCaseOptions options;
    options.worker = test::worker();
    options.max_solver_calls = 60;
    const Value solved = to_value(solve_case(
        object(with(fields(fixture), "settings", object(with(fields(key(fixture, "settings")), "work_only",
                                                             boolean(true))))),
        options));
    const Value& state = key(key(key(solved, "result"), "searchState"), "dfs");
    bool generations = false;
    for (const Value& frame : items(key(state, "frames"))) generations = generations || is_truthy(key(frame, "generation"));
    EXPECT_TRUE(any_record_with_frame_end(state));
    EXPECT_TRUE(generations);
    EXPECT_TRUE(identical(state, to_value(dfs_state_from_value(state))));
}

}  // namespace
}  // namespace pkc
