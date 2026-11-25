#include "pkc/search/dfs_state.hpp"

#include <gtest/gtest.h>

#include "support/values.hpp"

namespace pkc {
namespace {

using test::golden;
using test::identical;
using test::key;

bool any_record_with_frame_end(const Value& state) {
    for (const char* list : {"frames", "stack"})
        for (const Value& frame : items(key(state, list)))
            for (const Value& record : items(key(frame, "records")))
                if (py_truthy(get_or_null(fields(record), "frameEnd"))) return true;
    return false;
}

// The states a real (Python-mode) search published: the recorded corpus must still cover frame-end records and
// frontier generations, and each round-trips through the typed state.
TEST(ProgramModelTests, PublishedDfsStatesRoundTrip) {
    const Value g = golden("native_core/programs");
    const Array& states = items(key(g, "dfsStates"));
    bool frame_ends = false, generations = false;
    for (const Value& state : states) {
        frame_ends = frame_ends || any_record_with_frame_end(state);
        for (const Value& frame : items(key(state, "frames"))) generations = generations || py_truthy(key(frame, "generation"));
        EXPECT_TRUE(identical(state, to_value(dfs_state_from_value(state))));
    }
    EXPECT_TRUE(frame_ends && generations);
}

}  // namespace
}  // namespace pkc
