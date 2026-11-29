// Shared fixtures for the search tests: tests/support/checkpoint_guidance's flat scene and the continuation round trip.
#pragma once

#include "pkc/search/dfs_state.hpp"
#include "pkc/search/frontier.hpp"
#include "pkc/value.hpp"

namespace pkc::test {

Object flat_request();  // tests/support/checkpoint_guidance.flat_scene(), unprepared
Value flat_scene();     // tests/support/checkpoint_guidance.flat_scene()
// json.loads(json.dumps(continuation)): saved and read back inside a DfsState, the only codec the headers expose.
Continuation saved_and_resumed(const Continuation& continuation);

}  // namespace pkc::test
