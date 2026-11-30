// Shared fixtures for the search tests: tests/support/ordered_route's route, checkpoint_guidance's flat scene and the
// continuation round trip.
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "pkc/movement/generation.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/dfs_state.hpp"
#include "pkc/search/frontier.hpp"
#include "pkc/value.hpp"

namespace pkc {
struct Settings;  // search/application_internal.hpp
}

namespace pkc::test {

// Settings as task_settings makes them for a `work_only` case: no wall-time limit decides the outcome.
Settings work_only_settings();

Value route(int jumps = 2);  // a scheduled route of `jumps` jumps over equal blocks
Object flat_request();       // flat_scene's request, unprepared
Value flat_scene();
// `runs` run choices that stay on start, then a jump onto the goal block, from the normal choices (no gate).
Value flight(const Value& base, std::int64_t runs);
// The continuation saved and read back inside a DfsState, the only codec the headers expose.
Continuation saved_and_resumed(const Continuation& continuation);

struct Counts {  // a program's local T, J, R and A counts
    std::int64_t T = 0, J = 0, R = 0, A = 0;
};
Counts local_counts(const Program& program);
Counts local_counts(const Value& program);

// The Frontier over `scene` (threshold 0) with a real InteractionGate and AnchorScene. The screen is the NodeSearch
// screen, the program filter the frame's caps and hard latch (NodeSearch::eligible at proposal time) plus `eligible` at
// take time, the run policy's ordinary test `ordinary`, and a guide leg in `guide_points` gives expansion_context's
// forward and the same-face fit. Unset hooks
// are the defaults: every proposal passes, every program is eligible, nothing is live, no decision is ordinary.
struct FrontierRun {
    Value scene;
    InteractionGate gate;
    AnchorScene anchors;
    std::function<std::vector<MovementChoice>(const std::string&, const GenerationContext&)> choices;  // unset: generated
    std::function<Value(Program& program)> screen;
    std::function<bool(Value& program)> eligible;
    std::function<Value(Value& program, OrderedMap<Value>& nodes)> evaluate;
    std::function<bool(const Value& program)> ordinary;
    std::function<std::vector<Value>()> live;
    Object caps;           // NodeFrame::request
    bool latched = false;  // a hard latch on the start→goal span
    Array guide_points;
    Value policy_context;
    double seconds = 2;
    std::function<void(const Value& event)> record;  // the search records' sink; unset writes none

    explicit FrontierRun(const Value& s);

    NodeSearch node_search();
    bool node_eligible(Value& program);  // NodeSearch::eligible on the frame, as the DFS wires FrontierHooks::eligible
    Frontier frontier(Generation& generation, const Value& settings, std::vector<Value> initial);
};

}  // namespace pkc::test
