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

namespace pkc::test {

Value route(int jumps = 2);  // tests/support/ordered_route.route
Object flat_request();       // tests/support/checkpoint_guidance.flat_scene(), unprepared
Value flat_scene();          // tests/support/checkpoint_guidance.flat_scene()
// tests/support/minimum_runs.flight(scene, runs): `runs` run choices that stay on start, then a jump onto the goal block,
// from movement/normal's choices (interactionGate=None).
Value flight(const Value& base, std::int64_t runs);
// json.loads(json.dumps(continuation)): saved and read back inside a DfsState, the only codec the headers expose.
Continuation saved_and_resumed(const Continuation& continuation);

struct Counts {  // search/anchors/policy.local_counts
    std::int64_t T = 0, J = 0, R = 0, A = 0;
};
Counts local_counts(const Program& program);
Counts local_counts(const Value& program);

// persistent_programs(scene, settings, report, initial_programs, threshold=0., ...) on the native Frontier with a real
// InteractionGate and AnchorScene. The Python's screen is the NodeSearch screen, its program_filter the frame's caps
// and hard latch (NodeSearch::eligible at proposal time) plus `eligible` at take time, its run_policy['ordinary']
// `ordinary`, and a guide leg in `guide_points` gives expansion_context's forward and the same-face fit. Unset hooks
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

    explicit FrontierRun(const Value& s);

    NodeSearch node_search();
    bool node_eligible(Value& program);  // NodeSearch::eligible on the frame, as the DFS wires FrontierHooks::eligible
    Frontier frontier(Generation& generation, const Value& settings, std::vector<Value> initial);
};

}  // namespace pkc::test
