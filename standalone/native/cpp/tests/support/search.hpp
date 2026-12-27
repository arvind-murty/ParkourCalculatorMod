// Shared fixtures for the search tests: tests/support/ordered_route's route, checkpoint_guidance's flat scene and the
// continuation round trip.
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "pkc/movement/generation.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/application.hpp"
#include "pkc/search/bounds/remaining.hpp"
#include "pkc/search/goals.hpp"
#include "pkc/search/dfs_state.hpp"
#include "pkc/search/frontier.hpp"
#include "pkc/value.hpp"

namespace pkc::test {

Value route();               // an unprepared route of one 12-tick jump between two equal faces 2 apart
Object flat_request();       // flat_scene's request, unprepared
Scene flat_scene();
// One move of `generated`, a normal choice that jumps or not, ends on `support` (a face name) and, when `ticks` is
// given, lasts that many ticks.
struct GeneratedMove {
    bool jump = false;
    std::string support;
    std::optional<std::int64_t> ticks = std::nullopt;
};
// The program of `moves` from the start, each a normal choice (no gate) as asked: a run's on the support rectangle
// holding the start's x and z when one does, else (and a jump's) the first generated.
Program generated(const Scene& base, const std::vector<GeneratedMove>& moves);
// Every program `parent` gets from the normal choices that jump or not as asked and end on `support`, in generation
// order, with `gate` when given.
std::vector<Program> children(const Scene& base, const Program& parent, bool jump, const std::string& support,
                              InteractionGate* gate = nullptr);
// `runs` run choices that stay on start, then a jump onto the goal block.
Value flight(const Scene& base, std::int64_t runs);
// What a program's keys must follow, built from its fields directly (not the key's own field walk): the program without
// the fields its keys leave out, its rows unnamed and sorted with their owners; for the sibling key (`sibling`), also
// without its variant and repair rows and corner turns.
Value key_content(const Program& program, bool sibling);
// Every way the keys of `programs` disagree with their content, empty when none: equal sibling keys exactly when equal
// sibling content, equal program keys exactly when equal content, equal physics keys for equal program keys, and each
// key the same hashed from tick 0 (a program's stored parent chains only spare re-hashing).
std::vector<std::string> key_disagreements(const std::vector<Program>& programs);
// The Real11 anchor case (anchor-feasibility/real11-anchors.json): the scene, its anchor policy and its terminal goal.
struct Real11Anchors {
    Scene scene;
    AnchorPolicy policy;
    FaceGoal task;
};
Real11Anchors real11_anchors();
// The Real11 program onto b3: 8 runs on b1, a 9-tick jump onto b2, 2 runs on b2, then a 9-tick jump onto b3 that lands
// at tick 28.
Program real11_onto_b3(const Scene& scene);
// `program` solved as a search node solves it, maximizing `objective` (by default the end position's x).
ProgramSolve node_solve(const Scene& scene, Program program, const Objective& objective = {});
// The continuation saved and read back inside a DfsState, the only codec the headers expose.
Continuation saved_and_resumed(const Continuation& continuation);
std::vector<Program> waiting(const ProgramQueue& queue);        // its programs, in the order they are taken
ProgramQueue queue_of(const std::vector<Program>& programs);  // all under one key, so taken in this order

struct Counts {  // a program's local T, J, R and A counts
    std::int64_t T = 0, J = 0, R = 0, A = 0;
};
Counts local_counts(const Program& program);
Counts local_counts(const Value& program);

// A guide plan from a test's partial guide JSON, the fields it leaves out at their defaults. A stub without a
// coverPhase has covers taken after the support check ("post"), which the bounds do not pad.
GuidePlan guide_plan(const Value& stub);
MotionBound motion(const Value& stub);  // a motion bound from its JSON

// A FrontierHooks::budget that suspends the run on `generation` once `limit` more programs are expanded and every
// ready program is emitted, leaving the rest queued. `generation` must outlive it.
std::function<void()> stop_after_expansions(const Generation& generation, std::int64_t limit);

// The Frontier over `scene` (threshold 0) with a real InteractionGate and AnchorScene. The screen is the NodeSearch
// screen, the program filter the frame's caps and hard latch (NodeSearch::eligible at proposal time) plus `eligible` at
// take time, the run policy's ordinary test `ordinary`, and a guide leg in `guide_points` gives expansion_context's
// forward and the same-face fit. Unset hooks
// are the defaults: every proposal passes (its analysis built, as the real screen leaves it for the natural fit),
// every program is eligible, nothing is live, no decision is ordinary.
struct FrontierRun {
    Scene scene;
    InteractionGate gate;
    AnchorScene anchors;
    std::function<std::vector<MovementChoice>(MovementType, const GenerationContext&)> choices;  // unset: generated
    std::function<Value(Program& program)> screen;
    std::function<bool(Program& program)> eligible;
    std::function<NodeEvaluation(Program& program, OrderedMap<NodeEntry>& nodes)> evaluate;
    std::function<bool(const Program& program)> ordinary;
    std::function<std::vector<Program>()> live;  // the frame's own live work, which only grows
    SearchCaps caps;       // NodeFrame::caps
    bool latched = false;  // a hard latch on the start→goal span
    std::vector<GuidePoint> guide_points;
    std::optional<GuidePlan> guides;  // the whole guide plan, instead of one of `guide_points`
    BackwardRules backward_rules;     // NodeFrame::backward_rules, every rule off
    std::vector<SolvedLanding> landings;  // DfsState::landings, which the frontier adds to
    std::function<bool(const Program& faster, const Program& slower)> lands;  // NodeSearch::lands_fn
    std::optional<DecisionPolicy> policy_context = DecisionPolicy{};
    double seconds = 2;
    PriorityHook priority;  // unset: an ordinary decision's queue key
    std::optional<std::int64_t> expansions;  // stop_after_expansions' limit; unset runs on
    std::function<void(const Value& event)> record; // the search records' sink; unset writes none

    explicit FrontierRun(const Scene& s);

    NodeSearch node_search();
    bool node_eligible(Program& program);  // NodeSearch::eligible on the frame, as the DFS wires FrontierHooks::eligible
    Frontier frontier(Generation& generation, const MovementSettings& settings, std::vector<Program> initial);
};

}  // namespace pkc::test
