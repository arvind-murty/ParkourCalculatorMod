// The anchor DFS's search state, typed where the loop or its frontier owns it. Subtrees other units own (solver results
// and witnesses, adapter goals) stay Values. Some objects sit in two places (a closed frame
// in `frames` and `suspended`, a final record in a frame's records and `finalAttempts`, a record's child in the
// incumbent) and are mutated through either path; shared_ptr members keep that sharing within a session. Decoding,
// like a JSON round trip, shares nothing.
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "pkc/search/ordered_route.hpp"
#include "pkc/ordered_map.hpp"
#include "pkc/program.hpp"
#include "pkc/search/anchors/adapter.hpp"
#include "pkc/search/frontier.hpp"
#include "pkc/spatial/event_routes.hpp"
#include "pkc/value.hpp"

namespace pkc {

using SharedProgram = std::shared_ptr<Program>;  // a program more than one place holds

struct FrameParent {  // a frame's or discovery's parent
    std::int64_t frame = 0;
    std::string candidate;
};

struct InFlight {  // a frame's in-flight program
    std::string id;
    SharedProgram program;
};

struct Evaluation {  // a record's evaluation row
    std::int64_t session = 0;
    Nullable<WorkSummary> work;
};

struct Record {  // a frame's scored candidate (score, variant_record)
    std::string id;
    SharedProgram program;
    std::string status;
    Nullable<std::string> termination;
    Nullable<NodeFeasibility> node_feasibility;
    std::string objective_mode;
    Nullable<std::int64_t> arrival;
    Nullable<Num> value;
    Nullable<WorkSummary> work;
    GoalSpec goal;
    Value goal_key;
    std::vector<Evaluation> evaluations;
    bool tried = false;
    Nullable<SolveScope> solve_scope;
    Value solve_identity;
    std::vector<RouteAttempt> numerical_attempts;
    std::vector<ContactAttempt> contact_attempts;
    std::string candidate_key;
    Value score_context_key, guide_id;
    std::int64_t ticks = 0;
    bool complete = false;
    std::optional<RouteBest> witness;
    std::optional<SharedProgram> child;
    std::optional<RouteBest> guidance_witness;
    std::optional<Value> transfer_structure, earlier_transfers;
    std::optional<Nullable<std::int64_t>> refinement_session;
    std::optional<Value> preparation_deferral, time_bound_exclusion, refinement_time_exclusion;
    std::optional<std::string> variant_of;
    std::optional<std::int64_t> restored_fallbacks;
    std::optional<Value> frame_end;  // the frame-end re-solve's record once it ran
};

// Why a frame's held options were released: the failure that ran its other options out.
struct Recovery {
    std::string reason;
    std::optional<std::string> candidate, model;
    std::optional<std::int64_t> frame;
    std::optional<Nullable<std::int64_t>> frame_best_tick;
};

struct Frame {  // make_frame
    std::int64_t id = 0, index = 0;
    std::vector<Program> parents;
    Nullable<FrameParent> parent;
    GoalSpec goal;
    std::string phase;
    Generation generation;
    std::vector<SharedProgram> ready;
    std::vector<std::shared_ptr<Record>> records;
    Nullable<InFlight> in_flight;
    bool source_exhausted = false;
    std::int64_t batches = 0;
    GoalRequest goal_request;
    EventCursor semantic_cursor;
    std::string owner;
    std::optional<Value> guide, score_context_key;
    std::optional<std::string> comparison_context_id;
    std::optional<TickPeers> tick_peers;  // the peer index assess reads
    std::optional<std::int64_t> tick_peer_revision;
    std::optional<Recovery> recovery_failure;
    std::optional<bool> validated_finish;
    std::optional<std::vector<std::string>> failed_candidates;
};

// One search event: its kind, where and when, and the fields that kind records.
struct Transition {
    std::string kind;
    std::int64_t frame = 0, depth = 0, session = 0;
    Num elapsed_seconds;
    std::optional<std::string> candidate, status, termination, span;
    std::optional<Nullable<std::int64_t>> arrival;
    std::optional<Num> objective;
    std::optional<std::int64_t> count, inputs, revision;
    std::optional<bool> exhausted, refinement, cached_witness;
    std::optional<GoalSpec> goal;
    std::optional<Value> proof, parent;
    std::optional<PriorityKey> key;
    std::optional<Recovery> recovery;
};

struct WindowCheckpoint {
    std::int64_t tick = 0;
};

struct Retention {
    std::string policy;
};

struct Window {  // a frame's saved siblings when it opens a child
    WindowCheckpoint checkpoint;
    GoalSpec goal;
    std::int64_t frame = 0;
    std::vector<Record> candidates;  // copies
    std::vector<std::string> retained, deferred;
    std::int64_t scored = 0, unknown = 0, heuristic_drops = 0;
    Generation generation;
    Retention retention;
};

struct HardLatch {  // the state's hard latch of one pair
    std::int64_t version = 0, revision = 0;
    std::string candidate;
    std::int64_t frame = 0;
    Value model;
    std::int64_t inputs = 0;
    Value transfer_structure;
};

struct NodeResult {  // a decision node's verdict with its parent, depth and kind
    Nullable<std::string> parent;
    std::int64_t depth = 0;
    std::optional<std::string> kind;
    NodeFeasibility verdict;
};

struct QueryService {  // an observation's service (observability/turns.hpp)
    std::int64_t latch_revision = 0;
    bool hard_latched = false, run_deferral_enabled = false, tick_deferral_enabled = false;
    std::int64_t comparison_policy = 0;
};

struct ObservationQuery {
    Value model;
    std::string status;
    Num elapsed_seconds;
    WorkSummary metrics;
    QueryService service;
};

struct ObservationReplay {
    Value model;
    std::vector<Num> point;
    std::vector<TurnDistance> distances;
    bool would_flip = false;
};

struct ObservationDecision {  // an observation's event
    std::string id;
    Nullable<std::string> parent;
    std::int64_t depth = 0, last_solved_depth = 0, point_tick = 0;
    std::string point_source;
    std::int64_t version = 0;  // the classify label's fields
    std::string guide;
    std::int64_t span = 0;
    std::vector<Num> point;
    bool is_turnaround = false;
    std::vector<TurnDistance> distances;
    ComparisonCounts counts;
    std::string mode;
    PriorityKey key;
    std::string kind;
    std::vector<ObservationQuery> queries;
    std::vector<ObservationReplay> replays;
    std::optional<std::int64_t> selected;
};

struct Observations {
    bool enabled = false;
    OrderedMap<ObservationDecision> decisions;
};

struct TimeBoundExclusion {
    std::string id;
    Value proof;
};

struct MinimumRunExclusion {  // run_bound's deferral, and its restoration
    std::int64_t frame = 0;
    std::string candidate;
    Value proof;
    Program program;
    std::int64_t span = 0;
    Value decision;
    bool is_turnaround = false;
    std::int64_t latch_revision = 0;
    std::optional<bool> restored;
    std::optional<Recovery> recovery;
    std::optional<bool> retired;
    std::optional<Value> restoration_exclusion;
};

struct Discovery {  // the state's discovery of one owner
    std::string owner;
    std::int64_t index = 0;
    std::vector<Program> parents;
    Nullable<FrameParent> parent;
    EventCursor cursor;
    Value continuation;
    bool exhausted = false;
};

struct DiscoveryWork {
    std::int64_t expansions = 0, materializations = 0;
};

struct ComparisonWork {
    std::int64_t assessments = 0, cache_hits = 0, peer_checks = 0;
};

struct LocalSetupAlias {
    std::string owner;
    Value request;
};

struct Incumbent {  // a final record's witness, flat beside the record's child as its movement program
    SharedProgram movement_program;
    Value block_ids;
    RouteBest witness;
};

struct DfsState {
    std::int64_t version = 0;
    std::string kind, context;
    std::vector<Program> initial_roots;
    std::vector<std::shared_ptr<Frame>> stack, suspended, frames;
    std::vector<Transition> transitions;
    std::vector<Window> windows;
    std::vector<std::shared_ptr<Record>> final_attempts;
    Nullable<Incumbent> best;
    std::int64_t cumulative_calls = 0, session = 0, expanded = 0, next_frame = 0;
    std::vector<std::shared_ptr<Frame>> goal_queue;
    OrderedMap<std::vector<std::int64_t>> goal_owners;
    OrderedMap<Discovery> discovery;
    OrderedMap<HardLatch> hard_latches;
    std::int64_t latch_revision = 0;
    OrderedMap<NodeResult> node_results;
    Observations observations;
    std::vector<TimeBoundExclusion> time_bound_exclusions;
    std::vector<MinimumRunExclusion> minimum_run_exclusions;
    std::optional<DiscoveryWork> discovery_work;  // set when a session's loop starts
    std::optional<ComparisonWork> comparison_work;
    std::optional<OrderedMap<ComparisonDecision>> comparison_decisions;  // by "frame:candidate"
    std::optional<std::vector<LocalSetupAlias>> local_setup_aliases;
    std::optional<std::string> pending_goal_owner;
    std::optional<TransferBounds> transfer_time_bounds;
    std::optional<Num> first_full_solution_seconds;
};

DfsState dfs_state_from_value(const Value& value);
Value to_value(const DfsState& state);
Value to_value(const Incumbent& incumbent);
Value to_value(const HardLatch& latch);
MinimumRunExclusion minimum_run_exclusion_from_value(const Value& value);
Value to_value(const ObservationQuery& query);
Value to_value(const ObservationReplay& replay);

}  // namespace pkc
