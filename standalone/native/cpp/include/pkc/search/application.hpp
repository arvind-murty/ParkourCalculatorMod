// The solve entry: one task through the checkpoint route, the event search's sessions and the anchor search. It
// provides the search's services: the work budget (work.hpp), the compiler (the coefficient tables, scene checks and
// footprints, counted), the interaction gate's preparation cache, the node solves' services, the transfer-time bounds
// and the final replay. Routes with wall hits or ladder events are rejected (neither occurs: the search forces
// maxWallHits=0 and runs without ladders).
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "pkc/io/store.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/numerics/result.hpp"
#include "pkc/search/dfs_search.hpp"
#include "pkc/value.hpp"

namespace pkc {

class ConstraintVariants;

enum class EventSearchKind { event_route_search };

// One session's allocation of work, including whether its DFS advanced.
struct RouteAllocation {
    std::int64_t calls = 0, expanded = 0;
    std::string termination;
    std::int64_t before_depth = -1, after_depth = -1;  // deepest frame index, -1 with none
    bool advanced = false;
};

struct EventSearchState {
    std::int64_t schema = 2;
    EventSearchKind kind = EventSearchKind::event_route_search;
    std::string context;
    RouteDomain domain;
    EventGraph graph;
    Nullable<DfsState> dfs;
    Nullable<std::vector<Program>> initial_roots;
    Value effective_request;  // the authored request, solved again when resuming
    Nullable<Incumbent> best;
    std::int64_t sessions = 0;
    std::vector<RouteAllocation> allocations;
    std::optional<MotionBound> motion;
    std::optional<AnchorPolicy> anchor_policy;
    std::optional<GuidePlan> guide_plan;
};

struct SolveCaseOptions {
    std::optional<double> seconds;                  // settings.seconds override
    std::optional<std::int64_t> max_solver_calls;   // settings.max_solver_calls override
    std::string worker;                             // the pkc_numerics_worker executable
    std::function<bool()> cancelled;                // the cancel event; empty never cancels
    // The checkpoint store the run saves into, as the solve CLI's SearchCheckpoint does: with `save_progress` every
    // transition and repair progress, then always the final report {metadata, windows, result, validation}. Null
    // saves nothing.
    std::shared_ptr<CheckpointStore> store;
    Value metadata;
    bool save_progress = false;
    // Decodes a fresh owning state on each call: copying mutable DFS graphs would share them between runs.
    // Empty starts fresh; the input boundary owns the checkpoint bytes and decoding.
    std::function<EventSearchState()> load_resume_state;
    std::shared_ptr<SearchRecords> records;  // the run's search records (io/search_records.hpp); null writes none
    // Test seam: called before (result null) and after each relaxed request a
    // node solve dispatches, with the mode ('solve', 'confirmed', 'full_strength'); empty observes nothing.
    std::function<void(const std::string& mode, const Problem& problem, double seconds, bool stop_on_feasible,
                       const NumericalResult* result)>
        request_observer;
    // Test seam: sees each constraint-variant generator a node solve builds (EvaluateHooks::observe_variants); empty
    // sees none.
    std::function<void(const ConstraintVariants& variants)> observe_variants;
    // Tests only, unset in production: the frames' program source (DfsHooks::frame_source); empty uses the Frontier.
    decltype(DfsHooks::frame_source) frame_source;
    // Tests only, unset in production: sees each node solve's repair call (EvaluateHooks::observe_repair).
    decltype(EvaluateHooks::observe_repair) observe_repair;
    // Tests only, unset in production: the relaxed dispatch's alarm fraction; unset keeps disk's ALARM_FRACTION.
    std::optional<double> alarm_fraction;
    // Tests only, unset in production: sees each snapshot the search's saver published, after it, with its DfsHooks
    // name ('publish', 'begin_repair', 'repair_progress') and the event search state the saver fills (dfs null).
    std::function<void(const std::string& hook, const Value& outer, const DfsSnapshot& snapshot)> observe_publication;
};

// Solves the task `fixture` describes: {result, validation}. An invalid task throws std::invalid_argument.
Value solve_case(const Value& fixture, const SolveCaseOptions& options);

// An incumbent's independent replay on its scene: it passes when the scalar replay is feasible, reproduces the
// incumbent's horizontal motion exactly, keeps its support checks and passes the scene geometry check. A replay whose
// vertical schedule fails stops with only a reason.
struct WitnessReplay {
    bool passed = false;
    std::optional<std::string> reason;
    std::optional<bool> scalar_feasible, supports;
    std::optional<SceneCheck> geometry;  // the scene geometry check
    std::optional<bool> exact_horizontal_replay;
    std::optional<std::int64_t> ticks;
    std::optional<Num> threshold, objective;
    std::optional<bool> objective_has_y;
    std::optional<Nullable<std::string>> model;
};

// The best candidate's witness replayed on the scene.
WitnessReplay replay_witness(const Scene& scene, const RouteBest& best);

// The transfer-time bounds of the guide plan on a fresh gate, continuing from the `saved` records, as the entry's
// searches compute them.
TransferBounds transfer_bounds(const Scene& scene, const GuidePlan& guides, const MotionBound& motion,
                               const TransferBounds& saved = {});

}  // namespace pkc
