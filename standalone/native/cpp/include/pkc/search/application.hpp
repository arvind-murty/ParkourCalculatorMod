// The solve entry: one task through the checkpoint route, the event search's sessions and the anchor search. It
// provides the search's services: the work budget (work.hpp), the compiler (the coefficient tables, scene checks and
// footprints, counted), the interaction gate's preparation cache, the node solves' services, the transfer-time bounds
// and the final replay. Routes with wall hits or ladder events are rejected (neither occurs: the search forces
// maxWallHits=0 and runs without ladders).
#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "pkc/io/store.hpp"
#include "pkc/search/dfs_search.hpp"
#include "pkc/value.hpp"

namespace pkc {

class ConstraintVariants;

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
    Value resume_state;  // a saved event search state (report result.searchState) to continue; null starts fresh
    std::shared_ptr<SearchRecords> records;  // the run's search records (io/search_records.hpp); null writes none
    // Test seam: called before (result null) and after each relaxed request a
    // node solve dispatches, with the mode ('solve', 'confirmed', 'full_strength'); empty observes nothing.
    std::function<void(const std::string& mode, const Value& problem, double seconds, bool stop_on_feasible,
                       const Value* result)>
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

// The best candidate's witness replayed on the scene.
Value replay_witness(const Value& scene, const Value& best);

// The numerical problem the witness of `best` was solved on, rebuilt as the replay rebuilds it: {route, plan,
// problem}, with plan and problem null when the witness's vertical replay fails.
Value witness_problem(const Value& scene, const Value& best);

// One decision check of `program` (which names its decisionNode and decisionDepth) with the anchor search's node
// machinery: the gate's preparation, the relaxed dispatch with the post-alarm pipeline, and the repair loop over contact
// and obstacle-side variants, within `seconds`. Unlike a search node it has no guide plan or prior anchors (its
// candidate check accepts every witness), and it optimizes `objective`: the search's node objective when given (as
// AnchorScene::program_objective computes it), else the route's own objective. The check's result {status, program,
// alternatives, repairState}; a feasible check's repairState.acceptedResult.best is its witness.
Value solve_program(const Value& scene, const Value& program, const SolveCaseOptions& options, double seconds,
                    const Value& objective = Value{nullptr});

// The transfer-time bounds of the guide plan on a fresh gate, continuing from the `saved` records, as the entry's
// searches compute them.
Value transfer_bounds(const Value& scene, const Value& guides, const Value& motion, const Value& saved);

}  // namespace pkc
