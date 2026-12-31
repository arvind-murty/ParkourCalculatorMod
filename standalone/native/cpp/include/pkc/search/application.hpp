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

#include "pkc/io/search_checkpoint.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/numerics/result.hpp"
#include "pkc/search/dfs_search.hpp"
#include "pkc/value.hpp"

namespace pkc {

class ConstraintVariants;

enum class EventSearchKind { anchor_search };

// One session's allocation of work, including whether its DFS advanced.
struct RouteAllocation {
    std::int64_t calls = 0, expanded = 0;
    Termination termination = Termination::exhausted;
    std::int64_t before_depth = -1, after_depth = -1;  // deepest frame index, -1 with none
    bool advanced = false;
};

struct SearchTask {
    Scene scene;
    FaceGoal goal;
    SearchCaps caps;
};

SearchTask prepare_search_task(const Value& fixture);

struct EventSearchState {
    std::int64_t schema = 4;
    EventSearchKind kind = EventSearchKind::anchor_search;
    std::string context;
    std::optional<DfsState> dfs;
    std::optional<std::vector<Program>> initial_roots;
    SearchTask task;
    std::optional<Incumbent> best;
    std::int64_t sessions = 0;
    std::vector<RouteAllocation> allocations;
    std::optional<MotionBound> motion;
    std::optional<AnchorPolicy> anchor_policy;
    std::optional<GuidePlan> guide_plan;
};

// Which search solves the case: the anchor DFS from the start on, or the backward search from the goal back
// (search/backward/search.hpp). Never one after the other (owner, 2026-12-28: "no fallback").
enum class SearchDirection { forward, backward };

struct SolveCaseOptions {
    // The backward search keeps no state to resume and writes no records: with it, saving progress, resuming, records and
    // debug events are invalid.
    SearchDirection search = SearchDirection::forward;
    bool wall_hits = false;  // the backward search plans wall hits (BackwardOptions::wall_hits); invalid with the other
    bool weaker_presses = false;  // the same of weaker keys on single ticks (BackwardOptions::weaker_presses)
    std::optional<double> seconds;                 // settings.seconds override
    std::optional<std::int64_t> max_solver_calls;   // settings.max_solver_calls override
    std::string worker;                             // the pkc_numerics_worker executable
    std::function<bool()> cancelled;                // the cancel event; empty never cancels
    // The I/O boundary owns report metadata and creates savers for each frozen session. Empty writes no report.
    SearchSaverFactory make_saver;
    bool save_progress = false;  // save during the run too, and keep the whole state in the report so a run can resume it
    // Decodes a fresh owning state on each call: copying mutable DFS graphs would share them between runs.
    // Empty starts fresh; the input boundary owns the checkpoint bytes and decoding.
    std::function<EventSearchState()> load_resume_state;
    std::shared_ptr<SearchRecords> records;  // the run's search records (io/search_records.hpp); null writes none
    // Also write the debug events (pkc/debug.hpp) into the records, and keep feasible nodes' accepted results.
    bool debug = false;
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
    SearchPublicationObserver observe_publication;
};

struct SolvedCase {
    Value result;  // the report's result, its searchState entry null
    std::optional<EventSearchState> state;  // what that entry stands for; empty when the search stopped before keeping one
    Value validation;
};
// {result, validation} with the state's JSON in place, which is several times the state's size (io/state_pieces.hpp
// saves it without building it).
Value to_value(const SolvedCase& solved);

// Solves the task `fixture` describes. An invalid task throws std::invalid_argument.
SolvedCase solve_case(const Value& fixture, const SolveCaseOptions& options);

// An incumbent's independent replay on its scene: it passes when the scalar replay is feasible, reproduces the
// incumbent's horizontal motion exactly, keeps its support checks and passes the scene geometry check. A replay whose
// vertical schedule fails stops with only a reason.
enum class WitnessReplayReason { vertical_replay };

struct WitnessReplay {
    bool passed = false;
    std::optional<WitnessReplayReason> reason;
    std::optional<bool> scalar_feasible, supports;
    std::optional<SceneCheck> geometry;  // the scene geometry check
    std::optional<bool> exact_horizontal_replay;
    std::optional<std::int64_t> ticks;
    std::optional<double> threshold, objective;
    std::optional<bool> objective_has_y;
    std::optional<CandidateModel> model;
};

// The best candidate's witness replayed on the scene.
WitnessReplay replay_witness(const Scene& scene, const RouteBest& best);

// The numerical problem the witness of `best` was solved on, rebuilt as the replay rebuilds it. The plan (with its
// vertical replay) and the problem are absent when the witness's vertical replay fails.
struct WitnessProblem {
    Route route;
    std::optional<Plan> plan;
    std::optional<Problem> problem;
};
WitnessProblem witness_problem(const Scene& scene, const RouteBest& best);

// One decision check of `program` (which names its decision node and depth) with the anchor search's node machinery:
// the gate's preparation, the relaxed pipeline and the repair loop over contact and obstacle-side variants, within
// `seconds`. Unlike a search node it has no guide plan or prior anchors (its candidate check accepts every witness),
// and it optimizes `objective` when given (the search's node objective, as AnchorScene::program_aim computes
// it), else the route's own objective. A feasible check's repair_state->accepted_result->best is its witness.
struct ProgramSolve {
    NodeEvaluation evaluation;
    std::shared_ptr<const RepairState> repair_state;  // the check's last repair state
};
ProgramSolve solve_program(const Scene& scene, const Program& program, const SolveCaseOptions& options, double seconds,
                           const std::optional<Objective>& objective = std::nullopt);

// The transfer-time bounds of the guide plan on a fresh gate, continuing from the `saved` records, as the entry's
// searches compute them.
TransferBounds transfer_bounds(const Scene& scene, const GuidePlan& guides, const MotionBound& motion,
                               const TransferBounds& saved = {});

}  // namespace pkc
