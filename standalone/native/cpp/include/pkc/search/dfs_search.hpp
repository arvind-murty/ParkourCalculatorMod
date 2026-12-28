// The anchor DFS loop from its first publish through the main loop and its frame-end re-solves, owning the typed
// search state (search/dfs_state.hpp) and running each frame's movement frontier (search/frontier.hpp) with its
// decision checks. The solve entry (search/application.hpp) owns the preamble (roots, context digest, resume checks,
// the gate) and the result, and serves through DfsHooks the gate preparations, the anchor-leg, finish and node solve
// services, progress saving and the work budget. The anchor adapter (search/anchors/adapter.hpp) serves the stage
// views, discovery, advance and candidate checks.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "pkc/io/search_checkpoint.hpp"
#include "pkc/io/search_records.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/search/anchors/adapter.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/bounds/remaining.hpp"
#include "pkc/search/dfs.hpp"
#include "pkc/search/dfs_state.hpp"
#include "pkc/search/node.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/value.hpp"

namespace pkc {

// Full-strength solves have no deadline (user, 2026-11-23); this only bounds a hung one, and a work-only run lifts it.
inline constexpr double kFrameEndSeconds = 600.;

// One leg solve's arguments: the landing block, the solve policy, the guide objective (or null) and the budget. A
// frame-end re-solve runs on its own work with its own candidate budget and repairs the witness's route (else null).
struct LegArgs {
    std::string landing;
    SolvePolicy policy;
    std::optional<Objective> guide_objective;  // the stage's progress objective; absent in the final frame
    double seconds = 0;
    std::optional<double> candidate_seconds;
    bool progress = false, own_work = false;
    std::optional<Route> final_route;
};

struct DfsHooks {
    std::function<double()> monotonic;  // a monotonic clock in seconds
    std::function<bool()> cancelled;    // the run was cancelled
    // Progress saving: a full save, a repair's first save and a repair's progress, each given a snapshot; `progress`
    // says whether a saver is attached.
    bool progress = false;
    std::function<void(const Snapshot& state)> publish;
    std::function<void(const Snapshot& state)> begin_repair;
    std::function<void(const Snapshot& state)> repair_progress;
    // The checkpoint saver, when no observer needs the three hooks above: it takes every snapshot instead.
    std::shared_ptr<SearchSaver> saver;
    // The work budget: check (throws once it is spent), the solver call count, a named counter, an accepted candidate
    // and the termination (none while running).
    std::function<void()> check;
    std::function<std::int64_t()> solver_calls;
    std::function<void(const std::string& name, std::int64_t by)> count;
    std::function<void()> accepted;
    std::function<std::optional<Termination>()> termination;
    // An anchor-leg or finish solve, a node solve on the scene with `landing` as its goal block and the frame's stage
    // view, with `options` {landing, policy, firstWitness, guideObjective, seconds, finalRoute (or absent), progress,
    // ownWork, candidateSeconds}, runs after the gate's preparation of the complete program on that scene
    // (prepare_leg), then begin_leg starts the solve services (its numerical backend and seconds, on a fresh SearchWork
    // outside the run's budget when `own_work`, as a frame-end re-solve runs); the anchor adapter serves the candidate
    // check. A prepared route with wall
    // hits or ladder events throws Unsupported. With progress, the solve reports through DfsSearch::score_progress.
    std::function<std::shared_ptr<const Preparation>(const Program& program, const std::string& landing)> prepare_leg;
    std::function<NodeSolve(const Program& program, NumericalBackend numerical, double seconds, bool own_work)>
        begin_leg;
    // The transfer-time bounds (search/bounds/flight.hpp), continuing from the `saved` records; returns the records
    // after it.
    std::function<TransferBounds(const TransferBounds& saved)> transfer_bounds;
    // A decision check's services: the gate's preparation on the scene and the solve services (the anchor adapter
    // serves the node view's objective and candidate check).
    std::function<std::shared_ptr<const Preparation>(const Program& program)> prepare;
    std::function<NodeSolve(const Program& program)> begin_solve;
    // Tests only, unset in production: a prepared leg's or (`node`) decision check's result in place of the solve.
    // `args` is null for a decision check.
    std::function<SolveResult(std::int64_t frame, const Program& program, const LegArgs* args, bool node)>
        solve_override;
    // Tests only, unset in production: a frame's program source in place of the Frontier. Called once per generation
    // batch with the target scene, the frame's parents, its generation (the source keeps its cursor in the
    // continuation, which the DFS state saves) and the frame's node evaluator; the returned function yields the next
    // program, nullopt once the batch or source is done, and an empty one leaves the frame to the Frontier. The source
    // sets generation.continuation's exhausted itself (that is how the frame ends), and the generation and evaluator
    // references are valid only during that batch.
    using ProgramSource = std::function<std::optional<Program>()>;
    using NodeEvaluator = std::function<NodeEvaluation(Program& program, OrderedMap<NodeEntry>& nodes)>;
    std::function<ProgramSource(const Scene& target_scene, const std::vector<Program>& parents, Generation& generation,
                                const NodeEvaluator& evaluate_node)>
        frame_source;
};

struct DfsOptions {
    Scene scene;
    MovementSettings cfg;
    MotionBound motion;
    AnchorPolicy anchor_policy;  // the adapter's
    GuidePlan guide_plan;
    std::string faces_id;          // the digest of the scene's face table
    std::vector<Program> roots;    // the first frame's parents
    std::string task_face;
    SearchCaps caps;  // the admitted programs' restriction
    double deadline = 0, started = 0, candidate_seconds = 0, score_seconds = 0;
    NumericalBackend numerical_backend = NumericalBackend::ipopt;
    std::int64_t prior_calls = 0;
    std::int64_t comparison_policy = 0;  // the comparison policy version
    std::shared_ptr<SearchRecords> records;  // the run's search records; null writes none
    // The records also get the node and leg solves' debug events, and feasible nodes keep their repair's accepted results.
    bool debug = false;
};

class DfsSearch {
public:
    DfsSearch(DfsState state, DfsOptions options, DfsHooks hooks, std::shared_ptr<InteractionGate> gate,
              std::shared_ptr<AnchorScene> anchors, std::shared_ptr<AnchorAdapter> adapter);

    Ending run();  // the main loop; how it ended
    const DfsState& state() const { return state_; }  // the state as published
    // The state as a frozen snapshot with these repair targets (none for the result's).
    Snapshot snapshot(RepairTargets repair = {}) const;
    void score_progress(const NodeHooks::Repair& repair);  // an anchor-leg or finish solve's progress

private:
    using FramePtr = std::shared_ptr<Frame>;
    using RecordPtr = std::shared_ptr<Record>;

    using Stage = StageFacts;

    // search_goals' closures, in its order.
    // Saves a transition; one that names a candidate is also its search-records fate event, with `recorded` (fields
    // the saved state does not keep, such as a filter's proof) added there only.
    void transition(SearchEventKind kind, const Frame& f, Transition event = {}, TransitionRecordExtras recorded = {});
    // A search-records fate event of `candidate` in `f` when records are on.
    void record(const Frame& f, const std::string& candidate, SearchEventKind fate, FateEvent event = {});
    // The debug events' sink of `program`'s node (`node` set) or leg solve in `f`; empty unless records and debug are on.
    DebugSink debug_sink(const Frame& f, const Program& program, const std::optional<std::string>& node) const;
    FramePtr frame(std::int64_t index, const std::vector<Program>& parents, const std::optional<FrameParent>& parent,
                   const std::optional<AnchorCursor>& cursor);
    FramePtr make_frame(std::int64_t index, const std::vector<Program>& parents,
                        const std::optional<FrameParent>& parent, const FaceGoal& goal, const GoalRequest& goal_request,
                        const AnchorCursor& semantic_cursor, const std::string& owner);
    void expand_discovery(Discovery& discovery);
    const Stage& stage(Frame& f);
    std::optional<Objective> guide_objective(Frame& f);
    // What the program's own solve aims at (AnchorScene::program_aim), over the gate's preparation and analysis of it.
    ProgramAim program_aim(const Program& program);
    std::pair<std::int64_t, std::int64_t> span_info(Frame& f);
    std::tuple<std::int64_t, std::int64_t, std::int64_t> group_span(Frame& f);
    PriorityKey priority(const Program& program, Frame& f, const std::string& identity = "");
    PriorityKey record_priority(const Record& r, Frame& f);
    std::string pair_key(std::int64_t k) const;
    Audit visited(const Program& program) const;
    std::int64_t pair_of(const Program& program, Frame& f);
    TransferStructure pair_transfer(const Program& program, Frame& f, std::int64_t k, const Audit& arrivals,
                                    bool complete);
    std::optional<ExclusionProof> hard_bound(const Program& program, Frame& f);
    std::string score_key(const Program& program, Frame& f);
    std::optional<ExclusionProof> time_bound(const Program& program, Frame& f);
    std::optional<std::int64_t> best_arrival(const Frame& f) const;
    std::optional<ExclusionProof> reserve_slower(const SharedProgram& program, Frame& f);
    bool restore_first(Frame& f, const std::vector<std::size_t>& reserves, const std::optional<Recovery>& recovery);
    void retire_reserve(Frame& f, FinishReserve& reserve);
    // The program filter's proof, else none.
    std::optional<ExclusionProof> ineligibility(const SharedProgram& program, Frame& f);
    std::optional<ExclusionProof> reject_time(const Program& program, Frame& f);
    bool numerical_pending(const Record& r) const;
    bool final_frame(const Frame& f) const;
    void generate(Frame& f);
    LegArgs evaluation_args(Frame& f);
    // See DfsHooks::evaluate. `aims_past_turn`, when given, is set for a leg that aims at its own guide.
    SolveResult evaluate_leg(Frame& f, const Program& program, const LegArgs& args, bool* aims_past_turn = nullptr);
    RecordPtr score(Frame& f, const SharedProgram& program, const RecordPtr& old);
    void refine(Frame& f, const RecordPtr& pending);
    RecordPtr variant_record(Frame& f, const Record& record, const AcceptedVariant& variant);
    void close_frame(const FramePtr& f);
    bool frame_end(Frame& f, Record& chosen);
    CandidateRank witness_rank(const Record& record, Frame& f);
    bool improves(const Record& record) const;
    void rank_arrivals(Frame& f);
    // Drops the arrival, and the siblings held behind it, when a faster landing beats it (O14); whether it did.
    bool drop_beaten(Frame& f, Record& arrival);
    void commit_finish(Frame& f, Record& chosen);
    void confirm_at_budget_end();
    void succeed(Frame& f, const Program& program);
    bool restore_alternatives(Frame& f);
    NodeSearch node_search(Frame& f, const std::optional<DecisionPolicy>& policy_context = std::nullopt);
    NodeEvaluation evaluate_node(Program& program, OrderedMap<NodeEntry>& nodes, Frame& f);
    QueryService node_service(std::int64_t span) const;
    void replay_ancestors(const Program& program, const std::vector<std::array<double, 2>>& positions,
                          const std::string& model);
    void publish();
    void begin_repair(RepairTargets targets, const SharedProgram& program);
    void repair_progress();
    void report_repair(const Snapshot& state);  // to the native saver, else the repair_progress hook
    std::vector<CheckpointPath> frame_paths(const Frame& f) const;
    std::vector<CheckpointPath> program_paths(const SharedProgram& program) const;
    RepairTargets active_targets();
    std::vector<NodeId> live_work(const Frame& f) const;
    void apply(const NodeEffects& effects, Frame& f);
    Frame& current();

    DfsState state_;
    DfsOptions options_;
    DfsHooks hooks_;
    std::shared_ptr<InteractionGate> gate_;
    std::shared_ptr<AnchorScene> anchors_;
    std::shared_ptr<AnchorAdapter> adapter_;
    std::vector<std::string> anchor_names_;  // the anchor policy's anchors
    std::map<std::int64_t, Stage> stages_;
    std::set<std::pair<std::int64_t, std::string>> reserved_finishes_;
    Frame* scoring_ = nullptr;  // the frame whose anchor-leg or finish solve is running
    // The saver's base: the last full save's repair targets, and the program they follow (null for none, the
    // decision check's flag for a node program).
    RepairTargets repair_;
    SharedProgram repair_program_;
    bool repair_node_ = false;
};

}  // namespace pkc
