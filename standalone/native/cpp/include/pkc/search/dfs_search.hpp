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
#include "pkc/reachability/service.hpp"
#include "pkc/search/anchors/adapter.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/dfs.hpp"
#include "pkc/search/dfs_state.hpp"
#include "pkc/search/node.hpp"
#include "pkc/value.hpp"

namespace pkc {

// A published state, frozen, for the checkpoint saver to encode.
struct DfsSnapshot {
    Value state;
    RepairTargets repair;
};
using Snapshot = std::shared_ptr<const DfsSnapshot>;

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
    // and the termination (null while running).
    std::function<void()> check;
    std::function<std::int64_t()> solver_calls;
    std::function<void(const std::string& name, std::int64_t by)> count;
    std::function<void(const Value& candidate)> accepted;
    std::function<Value()> termination;
    // An anchor-leg or finish solve, a node solve on the scene with `landing` as its goal block and the frame's stage
    // view, with `options` {landing, policy, firstWitness, guideObjective, seconds, finalRoute (or absent), progress,
    // ownWork, candidateSeconds}, runs after the gate's preparation of the complete program on that scene
    // (prepare_leg), then begin_leg starts the solve services (its numerical backend and seconds, on a fresh SearchWork
    // outside the run's budget when `own_work`, as a frame-end re-solve runs); the anchor adapter serves the candidate
    // check. A prepared route with wall
    // hits or ladder events throws Unsupported. With progress, the solve reports through DfsSearch::score_progress.
    std::function<Value(const Value& program, const Value& landing)> prepare_leg;
    std::function<NodeSolve(const Value& program, const std::string& numerical, double seconds, bool own_work)>
        begin_leg;
    // The transfer-time bounds (search/bounds/flight.hpp), continuing from the `saved` records; returns the records
    // after it.
    std::function<Value(const Value& saved)> transfer_bounds;
    // A decision check's services: the gate's preparation on the scene and the solve services (the anchor adapter
    // serves the node view's objective and candidate check).
    std::function<Value(const Value& program)> prepare;
    std::function<NodeSolve(const Value& program)> begin_solve;
    // Tests only, unset in production: a prepared leg's or (`node`) decision check's result in place of the solve.
    std::function<Value(std::int64_t frame, const Value& program, const Value& options, bool node)> solve_override;
    // Tests only, unset in production: a frame's program source in place of the Frontier. Called once per generation batch with the target scene, the frame's parents, its
    // generation (the source keeps its cursor in the continuation, which the DFS state saves) and the frame's node
    // evaluator; the returned function yields the next program, nullopt once the batch or source is done. The source
    // sets generation.continuation's exhausted itself (that is how the frame ends), and the generation and evaluator
    // references are valid only during that batch.
    using ProgramSource = std::function<std::optional<Value>()>;
    using NodeEvaluator = std::function<Value(Value& program, OrderedMap<Value>& nodes)>;
    std::function<ProgramSource(const Value& target_scene, const std::vector<Value>& parents, Generation& generation,
                                const NodeEvaluator& evaluate_node)>
        frame_source;
};

struct DfsOptions {
    Value scene, cfg, motion, guide_plan, anchor_policy;  // anchor_policy: the adapter's
    Value policy_settings;         // the anchor policy's semantic settings
    Value faces_id;                // the digest of the scene's face table
    std::vector<Value> roots;      // the first frame's parents
    std::string task_face;
    Value initial_jump_inputs;  // the program filter's initial jump inputs, or null
    Object caps;                // the accepted program caps
    bool minimum_run_pruning = false;
    double deadline = 0, started = 0, candidate_seconds = 0, score_seconds = 0;
    std::int64_t batch_size = 1;
    std::string numerical_backend = "ipopt";
    std::int64_t prior_calls = 0, initial_expanded = 0;
    std::int64_t comparison_policy = 0;  // the comparison policy version
    std::shared_ptr<SearchRecords> records;  // the run's search records; null writes none
};

class DfsSearch {
public:
    DfsSearch(DfsState state, DfsOptions options, DfsHooks hooks, std::shared_ptr<InteractionGate> gate,
              std::shared_ptr<AnchorScene> anchors, std::shared_ptr<AnchorAdapter> adapter);

    std::string run();      // the main loop; the termination
    Value state() const;    // the state as published
    // The state as a frozen snapshot with these repair targets (none for the result's).
    Snapshot snapshot(RepairTargets repair = {}) const;
    std::int64_t viability_checked() const { return viability_checked_; }
    std::int64_t viability_excluded() const { return viability_excluded_; }
    void score_progress(const Value& repair);  // an anchor-leg or finish solve's progress

private:
    using FramePtr = std::shared_ptr<Frame>;
    using RecordPtr = std::shared_ptr<Record>;

    struct Stage {
        Value guide, score_context, cursor, objective, corridor;
    };

    // search_goals' closures, in its order.
    // Saves a transition; one that names a candidate is also its search-records fate event, with `recorded` (fields
    // the saved state does not keep, such as a filter's proof) added there only.
    void transition(const std::string& kind, const Frame& f, Object fields, Object recorded = {});
    // A search-records fate event of `candidate` in `f` when records are on.
    void record(const Frame& f, const std::string& candidate, const std::string& fate, Object fields = {});
    FramePtr frame(std::int64_t index, const std::vector<Value>& parents, const Nullable<FrameParent>& parent,
                   const std::optional<Value>& cursor);
    FramePtr make_frame(std::int64_t index, const std::vector<Value>& parents, const Nullable<FrameParent>& parent,
                        const Value& goal, const Value& goal_request, const Value& semantic_cursor,
                        const std::string& owner);
    void expand_discovery(Discovery& discovery);
    const Stage& stage(Frame& f);
    Value guide_objective(Frame& f);
    std::pair<std::int64_t, std::int64_t> span_info(Frame& f);
    std::tuple<std::int64_t, std::int64_t, std::int64_t> group_span(Frame& f);
    Value priority(const Value& program, Frame& f, const std::string& identity = "");
    Value record_priority(const Record& r, Frame& f);
    std::string pair_key(std::int64_t k) const;
    Audit visited(const Program& program) const;
    std::int64_t pair_of(const Program& program, Frame& f);
    bool group_latched(Frame& f);
    Value pair_transfer(const Program& program, Frame& f, std::int64_t k, const Audit& arrivals, bool complete);
    Value hard_bound(const Value& program, Frame& f);
    std::string score_key(const Value& program, Frame& f);
    Value time_bound(const Value& program, Frame& f);
    Value tick_label(const Value& program, Frame& f, const std::string& identity, bool validated);
    Value run_bound(const SharedValue& program, Frame& f);
    std::optional<std::int64_t> best_arrival(const Frame& f) const;
    Value reserve_slower(const SharedValue& program, Frame& f);
    bool restore_first(Frame& f, const std::vector<std::size_t>& reserves, const std::optional<Value>& recovery);
    Value ineligibility(const SharedValue& program, Frame& f);  // the program filter's proof, else null
    Value reject_time(const Value& program, Frame& f);
    bool numerical_pending(const Record& r) const;
    bool final_frame(const Frame& f) const;
    void generate(Frame& f);
    Object evaluation_args(Frame& f, const Value& program);
    Value evaluate_leg(Frame& f, const Value& program, const Value& args);  // see DfsHooks::evaluate
    RecordPtr score(Frame& f, const SharedValue& program, const RecordPtr& old);
    void refine(Frame& f, const RecordPtr& pending);
    RecordPtr variant_record(Frame& f, const Record& record, const Value& variant);
    std::vector<RecordPtr> fallback_sources(Frame& f);
    bool restore_fallback(Frame& f, const Value& recovery);
    void mark_failed(Frame& f, const std::string& candidate);
    void close_frame(const FramePtr& f);
    bool frame_end(Frame& f, Record& chosen);
    Value witness_rank(const Record& record) const;
    bool improves(const Record& record) const;
    void commit_finish(Frame& f, Record& chosen);
    void confirm_at_budget_end();
    void succeed(Frame& f, const Value& program);
    bool restore_alternatives(Frame& f);
    NodeSearch node_search(Frame& f, Value* context_id, const Value& policy_context = Value{nullptr});
    Value evaluate_node(Value& program, OrderedMap<Value>& nodes, Frame& f);
    Object node_service(const Value& program, std::int64_t span, Frame& f);
    void replay_ancestors(const Value& program, const Value& positions, const Value& model);
    void publish();
    void begin_repair(RepairTargets targets, const SharedValue& program);
    void repair_progress();
    void report_repair(const Snapshot& state);  // to the native saver, else the repair_progress hook
    std::vector<Array> frame_paths(const Frame& f) const;
    std::vector<Array> program_paths(const SharedValue& program) const;
    RepairTargets active_targets();
    std::vector<Value> live_programs(Frame& f);
    Value latches_value() const;
    void apply(const NodeEffects& effects, Frame& f, const Value& context_id);
    Frame& current();

    DfsState state_;
    DfsOptions options_;
    DfsHooks hooks_;
    std::shared_ptr<InteractionGate> gate_;
    std::shared_ptr<AnchorScene> anchors_;
    std::shared_ptr<AnchorAdapter> adapter_;
    std::vector<std::string> anchor_names_;  // the anchor policy's anchors
    std::map<std::int64_t, Stage> stages_;
    std::set<std::pair<std::int64_t, std::string>> excluded_runs_;
    std::int64_t viability_checked_ = 0, viability_excluded_ = 0;
    Frame* scoring_ = nullptr;  // the frame whose anchor-leg or finish solve is running
    // The saver's base: the last full save's repair targets, and the program they follow (null for none, the
    // decision check's flag for a node program).
    RepairTargets repair_;
    SharedValue repair_program_;
    bool repair_node_ = false;
};

}  // namespace pkc
