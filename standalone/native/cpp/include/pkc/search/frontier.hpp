// The movement frontier's persistent continuation, where each movement type's proposals are expanded by
// search/node.hpp.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "pkc/movement/settings.hpp"
#include "pkc/ordered_map.hpp"
#include "pkc/program.hpp"
#include "pkc/search/node.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/value.hpp"

namespace pkc {

enum class SideOutcome { failed, slack, tight };

// A decision check's outcome (search/dfs.hpp): the program the search continues from, the other top points queued
// beside it (`siblings`) and the programs held until those branches died (`alternatives`).
// For the search records: what a node solve optimized, and the kept witness's value when it found one.
struct NodeSolveObjective {
    Objective objective;
    std::optional<double> value;
};

struct NodeEvaluation {
    NodeStatus status = NodeStatus::untested;
    Program program;
    std::optional<SideOutcome> side_outcome;  // a forward side variant's: tight or slack
    bool input_program = true;                // `program` is the checked program, with every assign applied
    std::optional<NodeSolveObjective> solved;  // absent when this call solved nothing (a saved node)
    std::vector<Program> siblings;
};

using SideForward = std::tuple<std::optional<std::string>, AxisSide>;  // [decision node, side]

struct SideMove {  // one step's or slab boost's sides queued by this expansion (queue_child)
    std::string parent, move;  // the parent's search key and the side variants' move key
    std::vector<SideForward> forwards;  // each forward side that waits for a node solve
    std::vector<Program> held;    // the other sides' children
    bool complete = false;        // a forward side is a complete program, which no node solve settles
};

// A jump back onto its launch face that does not naturally fit there, held with its program.
struct HeldSameFace {
    HopFit fit;
    Program program;
};

struct ExpansionState {  // one decision's expansion, a movement type at a time
    Program program;
    std::int64_t kind = 0, cursor = 0;  // kind == types.size(): the types are done
    // An ordinary decision's jump-now children for faster_takeoffs: advantageous key -> [[node, landed ticks]], and the
    // landings on other faces.
    std::optional<OrderedMap<std::vector<ReachedBy>, EntryKey>> reached;
    std::optional<std::vector<ExpansionLanding>> landings;
    std::optional<std::vector<HeldSameFace>> held;
    std::optional<std::vector<SideMove>> sides;  // hold_sides reserves them at the expansion's end
};

// Programs held until other branches die: a node's siblings (restored when it was solved), held sides, a held same-face
// hop.
struct HeldAlternative {
    std::vector<Program> programs;
    std::vector<std::string> restored;  // decision nodes of the programs restored so far
    std::int64_t next = 0;
    // The nodes whose branches must die first (else the key).
    std::optional<std::vector<std::optional<std::string>>> watch;
    std::optional<std::vector<std::string>> side;  // a held side variant's slack forward nodes (settle_sides)
    // The depth of the decision it reserves for (restore goes deepest first), and whether it holds a backward variant
    // (restored after its decision's other reserves).
    std::optional<std::int64_t> depth;
    std::optional<bool> backward;
};

struct SideReserve {  // held sides waiting for their forwards' node solves
    std::vector<Program> programs;
    std::vector<SideForward> forwards;
    OrderedMap<SideOutcome> outcomes;
};

// The solve report's record of a reserved side: the expanded node and the side's child, its case, face and side, the
// forward sides it waits for, their outcomes once all are solved, and the held alternative it then waits in.
struct SideVariantRecord {
    std::optional<std::string> node, child;
    MovementCase movement_case = MovementCase::normal_step;  // key "case"
    std::string face;
    AxisSide side = AxisSide::x_plus;
    std::vector<SideForward> forwards;
    std::optional<OrderedMap<SideOutcome>> outcomes;
    std::optional<std::string> alternative;
};

// A decision node's entry in the node table: a running check's state (its program's repair state, null before one is
// saved), replaced by the check's record (its verdict, program and queued siblings) once it decides.
struct NodeEntry {
    NodeStatus status = NodeStatus::suspended;
    std::optional<std::string> parent;
    std::shared_ptr<const RepairState> repair_state;  // null before the check saves one
    std::optional<NodeFeasibility> query;
    std::optional<std::int64_t> depth, last_solved_depth;
    std::optional<Program> program;
    std::optional<SideOutcome> side_outcome;
    std::optional<std::vector<Program>> siblings;
};

// A decision's minimum-held-ticks ladder (O13). Waiting: its moves onto the anchor and its faster take-offs are
// watched; a feasible one closes it, all failed (with no take-off work of the decision left) starts it. Running: its
// strats are built one at a time, each released once every node of the one before has died; over once none is left.
enum class LadderState { waiting, closed, running, over };

// A strat whose last move waits to be built from one of its prefixes: the ladder's decision for a first move, else a
// strat program a jump landed as (its program in Ladder::prefixes).
struct QueuedStrat {
    std::int64_t strat = 0;  // in Ladder::strats
    std::optional<std::string> node;
};

struct Ladder {
    LadderState state = LadderState::waiting;
    std::optional<std::string> node;  // the decision's node (null at the frame start)
    Program program;                  // the decision as expanded, with its solved point
    std::string anchor;
    std::vector<std::optional<std::string>> watch;  // waiting: the nodes of its moves onto the anchor and faster take-offs
    std::optional<HeldSet> held;                    // running: the held set
    std::vector<Strat> strats;                      // every strat queued, in the order first queued
    std::vector<QueuedStrat> queue;                 // the fitting strats not yet built
    std::vector<QueuedStrat> unfit;                 // the end strat's candidates, until it is built
    OrderedMap<Program> prefixes;  // the strat programs with entries, by node, as expanded with their solved points
    std::vector<std::optional<std::string>> current;  // the last strat built: its prefix copies and their moves' nodes
};

struct Continuation {  // persistent_programs' state
    std::int64_t version = 0;
    std::string context;
    std::vector<Program> pending, ready;
    std::optional<ExpansionState> expansion;
    std::vector<std::string> seen;
    std::int64_t generated = 0, expanded = 0, emitted = 0, screened = 0, policy_rejections = 0;
    bool exhausted = false;
    std::vector<FrontierExclusion> exclusions;
    // Decision checks (a node evaluator): node solve records by decision node, deferred unknown checks, the decision
    // tree, held alternatives, nodes below a validated group-end arrival.
    std::optional<OrderedMap<NodeEntry>> nodes;
    std::optional<OrderedMap<std::optional<std::string>>> decision_parents;
    std::optional<OrderedMap<HeldAlternative>> alternatives;
    std::optional<std::vector<std::string>> succeeded_nodes;
    std::optional<std::vector<TakeoffLog>> takeoff_candidates;
    std::optional<OrderedMap<std::vector<LedgerMove>>> ledger;  // by arrival node (kFrameStart for the frame start)
    std::optional<OrderedMap<Ladder>> ladders;  // by decision node (kFrameStart for the frame start)
    std::optional<Program> node_in_flight;
    std::optional<std::vector<SideReserve>> side_reserves;
    std::optional<std::vector<SideVariantRecord>> side_variants;
};

struct GenerationReport {  // the frontier's progress, rewritten at each update
    Termination termination = Termination::running;
    std::optional<std::string> message;  // the budget that ended the run, when it named itself
    std::int64_t expanded_prefixes = 0, total_expanded_prefixes = 0, generated = 0, emitted_programs = 0,
                 screened_prefixes = 0, remaining_prefixes = 0, queued_complete_programs = 0,
                 queue_drops = 0, partial_queue_drops = 0, complete_queue_drops = 0, policy_rejections = 0;
    std::string queue_policy;
    std::vector<MovementType> types;
    bool explicit_program_priority = false;
    std::int64_t deferred_prefixes = 0;
    Continuation continuation;
    bool minimum_ticks_proven = false;
};

struct Generation {  // a frame's generation: {} until its frontier first reports
    std::optional<GenerationReport> report;

    Continuation* continuation() { return report ? &report->continuation : nullptr; }
    const Continuation* continuation() const { return report ? &report->continuation : nullptr; }
};

// The node a frame's initial program decides at: every node of the frame descends from it.
inline constexpr const char* kFrameStart = "frameStart";

// A program's queue key; `identity` names it when the caller already keyed it, else empty.
using PriorityHook = std::function<PriorityKey(const Program& program, const std::string& identity)>;

// Queues each held decision-node alternative whose branch died;
// whether anything was queued. `extra_live` adds the search's own pending work, its unreleased reserves
// included; every live program also keeps kFrameStart alive. Entries are released in the queue's priority order.
bool restore_alternatives(Continuation& state, const std::vector<Program>& extra_live,
                          const PriorityHook& priority);

struct FrontierHooks {
    std::function<void()> budget;  // throws Timeout when cancelled, out of work or past the deadline
    PriorityHook priority;
    // program_filter: the proof a program fails it with, else none.
    std::function<std::optional<ExclusionProof>(Program& program)> ineligibility;
    std::function<std::vector<Program>()> live_programs;
    // The decision check of the program in flight against the node table, which its hooks update in place.
    std::function<NodeEvaluation(Program& program, OrderedMap<NodeEntry>& nodes)> evaluate_node;
    // The node search: the screen and eligibility on the frame's current state, with the
    // comparison context id its effects record; apply(effects, context_id) makes those DFS state changes.
    std::function<NodeSearch(std::string& context_id)> node_search;
    std::function<void(const NodeEffects& effects, const std::string& context_id)> apply;
    std::function<bool(const Program& program)> ordinary;  // the run policy's ordinary test
    std::function<std::optional<Termination>()> termination;  // the work budget's termination
    // Writes a search-records event (io/search_records.hpp); empty when records are off.
    std::function<void(SearchEvent event)> record;
};

struct FrontierOptions {
    Scene scene;     // the target scene
    MovementSettings settings;  // maxPrefixes already reduced by the search's expansions
    std::vector<Program> initial_programs;
    std::optional<DecisionPolicy> policy_context;
    double threshold = 0;
    std::int64_t comparison_policy = 0;  // the comparison policy version
};

// A pull iterator over the frame's generation: next() runs to the next emitted program, nullopt once the generation is
// done; close() closes it. It works in place on the report's continuation.
class Frontier {
public:
    Frontier(Generation& generation, FrontierOptions options, FrontierHooks hooks);

    std::optional<Program> next();
    void close();
    Program take(std::vector<Program>& items) const;  // take_first(items, priority); public for the C++ tests

private:
    bool complete(const Program& program) const;
    bool restore();
    void commit(const std::vector<FrontierExclusion>& exclusions, std::int64_t screened, std::int64_t policy_rejections,
                const std::optional<std::string>& node);
    std::vector<std::optional<std::string>> faster_takeoffs(ExpansionState& e);
    void open_ladder(const ExpansionState& e, const std::vector<std::optional<std::string>>& takeoffs);
    void close_ladders(const std::optional<std::string>& node);
    void watch_siblings(const std::optional<std::string>& node, const std::vector<Program>& siblings);
    void hold_takeoffs(ExpansionState& e, const std::optional<std::string>& node,
                           const std::vector<TakeoffLog>& log, const std::vector<HeldTakeoff>& reserves);
    void hold_same_face(ExpansionState& e);
    void add_to_ledger(const std::optional<std::string>& node, const std::vector<LedgerMove>& moves);
    void hold_backward(ExpansionState& e, const Program& child);
    void queue_child(ExpansionState& e, const Program& parent, const std::optional<SideVariant>& tag, Program child);
    void hold_sides(ExpansionState& e);
    void settle_sides(const std::optional<std::string>& node, const NodeEvaluation* result = nullptr);
    void expand(ExpansionState& e);
    void update(Termination termination = Termination::running, std::optional<std::string> message = std::nullopt);
    std::optional<Program> run();
    // A search-records fate event of `program` (keyed by its candidate id as it is now) when records are on.
    void record(const Program& program, SearchEventKind fate, FateEvent event = {}) const;

    GenerationReport* report_;
    Continuation* state_;
    FrontierOptions options_;
    FrontierHooks hooks_;
    std::set<std::string> seen_;
    std::int64_t expanded_ = 0;
    std::array<double, 4> initial_bounds_{};
    std::vector<MovementType> types_;
    std::string goal_face_;  // the scene's goalFace: the frame's goal
    std::int64_t max_prefixes_ = 0, max_queued_prefixes_ = 0, max_choices_per_type_ = 0, max_inputs_ = 0,
                 max_interactions_ = 0;
    bool finished_ = false;
};

}  // namespace pkc
