// The movement frontier's persistent continuation, where each movement type's proposals are expanded by
// search/node.hpp.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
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
#include "pkc/search/reserves.hpp"
#include "pkc/value.hpp"

namespace pkc {

enum class SideOutcome { failed, slack, tight };

// A decision check's outcome (search/dfs.hpp): the program the search continues from, the other top points expanded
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

// [decision node, its judged crossings' sides]
using SideForward = std::tuple<std::optional<std::string>, std::vector<AxisSide>>;

struct SideMove {  // one move's sides queued by this expansion (queue_child)
    std::string parent, move;  // the parent's program key and the side variants' move key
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
    std::int64_t kind = 0;  // the next type to expand; types.size(): the types are done
    // An ordinary decision's queued jump-now children's landings on other faces, which set each face's N for
    // faster_takeoffs.
    std::optional<std::vector<ExpansionLanding>> landings;
    std::optional<std::vector<HeldSameFace>> held;
    std::optional<std::vector<SideMove>> sides;  // hold_sides reserves them at the expansion's end
};

// Programs held until other branches die: a node's runner-ups (restored when it was solved), a held side or sibling, a
// held same-face hop.
struct HeldAlternative {
    std::vector<Program> programs;
    std::vector<std::string> restored;  // decision nodes of the programs restored so far
    std::int64_t next = 0;
    // The nodes whose branches must die first (else the key).
    std::optional<std::vector<std::optional<std::string>>> watch;
    // The nodes a program that is live work while it is held waits behind: a side's slack forwards (settle_sides), a
    // sibling's expanded ones (rank_group).
    std::optional<std::vector<std::string>> behind;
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

// The solve report's record of a reserved side: the expanded node and the side's child, its judged crossings, the
// forward sides it waits for, their outcomes once all are solved, and the held alternative it then waits in.
struct SideVariantRecord {
    std::optional<std::string> node, child;
    std::vector<SideCrossing> crossings;
    std::vector<SideForward> forwards;
    std::optional<OrderedMap<SideOutcome>> outcomes;
    std::optional<std::string> alternative;
};

// A decision node's entry in the node table: a running check's state (its program's repair state, null before one is
// saved), replaced by the check's record (its verdict, program and queued siblings) once it decides.
struct NodeEntry {
    NodeStatus status = NodeStatus::suspended;
    std::optional<std::string> parent;
    // Null before the check saves one; a feasible node's holds only the log outside a debug run.
    std::shared_ptr<const RepairState> repair_state;
    std::optional<NodeFeasibility> query;
    std::optional<std::int64_t> depth, last_solved_depth;
    std::optional<Program> program;
    std::optional<SideOutcome> side_outcome;
    std::optional<std::vector<Program>> siblings;
};

// A checked sibling: its program, and its candidate id when it was taken, which its later events use (the node solve
// adds repair rows, so its own id changes).
struct SolvedSibling {
    Program program;
    std::string taken;
};

// The waiting programs with one sibling_key, taken together: all are checked before any is expanded. Each is in one
// place at a time: `members` until checked (the one being solved is Continuation::node_in_flight), then `solutions`,
// with its solve's runner-ups, then, once all are checked, held or in `kept` until its expansion starts, best first.
struct SiblingGroup {
    std::optional<std::string> sibling;  // null for a program taken alone
    std::vector<Program> members;
    std::vector<SolvedSibling> solutions, kept;
};

// A ranked group whose solutions had different guides, for the solve's state: only those with the furthest one were
// ranked (rank_group).
struct MixedGuides {
    std::string sibling;
    std::vector<std::tuple<std::string, std::string>> guides;  // each solution's node and its guide's face
};

// Programs waiting to be taken, the smallest key first and equal keys in the order they were added. A key is set once
// (PriorityHook): it reads only the program and its frame's span start, which stay the same while the program waits.
using ProgramQueue = std::multimap<PriorityKey, Program>;

struct Continuation {  // persistent_programs' state
    std::int64_t version = 0;
    std::string context;
    ProgramQueue pending, ready;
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
    std::optional<std::vector<std::string>> dropped_nodes;  // a faster landing beat them (O14), or they waited on one
    std::optional<std::vector<TakeoffLog>> takeoff_candidates;
    std::optional<SiblingGroup> group;      // the group being checked or expanded
    std::optional<Program> node_in_flight;  // its member being solved
    std::optional<std::vector<SideReserve>> side_reserves;
    std::optional<std::vector<SideVariantRecord>> side_variants;
    std::optional<std::vector<MixedGuides>> mixed_guides;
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
    Continuation continuation;
    bool minimum_ticks_proven = false;
};

struct Generation {  // a frame's generation: {} until its frontier first reports
    std::optional<GenerationReport> report;

    Continuation* continuation() { return report ? &report->continuation : nullptr; }
    const Continuation* continuation() const { return report ? &report->continuation : nullptr; }
};

struct FrontierHooks {
    std::function<void()> budget;  // throws Timeout when cancelled, out of work or past the deadline
    PriorityHook priority;
    // program_filter: the proof a program fails it with, else none.
    std::function<std::optional<ExclusionProof>(Program& program)> ineligibility;
    // The decision nodes of the frame's own live work added since the last call (Reserves::restore). While a generation
    // runs, none of that work ends.
    std::function<std::vector<NodeId>()> frame_work;
    // The decision check of the program in flight against the node table, which its hooks update in place.
    std::function<NodeEvaluation(Program& program, OrderedMap<NodeEntry>& nodes)> evaluate_node;
    // The node search: the screen and eligibility on the frame's current state, with the
    // comparison context id its effects record; apply(effects, context_id) makes those DFS state changes.
    std::function<NodeSearch(std::string& context_id)> node_search;
    std::function<void(const NodeEffects& effects, const std::string& context_id)> apply;
    std::function<bool(const Program& program)> ordinary;  // the run policy's ordinary test
    std::function<std::optional<Termination>()> termination;  // the work budget's termination
    // Told every landing the frontier expands (solved_landing), for NodeSearch::landings.
    std::function<void(SolvedLanding landing)> landed;
    // Writes a search-records event (io/search_records.hpp); empty when records are off.
    std::function<void(SearchEvent event)> record;
};

struct FrontierOptions {
    Scene scene;     // the target scene
    MovementSettings settings;
    std::vector<Program> initial_programs;
    std::optional<DecisionPolicy> policy_context;
    double threshold = kVerticalThreshold;
    std::int64_t comparison_policy = 0;  // the comparison policy version
};

// A pull iterator over the frame's generation: next() runs to the next emitted program, nullopt once the generation is
// done; close() closes it. It works in place on the report's continuation.
class Frontier {
public:
    Frontier(Generation& generation, FrontierOptions options, FrontierHooks hooks);

    std::optional<Program> next();
    void close();

private:
    bool complete(const Program& program) const;
    bool restore();
    void enqueue(const Program& program);  // the one way onto a queue
    Program take_ready();  // the first ready program, whose node stays alive until the next restore
    void take_group();     // the first waiting program and every other one with its sibling key
    bool check_member();   // checks the group's next member; false when the search stops in its solve
    // Keeps the group's competitive solutions that no faster landing beats, best first. The others are held behind them,
    // or dropped when a competitive one was beaten.
    void rank_group();
    // Drops a solved landing (O14) and what waits on it; `event` says what beat it or what it waited on.
    void drop(const SolvedSibling& landing, FateEvent event);
    // Of the group's next kept program, every member checked; false when none was kept or the filter refuses it.
    bool start_expansion();
    void commit(const std::vector<FrontierExclusion>& exclusions, std::int64_t screened, std::int64_t policy_rejections,
                const std::optional<std::string>& node);
    void faster_takeoffs(ExpansionState& e);
    void hold_takeoffs(ExpansionState& e, const std::optional<std::string>& node,
                           const std::vector<TakeoffLog>& log, const std::vector<HeldTakeoff>& reserves);
    void hold_same_face(ExpansionState& e);
    void hold_backward(ExpansionState& e, const Program& child);
    void queue_child(ExpansionState& e, const Program& parent, const std::optional<SideVariant>& tag, Program child);
    void hold_sides(ExpansionState& e);
    void settle_sides(const std::optional<std::string>& node, const NodeEvaluation* result = nullptr);
    void expand(ExpansionState& e);
    void update(Termination termination = Termination::running, std::optional<std::string> message = std::nullopt);
    std::optional<Program> run();
    // A search-records fate event of `program` (keyed by its candidate id as it is now) when records are on.
    void record(const Program& program, SearchEventKind fate, FateEvent event = {}) const;
    void record(const std::string& candidate, const NodeId& node, SearchEventKind fate, FateEvent event = {}) const;

    GenerationReport* report_;
    Continuation* state_;
    FrontierOptions options_;
    FrontierHooks hooks_;
    std::optional<Reserves> reserves_;  // built from the state by the first next()
    std::set<std::string> seen_;
    std::int64_t expanded_ = 0;
    std::array<double, 4> initial_bounds_{};
    std::vector<MovementType> types_;
    std::string goal_face_;  // the scene's goalFace: the frame's goal
    bool finished_ = false;
};

}  // namespace pkc
