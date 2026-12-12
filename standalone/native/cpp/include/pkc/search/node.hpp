// One DFS node expansion per movement type (the frontier's per-proposal loop
// with the DFS's screen, eligibility and configuration), batched: the
// proposals of one type are generated, screened, accepted and linked, and
// returned in order with the state changes to apply.
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <variant>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/reachability/viability.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/bounds/remaining.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/exclusions.hpp"
#include "pkc/search/events.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The frame and search state the node search reads.
struct NodeFrame {
    Scene scene;  // the frame's target scene
    std::int64_t frame_id = 0;
    std::string goal_face;  // the frame's goal: a landing on this face
    std::int64_t anchor_index = 0, group_end = 0, span_start = 0;
    std::string comparison_context_id;
    TickPeers tick_peers;
    // Whether the frame already holds comparisonContextId: run_bound reads it before tick_label first sets it.
    mutable bool comparison_context_set = false;
    std::int64_t tick_peer_revision = 0;
    std::optional<std::int64_t> incumbent;  // the ticks of the state's best
    std::optional<std::int64_t> frame_best;  // best_arrival
    std::optional<std::string> expanding_node;    // the decision node of the program the frontier is expanding
    std::set<std::string> hard_latches;  // the latched anchor pairs, "source→target"
    TransferBounds transfers;
    std::int64_t latch_revision = 0;
    bool minimum_run_pruning = false;
    GuidePlan guide_plan;
    MotionBound motion;
    BackwardRules backward_rules;  // the anchor policy's, every rule off when it has none
    std::vector<std::string> anchors;  // the anchor policy's
    std::string task_face;  // the task goal's face
    SearchCaps caps;
    std::int64_t max_inputs = 0;
    std::vector<MovementType> types;
    std::optional<DecisionPolicy> policy_context;
    mutable std::set<std::string> excluded_runs;  // candidates of this frame already in minimumRunExclusions
};

// State changes of dfs screens and eligibility, in call order.
struct NodeEffects {
    std::vector<TimeBoundExclusion> time_bound_exclusions;
    std::vector<MinimumRunExclusion> minimum_run_exclusions;
    std::vector<std::pair<std::string, ComparisonDecision>> comparison_decisions;  // by "frame:candidate"
    std::int64_t assessments = 0, cache_hits = 0, peer_checks = 0, viability_checked = 0, viability_excluded = 0;
    bool comparison_context_used = false;  // tick_label read the frame's comparisonContextId
};

enum class ExclusionScope { owned_proposal, unused_extension };
enum class TakeoffOutcome { kept, dominated, unreached, held };
enum class ProposalOutcome { screened, rejected, seen, queued, held, held_backward };

// A proposal the frontier excluded: its key's digest, its ticks, where the screen ran (owned_proposal or
// unused_extension; none for a policy rejection) and the proof, and the decision node whose expansion made it once
// the frontier commits it.
struct FrontierExclusion {
    std::string id;
    std::int64_t ticks = 0;
    std::optional<ExclusionScope> scope;
    ScreenProof proof;
    std::optional<std::string> node;
};

// One checked proposal's frontier exclusions and screen and policy counts.
struct ScreenBatch {
    std::vector<FrontierExclusion> exclusions;
    std::int64_t screened = 0, policy_rejections = 0;
};

struct NodeSearch {
    NodeFrame frame;
    InteractionGate* gate = nullptr;
    const AnchorScene* anchors = nullptr;
    // Test seam: a movement type's choices in an expansion's context, in place of generate_choices; empty calls it.
    std::function<std::vector<MovementChoice>(MovementType kind, const GenerationContext& context)> choices_fn;
    // Test seam: a proposal's screen proof (none passes it) in place of screen's own checks. Setting it also skips the
    // full program's unused-extension check, which needs the screen and gate; a test with a real
    // gate that relies on those exclusions cannot use it. Empty runs both.
    std::function<std::optional<ScreenProof>(Program& program, NodeEffects& effects)> screen_fn;
    // Build a search-records candidate event for each checked proposal (ProposalRecord::candidate,
    // FasterTakeoffs::candidates); the search itself is the same either way.
    bool records = false;

    std::optional<ExclusionProof> time_bound(const Program& program) const;
    std::optional<ExclusionProof> hard_bound(const Program& program) const;
    std::optional<ExclusionProof> run_bound(Program& program, NodeEffects& effects) const;
    void reserve(const Program& program, const ExclusionProof& proof, NodeEffects& effects) const;
    std::optional<ExclusionProof> reserve_slower(Program& program, NodeEffects& effects) const;
    bool eligible(Program& program, NodeEffects& effects) const;
    // The proof eligible rejects with, else none.
    std::optional<ExclusionProof> ineligibility(Program& program, NodeEffects& effects) const;
    bool admitted(const Program& program) const;  // accepted_program and the adapter's program_allowed
    std::optional<ExclusionProof> refusal(const Program& program) const;  // why admitted refuses the program
    // check_program may add a walk-off selection.
    std::optional<ScreenProof> screen(Program& program, NodeEffects& effects) const;
};

// One take-off search step at a decision node: an entry's key with its run count k, total ticks, airtime A and
// landing limit N, the round's lower bound and number, its outcome (kept, dominated, unreached, or held for a hop
// back onto the launch face that does not naturally fit, which adds its room and travel) and the decision nodes it
// queued.
struct TakeoffLog {
    std::optional<std::string> node;
    EntryKey key;
    std::optional<std::int64_t> k, total, airtime, landing_limit;
    std::int64_t lower = 0, round = 0;
    TakeoffOutcome outcome = TakeoffOutcome::kept;
    std::vector<std::optional<std::string>> nodes;
    std::optional<double> room, travel;
};

// Where a ledger move was built: an ordinary decision's expansion or its faster take-offs.
enum class LedgerSource { ordinary, faster_takeoff };

// A move built from an arrival (an ordinary decision standing on a face), once per named face it lands on: the
// arrival's ledger, from which a minimum-held-ticks ladder reuses the strats already built (heuristics/held_ticks.hpp).
// A jump, or a step up whose ticks count as run ticks; walk-offs are not recorded. Ticks count from the arrival's end.
struct LedgerMove {
    std::optional<std::string> node;  // the child's decision node
    LedgerSource source = LedgerSource::ordinary;
    std::string from, face;     // the arrival's face and the face the move lands on
    std::int64_t run_ticks = 0;  // before the jump, or a step up's ticks before it lands
    std::int64_t ticks = 0;     // to the landing on `face`
    bool jump = false;
    std::optional<MovementCase> movement_case;  // its first case's, key "case"
    std::optional<std::string> via;             // that case's face (stepping helper)
};

// A take-off search held as an alternative of its decision until the watched nodes' branches die.
struct HeldTakeoff {
    TakeoffSearch search;
    std::vector<std::optional<std::string>> watch;
};

// A child that reached advantageous targets: the decision node and its landing's ticks (null without a landing).
using ReachedBy = std::tuple<std::optional<std::string>, std::optional<std::int64_t>>;

// The next moves of a minimum-held-ticks strat (O13) from the program being expanded: a copy of the strat's prefix
// (the decision, or the strat program its last jump but one landed as) or a grounded program of the strat, which has
// made `runs` run ticks (steps included), `steps` steps and `jumps` jumps. A null `strat` is the ladder's start: its
// held set and first moves are worked out, nothing is built. With `extend`, a strat program its last jump landed as
// also works out the strats one jump longer, fitted from its own solved state.
struct LadderBuild {
    const Strat* strat = nullptr;
    std::string anchor;
    std::int64_t runs = 0, steps = 0, jumps = 0;
    const HeldSet* held = nullptr;  // the ladder's (null at its start)
    std::int64_t horizon = 0;       // the most ticks a strat holds after the ladder's decision
    bool extend = false;
};

// The expansion's faster take-offs without the frontier state changes: the frontier commits `exclusions` (one entry per
// screened proposal, in order) and queues `queued` (search keys and whether each choice was meaningful), appends
// `log` to takeoffCandidates and holds each reserve; `effects` are the DFS state changes.
// The expansion's `reached` and `landings` are absent for a held take-off search. With a LadderBuild it builds only
// the strat's next moves: every queued child has the progress its strat note takes (`step`), `strat_nodes` are the
// nodes of every move built (already built ones included), the start adds its held set, and the start and an
// extending strat program add the strats one move longer.
struct FasterTakeoffs {
    std::vector<ScreenBatch> exclusions;
    NodeEffects effects;
    struct Queued {
        Program child;
        bool meaningful = false;
        std::string identity;
        std::shared_ptr<const Program> parent;  // the program the child was appended to
        std::optional<SideVariant> side_variant;  // its choice's side-variant tag
        std::vector<LedgerMove> ledger;           // the child's ledger moves
        std::optional<LadderNote> step;           // a strat move's progress (its ladder and strat set by the frontier)
    };
    std::vector<Queued> queued;
    std::vector<TakeoffLog> log;
    std::vector<HeldTakeoff> reserves;
    std::vector<CandidateEvent> candidates;  // with records: one event per checked proposal, in check order
    std::vector<std::optional<std::string>> strat_nodes;
    std::optional<HeldSet> held;
    std::optional<StratExtensions> extensions;
};
FasterTakeoffs faster_takeoffs(const NodeSearch& search, const Program& program,
                         const std::optional<OrderedMap<std::vector<ReachedBy>, EntryKey>>& reached,
                         const std::optional<std::vector<ExpansionLanding>>& landings,
                         const std::array<double, 4>& initial_bounds,
                         std::int64_t settings_max_inputs, const std::set<std::string>& seen,
                         const std::function<void()>& budget, const LadderBuild* build = nullptr);

// The next anchor of an ordinary decision (the frontier's ladder gate, O13).
std::string next_anchor(const NodeSearch& search, const Program& decision);

// The faster take-off entries from `launch` toward `next_owner`, sorted by key: the jumps from the gate's airtime table,
// plus run-offs and step-ups. A null launch is a program on no face.
std::vector<TakeoffEntry> faster_takeoff_entries(InteractionGate& gate, const std::optional<std::string>& launch,
                                                       double top,
                                                       const std::string& next_owner,
                                                       const std::vector<MovementType>& types);

// A jump back onto its launch face measured by the natural-fit test with that face alone held (O11): the face and the
// ticks to its first landing.
struct HopFit {
    NaturalFit fit;
    std::string face;
    std::int64_t total = 0;
};

// One proposal's outcome, in ordinal order.
struct ProposalRecord {
    std::int64_t ordinal = 0;
    ProposalOutcome outcome = ProposalOutcome::queued;  // screened | rejected | seen | queued | held | held_backward
    std::optional<Program> child;   // the linked child, when queued or held
    bool meaningful = false;
    std::vector<FrontierExclusion> exclusions;  // the frontier exclusions this proposal adds (node set by the caller)
    std::int64_t screened = 0, policy_rejections = 0;
    NodeEffects effects;
    std::optional<SideVariant> side_variant;  // the queued child's choice's side-variant tag
    // An ordinary decision's accepted child: the advantageous keys it reaches, its earliest landing's ticks after the
    // decision (null without one), its landings on other faces, a hop's fit (null for other moves or without the next
    // anchor's guide set or a physics model) and its ledger moves.
    struct Ordinary {
        std::vector<EntryKey> targets;
        std::optional<std::int64_t> landed;
        std::vector<ExpansionLanding> landings;
        std::optional<HopFit> fit;
        std::vector<LedgerMove> ledger;
    };
    std::optional<Ordinary> ordinary;
    std::optional<CandidateEvent> candidate;  // with records: the proposal's candidate event
};

// The frontier's loop over the proposals of `kind` from `cursor` for an expansion of `parent`; an `ordinary` decision
// also finds each accepted child's landings, a hop's natural fit (holding one that does not fit) and advantageous
// targets for its faster take-offs. `seen` holds the queued search keys; `budget` is called per
// proposal and may throw (nothing is returned then). It stops after a proposal that brings
// the cursor to a multiple of `choices_per_type` while a complete program is ready, so the frontier can emit it;
// `finished` says whether the type's proposals ran out instead.
struct Expansion {
    std::vector<ProposalRecord> records;
    NodeEffects effects;  // of the work no record keeps: a strat's dropped mid-air contacts' landing peeks
    bool finished = false;
};
Expansion expand_type(const NodeSearch& search, const Program& parent, MovementType kind, std::int64_t cursor,
                      const std::array<double, 4>& initial_bounds,
                      std::int64_t settings_max_inputs, std::int64_t choices_per_type, bool ready, bool ordinary,
                      std::set<std::string> seen, const std::function<void()>& budget);

// The take's screen of a restored backward variant, which expand_type held unscreened: the creation screen it skipped
// (its proof and exclusion when it fails). Clears the program's held_backward note.
struct HeldScreen {
    std::optional<ScreenProof> proof;
    std::vector<FrontierExclusion> exclusions;
    NodeEffects effects;
};
HeldScreen screen_held(const NodeSearch& search, Program& program);

}  // namespace pkc
