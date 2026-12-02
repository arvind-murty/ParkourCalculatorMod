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
#include "pkc/value.hpp"

namespace pkc {

inline constexpr double kSameFaceFitFactor = .7;  // a same-face jump fits when the room exceeds this share of its radius

// The frame and search state the node search reads.
struct NodeFrame {
    Scene scene;  // the frame's target scene
    std::int64_t frame_id = 0;
    std::string goal_kind, goal_block;
    std::vector<std::string> goal_blocks;  // the goal's blocks, else its one block
    std::int64_t anchor_index = 0, group_end = 0, span_start = 0;
    std::string comparison_context_id;
    TickPeers tick_peers;
    // Whether the frame already holds comparisonContextId: run_bound reads it before tick_label first sets it.
    mutable bool comparison_context_set = false;
    std::int64_t tick_peer_revision = 0;
    std::optional<std::int64_t> incumbent;  // the ticks of the state's best
    std::optional<std::int64_t> frame_best;  // best_arrival
    Nullable<std::string> expanding_node;    // the decision node of the program the frontier is expanding
    std::set<std::string> hard_latches;  // the latched anchor pairs, "source→target"
    TransferBounds transfers;
    std::int64_t latch_revision = 0;
    bool minimum_run_pruning = false;
    GuidePlan guide_plan;
    MotionBound motion;
    Num turnaround_margin;
    std::vector<std::string> anchors;  // the anchor policy's
    std::string task_block;
    SearchCaps caps;
    std::int64_t max_inputs = 0;
    std::vector<std::string> types;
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

// Why the node screen dropped a proposal: the gate's program proof (search_policy for a policy rejection), a bound's
// exclusion proof, or a dead airborne prefix.
using ScreenProof = std::variant<ProgramProof, ExclusionProof, Viability>;

// A proposal the frontier excluded: its key's digest, its ticks, where the screen ran (owned_proposal or
// unused_extension; none for a policy rejection) and the proof, and the decision node whose expansion made it once
// the frontier commits it.
struct FrontierExclusion {
    std::string id;
    std::int64_t ticks = 0;
    std::optional<std::string> scope;
    ScreenProof proof;
    std::optional<Nullable<std::string>> node;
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
    std::function<std::vector<MovementChoice>(const std::string& kind, const GenerationContext& context)> choices_fn;
    // Test seam: a proposal's screen proof (none passes it) in place of screen's own checks. Setting it also skips the
    // full program's unused-extension check, which needs the screen and gate; a test with a real
    // gate that relies on those exclusions cannot use it. Empty runs both.
    std::function<std::optional<ScreenProof>(Program& program, NodeEffects& effects)> screen_fn;
    // Build a search-records candidate event for each checked proposal (ProposalRecord::candidate,
    // MinimumRuns::candidates); the search itself is the same either way.
    bool records = false;

    std::string candidate_key(const Program& program) const;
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

// Whether a jump back onto its launch face fits there: the room ahead along the guide leg against the jump's travel
// (fits when the room exceeds it by kSameFaceFitFactor); a held fit adds the face's name and the landing's ticks.
struct SameFaceFit {
    Num room, jump;
    bool fits = false;
    std::optional<std::string> face;
    std::optional<std::int64_t> total;
};

// One minimum-run search step at a decision node: an entry's key with its run count k, total ticks, airtime A and
// landing limit N, the round's lower bound and number, its outcome (kept, dominated, unreached, or held for a
// same-face jump, which adds its room and jump) and the decision nodes it queued.
struct MinimumRunLog {
    Nullable<std::string> node;
    std::string key;
    Nullable<std::int64_t> k, total, airtime, landing_limit;
    std::int64_t lower = 0, round = 0;
    std::string outcome;
    std::vector<Nullable<std::string>> nodes;
    std::optional<Num> room, jump;
};

// A minimum-run search held as an alternative of its decision until the watched nodes' branches die.
struct HeldMinimumRun {
    MinimumRunSearch search;
    std::vector<Nullable<std::string>> watch;
};

// A child that reached advantageous targets: the decision node and its landing's ticks (null without a landing).
using ReachedBy = std::tuple<Nullable<std::string>, Nullable<std::int64_t>>;

// The expansion's minimum runs without the frontier state changes: the frontier commits `exclusions` (one entry per
// screened proposal, in order) and queues `queued` (search keys and whether each choice was meaningful), appends
// `log` to minimumRunCandidates and holds each reserve; `effects` are the DFS state changes.
// The expansion's `reached` and `landings` are absent for a held minimum-run search.
struct MinimumRuns {
    std::vector<ScreenBatch> exclusions;
    NodeEffects effects;
    struct Queued {
        Program child;
        bool meaningful = false;
        std::string identity;
        std::shared_ptr<const Program> parent;  // the program the child was appended to
        std::optional<SideVariant> side_variant;  // its choice's side-variant tag
    };
    std::vector<Queued> queued;
    std::vector<MinimumRunLog> log;
    std::vector<HeldMinimumRun> reserves;
    Array candidates;  // with NodeSearch::records: a candidate event per checked proposal, in check order
};
MinimumRuns minimum_runs(const NodeSearch& search, const Program& program,
                         const std::optional<OrderedMap<std::vector<ReachedBy>>>& reached,
                         const std::optional<std::vector<ExpansionLanding>>& landings,
                         const std::vector<std::string>& stop_supports, const std::array<double, 4>& initial_bounds,
                         std::int64_t settings_max_inputs, const std::set<std::string>& seen,
                         const std::function<void()>& budget);

// The advantageous candidates from `launch` toward `next_owner`, sorted by key. A null launch is a program on no face.
std::vector<AdvantageousEntry> advantageous_candidates(InteractionGate& gate, const AnchorScene& anchors,
                                                       const std::optional<std::string>& launch, const Num& top,
                                                       const std::string& next_owner,
                                                       const std::vector<std::string>& types, const Num& threshold);

// One proposal's outcome, in ordinal order.
struct ProposalRecord {
    std::int64_t ordinal = 0;
    std::string outcome;            // screened | rejected | seen | queued | held (a same-face jump that does not fit)
    std::optional<Program> child;   // the linked child, when queued
    bool meaningful = false;
    std::vector<FrontierExclusion> exclusions;  // the frontier exclusions this proposal adds (node set by the caller)
    std::int64_t screened = 0, policy_rejections = 0;
    NodeEffects effects;
    std::optional<SideVariant> side_variant;  // the queued child's choice's side-variant tag
    // An ordinary decision's accepted child: the advantageous keys it reaches, its earliest landing's ticks after the
    // decision (null without one), its landings on other faces, and its same-face fit (null without one).
    struct Ordinary {
        std::vector<std::string> targets;
        Nullable<std::int64_t> landed;
        std::vector<ExpansionLanding> landings;
        Nullable<SameFaceFit> fit;
    };
    std::optional<Ordinary> ordinary;
    Value candidate;  // with NodeSearch::records: the proposal's candidate event, else null
};

// The frontier's loop over the proposals of `kind` from `cursor` for an expansion of `parent`; an `ordinary` decision
// also finds each accepted child's landings, same-face fit and advantageous targets for its minimum-run bookkeeping. `seen` holds the queued search keys; `budget` is called per
// proposal and may throw (nothing is returned then). It stops after a proposal that brings
// the cursor to a multiple of `choices_per_type` while a complete program is ready, so the frontier can emit it;
// `finished` says whether the type's proposals ran out instead.
struct Expansion {
    std::vector<ProposalRecord> records;
    bool finished = false;
};
Expansion expand_type(const NodeSearch& search, const Program& parent, const std::string& kind, std::int64_t cursor,
                      const std::vector<std::string>& stop_supports, const std::array<double, 4>& initial_bounds,
                      std::int64_t settings_max_inputs, std::int64_t choices_per_type, bool ready, bool ordinary,
                      std::set<std::string> seen, const std::function<void()>& budget);

}  // namespace pkc
