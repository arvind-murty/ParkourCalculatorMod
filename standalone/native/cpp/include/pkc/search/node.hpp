// One DFS node expansion per movement type (the frontier's per-proposal loop
// with the DFS's screen, eligibility and configuration), batched: the
// proposals of one type are generated, screened, accepted and linked, and
// returned in order with the state changes to apply.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <variant>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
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
    std::vector<MovementType> types;
    std::optional<DecisionPolicy> policy_context;
    mutable std::set<std::string> excluded_runs;  // candidates of this frame already in minimumRunExclusions
};

// State changes of dfs screens and eligibility, in call order.
struct NodeEffects {
    std::vector<TimeBoundExclusion> time_bound_exclusions;
    std::vector<MinimumRunExclusion> minimum_run_exclusions;
    std::vector<std::pair<std::string, ComparisonDecision>> comparison_decisions;  // by "frame:candidate"
    std::int64_t assessments = 0, cache_hits = 0, peer_checks = 0;
    bool comparison_context_used = false;  // tick_label read the frame's comparisonContextId
};

enum class ExclusionScope { owned_proposal };
enum class TakeoffOutcome { kept, unreached, held };
enum class ProposalOutcome { screened, rejected, seen, queued, held, held_backward };

// A proposal the frontier excluded: its key's digest, its ticks, where the screen ran (owned_proposal; none for a
// policy rejection) and the proof, and the decision node whose expansion made it once the frontier commits it.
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

// A solved landing the search expanded, an anchor arrival whose frame started included: what a slower one is compared
// with (beaten_by).
struct SolvedLanding {
    std::int64_t frame = 0;
    std::string node;          // its decision node
    EntryKey face;             // where it stands, a pretend face its own (face_key)
    std::int64_t reached = 0;  // the anchors it reached, over the whole route
    std::shared_ptr<Program> program;
};

struct NodeSearch {
    NodeFrame frame;
    InteractionGate* gate = nullptr;
    const AnchorScene* anchors = nullptr;
    const std::vector<SolvedLanding>* landings = nullptr;  // every one so far, of any frame; null compares none
    // Test seam: whether the faster program can land where the slower one does, at least as fast, in place of
    // beaten_by's solves.
    std::function<bool(const Program& faster, const Program& slower)> lands_fn;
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
    // `screen_fn`, when set, replaces the screen. Contract the natural fit relies on: a program the screen passes has
    // its analysis in the gate's cache (the real screen analyzes before passing; a test's screen_fn must do the same,
    // as FrontierRun's does), since the hop hold reads that analysis right after and never builds one.
    std::optional<ScreenProof> screen(Program& program, NodeEffects& effects) const;
};

// A natural fit (heuristics/held_ticks) at the absolute `state` a move's constructed rows bind, from the decision's
// point and velocity over the program's compiled inputs from the decision to that state. At the decision itself there
// is no travel yet, so it is `neutral` and unmeasured; every other position is measured (missing data is an error).
// A miss suggests braking and never proves the move infeasible.
struct FitMeasure {
    std::int64_t state = 0;
    std::optional<NaturalFit> fit;
    bool neutral = false;
};

// A stepping case position of a jump: its case's absolute input and whether it is the position after it, else the one
// before (a flight case's lower landing, a ground case's starting face within a jump tick of its position after).
struct CaseFit {
    std::int64_t input = 0;
    bool after = false;
    FitMeasure measure;
};

// A jump's measurements, each once: its stepping case positions in state order, and its destination's, the final
// landing contact's (`landing`) or, when that is a case's position after (an ending blip, blip-up or corner case, or a
// slab boost's landing), the index of that entry in `cases`. A ceiling hit's move is also measured to its ceiling
// rectangle at its hit (`ceiling`), and every position after the hit through it (natural_fit's `via`).
struct TransferFit {
    std::vector<CaseFit> cases;
    std::optional<FitMeasure> landing;
    std::optional<std::size_t> destination_case;
    std::optional<FitMeasure> ceiling;
};

// The case at `input`'s verdict: both its positions fit (a neutral one counts as fitting); none when there is no case
// at `input`.
std::optional<bool> case_fits(const TransferFit& fit, std::int64_t input);

// One forward move from a grounded program to the next grounded state: the unprojected program and the one choice
// appended to the base (a ceiling hit, grind or corner jump cancel included: every choice lands). Its terminal_support
// alone names a destination face; a grounded end without one (a blip-up or corner blip) is a move of its own.
// `last_visited_face` is visit history (AnchorScene::launch), never a floor.
struct CompletedMove {
    std::string last_visited_face;
    Program program;
    MovementChoice first;
    std::optional<TransferFit> fit;  // measure_moves' (a measured jump's), else none
};

// Every distinct completed move the frame's types generate from `base` in one pass: raw physical proposals, never
// screened, checked or solved, so any may still fail search policy, feasibility or validation. `base` is grounded
// with a known last visit (no ladder), `decision` its last solved decision (the base itself for an immediate
// expansion) giving the heading, point and deferred side, and `search` initialized as for expand_type.
// A plain run (one input staying on the base's named support, forming no decision node) is never a move; every other
// grounded child is, a walk-off or a one-input crossing onto another face included. Results keep type and
// choice order and the first of equal program_key; `budget` is called before each append and
// may throw, and no search state changes (the gate caches as generation does).
std::vector<CompletedMove> complete_moves(const NodeSearch& search, const Program& base, const Program& decision,
                                          const std::function<void()>& budget);

// The completed moves after one run-prepared base: `base` is the grounded program after p plain runs on the
// decision's face (p is its duration less the decision's), shared by its moves.
struct PreparedMoves {
    std::shared_ptr<const Program> base;
    std::vector<CompletedMove> moves;
    std::optional<FitMeasure> run_fit;  // measure_moves' (p > 0), else none
};

// Every distinct completed move after p consecutive plain runs on the decision's named face L, p = 0 included, as
// complete_moves gives them from each base: the moves of all destinations in one pass, nothing screened, linked, fitted
// or solved. `decision` is the grounded base at p = 0 and gives every base the heading, point and deferred side; the
// other preconditions are complete_moves'. A move ends the transfer (a hop back onto L, a step, jump or walk-off
// elsewhere, a grounded end without a support), so no move is extended by runs. The run bases grow one level at a time
// from the plain runs of the level before, each distinct history once. Two
// preparation limits cap them, with H the shortest return to L among the decision's own moves (p = 0): p
// stays within max_takeoff_run_ticks() and below H, and a prepared jump back onto L (p > 0, a jump first choice ending
// on L's support) is kept only when its duration stays below 2H. Without a return only the take-off cap applies;
// without a named face there are no runs. Groups are in p and discovery order, only those with moves; a move's key is
// kept at its first admission in the call; nothing else differs from complete_moves'. `budget` is called before each
// append and may throw, leaving no result.
std::vector<PreparedMoves> moves_after_runs(const NodeSearch& search, const Program& decision,
                                            const std::function<void()>& budget);

// moves_after_runs' `groups` from `decision`, returned in the same order with the same bases, programs and choices,
// with natural fits measured toward the next anchor's guide set (both from the decision): each run-prepared
// base's preparation on L, at the state its last plain run's support rows bind (neutral after one run), and each
// jump's stepping positions and destination, at the states their own rows bind, by the rows alone
// (docs/ANCHOR_SEARCH_EXECUTION_REFERENCE.md). Each jump's measurement is the one expand_type's hop hold (O11) takes of
// a hop. Every estimate starts at the decision's annotated point and velocity, so a decision without them, or with no
// anchor left, returns the groups unmeasured. A move that does not jump first, or whose visits after its base reach the
// next anchor, has no fit. Travel is read from each measured program's compiled coefficients
// (InteractionGate::coefficients): no envelopes are built, and nothing is ordered, screened, generated or solved.
// `budget` is called before each program's measurement and may throw, leaving no result.
std::vector<PreparedMoves> measure_moves(const NodeSearch& search, const Program& decision,
                                         std::vector<PreparedMoves> groups, const std::function<void()>& budget);

// One take-off search step at a decision node: a landing face's key with its transfer's run count k, total ticks,
// airtime A and the face's N (its fastest jump-now landing; absent without one), the round (the face's restores, 0 at
// the decision's own expansion), its outcome (kept, unreached, or held for a hop back onto the launch face that does
// not naturally fit, which adds its room and travel) and the decision nodes it queued.
struct TakeoffLog {
    std::optional<std::string> node;
    EntryKey key;
    std::optional<std::int64_t> k, total, airtime, landing_limit;
    std::int64_t round = 0;
    TakeoffOutcome outcome = TakeoffOutcome::kept;
    std::vector<std::optional<std::string>> nodes;
    std::optional<double> room, travel;
};

// A take-off search held as an alternative of its decision until the watched nodes' branches die.
struct HeldTakeoff {
    TakeoffSearch search;
    std::vector<std::optional<std::string>> watch;
};

// The expansion's faster take-offs without the frontier state changes: the frontier commits `exclusions` (one entry per
// screened proposal, in order) and queues `queued` (program keys and whether each choice was meaningful), appends
// `log` to takeoffCandidates and holds each reserve; `effects` are the DFS state changes.
// The expansion's `landings` are absent for a held take-off search.
struct FasterTakeoffs {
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
    std::vector<TakeoffLog> log;
    std::vector<HeldTakeoff> reserves;
    std::vector<CandidateEvent> candidates;  // with records: one event per checked proposal, in check order
};
FasterTakeoffs faster_takeoffs(const NodeSearch& search, const Program& program,
                               const std::optional<std::vector<ExpansionLanding>>& landings,
                               const std::array<double, 4>& initial_bounds, const std::set<std::string>& seen,
                               const std::function<void()>& budget);

// A landing face's key: a supported face by name, a pretend face by name and height.
EntryKey face_key(const Launch& launch);

// The run counts a transfer of `start` may have before it (first > last: none). An ordinary decision's own expansion
// builds the jumps at 0 run ticks, so a jumping transfer has 1 to max_takeoff_run_ticks(); a walk-off's walk-off
// input is a grounded input, so 0 to one less; a step-up 0 or 1. A pretend face holds no runs: only a walk-off or
// step-up at 0 (owner, 2026-12-24: "we need to jump or walk-off immediately").
std::pair<std::int64_t, std::int64_t> takeoff_runs(StartClass start, bool pretend);

// A transfer from a launch onto one landing face (faster_takeoff_entries): the face's key, how it leaves, the
// table's airtime onto that face and the run counts it may have before it.
struct TakeoffEntry {
    EntryKey key;
    StartClass start = StartClass::jumping;
    std::int64_t airtime = 0;  // "A": from the departure's first input through the landing input
    std::int64_t first = 0, last = 0;
};

// Every transfer from `launch` onto another face, sorted by key, start class and airtime: each table start's
// endings of every kind (land and the blip family) and the ground moves, whose generator the frame enables (a land
// ending's is its start's, start_generator; a blip family ending's is stepping after a jump, corner jump cancel or
// walk-off and ceiling after a ceiling hit or grind; a ground move's stepping). One entry per (face, start class,
// airtime); none onto the launch face itself. A null launch is a program on no face (AnchorScene::takeoff_launch).
std::vector<TakeoffEntry> faster_takeoff_entries(InteractionGate& gate, const std::optional<Launch>& launch,
                                                 const std::vector<MovementType>& types);

// A jump back onto its launch face measured by the natural-fit test with that face alone held, through the state its
// landing's region rows bind (O11): the face and all the ticks to its first landing. A ceiling hit's hop is also
// measured to its ceiling (`ceiling`; none when the hit binds at the decision itself, which is neutral), and its
// landing's room runs through that ceiling. A pretend face over the launch face counts as it, at either end.
struct HopFit {
    NaturalFit fit;
    std::string face;
    std::int64_t total = 0;
    std::optional<NaturalFit> ceiling;
};

// Whether a hop naturally fits: its landing does, and so does its ceiling part when it has one.
bool hop_fits(const HopFit& fit);

// One proposal's outcome, in ordinal order.
struct ProposalRecord {
    std::int64_t ordinal = 0;
    ProposalOutcome outcome = ProposalOutcome::queued;  // screened | rejected | seen | queued | held | held_backward
    std::optional<Program> child;   // the linked child, when queued or held
    std::string identity;           // its program key
    bool meaningful = false;
    std::vector<FrontierExclusion> exclusions;  // the frontier exclusions this proposal adds (node set by the caller)
    std::int64_t screened = 0, policy_rejections = 0;
    NodeEffects effects;
    std::optional<SideVariant> side_variant;  // the queued child's choice's side-variant tag
    // An ordinary decision's accepted child: its landing on another face than the decision's (none on the decision's
    // own face), and a hop's fit (null for other moves or without the next anchor's guide set, a preparation or a
    // measured destination).
    struct Ordinary {
        std::vector<ExpansionLanding> landings;
        std::optional<HopFit> fit;
    };
    std::optional<Ordinary> ordinary;
    std::optional<CandidateEvent> candidate;  // with records: the proposal's candidate event
};

// The most jumps back onto one face that do not fit (O11) a program is restored through (user, 2026-12-25). Past a
// turnaround, where no landing is compared with a faster one (O14), nothing else ends a chain of them.
inline constexpr std::int64_t kMostHeldHops = 3;

// The proposals of `kind` for an expansion of `parent`; an `ordinary` decision also finds each accepted child's landing
// face (each face's N for its faster take-offs) and a hop's natural fit (holding one that does not fit, refused after
// kMostHeldHops). `seen` holds the queued program keys; `budget` is called per
// proposal and may throw (nothing is returned then). A turnaround, whose run ticks come one per expansion, proposes
// none past max_takeoff_run_ticks() since its decision.
std::vector<ProposalRecord> expand_type(const NodeSearch& search, const Program& parent, MovementType kind,
                                        const std::array<double, 4>& initial_bounds, bool ordinary,
                                        const std::set<std::string>& seen, const std::function<void()>& budget);

// The take's screen of a restored backward variant, which expand_type held unscreened: the creation screen it skipped
// (its proof and exclusion when it fails). Clears the program's held_backward note.
struct HeldScreen {
    std::optional<ScreenProof> proof;
    std::vector<FrontierExclusion> exclusions;
    NodeEffects effects;
};
HeldScreen screen_held(const NodeSearch& search, Program& program);

// How far a solved program is from its guide, which ranks solved siblings
// (docs/design/ANCHOR_POLICY_DECISIONS.md#o13--only-competitive-siblings-are-expanded). Its guide is its next anchor's
// guide set or, solved inside that anchor's turn, the set of the anchor after it (decision_index).
struct GuideDistance {
    std::int64_t index = 0;  // the guide's place along the route
    std::string face;
    double blocks = 0;  // straight and horizontal, from one free tick past its end, the point its solve scored
};
GuideDistance guide_distance(const NodeSearch& search, const Program& program);

// Whether the program's end is its own solve's: only that stamps its decision point's tick.
bool solved(const Program& program);
// Whether two siblings are both solved and end at one point with the same speeds.
bool ends_alike(const Program& a, const Program& b);

// The program as a landing the search compares by where it can land
// (docs/design/ANCHOR_POLICY_DECISIONS.md#o14--a-landing-a-faster-one-beats-is-dropped); none when it is not compared:
// unsolved, a held take-off search, standing on no face, with no anchor left, or one whose own solve aimed past a
// turnaround.
std::optional<SolvedLanding> solved_landing(const NodeSearch& search, const Program& program);
// The first landing with fewer ticks, on the same face with the same anchors reached, that can land where `slower` does
// at least as fast; null when none can.
const SolvedLanding* beaten_by(const NodeSearch& search, const SolvedLanding& slower);

}  // namespace pkc
