// Search transitions and opt-in candidate/fate records; JSON encoding belongs to their writers.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "pkc/heuristics/held_ticks.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/screen.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/exclusions.hpp"
#include "pkc/search/goals.hpp"
#include "pkc/search/ordered_route.hpp"

namespace pkc {

enum class SearchEventKind {
    accepted, arrival_seen, backtrack, candidate_exclusion, choose, descendant_failed, dispatch, dropped, duplicate,
    emitted, expanded, frame_end_confirmed, frame_end_rejected, frame_root, generated_batch, hard_jump_latched,
    held_backward, held_same_face, held_side, incumbent, invalid, node_solved, open, policy_rejected,
    policy_rejected_at_take, preparation_deferral, queued, queued_alternative, released, reserve_retired,
    restore_node_alternative, restore_run, run_base, runs_reserved, scored, screened, sibling_ranked, side_settled
};
enum class TakeoffRole { base, move };
enum class SideSettlement { held, queued };

// The gate's program proof or a bound's exclusion proof.
using ScreenProof = std::variant<ProgramProof, ExclusionProof>;

struct ExpansionRule {
    MovementType type = MovementType::normal;
    std::int64_t ordinal = 0;
};
struct TakeoffRule {
    TakeoffRole role = TakeoffRole::base;
    std::int64_t k = 0;  // the run ticks before the checked choice
    std::optional<EntryKey> entry;
};
using CandidateRule = std::variant<ExpansionRule, TakeoffRule>;

struct RecordedMovement {
    MovementType type = MovementType::normal;
    std::vector<MovementCase> cases;
    std::int64_t ticks = 0, run_ticks = 0;
    bool jump = false;
    std::optional<std::string> support, target;
    std::vector<AxisSide> sides;  // a side variant's judged crossings' sides; none untagged
};

struct CandidateEvent {
    std::int64_t frame = 0;
    std::optional<std::string> candidate, node;
    std::optional<std::string> sibling;  // the checked program's sibling key, with its candidate id
    std::string parent_node;
    std::int64_t parent_ticks = 0;
    CandidateRule rule;
    RecordedMovement movement;
    SearchEventKind fate = SearchEventKind::accepted;
    std::optional<std::string> move_key;
    std::optional<ScreenProof> proof;
    std::optional<std::string> reserve;
    std::optional<std::optional<NaturalFit>> fit;  // a reserved hop's (held_same_face)
    std::optional<NaturalFit> ceiling_fit;          // that hop's fit to its ceiling, for a ceiling hit's hop
    std::optional<ComparisonLabel> label;  // the checked program's priority label (DfsSearch::priority)
    // The landing rules' measures on each landing region the move keeps; none with every rule off.
    std::optional<std::vector<BackwardMeasures>> backward_rules;
    std::optional<BackwardVerdict> backward;  // a backward variant's verdict (held_backward)
};

struct FrameParent {  // a frame's or discovery's parent
    std::int64_t frame = 0;
    std::string candidate;
};

// The semantic fields mirrored from a saved transition into its candidate's later fate.
struct TransitionDetails {
    std::optional<NodeStatus> status;  // a scored record's solve status or a solved node's status
    std::optional<std::string> span;
    std::optional<Termination> termination;
    std::optional<std::optional<std::int64_t>> arrival;
    std::optional<double> objective;
    std::optional<std::int64_t> count, inputs, revision;
    std::optional<bool> exhausted, refinement, cached_witness;
    std::optional<FaceGoal> goal;
    std::optional<std::optional<FrameParent>> parent;
    std::optional<PriorityKey> key;
    std::optional<Recovery> recovery;
};

struct Transition : TransitionDetails {
    SearchEventKind kind = SearchEventKind::open;
    std::int64_t frame = 0, depth = 0, session = 0;
    double elapsed_seconds{};
    std::optional<std::string> candidate;
    std::optional<ExclusionProof> proof;
};

struct RecordedAlternative {
    std::string candidate;
    std::optional<std::string> node;
};

struct BeatenBy {  // a faster landing, by its frame and decision node
    std::int64_t frame = 0;
    std::string node;
};

struct FateEvent : TransitionDetails {
    SearchEventKind fate = SearchEventKind::accepted;
    std::string candidate;
    std::optional<std::int64_t> frame, child;
    std::optional<std::optional<std::string>> node, decision;
    std::optional<std::string> record, source;
    std::optional<ExclusionProof> proof;
    std::optional<SideSettlement> outcome;
    std::optional<TakeoffSearch> reserve;
    // Absent: no query field; present null: the node table has no query, emitted as {}.
    std::optional<std::optional<NodeFeasibility>> query;
    std::optional<std::vector<RecordedAlternative>> alternatives;
    std::optional<Objective> solved_objective;  // what a node solve optimized; `objective` is the kept witness's value
    // A ranked sibling's guide face, its distance to it (GuideDistance) and whether it is expanded or held; for one held
    // only because an expanded sibling ends at the same point with the same speed, that sibling's node.
    std::optional<std::string> guide, same_end;
    std::optional<double> guide_distance;
    std::optional<bool> kept;
    // A dropped landing's: the faster landing that beat it, or the dropped node (an arrival's record) it waited on.
    std::optional<BeatenBy> beaten_by;
    std::optional<std::string> waited_on;
};

using SearchEvent = std::variant<CandidateEvent, FateEvent>;

// Fields recorded at dispatch or filtering that the saved transition does not keep.
struct TransitionRecordExtras {
    std::optional<std::string> candidate, source;
    std::optional<ExclusionProof> proof;
};

}  // namespace pkc
