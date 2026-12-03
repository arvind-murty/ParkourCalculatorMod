// Intermediate movement ordering, the comparison policy and deferral assessment.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include "pkc/ordered_map.hpp"
#include "pkc/program.hpp"

namespace pkc {

inline constexpr std::int64_t kComparisonPolicyVersion = 1;  // the comparison policy version

enum class ComparisonMode { ordinary, turnaround };
enum class ComparisonBasis { anchor_arrival, open_prefix };
enum class ComparisonBackend { automatic_anchor };
enum class ComparisonAction {
    keep, exclude_bound, keep_incomparable, keep_protected, keep_equal_time, defer_preparation
};
enum class ProtectionReason { more_jump_inputs, fewer_run_inputs, fewer_air_inputs };
enum class CompatibilityReason { different_or_unavailable_comparison_context };
enum class ExclusionReason {
    accepted_program,
    elapsed_inputs_exceed_incumbent_finish,
    frame_best_reached,
    global_single_jump_latch,
    higher_ticks_without_structural_advantage,
    initial_jump_inputs,
    optimistic_remaining_time_exceeds_incumbent,
    stage_policy
};

// [T, -J, tickCost, id]: fewer ticks first, then more jump inputs, then fewer ticks of the mode's cost.
using PriorityKey = std::tuple<std::int64_t, std::int64_t, std::int64_t, std::string>;

// An interval's input counts; J, R and A are null when the profile does not cover the interval, never zero.
struct ComparisonCounts {
    std::int64_t T = 0;
    Nullable<std::int64_t> J, R, A;
    std::optional<std::int64_t> start;
};

// The optimistic ticks still needed after the label's interval, and the transfer proofs that bound them.
struct RemainingFinishBound {
    std::int64_t ticks = 0;
    std::vector<std::string> proof_ids;
};

// A candidate's interval counts and the context it compares in. A bound check against the incumbent reads only T and
// remaining_finish_bound.
struct ComparisonLabel {
    std::string id;
    std::int64_t T = 0, through = 0, start = 0;
    ComparisonMode mode = ComparisonMode::ordinary;  // turnaround's tick cost is its air ticks
    Nullable<std::int64_t> J, R, A, tick_cost;
    std::optional<std::string> comparison_context;
    std::optional<ComparisonBasis> basis;
    std::optional<Nullable<ScopeRequest>> scope;
    std::optional<std::string> milestone;
    std::optional<LandingPhase> landing_phase;
    std::optional<bool> validated;
    std::optional<RemainingFinishBound> remaining_finish_bound;
};

// Labels with equal context only are peers; a disabled or unlatched automatic context skips peer work.
struct ComparisonContext {
    std::optional<ComparisonBackend> backend;
    bool local_deferral_enabled = false, hard_latched = false;
    Nullable<std::string> id;
};

struct ComparisonDecision {
    std::int64_t version = 1;
    ComparisonAction action = ComparisonAction::keep;
    std::string candidate_id;
    Nullable<std::string> peer_id, context_id;
    PriorityKey priority_key;
    std::vector<ProtectionReason> protection_reasons;
    bool peer_lookup_allowed = false;
    std::int64_t elapsed_T = 0;
    std::optional<std::int64_t> optimistic_finish, incumbent_T;
    std::optional<std::vector<std::string>> bound_proof_ids;
    std::optional<ExclusionReason> reason;
    std::optional<CompatibilityReason> compatibility_reason;
    std::optional<ComparisonCounts> candidate_counts, peer_counts;
    std::optional<std::int64_t> peer_checks;
};

// The peer index: the best label per comparison context, mode, landing phase, J and tick cost.
using TickPeers = OrderedMap<ComparisonLabel>;

// `through` defaults to the program's duration.
ComparisonLabel comparison_label(const Program& program, std::int64_t start, std::optional<std::int64_t> through,
                                 const std::string& identity, ComparisonMode mode);
PriorityKey priority_key(const ComparisonLabel& label);
// Compares `candidate` with `peer` (may be null) and the incumbent's ticks (may be absent).
ComparisonDecision compare_candidates(const ComparisonLabel& candidate, const ComparisonLabel* peer,
                                      const ComparisonContext& context, std::optional<std::int64_t> incumbent_ticks);
// The deferral decision for `label` against its peers, with its peerChecks count.
ComparisonDecision assess(const ComparisonLabel& label, const TickPeers& peers, const ComparisonContext& context);
// Keeps the label in the peer index; whether its entry changed.
bool remember_peer(TickPeers& peers, const ComparisonLabel& label);

}  // namespace pkc
