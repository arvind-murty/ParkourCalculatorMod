// Intermediate movement comparison and deferral assessment.
#include "pkc/search/comparison.hpp"

#include "../schema.hpp"
#include "comparison_records.hpp"
#include "pkc/canonical.hpp"

namespace pkc {
namespace {

bool known(const ComparisonLabel& label) {
    return label.J.value && label.R.value && label.A.value && label.tick_cost.value;
}

// The label's scope; a missing and a null scope compare equal.
const ScopeRequest* scope_of(const ComparisonLabel& label) {
    return label.scope && label.scope->value ? &*label.scope->value : nullptr;
}

bool same_scope(const ScopeRequest* a, const ScopeRequest* b) {
    if (!a || !b) return a == b;
    return a->purpose == b->purpose && a->modeled_blocks == b->modeled_blocks && a->through == b->through;
}

// Contract: docs/design/TIME_PROGRESS_FRONTIER.md#contract
std::vector<ProtectionReason> count_protections(const ComparisonLabel& candidate, const ComparisonLabel& peer) {
    std::vector<ProtectionReason> reasons;
    if (*candidate.J.value > *peer.J.value) reasons.push_back(ProtectionReason::more_jump_inputs);
    if (*candidate.tick_cost.value < *peer.tick_cost.value)
        reasons.push_back(candidate.mode == ComparisonMode::turnaround ? ProtectionReason::fewer_air_inputs
                                                                      : ProtectionReason::fewer_run_inputs);
    return reasons;
}

ComparisonCounts counts(const ComparisonLabel& label) { return {label.T, label.J, label.R, label.A, std::nullopt}; }

}  // namespace

ComparisonLabel comparison_label(const Program& program, std::int64_t start, std::optional<std::int64_t> through,
                                 const std::string& identity, ComparisonMode mode) {
    const Profile& p = program.profile;
    const std::int64_t end = through.value_or(p.duration);
    if (!(0 <= start && start <= end && end <= p.duration)) fail("Comparison interval lies outside the program");
    ComparisonLabel label;
    label.id = identity;
    label.T = label.through = end;
    label.start = start;
    label.mode = mode;
    // Counts exist only when the profile covers the interval; missing counts are null, never zero.
    const bool counted =
        static_cast<std::int64_t>(p.grounded.size()) >= end && static_cast<std::int64_t>(p.jump.size()) >= end;
    if (!counted) return label;
    std::int64_t jumps = 0, runs = 0, air = 0;
    for (std::int64_t t = start; t < end; ++t) (p.grounded[t] && p.jump[t] ? jumps : p.grounded[t] ? runs : air) += 1;
    label.J.value = jumps;
    label.R.value = runs;
    label.A.value = air;
    label.tick_cost.value = mode == ComparisonMode::turnaround ? air : runs;
    return label;
}

// Contract: docs/design/TIME_PROGRESS_FRONTIER.md#contract
PriorityKey priority_key(const ComparisonLabel& label) {
    return {label.T, -label.J.value.value_or(0), label.tick_cost.value.value_or(0), label.id};
}

ComparisonDecision compare_candidates(const ComparisonLabel& candidate, const ComparisonLabel* peer,
                                      const ComparisonContext& context, std::optional<std::int64_t> incumbent_ticks) {
    ComparisonDecision result;
    result.candidate_id = candidate.id;
    if (peer) result.peer_id.value = peer->id;
    result.context_id = context.id;
    result.priority_key = priority_key(candidate);
    result.elapsed_T = candidate.T;
    if (incumbent_ticks) {
        const RemainingFinishBound remaining = candidate.remaining_finish_bound.value_or(RemainingFinishBound{});
        const std::int64_t optimistic = candidate.T + remaining.ticks;
        result.optimistic_finish = optimistic;
        result.incumbent_T = *incumbent_ticks;
        result.bound_proof_ids = remaining.proof_ids;
        if (optimistic > *incumbent_ticks) {
            result.action = ComparisonAction::exclude_bound;
            result.reason = candidate.T > *incumbent_ticks
                                ? ExclusionReason::elapsed_inputs_exceed_incumbent_finish
                                : ExclusionReason::optimistic_remaining_time_exceeds_incumbent;
            return result;
        }
    }
    const bool enabled = context.local_deferral_enabled &&
                         !(context.backend == ComparisonBackend::automatic_anchor && !context.hard_latched);
    if (!enabled) return result;
    const bool available = known(candidate) && candidate.basis != ComparisonBasis::open_prefix;
    result.peer_lookup_allowed = available;
    if (!peer) return result;
    const bool compatible = available && known(*peer) && peer->validated.value_or(false) &&
                            candidate.mode == peer->mode && candidate.comparison_context == peer->comparison_context &&
                            same_scope(scope_of(candidate), scope_of(*peer)) &&
                            candidate.milestone == peer->milestone && candidate.landing_phase == peer->landing_phase;
    if (!compatible) {
        result.action = ComparisonAction::keep_incomparable;
        result.compatibility_reason = CompatibilityReason::different_or_unavailable_comparison_context;
        return result;
    }
    result.protection_reasons = count_protections(candidate, *peer);
    result.candidate_counts = counts(candidate);
    result.peer_counts = counts(*peer);
    if (!result.protection_reasons.empty()) {
        result.action = ComparisonAction::keep_protected;
    } else if (candidate.T == peer->T) {
        result.action = ComparisonAction::keep_equal_time;
    } else if (peer->T < candidate.T) {
        result.action = ComparisonAction::defer_preparation;
    }
    return result;
}

ComparisonDecision assess(const ComparisonLabel& label, const TickPeers& peers, const ComparisonContext& context) {
    ComparisonDecision decision = compare_candidates(label, nullptr, context, std::nullopt);
    if (!decision.peer_lookup_allowed) return decision;
    std::optional<ComparisonDecision> protected_decision;
    std::int64_t checks = 0;
    for (const auto& [_, peer] : peers.items) {
        ++checks;
        ComparisonDecision checked = compare_candidates(label, &peer, context, std::nullopt);
        if (checked.action == ComparisonAction::defer_preparation) {
            checked.peer_checks = checks;
            return checked;
        }
        if (checked.action == ComparisonAction::keep_protected) protected_decision = std::move(checked);
    }
    if (protected_decision) decision = std::move(*protected_decision);
    decision.peer_checks = checks;
    return decision;
}

bool remember_peer(TickPeers& peers, const ComparisonLabel& label) {
    const auto peer_key = std::make_tuple(Nullable<std::string>{label.comparison_context}, label.mode,
                                          Nullable<LandingPhase>{label.landing_phase}, label.J, label.tick_cost);
    const std::string key = dumps(codec::encode(peer_key), false, false);
    ComparisonLabel* old = peers.find(key);
    // Keeps old unless the label's priority key orders strictly first.
    if (old && !(priority_key(label) < priority_key(*old))) return false;
    if (old) {
        *old = label;
    } else {
        peers.items.emplace_back(key, label);
    }
    return true;
}

}  // namespace pkc
