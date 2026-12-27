#include "pkc/search/comparison.hpp"

#include "../schema.hpp"

namespace pkc {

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
    label.J = jumps;
    label.R = runs;
    label.A = air;
    label.tick_cost = mode == ComparisonMode::turnaround ? air : runs;
    return label;
}

// Contract: docs/design/TIME_PROGRESS_FRONTIER.md#contract
PriorityKey priority_key(const ComparisonLabel& label) {
    return {label.T, -label.J.value_or(0), label.tick_cost.value_or(0), label.id};
}

std::optional<ExclusionReason> finish_bound(std::int64_t ticks, std::int64_t remaining, std::int64_t incumbent) {
    if (ticks > incumbent) return ExclusionReason::elapsed_inputs_exceed_incumbent_finish;
    if (ticks + remaining > incumbent) return ExclusionReason::optimistic_remaining_time_exceeds_incumbent;
    return std::nullopt;
}

}  // namespace pkc
