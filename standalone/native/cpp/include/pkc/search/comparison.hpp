// The order intermediate programs are searched in, and the bound the best finish sets.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <tuple>

#include "pkc/program.hpp"

namespace pkc {

inline constexpr std::int64_t kComparisonPolicyVersion = 1;  // the comparison policy version

enum class ExclusionReason {
    elapsed_inputs_exceed_incumbent_finish,
    frame_best_reached,
    global_single_jump_latch,
    held_hop_limit,
    initial_jump_inputs,
    optimistic_remaining_time_exceeds_incumbent,
    stage_policy
};

// [T, -J, tickCost, id]: fewer ticks first, then more jump inputs, then fewer ticks of the mode's cost.
using PriorityKey = std::tuple<std::int64_t, std::int64_t, std::int64_t, std::string>;

// An interval's input counts; J, R and A are null when the profile does not cover the interval, never zero.
struct ComparisonCounts {
    std::int64_t T = 0;
    std::optional<std::int64_t> J, R, A;
    std::optional<std::int64_t> start;
};

// A candidate's interval and its input counts.
struct ComparisonLabel {
    std::string id;
    std::int64_t T = 0, through = 0, start = 0;
    ComparisonMode mode = ComparisonMode::ordinary;  // turnaround's tick cost is its air ticks
    std::optional<std::int64_t> J, R, A, tick_cost;
};

// `through` defaults to the program's duration.
ComparisonLabel comparison_label(const Program& program, std::int64_t start, std::optional<std::int64_t> through,
                                 const std::string& identity, ComparisonMode mode);
PriorityKey priority_key(const ComparisonLabel& label);
// Why a program `ticks` long, at least `remaining` more from the goal, finishes after the incumbent; none when it can
// still tie it.
std::optional<ExclusionReason> finish_bound(std::int64_t ticks, std::int64_t remaining, std::int64_t incumbent);

}  // namespace pkc
