// Why the anchor search excludes or defers a candidate, and the reserves a deferral keeps for later.
#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "pkc/program.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/bounds/remaining.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/value.hpp"

namespace pkc {

enum class RecoveryReason {
    descendant_failed,
    frame_best_failed,
    frame_options_failed,
    restored_internal_preparation_failed,
    restored_preparation_oracle_rejected
};

// A bound that excludes or defers a candidate; `reason` names it and the other fields are that bound's:
// - the incumbent ("elapsed_inputs_exceed_incumbent_finish", "optimistic_remaining_time_exceeds_incumbent"): the
//   elapsed inputs, the incumbent's ticks and, when the optimistic finish decided, the remaining-time bound;
// - a hard latch ("global_single_jump_latch"): the anchor pair, the latch revision and the transfer's structure;
// - a preparation deferral ("higher_ticks_without_structural_advantage"): heuristic, and the comparison decision;
// - the final frame's best ("frame_best_reached"): the elapsed inputs and the best finish's ticks.
struct ExclusionProof {
    ExclusionReason reason = ExclusionReason::stage_policy;
    std::optional<std::int64_t> elapsed_inputs, incumbent_tick, frame_best_tick;
    std::optional<RemainingBound> remaining_bound;
    std::optional<std::string> span;
    std::optional<std::int64_t> revision;
    std::optional<TransferStructure> transfer;
    std::optional<bool> heuristic;
    std::optional<ComparisonDecision> comparison;
};

// Why a frame's held options were released: the failure that ran its other options out.
struct Recovery {
    RecoveryReason reason = RecoveryReason::frame_options_failed;
    std::optional<std::string> candidate, model;
    std::optional<std::int64_t> frame;
    std::optional<std::optional<std::int64_t>> frame_best_tick;
};

struct TimeBoundExclusion {
    std::string id;
    ExclusionProof proof;
};

struct MinimumRunExclusion {  // run_bound's deferral, and its restoration
    std::int64_t frame = 0;
    std::string candidate;
    ExclusionProof proof;
    Program program;
    std::int64_t span = 0;
    std::string decision;  // the decision node it was reserved at, or kFrameStart
    bool is_turnaround = false;
    std::int64_t latch_revision = 0;
    std::optional<bool> restored;
    std::optional<Recovery> recovery;
    std::optional<bool> retired;
    std::optional<ExclusionProof> restoration_exclusion;
};

}  // namespace pkc
