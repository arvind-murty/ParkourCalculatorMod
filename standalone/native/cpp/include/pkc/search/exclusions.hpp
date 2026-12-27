// Why the anchor search excludes or reserves a candidate, and the final frame's reserves.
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
    frame_best_failed,
    restored_internal_preparation_failed,
    restored_preparation_oracle_rejected
};

// A bound that excludes or reserves a candidate; `reason` names it and the other fields are that bound's:
// - the incumbent ("elapsed_inputs_exceed_incumbent_finish", "optimistic_remaining_time_exceeds_incumbent"): the
//   elapsed inputs, the incumbent's ticks and, when the optimistic finish decided, the remaining-time bound;
// - a hard latch ("global_single_jump_latch"): the anchor pair, the latch revision and the transfer's structure;
// - the final frame's best ("frame_best_reached"): the elapsed inputs and the best finish's ticks.
struct ExclusionProof {
    ExclusionReason reason = ExclusionReason::stage_policy;
    std::optional<std::int64_t> elapsed_inputs, incumbent_tick, frame_best_tick;
    std::optional<RemainingBound> remaining_bound;
    std::optional<std::string> span;
    std::optional<std::int64_t> revision;
    std::optional<TransferStructure> transfer;
};

// Why a final frame's reserves were released: the failure that ran its other finishes out.
struct Recovery {
    RecoveryReason reason = RecoveryReason::frame_best_failed;
    std::optional<std::string> candidate, model;
    std::optional<std::int64_t> frame_best_tick;
};

struct TimeBoundExclusion {
    std::string id;
    ExclusionProof proof;
};

// A final-frame program already as slow as the frame's best finish, held until that fails (NodeSearch::reserve_slower).
struct FinishReserve {
    std::int64_t frame = 0;
    std::string candidate;
    ExclusionProof proof;
    Program program;
    std::string decision;  // the decision node it was reserved at, or kFrameStart
    std::optional<bool> restored;
    std::optional<Recovery> recovery;
    std::optional<bool> retired;
    std::optional<ExclusionProof> restoration_exclusion;
};

}  // namespace pkc
