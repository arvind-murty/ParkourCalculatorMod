// Optimistic remaining time between anchor landing regions, with the flight bound's state covers.
#pragma once

#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "pkc/ordered_map.hpp"
#include "pkc/program.hpp"
#include "pkc/screen.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct GuidePlan;  // search/anchors/policy.hpp

// The scene's motion bounds from a sampled compile: the stored horizontal speed and the largest movement after a
// support check, which pads a landing cover; a bound left out is unknown.
struct MotionBound {
    std::optional<Num> stored_speed_norm, movement_after_support_check, ground_magnitude;
};

enum class TransferBoundStatus { unknown, bounded };

// A ceiling a transfer's ordinary jump could hit, and the interaction proof of whether its launch can reach it.
struct CeilingCheck {
    std::int64_t solid = 0, input = 0;
    InteractionStatus status = InteractionStatus::unknown;
    std::string proof;  // the proof's id
};

// The hard transfer time from anchor `source` to `target` (threshold 0): bounded once every ceiling that could
// shorten the ordinary jump is proved unreachable, else unknown with the reason.
struct TransferBound {
    std::int64_t version = 1;
    std::string source, target;
    Num source_top;
    Box source_box;
    Num threshold;
    std::string assumption = "hard_transfer_without_stepping";
    std::int64_t ticks = 0;
    TransferBoundStatus status = TransferBoundStatus::unknown;
    std::vector<std::string> proof_ids;
    std::vector<CeilingCheck> ceilings;
    std::optional<std::int64_t> ordinary_ticks;
    std::optional<std::string> ceiling_domain, reason;
    std::string id;  // "transfer-time:" and the digest of the other fields
};

using TransferBounds = OrderedMap<TransferBound>;  // by "source→target"

// A latched transfer's ticks the remaining time still pays, and why: a future transfer, a grounded source or the
// launch inputs already paid in the air.
struct TransferTerm {
    std::string source, target;
    std::int64_t ticks = 0;
    std::string reason;
    std::string proof;  // the transfer bound's id
};

// The landing-cover distance between consecutive anchors.
struct CoverSegment {
    std::string source, target;
    Num distance;
};

// The larger of the horizontal ticks (cover distance at the largest movement) and the latched transfers' ticks.
struct RemainingBound {
    std::int64_t remaining_ticks = 0, horizontal_ticks = 0, vertical_ticks = 0;
    std::vector<TransferTerm> transfer_terms;
    std::vector<std::string> proof_ids;
    std::string reason;  // "relaxed_remaining_time", or "partial_unknown_landing_enclosure" when a cover is missing
    Num distance_lower_bound, movement_upper_bound;
    std::vector<CoverSegment> segments;
    Num guide_distance_estimate;  // the guide points' straight-line distance, for reports
};

// The optimistic remaining time of `program` from guide span `span`; `hard_latches` holds the latched anchor pairs.
RemainingBound remaining_bound(const GuidePlan& guides, std::int64_t span, const Program& program,
                               const MotionBound& motion, const TransferBounds& transfers,
                               const std::set<std::string>& hard_latches);

}  // namespace pkc
