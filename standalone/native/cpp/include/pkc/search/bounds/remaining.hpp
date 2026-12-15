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
    std::optional<double> stored_speed_norm, movement_after_support_check, ground_magnitude;
};

enum class TransferBoundStatus { unknown, bounded };

// A ceiling a transfer's ordinary jump could hit (one cover rectangle of an underside face per check), and the
// interaction proof of whether its launch can reach it.
struct CeilingCheck {
    std::string face;
    std::int64_t input = 0;
    InteractionStatus status = InteractionStatus::unknown;
    std::string proof;  // the proof's id
};

enum class TransferBoundReason {
    no_ordinary_profile,
    no_shortening_ceiling_height_window,
    shortening_ceiling_not_excluded,
    shortening_ceilings_unreachable,
    unknown_launch_enclosure,
    unknown_scalar_approach
};
enum class TransferTermReason { future_transfer, grounded_source, paid_transfer_inputs };
// What a hard-transfer record assumes: one transfer jump without stepping.
enum class TransferAssumption { hard_transfer_without_stepping };
// Why a transfer bound has no ceiling domain: ceilings are off.
enum class CeilingDomain { disabled };
enum class RemainingReason { partial_unknown_landing_enclosure, relaxed_remaining_time };

// The hard transfer time from anchor `source` to `target` (at the vertical threshold): bounded once every ceiling that could
// shorten the ordinary jump is proved unreachable, else unknown with the reason.
struct TransferBound {
    std::int64_t version = 2;
    std::string source, target;  // anchor faces
    double source_plane{};
    std::vector<Rect> source_cover;
    double threshold{};
    TransferAssumption assumption = TransferAssumption::hard_transfer_without_stepping;
    std::int64_t ticks = 0;
    TransferBoundStatus status = TransferBoundStatus::unknown;
    std::vector<std::string> proof_ids;
    std::vector<CeilingCheck> ceilings;
    std::optional<std::int64_t> ordinary_ticks;
    std::optional<CeilingDomain> ceiling_domain;
    std::optional<TransferBoundReason> reason;
    std::string id;  // "transfer-time:" and the digest of the other fields
};

using TransferBounds = OrderedMap<TransferBound>;  // by "source→target"

// A latched transfer's ticks the remaining time still pays, and why: a future transfer, a grounded source or the
// launch inputs already paid in the air.
struct TransferTerm {
    std::string source, target;
    std::int64_t ticks = 0;
    TransferTermReason reason = TransferTermReason::future_transfer;
    std::string proof;  // the transfer bound's id
};

// The landing-cover distance between consecutive anchors.
struct CoverSegment {
    std::string source, target;
    double distance{};
};

// The larger of the horizontal ticks (cover distance at the largest movement) and the latched transfers' ticks.
struct RemainingBound {
    std::int64_t remaining_ticks = 0, horizontal_ticks = 0, vertical_ticks = 0;
    std::vector<TransferTerm> transfer_terms;
    std::vector<std::string> proof_ids;
    RemainingReason reason = RemainingReason::relaxed_remaining_time;  // partial_unknown_...: a cover is missing
    double distance_lower_bound{}, movement_upper_bound{};
    std::vector<CoverSegment> segments;
    double guide_distance_estimate{};  // the guide points' straight-line distance, for reports
};

// The optimistic remaining time of `program` from guide span `span`; `hard_latches` holds the latched anchor pairs.
RemainingBound remaining_bound(const GuidePlan& guides, std::int64_t span, const Program& program,
                               const MotionBound& motion, const TransferBounds& transfers,
                               const std::set<std::string>& hard_latches);

}  // namespace pkc
