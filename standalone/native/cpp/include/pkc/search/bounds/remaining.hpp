// Optimistic remaining time between anchor landing regions, with the flight bound's state covers.
#pragma once

#include <cstdint>

#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The optimistic remaining time of `program` from guide span `span`; `transfers` and `hard_latches` may be null.
// `hard_latches` is read for its keys.
Value remaining_bound(const Value& guides, std::int64_t span, const Program& program, const Value& motion,
                      const Value& transfers, const Value& hard_latches);

}  // namespace pkc
