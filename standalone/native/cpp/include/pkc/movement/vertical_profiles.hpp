// Scalar Y traces of a movement schedule.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

// The vertical trace of a ladder schedule on JSON values; `jump`, `target_top`, `contacts` and `occupied_y_bounds`
// may be null. Malformed input throws std::invalid_argument.
Value trace_ladder_schedule(const Value& initial, const Value& ladder, const Value& sneak, const Value& hit,
                            const Value& jump, const Value& target_top, const Value& min_landing_state,
                            const Value& contacts, const Value& occupied_y_bounds, bool stop_on_landing,
                            const Value& threshold);

}  // namespace pkc
