// Scalar replay of a fixed continuous request.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

// Replays `yaw` on a prepared problem. Malformed input throws std::invalid_argument.
Value validate(const Value& problem, const Value& yaw);

// validate_controls(problem, controls): replay of a relaxed (|a| <= magnitude) candidate.
Value validate_controls(const Value& problem, const Value& controls);

// Each wall's slack at replayed positions and facings (validate's `positions` and `yaw`), positive when satisfied; an
// EQ wall's slack is minus its residual's magnitude.
Value wall_slacks(const Value& problem, const Value& positions, const Value& yaw);

}  // namespace pkc
