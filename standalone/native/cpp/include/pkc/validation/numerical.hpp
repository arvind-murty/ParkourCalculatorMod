// Scalar replay of a fixed continuous request.
#pragma once

#include "pkc/numerics/model.hpp"
#include "pkc/value.hpp"

namespace pkc {

// Replays `yaw` on a prepared problem. Malformed input throws std::invalid_argument.
Value validate(const Problem& problem, const Value& yaw);

// Replays a relaxed (|a| <= magnitude) candidate's controls.
Value validate_controls(const Problem& problem, const Value& controls);

}  // namespace pkc
