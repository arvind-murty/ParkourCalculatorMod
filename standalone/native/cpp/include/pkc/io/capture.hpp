// A recorded 1.8.x ladder capture attached to a numerical request (prescribed ladder ticks, vertical
// contacts and the recorded Y reference).
#pragma once

#include <cstdint>
#include <optional>

#include "pkc/numerics/model.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The request with `capture` attached from tick `start`; an inconsistent capture throws std::invalid_argument.
Problem attach_capture(const Value& request, const Value& capture, std::optional<std::int64_t> start);

}  // namespace pkc
