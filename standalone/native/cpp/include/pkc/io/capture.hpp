// io/capture.py: a recorded 1.8.x ladder capture attached to a numerical request (prescribed ladder ticks, vertical
// contacts and the recorded Y reference).
#pragma once

#include <cstdint>
#include <optional>

#include "pkc/value.hpp"

namespace pkc {

// attach_capture(request, capture, start): the prepared request; raises std::invalid_argument as the Python raises
// ValueError.
Value attach_capture(const Value& request, const Value& capture, std::optional<std::int64_t> start);

}  // namespace pkc
