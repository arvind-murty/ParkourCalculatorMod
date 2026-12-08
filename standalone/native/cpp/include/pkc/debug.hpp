// The opt-in debug events (pkc_solve --debug): what a repair saw and decided, written beside the search records
// (docs/design/SEARCH_RECORDS.md#debug-events). Emitting them never changes the search.
#pragma once

#include <functional>

#include "pkc/value.hpp"

namespace pkc {

// Takes one event's kind and its own fields; the search adds where it happened. Empty emits nothing, and an emit
// site builds its fields only when the sink is set.
using DebugSink = std::function<void(const char* kind, Object fields)>;

}  // namespace pkc
