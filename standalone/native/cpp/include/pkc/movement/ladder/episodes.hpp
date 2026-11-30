// One program composed from ladder episodes, on JSON values.
#pragma once

#include <cstdint>

#include "pkc/value.hpp"

namespace pkc {

struct EpisodeOptions {
    std::int64_t max_inputs = 200;
    Value sneak;  // may be null
    Array contacts;
    Value initial_velocity;  // null: REST_CARRY
    bool initial_ground = true, jump_at_start = true;
};

// The program composed from `episodes` between the two tops, or null when it does not hold; malformed episodes throw
// std::invalid_argument.
Value compose_ladder_episodes(const Value& source_top, const Value& target_top, const Value& episodes,
                              const EpisodeOptions& options);

}  // namespace pkc
