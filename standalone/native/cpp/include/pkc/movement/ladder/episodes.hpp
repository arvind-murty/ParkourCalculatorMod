// movement/ladder/episodes.py on JSON values: one program composed from ladder episodes.
#pragma once

#include <cstdint>

#include "pkc/value.hpp"

namespace pkc {

struct EpisodeOptions {  // compose_ladder_episodes' keyword arguments
    std::int64_t max_inputs = 200;
    Value sneak;  // null: None
    Array contacts;
    Value initial_velocity;  // null: REST_CARRY
    bool initial_ground = true, jump_at_start = true;
};

// compose_ladder_episodes(source_top, target_top, episodes, ...): the program dict, or null when it does not hold;
// std::invalid_argument with the Python's messages.
Value compose_ladder_episodes(const Value& source_top, const Value& target_top, const Value& episodes,
                              const EpisodeOptions& options);

}  // namespace pkc
