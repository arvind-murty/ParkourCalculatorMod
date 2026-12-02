// The declared movement domain settings.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "pkc/scene/scene.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The movement generators' names, in registration order.
inline const std::vector<MovementType> kMovementTypes = {
    MovementType::ceiling, MovementType::stepping, MovementType::normal,
    MovementType::ladder_climb, MovementType::ladder_fall};

// The movement domain a search's identity hashes: the input and interaction limits and the chosen generators.
struct MovementDomain {
    std::int64_t max_inputs = 200, max_interactions = 200, max_entry_inputs = 14;
    std::vector<MovementType> types;
};

// The movement domain and the generation budget, which a resumed search may change without changing its identity.
struct MovementSettings {
    MovementDomain domain;
    std::int64_t max_prefixes = 256, max_queued_prefixes = 512, max_choices_per_type = 64, expansions_per_proposal = 8;
};

// The scene's movement settings, `registered` naming the known generators and the default types; invalid settings
// throw std::invalid_argument.
MovementSettings movement_settings(const Scene& scene, const std::vector<MovementType>& registered = kMovementTypes);
// The declared movement search that sets every one of `settings`.
MovementSearch movement_search(const MovementSettings& settings);

}  // namespace pkc
