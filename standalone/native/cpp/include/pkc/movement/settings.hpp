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

// The movement domain a search's identity hashes: the input limits and the chosen generators.
struct MovementDomain {
    std::int64_t max_inputs = 200, max_entry_inputs = 14;
    std::vector<MovementType> types;
};

struct MovementSettings {
    MovementDomain domain;
};

// The scene's movement settings, `registered` naming the known generators and the default types; invalid settings
// throw std::invalid_argument.
MovementSettings movement_settings(const Scene& scene, const std::vector<MovementType>& registered = kMovementTypes);
// The declared movement search that sets every one of `settings`.
MovementSearch movement_search(const MovementSettings& settings);

}  // namespace pkc
