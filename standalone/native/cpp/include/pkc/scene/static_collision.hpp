// Finite-scene collision replay.
#pragma once

#include <optional>
#include <stdexcept>

#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

// Thrown when a replay runs past its budget.
struct Timeout : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// The answer to one `sceneCheck` message on the scene's face table; `seconds` is the budget left when the call starts.
// Invalid requests throw std::invalid_argument.
Value check_scene(const SceneGeometry& geometry, const Value& request, std::optional<double> seconds);

}  // namespace pkc
