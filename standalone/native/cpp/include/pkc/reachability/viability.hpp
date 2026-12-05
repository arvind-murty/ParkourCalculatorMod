// Dead airborne prefixes.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The viability verdict of the program's airborne prefix for `required_contacts` by `terminal_tick` over the scene's
// top faces; nullopt or empty types mean normal, stepping and ceiling.
Value prefix_viability(const SceneGeometry& geometry, const Value& scene, const Program& program,
                       const std::vector<std::string>& required_contacts,
                       std::int64_t terminal_tick, const std::optional<std::vector<std::string>>& enabled_types);

}  // namespace pkc
