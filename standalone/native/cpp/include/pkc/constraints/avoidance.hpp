// Obstacle passage helpers and the refusal of routes with passages.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

// face_clearance(route, leg, offset, face): no clearance against a face a contact event hits there, else the solver
// margin.
Num face_clearance(const Route& route, std::int64_t leg, std::int64_t offset, const SideBound& face);
// phase_states(tick, phase, axis): state coordinates of an ordinary Y/X/Z collision sweep.
std::vector<std::int64_t> phase_states(std::int64_t tick, const std::string& phase, const std::string& axis);
// blockage_counts(chain) and passage_kind(chain) over a passage's faces.
Value blockage_counts(const Array& chain);
std::string passage_kind(const Array& chain);
// validate_passages(route): drops the legacy passageCaps and refuses authored route passages.
void validate_passages(Object& route);

}  // namespace pkc
