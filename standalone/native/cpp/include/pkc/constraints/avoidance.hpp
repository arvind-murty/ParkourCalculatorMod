// Obstacle passage helpers and the refusal of routes with passages.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/spatial/passage.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The blockage counts and the passage kind of a face chain.
BlockageCounts blockage_counts(const std::vector<EncounterSide>& chain);
PassageKind passage_kind(const std::vector<EncounterSide>& chain);

// No clearance against a face a contact event hits there, else the solver
// margin.
double face_clearance(const Route& route, std::int64_t leg, std::int64_t offset, const SideBound& face);
// State coordinates of an ordinary Y/X/Z collision sweep.
std::vector<std::int64_t> phase_states(std::int64_t tick, MovementPhase phase, Axis axis);
// Drops the legacy passageCaps and refuses authored route passages.
void validate_passages(Object& route);

}  // namespace pkc
