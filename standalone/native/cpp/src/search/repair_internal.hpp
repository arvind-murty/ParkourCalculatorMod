// File-local parts of repair.cpp that the C++ tests reach.
#pragma once

#include <vector>

#include "pkc/scene/route.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct RepairContext;
bool compatible_repair_context(const RepairContext& previous, const RepairContext& current);

// The timeline of the passages' gates.
std::vector<GateEvent> gate_timeline(const std::vector<Passage>& passages);

}  // namespace pkc
