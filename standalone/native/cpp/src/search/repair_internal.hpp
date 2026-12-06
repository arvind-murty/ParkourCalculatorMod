// File-local parts of repair.cpp that the C++ tests reach.
#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "pkc/constraints/contacts.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct RepairContext;
bool compatible_repair_context(const RepairContext& previous, const RepairContext& current);

// The contact conflicts of the candidate against the plan's checks.
// A checked floor the candidate's position lands inside at plan state `state`.
struct ContactConflict {
    ContactCheck check;
    std::int64_t state = 0;
    std::array<double, 2> position{};
};
std::vector<ContactConflict> contact_conflicts(const std::vector<ContactCheck>& checks, const Plan& plan,
                                               const Candidate& candidate);
// The timeline of the passages' gates over the events.
std::vector<GateEvent> gate_timeline(const std::vector<Passage>& passages, const std::vector<PlanEvent>& events);

}  // namespace pkc
