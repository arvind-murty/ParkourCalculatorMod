// Ladder ceiling ownership: movement/ladder/ceiling.py, on JSON values.
#pragma once

#include <utility>

#include "pkc/value.hpp"

namespace pkc {

// own_ceiling_contacts(contacts, units) -> (contacts, units).
std::pair<Array, Array> own_ceiling_contacts(const Array& contacts, const Array& units);
// own_schedule_ceilings(schedule, region_id): the schedule itself when it has no ceiling contact.
Value own_schedule_ceilings(const Value& schedule, const Value& region_id);

}  // namespace pkc
