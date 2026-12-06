// Ladder ceiling ownership, on JSON values.
#pragma once

#include <cstdint>
#include <optional>
#include <utility>

#include "pkc/movement/contact_combinations.hpp"
#include "pkc/value.hpp"

namespace pkc {

// own_ceiling_contacts(contacts, units) -> (contacts, units).
std::pair<Array, Array> own_ceiling_contacts(const Array& contacts, const Array& units);
// predict_ceiling_sequences(schedule, option, start=start, end=end), `option` one of `solids`' ceiling options.
Array predict_ceiling_sequences(const Array& solids, const Object& schedule, const Face& option, std::int64_t start,
                                std::optional<std::int64_t> end);
// own_schedule_ceilings(schedule, region_id): the schedule itself when it has no ceiling contact.
Value own_schedule_ceilings(const Value& schedule, const Value& region_id);

}  // namespace pkc
