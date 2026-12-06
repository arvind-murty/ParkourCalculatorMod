// Ladder ceiling ownership: a ceiling hit during a climb that goes on climbing belongs to the climb.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/movement/contact_combinations.hpp"
#include "pkc/program.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

// The contacts and units with each ceiling contact a climbing unit owns marked as its ladder ceiling and added to its
// effects (a climb's own ceiling effect at that tick is replaced); a ladder ceiling without a climbing owner, or one
// not followed by a climb, throws std::invalid_argument.
std::pair<std::vector<ContactEvent>, std::vector<MovementUnit>> own_ceiling_contacts(
    std::vector<ContactEvent> contacts, std::vector<MovementUnit> units);
// The ceiling sequences `option` (one of `solids`' ceiling options) predicts along a trace of `ticks` inputs over
// [start, end): the whole sequence, then each of its prefixes; with a ladder schedule's units, a ceiling a climb owns
// without climbing on is skipped.
std::vector<std::vector<ContactEvent>> predict_ceiling_sequences(const std::vector<Box>& solids, std::int64_t ticks,
                                                                  const Trace& trace, const std::vector<bool>& ladder,
                                                                  const std::vector<MovementUnit>& phases,
                                                                  const Face& option, std::int64_t start,
                                                                  std::optional<std::int64_t> end);
// The schedule with its ceiling contacts owned (and its ladder ceiling events listed); unchanged without a ceiling.
LadderSchedule own_schedule_ceilings(LadderSchedule schedule, const std::optional<std::string>& region_id);

}  // namespace pkc
