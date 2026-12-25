// Movement units (program.hpp MovementUnit): a program's input timeline split into movement types.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct UnitMasks {  // compile_units' result
    std::vector<bool> ladder_ticks, hit, sneak;
};

// The parts of a profile its unit program reads: the duration, case and contact events, a ceiling event's input (a
// ceiling hit there when no contact event names one), and the jump, ground and sneak flags (none: no sneaking).
struct ProfileTimeline {
    std::int64_t duration = 0;
    std::vector<CaseEvent> case_events;
    std::vector<ContactEvent> contact_events;
    std::optional<std::int64_t> ceiling_event;
    std::vector<bool> jump, grounded;
    std::optional<std::vector<bool>> sneak;
};

bool is_ladder_type(MovementType type);  // effects are not standalone movement types
MovementUnit movement_unit(MovementType kind, std::int64_t start, std::int64_t end);
// A program without ladders: one normal unit.
std::vector<MovementUnit> movement_program(std::int64_t ticks);
// A program's units around its ladder events.
std::vector<MovementUnit> movement_program(std::int64_t ticks, const std::vector<LadderEvent>& events);
// The units of a ladder schedule, in `region` when given.
std::vector<MovementUnit> ladder_units(const LadderSchedule& schedule, const std::optional<std::string>& region);
// Whether a ladder exit of `kind` (side, top or bottom) at height y leaves the region's heights [min_y, max_y).
bool exit_matches(LadderExitKind kind, double y, double min_y, double max_y);
UnitMasks compile_units(std::int64_t ticks, const std::vector<MovementUnit>& units);
// Fails unless the units of a move without ladders partition its ticks and list its profile's inputs.
void validate_units(const Profile& move);
MovementUnit shifted_unit(MovementUnit unit, std::int64_t offset);
std::vector<MovementUnit> profile_program(const ProfileTimeline& profile);
// The units with their non-ladder spans replaced by the templates over them.
std::vector<MovementUnit> overlay_program(const std::vector<MovementUnit>& units,
                                          const std::vector<MovementUnit>& templates);

}  // namespace pkc
