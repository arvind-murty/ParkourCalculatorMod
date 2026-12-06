// Route movement units, refusing route ladder events.
#include "pkc/movement/ladder/events.hpp"

#include <optional>
#include <utility>

#include "../../schema.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/program.hpp"

namespace pkc {

void validate_ladder_events(Object& route) {
    const Value entries_value = get_or_insert(route, "ladderEvents", array({}));
    if (!is_list(entries_value)) fail("ladderEvents must be a list");
    if (!items(entries_value).empty())
        throw Unsupported("a route with ladder events is not supported (deprecated; see "
                          "docs/design/ROUTE_EVENT_EVALUATION.md)");
}

std::vector<MovementUnit> route_movement_units(const Route& route) {
    const Profile& profile = route.profile.profile;
    const std::int64_t ticks = profile.duration;
    std::vector<MovementUnit> units = profile.generated_units;
    const UnitMasks compiled = compile_units(ticks, units);
    for (const MovementUnit& unit : units)
        for (const auto& [listed, flags] : {std::pair{&unit.jump_inputs, &profile.jump},
                                            std::pair{&unit.grounded_inputs, &profile.grounded},
                                            std::pair{&unit.sneak_inputs, &profile.sneak}}) {
            if (!*listed) continue;
            std::vector<std::int64_t> expected;
            for (std::int64_t t = unit.start; t < unit.end; ++t)
                if (flags->at(static_cast<std::size_t>(t))) expected.push_back(t);
            if (**listed != expected) fail("Movement unit controls disagree with scalar profile");
        }
    for (std::int64_t t = 0; t <= ticks; ++t)
        if (compiled.ladder_ticks.at(static_cast<std::size_t>(t))) fail("Movement units disagree with ladder occupancy");
    return units;
}

}  // namespace pkc
