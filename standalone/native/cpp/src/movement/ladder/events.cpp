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

std::vector<std::vector<MovementUnit>> route_movement_units(const Route& route) {
    const std::vector<LegProfile> no_profiles;
    const std::vector<LegProfile>& profiles = route.vertical_profiles ? *route.vertical_profiles : no_profiles;
    std::vector<std::vector<MovementUnit>> all_units;
    for (std::size_t leg = 0; leg < route.airtimes.size(); ++leg) {
        const std::int64_t ticks = route.airtimes[leg];
        const Profile* profile = leg < profiles.size() ? &profiles[leg].profile : nullptr;
        std::vector<MovementUnit> units = profile ? profile->generated_units : movement_program(ticks);
        const UnitMasks compiled = compile_units(ticks, units);
        if (profile)
            for (const MovementUnit& unit : units)
                for (const auto& [listed, flags] : {std::pair{&unit.jump_inputs, &profile->jump},
                                                    std::pair{&unit.grounded_inputs, &profile->grounded},
                                                    std::pair{&unit.sneak_inputs, &profile->sneak}}) {
                    if (!*listed) continue;
                    std::vector<std::int64_t> expected;
                    for (std::int64_t t = unit.start; t < unit.end; ++t)
                        if (flags->at(static_cast<std::size_t>(t))) expected.push_back(t);
                    if (**listed != expected) fail("Movement unit controls disagree with scalar profile");
                }
        for (std::int64_t t = 0; t <= ticks; ++t)
            if (compiled.ladder_ticks.at(static_cast<std::size_t>(t)))
                fail("Movement units disagree with ladder occupancy");
        all_units.push_back(std::move(units));
    }
    return all_units;
}

}  // namespace pkc
