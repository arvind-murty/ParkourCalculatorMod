// Route movement units, refusing route ladder events.
#include "pkc/movement/ladder/events.hpp"

#include <optional>
#include <utility>

#include "../../codec.hpp"
#include "../../program_records.hpp"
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
    const Array& airtimes = items(at(route, "airtimes"));
    const Value* profiles_value = get(route, "verticalProfiles");
    const Array profiles = profiles_value ? items(*profiles_value) : Array{};
    Array all_units;
    for (std::size_t leg = 0; leg < airtimes.size(); ++leg) {
        const std::int64_t ticks = as_int(airtimes[leg]);
        const Object empty;
        const Object& profile = leg < profiles.size() ? fields(profiles[leg]) : empty;
        // A leg's profile carries its program's units; a leg without one is the default movement program.
        const std::vector<MovementUnit> units =
            leg < profiles.size()
                ? codec::from_value<std::vector<MovementUnit>>(at(profile, "generatedUnits"), "generatedUnits")
                : movement_program(ticks);
        UnitMasks compiled = compile_units(ticks, units);
        for (const MovementUnit& unit : units) {
            for (const auto& [listed, mask] :
                 {std::pair{&unit.jump_inputs, "jump"}, std::pair{&unit.grounded_inputs, "grounded"},
                  std::pair{&unit.sneak_inputs, "sneak"}}) {
                const Value* flags = get(profile, mask);
                if (!*listed || !flags) continue;
                std::vector<std::int64_t> expected;
                for (std::int64_t t = unit.start; t < unit.end; ++t)
                    if (is_truthy(items(*flags).at(t))) expected.push_back(t);
                if (**listed != expected) fail("Movement unit controls disagree with scalar profile");
            }
        }
        for (std::int64_t t = 0; t <= ticks; ++t)
            if (compiled.ladder_ticks.at(t)) fail("Movement units disagree with ladder occupancy");
        all_units.push_back(codec::encode(units));
    }
    put(route, "movementUnits", array(std::move(all_units)));
}

}  // namespace pkc
