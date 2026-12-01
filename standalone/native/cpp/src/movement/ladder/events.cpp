// Route movement units, refusing route ladder events.
#include "pkc/movement/ladder/events.hpp"

#include <optional>
#include <utility>

#include "../../codec.hpp"
#include "../../program_records.hpp"
#include "../../schema.hpp"
#include "pkc/movement/vertical_profiles.hpp"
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
        const Value* templates_value = get(profile, "generatedUnits");
        if (!templates_value) templates_value = get(profile, "movementUnits");
        std::optional<std::vector<MovementUnit>> templates;
        if (templates_value)
            templates = codec::from_value<std::vector<MovementUnit>>(*templates_value, "movementUnits");
        if (!templates && (is_truthy(get_or_null(profile, "caseEvents")) || is_truthy(get_or_null(profile, "contactEvents"))))
            templates = profile_program(profile_timeline(profile));
        std::vector<MovementUnit> units;
        if (json_equal(get_or_null(profile, "composition"), text("movement_program"))) {
            if (!templates) fail("A movement_program profile without units or events");
            units = *templates;
        } else {
            units = movement_program(ticks);
            if (templates) {
                compile_units(ticks, *templates);
                std::vector<MovementUnit> kept;
                for (const MovementUnit& u : *templates)
                    if (u.type.rfind("ladder_", 0) != 0) kept.push_back(u);
                units = overlay_program(units, kept);
            }
        }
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
