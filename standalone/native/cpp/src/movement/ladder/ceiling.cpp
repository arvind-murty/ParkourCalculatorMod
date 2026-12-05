#include "pkc/movement/ladder/ceiling.hpp"

#include <algorithm>

#include "../../schema.hpp"
#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/units.hpp"

namespace pkc {
namespace {

std::optional<std::size_t> unit_at(const std::vector<MovementUnit>& units, std::int64_t tick) {
    for (std::size_t i = 0; i < units.size(); ++i)
        if (units[i].start <= tick && tick < units[i].end) return i;
    return std::nullopt;
}

template <class T>
const T& required(const std::optional<T>& field, const char* name) {
    if (!field) fail(std::string("A ladder ceiling contact needs its ") + name);
    return *field;
}

bool is_ceiling(const ContactEvent& contact) {
    return contact.axis == Axis::y && contact.role == ContactRole::ceiling;
}

}  // namespace

std::pair<std::vector<ContactEvent>, std::vector<MovementUnit>> own_ceiling_contacts(
    std::vector<ContactEvent> contacts, std::vector<MovementUnit> units) {
    for (MovementUnit& unit : units) {
        if (!unit.effects) continue;
        auto& effects = *unit.effects;
        effects.erase(std::remove_if(effects.begin(), effects.end(),
                                     [](const MovementUnit& e) { return e.type == MovementType::ladder_ceiling; }),
                      effects.end());
        if (effects.empty()) unit.effects.reset();
    }
    for (ContactEvent& contact : contacts) {
        if (!is_ceiling(contact)) continue;
        const std::int64_t tick = contact.offset;
        const std::optional<std::size_t> owner = unit_at(units, tick), following = unit_at(units, tick + 1);
        if (!owner || units[*owner].type != MovementType::ladder_climb) {
            if (contact.effect == ContactEffect::ladder_ceiling) fail("Ladder ceiling requires a climbing owner");
            continue;
        }
        if (!following || units[*following].type != MovementType::ladder_climb)
            fail("Ladder ceiling must be followed by ladder_climb");
        MovementUnit& unit = units[*owner];
        if (unit.effects)
            unit.effects->erase(std::remove_if(unit.effects->begin(), unit.effects->end(),
                                               [&](const MovementUnit& e) {
                                                   return e.type == MovementType::ceiling && e.start == tick;
                                               }),
                                unit.effects->end());
        contact.effect = ContactEffect::ladder_ceiling;
        contact.owner_type = MovementType::ladder_climb;
        contact.successor_type = MovementType::ladder_climb;
        const std::optional<std::string> region = unit.region ? *unit.region : std::nullopt;
        contact.owner_region = region;
        MovementUnit effect;
        effect.type = MovementType::ladder_ceiling;
        effect.movement_case = MovementCase::ceiling_hit;
        effect.start = tick;
        effect.end = tick + 1;
        effect.successor_type = MovementType::ladder_climb;
        effect.anchors = Anchors{{"hit", tick + 1}, {"nextClimb", tick + 1}};
        effect.plane = required(contact.plane, "plane");
        effect.boxes = required(contact.boxes, "boxes");
        effect.surface = contact.surface.value_or(std::optional<std::string>{});
        effect.regions = required(contact.regions, "regions");
        if (region) effect.region = std::optional<std::string>{region};
        if (!unit.effects) unit.effects.emplace();
        unit.effects->push_back(std::move(effect));
    }
    return {std::move(contacts), std::move(units)};
}

LadderSchedule own_schedule_ceilings(LadderSchedule schedule, const std::optional<std::string>& region_id) {
    if (std::none_of(schedule.contact_events.begin(), schedule.contact_events.end(), is_ceiling)) return schedule;
    const std::vector<MovementUnit> phases = ladder_units(schedule, region_id);
    schedule.contact_events = own_ceiling_contacts(schedule.contact_events, phases).first;
    std::vector<ContactEvent> owned;
    for (const ContactEvent& e : schedule.contact_events)
        if (e.effect == ContactEffect::ladder_ceiling) owned.push_back(e);
    schedule.ladder_ceiling_events = std::move(owned);
    for (std::optional<std::vector<MovementUnit>>* units : {&schedule.generated_units, &schedule.movement_units})
        if (*units) **units = own_ceiling_contacts(schedule.contact_events, **units).second;
    return schedule;
}

std::vector<std::vector<ContactEvent>> predict_ceiling_sequences(std::int64_t ticks, const Trace& trace,
                                                                  const std::vector<bool>& ladder,
                                                                  const std::vector<MovementUnit>& phases,
                                                                  const FaceOption& option, std::int64_t start,
                                                                  std::optional<std::int64_t> end) {
    const std::int64_t last = end.value_or(ticks);
    std::vector<ContactEvent> selected;
    for (const ContactEvent& contact : ceiling_sequence(ticks, trace, ladder, option, start)) {
        const std::int64_t tick = contact.offset;
        if (tick >= last) continue;
        const std::optional<std::size_t> owner = unit_at(phases, tick), following = unit_at(phases, tick + 1);
        if (owner && phases[*owner].type == MovementType::ladder_climb &&
            (!following || phases[*following].type != MovementType::ladder_climb))
            continue;
        selected.push_back(contact);
    }
    if (selected.empty()) return {};
    std::vector<std::vector<ContactEvent>> result{selected};
    for (std::size_t length = 1; length < selected.size(); ++length)
        result.emplace_back(selected.begin(), selected.begin() + static_cast<std::ptrdiff_t>(length));
    return result;
}

}  // namespace pkc
