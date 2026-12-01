// Ladder ceiling ownership: own ceiling contacts, schedule ceilings and predicted ceiling sequences.
#include "pkc/movement/ladder/ceiling.hpp"

#include "../../codec.hpp"
#include "../../program_records.hpp"
#include "../../schema.hpp"
#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/units.hpp"

namespace pkc {
namespace {

bool is_text(const Value& value, const char* expected) {  // value == expected
    return std::holds_alternative<std::string>(value.data) && as_text(value) == expected;
}

std::optional<std::size_t> unit_at(const std::vector<Object>& units, std::int64_t tick) {  // _unit_at
    for (std::size_t i = 0; i < units.size(); ++i)
        if (as_int(at(units[i], "start")) <= tick && tick < as_int(at(units[i], "end"))) return i;
    return std::nullopt;
}

}  // namespace

std::pair<Array, Array> own_ceiling_contacts(const Array& contacts_value, const Array& units_value) {
    std::vector<Object> units;
    for (const auto& u : units_value) {
        Object unit = fields(u);
        if (const Value* effects = get(unit, "effects")) {
            Array kept;
            for (const auto& e : items(*effects))
                if (!json_equal(at(fields(e), "type"), text("ladder_ceiling"))) kept.push_back(e);
            if (kept.empty()) {
                erase(unit, "effects");
            } else {
                put(unit, "effects", array(std::move(kept)));
            }
        }
        units.push_back(std::move(unit));
    }
    Array contacts;
    for (const auto& c_value : contacts_value) {
        Object contact = fields(c_value);
        if (!json_equal(at(contact, "axis"), text("Y")) || !json_equal(get_or_null(contact, "role"), text("ceiling"))) {
            contacts.push_back(object(std::move(contact)));
            continue;
        }
        const std::int64_t tick = as_int(at(contact, "offset"));
        const auto owner = unit_at(units, tick);
        const auto following = unit_at(units, tick + 1);
        if (!owner || !json_equal(at(units[*owner], "type"), text("ladder_climb"))) {
            if (json_equal(get_or_null(contact, "effect"), text("ladder_ceiling"))) fail("Ladder ceiling requires a climbing owner");
            contacts.push_back(object(std::move(contact)));
            continue;
        }
        if (!following || !json_equal(at(units[*following], "type"), text("ladder_climb")))
            fail("Ladder ceiling must be followed by ladder_climb");
        Object& unit = units[*owner];
        if (const Value* effects = get(unit, "effects")) {
            Array kept;
            for (const auto& e : items(*effects)) {
                const Object& effect = fields(e);
                if (!json_equal(at(effect, "type"), text("ceiling")) || as_int(at(effect, "start")) != tick) kept.push_back(e);
            }
            put(unit, "effects", array(std::move(kept)));
        }
        put(contact, "effect", text("ladder_ceiling"));
        put(contact, "ownerType", text("ladder_climb"));
        put(contact, "successorType", text("ladder_climb"));
        const Value& region = get_or_null(unit, "region");
        if (!is_null(region)) {
            put(contact, "ownerRegion", region);
        } else {
            erase(contact, "ownerRegion");
        }
        Object effect{{"type", text("ladder_ceiling")},
                      {"case", text("ceiling_hit")},
                      {"start", integer_value(tick)},
                      {"end", integer_value(tick + 1)},
                      {"successorType", text("ladder_climb")},
                      {"anchors", object({{"hit", integer_value(tick + 1)}, {"nextClimb", integer_value(tick + 1)}})},
                      {"plane", at(contact, "plane")},
                      {"boxes", at(contact, "boxes")},
                      {"surface", get_or_null(contact, "surface")},
                      {"regions", at(contact, "regions")}};
        if (!is_null(region)) effect.emplace_back("region", region);
        const Value existing = get(unit, "effects") ? at(unit, "effects") : array({});
        Array effects = items(existing);
        effects.push_back(object(std::move(effect)));
        put(unit, "effects", array(std::move(effects)));
        contacts.push_back(object(std::move(contact)));
    }
    Array out_units;
    for (auto& u : units) out_units.push_back(object(std::move(u)));
    return {std::move(contacts), std::move(out_units)};
}

Value own_schedule_ceilings(const Value& schedule, const Value& region_id) {
    const Object& original = fields(schedule);
    bool ceilings = false;
    if (const Value* events = get(original, "contactEvents"))
        for (const Value& e : items(*events)) {
            const Object& event = fields(e);
            ceilings = ceilings || (as_text(at(event, "axis")) == "Y" && is_text(get_or_null(event, "role"), "ceiling"));
        }
    if (!ceilings) return schedule;
    Object result = original;
    const std::optional<std::string> region = is_null(region_id) ? std::nullopt : std::optional(as_text(region_id));
    const Array phases = items(codec::encode(ladder_units(result, region)));
    const Array contacts = own_ceiling_contacts(items(at(result, "contactEvents")), phases).first;
    put(result, "contactEvents", array(contacts));
    Array owned;
    for (const Value& e : contacts) {
        if (is_text(get_or_null(fields(e), "effect"), "ladder_ceiling")) owned.push_back(e);
    }
    put(result, "ladderCeilingEvents", array(owned));
    for (const char* key : {"generatedUnits", "movementUnits"})
        if (const Value* units = get(result, key)) {
            Array owned_units = own_ceiling_contacts(contacts, items(*units)).second;
            put(result, key, array(std::move(owned_units)));
        }
    return object(std::move(result));
}

Array predict_ceiling_sequences(const Object& schedule, const FaceOption& option, std::int64_t start,
                                std::optional<std::int64_t> end) {
    const Array sequence = ceiling_sequence(schedule, option, start);
    const std::int64_t last = end ? *end : as_int(at(schedule, "ticks"));
    std::vector<Object> phases;
    if (get(schedule, "entryState"))
        for (const MovementUnit& unit : ladder_units(schedule, std::nullopt))
            phases.push_back(fields(codec::encode(unit)));
    Array selected;
    for (const Value& contact : sequence) {
        const std::int64_t tick = as_int(at(fields(contact), "offset"));
        if (tick >= last) continue;
        const std::optional<std::size_t> owner = unit_at(phases, tick), following = unit_at(phases, tick + 1);
        if (owner && is_text(at(phases[*owner], "type"), "ladder_climb") &&
            (!following || !is_text(at(phases[*following], "type"), "ladder_climb")))
            continue;
        selected.push_back(contact);
    }
    if (selected.empty()) return {};
    Array result{array(selected)};
    for (std::size_t length = 1; length < selected.size(); ++length)
        result.push_back(array(Array(selected.begin(), selected.begin() + static_cast<std::ptrdiff_t>(length))));
    return result;
}

}  // namespace pkc
