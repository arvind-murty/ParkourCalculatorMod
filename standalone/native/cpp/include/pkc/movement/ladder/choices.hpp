// movement/ladder/contacts.py (climb_contacts, with_contacts) and movement/ladder/generation.py
// (ladder_choices, ladder_event_choice) on JSON values.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>

#include "pkc/movement/contacts.hpp"
#include "pkc/value.hpp"

namespace pkc {

// climb_contacts(schedule, wall); std::invalid_argument('Climb hit has no finite face').
Array climb_contacts(const Object& schedule, const Object& wall);
// with_contacts(schedule, extra, column, wall, target_top, max_inputs=...): null when the contacts do not compose.
Value with_contacts(const Value& schedule, const Array& extra, const Object& column, const Object& wall,
                    const Value& target_top, std::int64_t max_inputs);
// ladder_event_choice(event, start=start): the movement choice dict, or null for an invalid trace.
Value ladder_event_choice(const Value& event, std::int64_t start = 0);

// A ladder generator context's pool cache (context['ladderPools']): one schedule pool per region, wall, inside and
// jump.
struct LadderPools {
    std::map<std::string, Value> by_key;
};

struct LadderContext {
    Value scene, program, state;  // `program` or `state` (scalar), the other null
    std::optional<std::int64_t> max_inputs, max_entry_inputs;
    Object ladder_request;
    std::function<bool(const Value& region)> region_allowed;
    std::function<void()> check_budget;
    ContactStops stops;  // deadline, cancel event and box_allowed
};

// ladder_choices(context, kind): the choices, filling `pools` and appending to `records` as the Python fills
// context['ladderPools'] and context['generationRecords'].
Array ladder_choices(const LadderContext& context, const std::string& kind, LadderPools& pools, Array& records);

}  // namespace pkc
