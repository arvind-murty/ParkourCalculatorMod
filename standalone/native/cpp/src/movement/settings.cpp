// The declared movement domain settings.
#include "pkc/movement/settings.hpp"

#include <algorithm>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "../schema.hpp"
#include "pkc/program.hpp"

namespace pkc {

MovementSettings movement_settings(const Scene& scene, const std::vector<MovementType>& registered) {
    MovementSettings s;
    s.domain.types = registered;
    const MovementSearch declared = scene.movement_search.value_or(MovementSearch{});
    const std::vector<std::tuple<const char*, const std::optional<std::int64_t>*, std::int64_t*>> limits = {
        {"maxInputs", &declared.max_inputs, &s.domain.max_inputs},
        {"maxPrefixes", &declared.max_prefixes, &s.max_prefixes},
        {"maxQueuedPrefixes", &declared.max_queued_prefixes, &s.max_queued_prefixes},
        {"maxChoicesPerType", &declared.max_choices_per_type, &s.max_choices_per_type},
        {"maxInteractions", &declared.max_interactions, &s.domain.max_interactions},
        {"maxEntryInputs", &declared.max_entry_inputs, &s.domain.max_entry_inputs},
        {"expansionsPerProposal", &declared.expansions_per_proposal, &s.expansions_per_proposal}};
    for (const auto& [key, value, out] : limits)
        if (*value) {
            const std::string name = key;
            const std::int64_t lower = name == "maxEntryInputs" ? 0 : 1;
            const std::int64_t upper = name == "maxInputs" ? kMaxInputs : name == "maxInteractions" ? 200 : 200000;
            if (**value < lower || **value > upper) fail(name + " is out of range");
            *out = **value;
        }
    if (declared.types) {
        bool valid = true;
        std::set<MovementType> seen;
        s.domain.types.clear();
        for (MovementType name : *declared.types) {
            valid = valid && seen.insert(name).second &&
                    std::find(registered.begin(), registered.end(), name) != registered.end();
            if (valid) s.domain.types.push_back(name);
        }
        if (!valid) fail("Select registered movement types");
    }
    if (s.domain.types.empty()) fail("Select registered movement types");
    return s;
}

MovementSearch movement_search(const MovementSettings& settings) {
    const MovementDomain& d = settings.domain;
    return {d.max_inputs,       settings.max_prefixes,     settings.max_queued_prefixes, settings.max_choices_per_type,
            d.max_interactions, d.max_entry_inputs,         settings.expansions_per_proposal, d.types};
}

}  // namespace pkc
