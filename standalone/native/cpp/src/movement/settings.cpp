// The declared movement domain settings.
#include "pkc/movement/settings.hpp"

#include <algorithm>
#include <set>

#include "../schema.hpp"

namespace pkc {

MovementSettings movement_settings(const Scene& scene, const std::vector<std::string>& registered) {
    MovementSettings s;
    s.domain.types = registered;
    const std::vector<std::pair<const char*, std::int64_t*>> limits = {
        {"maxInputs", &s.domain.max_inputs},           {"maxPrefixes", &s.max_prefixes},
        {"maxQueuedPrefixes", &s.max_queued_prefixes}, {"maxChoicesPerType", &s.max_choices_per_type},
        {"maxInteractions", &s.domain.max_interactions}, {"maxEntryInputs", &s.domain.max_entry_inputs},
        {"expansionsPerProposal", &s.expansions_per_proposal}};
    const Object declared = scene.movement_search ? fields(*scene.movement_search) : Object{};
    for (const auto& [key, value] : declared)
        if (key != "types" &&
            std::none_of(limits.begin(), limits.end(), [&](const auto& limit) { return key == limit.first; }))
            fail("Unsupported movement search settings");
    for (const auto& [key, out] : limits)
        if (const Value* value = get(declared, key)) {
            const std::string name = key;
            *out = integer(*value, name, name == "maxEntryInputs" ? 0 : 1,
                           name == "maxInputs" || name == "maxInteractions" ? 200 : 200000);
        }
    if (const Value* chosen = get(declared, "types")) {
        bool valid = is_list(*chosen);
        std::set<std::string> seen;
        s.domain.types.clear();
        if (valid)
            for (const auto& kind : items(*chosen)) {
                const auto* name = std::get_if<std::string>(&kind.data);
                valid = valid && name && seen.insert(*name).second &&
                        std::find(registered.begin(), registered.end(), *name) != registered.end();
                if (valid) s.domain.types.push_back(*name);
            }
        if (!valid) fail("Select registered movement types");
    }
    if (s.domain.types.empty()) fail("Select registered movement types");
    return s;
}

}  // namespace pkc
