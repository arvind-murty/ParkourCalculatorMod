// The declared movement domain settings.
#include "pkc/movement/settings.hpp"

#include <algorithm>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "../schema.hpp"

namespace pkc {

MovementSettings movement_settings(const Scene& scene, const std::vector<MovementType>& registered) {
    MovementSettings s;
    s.types = registered;
    const MovementSearch declared = scene.movement_search.value_or(MovementSearch{});
    if (declared.max_entry_inputs)
        s.max_entry_inputs = check_range(*declared.max_entry_inputs, "maxEntryInputs", 0, 200000);
    if (declared.types) {
        bool valid = true;
        std::set<MovementType> seen;
        s.types.clear();
        for (MovementType name : *declared.types) {
            valid = valid && seen.insert(name).second &&
                    std::find(registered.begin(), registered.end(), name) != registered.end();
            if (valid) s.types.push_back(name);
        }
        if (!valid) fail("Select registered movement types");
    }
    if (s.types.empty()) fail("Select registered movement types");
    return s;
}

MovementSearch movement_search(const MovementSettings& settings) {
    return {settings.max_entry_inputs, settings.types};
}

}  // namespace pkc
