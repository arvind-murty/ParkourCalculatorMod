// Dead airborne prefixes.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/envelopes.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

// A floor a descending prefix cannot touch first: its top face and plane, the inputs checked, the feet's highest
// height and the first input's verdict (null without inputs).
struct FloorExclusion {
    std::string face;
    double top{};
    std::int64_t checked_inputs = 0;
    double max_feet_y{};
    std::optional<ReachVerdict> first_exclusion;
};

enum class ViabilityReason {
    descending_without_any_first_floor_contact,
    grounded_or_rising_continuation,
    mandatory_contacts_after_horizon,
    no_outstanding_contact_requirement,
    possible_first_floor_contact,
    unknown_scalar_continuation,
    unsupported_first_event_scope
};

// Whether an airborne prefix is dead: it cannot meet its outstanding contacts by the horizon, or descends with no
// first floor contact (the floors it was checked against and why that leaves no move). A live verdict names why it
// was kept (and a possible first floor contact's face and input).
struct Viability {
    bool dead = false;
    ViabilityReason reason = ViabilityReason::no_outstanding_contact_requirement;
    std::optional<std::vector<std::string>> remaining;
    std::optional<std::string> face;
    std::optional<std::int64_t> input, through;
    std::optional<std::vector<MovementType>> enabled_types;
    std::optional<std::vector<FloorExclusion>> floor_exclusions;
    std::optional<std::string> justification;
};

// The viability verdict of the program's airborne prefix for `required_contacts` by `terminal_tick` over the scene's
// top faces; nullopt or empty types mean normal, stepping and ceiling.
Viability prefix_viability(const SceneGeometry& geometry, const Scene& scene, const Program& program,
                           const std::vector<std::string>& required_contacts,
                           std::int64_t terminal_tick, const std::optional<std::vector<MovementType>>& enabled_types);

}  // namespace pkc
