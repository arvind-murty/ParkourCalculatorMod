// Dead airborne prefixes.
#include "pkc/reachability/viability.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

#include "../schema.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/movement/normal.hpp"

namespace pkc {

Viability prefix_viability(const SceneGeometry& geometry, const Scene& scene, const Program& program,
                           const std::vector<std::string>& required_contacts,
                           std::int64_t terminal_tick, const std::optional<std::vector<MovementType>>& enabled_types) {
    const auto live = [](ViabilityReason reason) {
        Viability out;
        out.dead = false;
        out.reason = reason;
        return out;
    };
    if (required_contacts.empty()) return live(ViabilityReason::no_outstanding_contact_requirement);
    const ScalarState state = boundary_state(program);
    const std::int64_t remaining = terminal_tick - program.profile.duration;
    if (remaining <= 0) {
        Viability out;
        out.dead = true;
        out.reason = ViabilityReason::mandatory_contacts_after_horizon;
        out.remaining = required_contacts;
        return out;
    }
    const std::vector<MovementType> given = enabled_types && !enabled_types->empty()
                                               ? *enabled_types
                                               : std::vector<MovementType>{MovementType::normal, MovementType::stepping,
                                                                           MovementType::ceiling};
    const std::set<MovementType> kinds(given.begin(), given.end());
    const bool other = std::any_of(kinds.begin(), kinds.end(),
                                   [](MovementType k) {
                                       return k != MovementType::normal && k != MovementType::stepping &&
                                              k != MovementType::ceiling;
                                   });
    if (other || (scene.climbable_cells && !scene.climbable_cells->empty()) || scene.max_wall_hits.value_or(0) != 0)
        return live(ViabilityReason::unsupported_first_event_scope);
    if (state.on_ground || state.velocity >= 0) return live(ViabilityReason::grounded_or_rising_continuation);
    const Trace trace = replay(state, remaining, false, {}, {}, program.threshold.value_or(.005));
    if (trace.status == TraceStatus::invalid) return live(ViabilityReason::unknown_scalar_continuation);
    const double inf = std::numeric_limits<double>::infinity();
    const Interval open{-inf, inf};
    const SpaceBox unknown{open, open, open};
    Envelopes envelopes;  // the vertical trace only: only its Y phases are asked
    for (const auto& y : trace.position) envelopes.states.push_back({open, {y, y}, open});
    for (std::size_t t = 0; t + 1 < trace.position.size(); ++t) {
        const double &a = trace.position[t], &b = trace.position[t + 1];
        envelopes.phases.push_back({{open, {std::min(a, b), std::max(a, b)}, open}, unknown, unknown});
    }
    double highest = trace.position.front();
    for (const auto& y : trace.position) highest = std::max(highest, y);
    std::vector<FloorExclusion> excluded;
    for (const Face& face : geometry.faces(1, 1)) {
        FloorExclusion floor{face.name, face.plane, remaining, highest, {}};
        for (std::int64_t t = 0; t < remaining; ++t) {
            Interaction reached;  // one alternative per cover rectangle at the plane
            for (const Rect& r : face.cover)
                reached.alternatives.push_back(
                    Interaction{{}, {{t, MovementPhase::y, Box{r[0], face.plane, r[1], r[2], face.plane, r[3]}, false}},
                                {}});
            ReachVerdict checked = interaction_reachability(envelopes, reached);
            if (!checked.ruled_out) {
                Viability out = live(ViabilityReason::possible_first_floor_contact);
                out.face = face.name;
                out.input = t;
                return out;
            }
            if (t == 0) floor.first_exclusion = std::move(checked);
        }
        excluded.push_back(std::move(floor));
    }
    Viability out;
    out.dead = true;
    out.reason = ViabilityReason::descending_without_any_first_floor_contact;
    out.remaining = required_contacts;
    out.through = terminal_tick;
    out.enabled_types = std::vector<MovementType>(kinds.begin(), kinds.end());
    out.floor_exclusions = std::move(excluded);
    out.justification =
        "airborne descent cannot jump or hit a ceiling upward; supported steps require a first floor contact";
    return out;
}

}  // namespace pkc
