// Route passage validation and avoidance rows.
#include "pkc/constraints/avoidance.hpp"

#include <string>
#include <vector>

#include "../schema.hpp"

namespace pkc {

Num face_clearance(const Route& route, std::int64_t leg, std::int64_t offset, const SideBound& face) {
    for (const ContactEvent& hit : route.contact_events)
        if (hit.leg == leg && hit.offset + 1 == offset && hit.axis == face.axis &&
            hit.plane->value == face.plane.value && hit.direction == -face.direction)
            return flt(0.);
    return flt(kSolverMargin);
}

std::vector<std::int64_t> phase_states(std::int64_t tick, MovementPhase phase, Axis axis) {
    if (axis == Axis::x) {
        if (phase == MovementPhase::y) return {tick};
        if (phase == MovementPhase::x) return {tick, tick + 1};
        return {tick + 1};
    }
    if (axis == Axis::z) return phase == MovementPhase::z ? std::vector<std::int64_t>{tick, tick + 1} : std::vector<std::int64_t>{tick};
    return phase == MovementPhase::y ? std::vector<std::int64_t>{tick, tick + 1} : std::vector<std::int64_t>{tick + 1};
}

BlockageCounts blockage_counts(const std::vector<EncounterSide>& chain) {
    std::int64_t horizontal = 0;
    for (std::size_t i = 0; i + 1 < chain.size(); ++i)
        horizontal += chain[i].axis != EncounterAxis::y && chain[i + 1].axis != EncounterAxis::y;
    const auto total = static_cast<std::int64_t>(chain.size()) - 1;
    return {horizontal, total - horizontal, total};
}

PassageKind passage_kind(const std::vector<EncounterSide>& chain) {
    const std::int64_t count = blockage_counts(chain).horizontal;
    return count == 1   ? PassageKind::cross_neo
           : count == 2 ? PassageKind::wide_neo
           : count == 0 ? PassageKind::vertical_passage
                        : PassageKind::long_neo;
}

void validate_passages(Object& route) {
    erase(route, "passageCaps");
    const Value& passages = get_or_insert(route, "passages", array({}));
    if (!is_list(passages)) fail("Passages must be a list");
    if (!items(passages).empty())
        throw Unsupported("a route with passages is not supported (deprecated; see "
                          "docs/design/ROUTE_EVENT_EVALUATION.md)");
    erase(route, "passages");
}

}  // namespace pkc
