// Route contact events, their merge and compiled rows.
#pragma once

#include <cstdint>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"

namespace pkc {

// The contact events merged by input slot (offset, axis), in slot order: events on one slot must agree on plane,
// direction and face (std::invalid_argument otherwise), and the first is kept.
std::vector<ContactEvent> merge_contact_events(std::vector<ContactEvent> events);
// Checks a route's contact events against its program's duration; an authored single `box` becomes its boxes and
// region and a missing role is "contact". A contact names its face; ladder geometry (no face table) and legacy inputs
// carry their collision boxes.
void validate_contact_events(std::vector<ContactEvent>& events, std::int64_t duration, bool shared_movement);
// The smallest rectangle holding every region.
Region bounding_region(const std::vector<Region>& regions);
// The tangent rectangle of the player-space face of `box` on `axis`, shrunk by `clearance`.
Region expanded_face(const Box& box, int axis, double clearance);
// The rows that keep the position on the tangent rectangle `region` of a face on `axis`, at state t1.
std::vector<ConstraintRow> finite_rows(int axis, const Region& region, std::int64_t t1);
// The state a route contact event's region rows bind: the event's tick, one later for a Z contact or a step.
std::int64_t contact_region_offset(const ContactEvent& event);
// The region rows ('contact:region') of a route contact event: its finite region on the tangent X and Z axes, at
// contact_region_offset.
std::vector<ConstraintRow> contact_region_rows(const ContactEvent& event);
struct CompiledContacts {
    std::vector<ConstraintRow> rows;
    std::vector<HorizontalContact> horizontal;
    std::vector<SceneContact> scene;
    std::vector<VerticalContact> vertical;
};
CompiledContacts compile_contact_events(const Route& route);

}  // namespace pkc
