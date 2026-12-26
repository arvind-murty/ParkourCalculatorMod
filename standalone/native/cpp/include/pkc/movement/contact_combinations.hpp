// Route contact events, their merge and compiled rows.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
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
// The name of the rows holding the player on a contact's rectangle.
inline constexpr const char* kContactRows = "contact:region";
// The rows that keep the position on the tangent rectangle `region` of a face on `axis`, at state t1.
std::vector<ConstraintRow> finite_rows(int axis, const Region& region, std::int64_t t1);
// The state a route contact event's region rows bind: the event's tick, one later for a Z contact or a step.
std::int64_t contact_region_offset(const ContactEvent& event);
// The region rows ('contact:region') of a contact event that carries its regions (ladder geometry and authored route
// input): their bounding rectangle on the tangent X and Z axes, at contact_region_offset. None for a generated
// contact, whose program's rows hold its rectangle.
std::vector<ConstraintRow> contact_region_rows(const ContactEvent& event);
// The rectangle [x0, z0, x1, z1] rows named `name` hold the player in at `state`; none when no such row is there.
std::optional<Region> named_rectangle(const std::vector<ConstraintRow>& rows, std::int64_t state,
                                      const std::string& name);
// The rectangle a generated landing or ceiling contact holds the player in, read from its program's position `rows`:
// its 'contact:region' rows at contact_region_offset; else, for a slab boost's landing (one interaction with its
// position after, which alone writes rows), the position after's rows of a case in `cases` ending on the contact's
// face at that state. None for an event without either (ladder geometry, authored input).
std::optional<Region> contact_rectangle(const std::vector<ConstraintRow>& rows, const std::vector<CaseEvent>& cases,
                                        const ContactEvent& event);
struct CompiledContacts {
    std::vector<ConstraintRow> rows;
    std::vector<HorizontalContact> horizontal;
    std::vector<SceneContact> scene;
    std::vector<VerticalContact> vertical;
};
CompiledContacts compile_contact_events(const Route& route);

}  // namespace pkc
