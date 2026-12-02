// Contact events on JSON values.
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

// merge_contacts(contacts, scene=scene) on (state, axis) keys; `axis` stands in for every contact's own.
Array merge_contacts(const Array& contacts, bool scene, std::optional<std::int64_t> axis = std::nullopt);
void validate_contact_events(Object& route);  // edits the route in place
Value bounding_region(const Array& regions);
Value expanded_face(const Array& box, int axis, const Num& clearance);
// finite_rows(axis, region, **at): `at` holds the trailing keys (t1, or leg and offset).
Array finite_rows(int axis, const Array& region, const Object& at);
// The region rows ('contact:region') of a route contact event whose leg jumps at `jump`: its finite region on the
// tangent X and Z axes, at the event's tick, one later for a Z contact or a step.
Array contact_region_rows(const Object& event, std::int64_t jump);
struct CompiledContacts {
    Array rows, horizontal, scene, vertical;
};
CompiledContacts compile_contact_events(const Object& route, const Array& events, std::int64_t ticks);

}  // namespace pkc
