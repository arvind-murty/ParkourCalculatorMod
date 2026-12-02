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

// spatial/surfaces.ContactOption: one connected face of the member solids.
struct FaceOption {
    std::string surface;
    Value plane;
    std::vector<std::int64_t> members;
    Array boxes;    // the members' collision solids
    Array regions;  // player-space rectangles [u0, v0, u1, v1]
};

using SolidOwners = std::map<std::int64_t, std::set<std::string>>;

// The scene's contact options on `axis` and `sign` (no members: the offered blocks').
std::vector<FaceOption> scene_contact_options(const Value& scene, const SceneGeometry& geometry, int axis,
                                              std::int64_t sign,
                                              std::optional<std::vector<std::int64_t>> members = std::nullopt);
SolidOwners solid_owners(const Value& scene);
std::string face_name(const FaceOption& option, const SolidOwners& owners);
// The owners of the top face `name` (every top face's owners without a name).
std::set<std::string> face_owners(const std::vector<FaceOption>& top_faces, const SolidOwners& owners,
                                  const std::optional<std::string>& name);

}  // namespace pkc
