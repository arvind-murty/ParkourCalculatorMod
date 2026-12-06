// Route contact events, their merge and compiled rows, and the scene's contact faces.
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

// The contact events merged by input slot (offset, axis), in slot order: events on one slot must agree on plane,
// direction and surface (std::invalid_argument otherwise), and the first is kept.
std::vector<ContactEvent> merge_contact_events(std::vector<ContactEvent> events);
// Checks a route's contact events against its leg airtimes; an authored single `box` becomes its boxes and region and
// a missing role is "contact".
void validate_contact_events(std::vector<ContactEvent>& events, const std::vector<std::int64_t>& airtimes,
                             bool shared_movement);
// The smallest rectangle holding every region.
Region bounding_region(const std::vector<Region>& regions);
// The tangent rectangle of the player-space face of `box` on `axis`, shrunk by `clearance`.
Region expanded_face(const Box& box, int axis, double clearance);
// The rows that keep the position on the tangent rectangle `region` of a face on `axis`, at state t1.
std::vector<ConstraintRow> finite_rows(int axis, const Region& region, std::int64_t t1);
// The same rows addressed by leg and input offset.
std::vector<ConstraintRow> finite_rows(int axis, const Region& region, std::int64_t leg, std::int64_t offset);
struct CompiledContacts {
    std::vector<ConstraintRow> rows;
    std::vector<HorizontalContact> horizontal;
    std::vector<SceneContact> scene;
    std::vector<VerticalContact> vertical;
};
CompiledContacts compile_contact_events(const Route& route, const std::vector<PlanEvent>& events, std::int64_t ticks);

// spatial/surfaces.ContactOption: one connected face of the member solids.
struct FaceOption {
    std::string surface;
    double plane{};
    std::vector<std::int64_t> members;
    std::vector<Box> boxes;       // the members' collision solids
    std::vector<Region> regions;  // player-space rectangles [u0, v0, u1, v1]
};

// A contact option of `solids` (the solids its member indices refer to) as a FaceOption.
FaceOption face_option(const ContactOption& option, const std::vector<Box>& solids);

using SolidOwners = std::map<std::int64_t, std::set<std::string>>;

// The scene's contact options on `axis` and `sign` (no members: the offered blocks').
std::vector<FaceOption> scene_contact_options(const Scene& scene, const SceneGeometry& geometry, int axis,
                                              std::int64_t sign,
                                              std::optional<std::vector<std::int64_t>> members = std::nullopt);
SolidOwners solid_owners(const Scene& scene);
std::string face_name(const FaceOption& option, const SolidOwners& owners);
// The owners of the top face `name` (every top face's owners without a name).
std::set<std::string> face_owners(const std::vector<FaceOption>& top_faces, const SolidOwners& owners,
                                  const std::optional<std::string>& name);

}  // namespace pkc
