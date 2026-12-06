// Floor requirements of a run-off.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/envelopes.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

// The exposed top regions [x0, z0, x1, z1] of a block in a scene with a collision scene.
std::vector<Region> exposed_tops(const SceneGeometry& geometry, const Support& block);

enum class ContactCheckReason { earlier_floor, unplanned_stair };

// A floor a profile could meet before its planned landing: its leg and offset, the block and one exposed top region
// of it, and why it is checked.
struct ContactCheck {
    std::int64_t leg = 0, offset = 0;
    Support block;
    Region region{};
    ContactCheckReason reason = ContactCheckReason::earlier_floor;
};

// The floor checks of `block_ids` for `profiles`; `envelopes` may be null.
std::vector<ContactCheck> floor_checks(const Scene& scene, const std::vector<std::string>& block_ids,
                                       const std::vector<LegProfile>& profiles, const Envelopes* envelopes);

// The rows that avoid a contact conflict, given its leg, offset, reason, block id, region and position.
std::vector<ConstraintRow> avoid_contact_rows(std::int64_t leg, std::int64_t offset, const std::string& reason,
                                              const std::string& block_id, const Region& region, double x, double z);

// The faces a program can walk off at a cut: the launch support's solids, the bounding region of their exposed tops,
// whether the walk-off leaves diagonally, and the face rows it can leave by.
struct WalkOffFaces {
    std::vector<std::int64_t> solids;
    Region region{};
    bool diagonal = false;
    std::vector<ConstraintRow> options;
};

// The faces the program can walk off at `cut`, or nullopt when there are none; `landing_boxes` may be empty.
std::optional<WalkOffFaces> walk_off_faces(const Scene& scene, const SceneGeometry& geometry, const Program& program,
                                           std::int64_t cut, const Envelopes& envelopes,
                                           const std::vector<Box>& landing_boxes);

}  // namespace pkc
