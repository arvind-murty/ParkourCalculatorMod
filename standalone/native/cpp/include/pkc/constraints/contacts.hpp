// Floor requirements of a run-off.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/envelopes.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

// exposed_tops(scene, block) for a scene with a collisionScene: [[x0, z0, x1, z1], ...].
Array exposed_tops(const SceneGeometry& geometry, const Support& block);

// The floor checks of `block_ids` for `profiles`; `envelopes` may be null.
Array floor_checks(const Scene& scene, const std::vector<std::string>& block_ids, const Array& profiles,
                   const Envelopes* envelopes);

// The rows that avoid a contact conflict, given its leg, offset, reason, block id, region and position.
std::vector<ConstraintRow> avoid_contact_rows(std::int64_t leg, std::int64_t offset, const std::string& reason,
                                              const std::string& block_id, const Array& region, double x, double z);

// The faces the program can walk off at `cut`: nullopt when there are none, else {solids, region, diagonal, options}.
// `landing_boxes` may be null.
std::optional<Value> walk_off_faces(const Scene& scene, const SceneGeometry& geometry, const Program& program,
                                    std::int64_t cut, const Envelopes& envelopes, const Value& landing_boxes);

}  // namespace pkc
