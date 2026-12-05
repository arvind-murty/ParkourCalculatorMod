// Floor requirements of a run-off.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

// exposed_tops(scene, block) for a scene with a collisionScene: [[x0, z0, x1, z1], ...].
Array exposed_tops(const SceneGeometry& geometry, const Object& block);

// The floor checks of the program `profile`, landing on the scene's goal face; `envelopes` may be null.
Array floor_checks(const Value& scene, const Object& profile, const Value* envelopes);

// The rows that avoid a contact conflict, given its tick, reason, block id, region and position.
Array avoid_contact_rows(std::int64_t tick, const std::string& reason, const std::string& block_id,
                         const Array& region, double x, double z);

// One way to leave a footprint: an axis ("X" or "Z") and a direction (-1 or 1) along it.
using LeaveFace = std::pair<std::string, int>;

// Which faces of a footprint to leave by, toward a landing, as sets tried in turn (the next one only when every face
// in a set is blocked). Rectangles are [x0, z0, x1, z1]. A landing beyond one side: that face and the two side faces
// (the one toward the landing first), then the opposite face. Beyond two (diagonal): the two facing faces (the larger
// displacement first), then the two opposite. Overlapping, or no landing: `overlap`, in the caller's order.
struct LeaveSets {
    std::vector<std::vector<LeaveFace>> sets;
    bool diagonal = false;
};
LeaveSets leave_sets(const std::array<double, 4>& footprint, const std::optional<std::array<double, 4>>& landing,
                     const std::vector<LeaveFace>& overlap);

// The faces the program can walk off at `cut`: nullopt when there are none, else {solids, region, diagonal, options}.
// `landing_boxes` may be null.
std::optional<Value> walk_off_faces(const Value& scene, const SceneGeometry& geometry, const Program& program,
                                    std::int64_t cut, const Value& envelopes, const Value& landing_boxes);

}  // namespace pkc
