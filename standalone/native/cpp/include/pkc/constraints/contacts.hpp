// The faces a run-off leaves its launch face by.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/envelopes.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

// The rows that keep the player outside `region` at `tick`, one per side, named `<reason>:<face>`, nearest side to the
// position (x, z) first.
std::vector<ConstraintRow> avoid_contact_rows(std::int64_t tick, const std::string& reason, const std::string& face,
                                              const Region& region, double x, double z);

// One way to leave a footprint: an axis (X or Z) and a direction (-1 or 1) along it.
using LeaveFace = std::pair<Axis, int>;

// Which faces of a footprint to leave by, toward a landing, as sets tried in turn (the next one only when every face
// in a set is blocked). Rectangles are [x0, z0, x1, z1]. A landing beyond one side: that face and the two side faces
// (the one toward the landing first), then the opposite face. Beyond two (diagonal): the two facing faces (the larger
// displacement first), then the two opposite. Overlapping, or no landing: `overlap`, in the caller's order.
struct LeaveSets {
    std::vector<std::vector<LeaveFace>> sets;
    bool diagonal = false;
};
LeaveSets leave_sets(const Region& footprint, const std::optional<Region>& landing,
                     const std::vector<LeaveFace>& overlap);

// The ways a program can walk off its launch face at a cut: the face, the bounding region of its cover, whether the
// walk-off leaves diagonally, and the face rows it can leave by: the open sides the envelopes reach at the cut, from the
// first leave set, in preference order, that has any (none: no set has one).
struct WalkOffFaces {
    std::string face;
    Region region{};
    bool diagonal = false;
    std::vector<ConstraintRow> options;
};

// The ways the program can walk off its launch face at `cut`, or nullopt when there are none; `landing_regions`
// (player space) may be empty.
std::optional<WalkOffFaces> walk_off_faces(const Scene& scene, const SceneGeometry& geometry, const Program& program,
                                           std::int64_t cut, const Envelopes& envelopes,
                                           const std::vector<Region>& landing_regions);

}  // namespace pkc
