// The faces a run-off leaves its launch face by.
#pragma once

#include <array>
#include <cstddef>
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
// Superseded by the per-way overload below; removed when its last caller, the repair's vertical avoid, moves to it.
struct LeaveSets {
    std::vector<std::vector<LeaveFace>> sets;
};
LeaveSets leave_sets(const Region& footprint, const std::optional<Region>& landing,
                     const std::vector<LeaveFace>& overlap);

// Which of `ways` (ways_off of `face`) to leave by toward `next`, as sets of indices tried in turn (the next one only
// when no way in a set is reachable). Backward: past one of its bounds the whole face lies between it and `next`
// (`next` entirely past the face's extent on that axis). Forward: otherwise, `next` entirely past the line of an edge
// it touches. The rest are side ways. First set: forward, then side ways; second: backward ways; an empty set is
// left out, so backward ways stay last even when a wall leaves no forward way. Each set nearest `midpoint` (x, z) first.
std::vector<std::vector<std::size_t>> leave_sets(const Face& face, const std::vector<FaceSide>& ways,
                                                 const std::optional<Region>& next,
                                                 const std::array<double, 2>& midpoint);

// The ways a program can walk off its launch face at a cut: the face, the bounding region of its cover, and the face
// rows it can leave by: the open sides the envelopes reach at the cut, from the first leave set, in preference order,
// that has any (none: no set has one). Generation makes one walk-off per row.
struct WalkOffFaces {
    std::string face;
    Region region{};
    std::vector<ConstraintRow> options;
};

// The ways the program can walk off its launch face at `cut`, or nullopt when there are none; `landing` is the
// rectangle it lands in (player space).
std::optional<WalkOffFaces> walk_off_faces(const Scene& scene, const SceneGeometry& geometry, const Program& program,
                                           std::int64_t cut, const Envelopes& envelopes, const Region& landing);

}  // namespace pkc
