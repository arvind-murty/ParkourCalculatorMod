// Box helpers on boxes whose coordinates keep their integer or real kinds.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/value.hpp"

namespace pkc {

using NumBox = std::array<Num, 6>;  // minX, minY, minZ, maxX, maxY, maxZ
using Rect = std::array<Num, 4>;    // (u_lo, v_lo, u_hi, v_hi) on one plane

// subtract_open(box, obstacle, boundaries=...).
std::vector<NumBox> subtract_open(const NumBox& box, const NumBox& obstacle, bool boundaries = false);

std::optional<NumBox> intersection(const NumBox& a, const NumBox& b);
int dimension(const NumBox& box);

enum class ContactPatchKind { support, ceiling, wall };

// Where cell `cell` touches face (axis, side) of solid `solid`.
struct ContactPatch {
    std::int64_t cell = 0, solid = 0;
    std::string owner;  // the solid's block (its source block)
    int axis = 0, side = 0;
    ContactPatchKind kind = ContactPatchKind::support;
    NumBox bounds;
};

struct Portal {  // the shared boundary of two cells
    std::array<std::int64_t, 2> cells;
    NumBox bounds;
};

struct DecompositionStatistics {
    std::int64_t raw_cells = 0, base_cells = 0, volume_cells = 0, boundary_cells = 0, cells = 0, portals = 0,
                 contact_patches = 0;
    bool support_refinement = false;
};

// The scene's free space for the player's feet, cut into boxes (a cell's dimension is dimension(bounds)).
struct Decomposition {
    NumBox bounds;
    std::vector<NumBox> cells;
    std::vector<Portal> portals;
    std::vector<ContactPatch> contacts;
    std::vector<std::pair<std::int64_t, std::vector<BlockCell>>> climbable;  // a cell and the ladder blocks it meets
    std::vector<std::vector<std::int64_t>> parents;  // per cell: the base cells support refinement cut it from
    DecompositionStatistics statistics;
};

// decompose(scene, max_cells=..., deadline=..., refine_support=...). `seconds` is the deadline's remaining budget;
// running past it throws Timeout.
Decomposition decompose(const Scene& scene, std::int64_t max_cells, std::optional<double> seconds,
                        bool refine_support);

}  // namespace pkc
