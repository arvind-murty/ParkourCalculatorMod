// Player-space contact faces and obstacle clusters.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "pkc/spatial/cells.hpp"
#include "pkc/value.hpp"

namespace pkc {

// free_rectangles(boxes): maximal closed X/Z rectangles disjoint from the boxes' open rectangles.
std::vector<Rect> free_rectangles(const std::vector<NumBox>& boxes);
Value free_rectangles(const Value& boxes);  // the same on JSON boxes, rows as lists

// One bounding plane of a free side region: the plane `axis` = `plane`, faced by moving in `direction`, and the
// solids whose faces lie in it.
struct SideBound {
    std::string axis;
    std::int64_t direction = 0;
    Num plane;
    std::vector<std::int64_t> owners;
};

// A free X/Z region around a cluster and the cluster faces bounding it (a missing side is unbounded: infinite).
struct ClusterSide {
    std::vector<SideBound> bounds;
    Rect region;
};

// A connected face of the member solids on one plane, and the regions of it a player can stand or press on.
struct ContactOption {
    std::string surface;
    Num plane;
    std::vector<std::int64_t> members;
    std::vector<Rect> regions;
};

class SceneGeometry {
public:
    explicit SceneGeometry(const std::vector<Box>& solids);  // collision solids; boxes are their expanded boxes

    // The clusters of `indices` as sorted member lists, in the order of their minimum members.
    std::vector<std::vector<std::int64_t>> cluster_groups(std::vector<std::int64_t> indices) const;

    // The free sides of the cluster with these member solids (`active` indexes into `members`), sorted by bounds.
    std::vector<ClusterSide> sides(const std::vector<std::int64_t>& members,
                                   const std::vector<std::int64_t>& active) const;

    // The members' contact options on `axis` facing `sign`, their regions shrunk by `clearance`.
    std::vector<ContactOption> contact_options(int axis, std::int64_t sign, const Num& clearance,
                                               std::vector<std::int64_t> members) const;

    // near(rectangle): the sorted indices of the expanded boxes meeting the closed X/Z rectangle.
    std::vector<std::int64_t> near(double x0, double z0, double x1, double z1) const;
    const std::vector<NumBox>& boxes() const { return boxes_; }
    // touching(index, indices): the solids in the sorted `indices` whose expanded box touches solid `index`'s.
    std::vector<std::int64_t> touching(std::int64_t index, const std::vector<std::int64_t>& indices) const;

private:
    std::vector<NumBox> boxes_;
};

}  // namespace pkc
