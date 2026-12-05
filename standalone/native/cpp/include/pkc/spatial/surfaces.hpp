// Player-space contact faces and obstacle clusters.
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "pkc/spatial/cells.hpp"
#include "pkc/value.hpp"

namespace pkc {

// free_rectangles(boxes): maximal closed X/Z rectangles disjoint from the boxes' open rectangles.
std::vector<Rect> free_rectangles(const std::vector<NumBox>& boxes);
Value free_rectangles(const Value& boxes);  // the same on JSON boxes, rows as lists

// One face of the scene's face table: a connected player-space contact face in one direction, clipped by every solid.
// Names are unique per scene: the member blocks' ids, sorted and joined by '+', then " under" (Y-) or " X+", " X-",
// " Z+", " Z-" for sides (none for tops), then "#1", "#2", ... when one direction has several faces of that name (a
// top cut fully across), ordered by plane, then the cover's lowest world X, Z and Y.
struct Face {
    std::string name;
    std::string id;                     // "surface:<geometry key of axis, sign, plane, cover>"
    int axis = 0;                       // 0 X, 1 Y, 2 Z
    std::int64_t sign = 0;              // the outward normal's sign along `axis`
    Value plane;                        // the expanded boxes' plane, keeping its integer or real kind
    std::vector<std::int64_t> members;  // sorted solid indices
    Array boxes;                        // the members' collision solids, for exact collision only
    Array cover;                        // tangent rectangles [u0, v0, u1, v1]: the clipped component, player space
    Array regions;                      // cover less kSolverMargin on horizontal tangent axes; empty for a face too
                                        // narrow to stand inside
    // A side face's cover rectangles: whether each one's [lower, upper] height edge is closed. Closed where another
    // block hides the face beyond the edge (feet exactly there are at its height), open at a member's own bottom or top.
    std::vector<std::array<bool, 2>> closed;
};

// face_sides(face, cover): the free sides around `cover` (some of the face's cover rectangles) as
// [[bounds [[axis, direction, plane], ...], region], ...], each region [x0, z0, x1, z1] (infinite where unbounded). A
// side face has its own side (beyond its plane), a side past each end of the cover along its horizontal tangent and one
// in each gap between the cover's pieces; a top or underside has the free rectangles around the cover.
Value face_sides(const Face& face, const Array& cover);

class SceneGeometry {
public:
    explicit SceneGeometry(const Value& solids);  // collision solids; boxes are their expanded boxes; no face table
    // The same, with the face table named by each solid's block id.
    SceneGeometry(const Value& solids, std::vector<std::string> block_ids);

    // The clusters of `indices` as sorted member lists, in the order of their minimum members.
    std::vector<std::vector<std::int64_t>> cluster_groups(std::vector<std::int64_t> indices) const;

    // sides(cluster, active) for the cluster with these member solids, as
    // [[bounds [[axis, direction, plane], ...], owners [[solid, ...], ...], region], ...].
    Value sides(const std::vector<std::int64_t>& members, const std::vector<std::int64_t>& active) const;

    // The face table (requires block ids): every face of a direction, and those with regions to stand or press on.
    const std::vector<Face>& faces(int axis, std::int64_t sign) const;
    const std::vector<Face>& contact_faces(int axis, std::int64_t sign) const;
    const Face& face(const std::string& name) const;     // fails on an unknown name
    const Face* find_face(const std::string& name) const;  // nullptr for an unknown name
    const Face* face_by_id(const std::string& id) const;
    std::vector<const Face*> faces_of(std::int64_t solid, int axis, std::int64_t sign) const;
    const std::string& block_id(std::int64_t solid) const { return block_ids_.at(static_cast<std::size_t>(solid)); }
    // The top face holding a block's top. Anchors, the start and the goal are declared as blocks and are assumed to
    // sit on different faces, each face possibly merged but never split; same-face anchors may be supported later.
    const Face& block_top(const std::string& block) const;
    // The scene's start face and goal face: a search's `startFace` and `goalFace` (a frame's or a transfer's), else the
    // start and goal blocks' tops.
    const Face& start_face(const Value& scene) const;
    const Face& goal_face(const Value& scene) const;
    Value faces_value() const;  // every face as {name, id, axis, sign, plane, members (block ids), cover, regions}

    // contact_options(axis, sign, clearance=..., members=...) as [[surface, plane, members, regions], ...].
    Value contact_options(int axis, std::int64_t sign, const Value& clearance, std::vector<std::int64_t> members) const;

    // near(rectangle): the sorted indices of the expanded boxes meeting the closed X/Z rectangle.
    std::vector<std::int64_t> near(double x0, double z0, double x1, double z1) const;
    const std::vector<NumBox>& boxes() const { return boxes_; }
    // touching(index, indices): the solids in the sorted `indices` whose expanded box touches solid `index`'s.
    std::vector<std::int64_t> touching(std::int64_t index, const std::vector<std::int64_t>& indices) const;

private:
    void build_faces();

    std::vector<NumBox> boxes_;
    Array solids_;
    std::vector<std::string> block_ids_;              // empty without a face table
    std::array<std::vector<Face>, 6> faces_, contact_faces_;  // by direction: 2 * axis + (sign > 0)
    std::map<std::string, std::pair<std::size_t, std::size_t>> by_name_, by_id_;  // (direction, index)
};

// The scene's geometry with its face table: collisionScene solids, each named by the block whose solidIndex it is.
SceneGeometry scene_geometry(const Value& scene);

}  // namespace pkc
