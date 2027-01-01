// Player-space contact faces: the scene's face table, its faces' properties and each launch's reachable faces.
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/spatial/cells.hpp"
#include "pkc/value.hpp"

namespace pkc {

// Maximal closed X/Z rectangles disjoint from the boxes' open rectangles.
std::vector<Rect> free_rectangles(const std::vector<NumBox>& boxes);

// One bounding plane of a free side region: the plane `axis` = `plane`, faced by moving in `direction`.
struct SideBound {
    Axis axis = Axis::x;
    std::int64_t direction = 0;
    double plane{};
};

// A free X/Z region beside a face's cover and the planes bounding it (a missing side is unbounded: infinite).
struct FaceSide {
    std::vector<SideBound> bounds;
    Rect region{};
};

// A connected face of the member solids on one plane, and the regions of it a player can stand or press on.
struct ContactOption {
    std::string surface;
    double plane{};
    std::vector<std::int64_t> members;
    std::vector<Rect> regions;
};

// Lines and lengths closer than this are one: the face table's touching gap (half the narrowest free gap it keeps).
// Player-space coordinates of different blocks differ by float noise (4 - 0.3f against 3.4 + 0.3f).
inline constexpr double kEdgeTolerance = .006;

// The per-tick horizontal speed limits the user gave: an air tick, a jump tick, a run tick.
inline constexpr double kAirTick = .4, kJumpTick = .7, kRunTick = .5;

// The same exactly, for what must not leave out a real move: the farthest a player moves in one tick on ordinary ground
// (owner, 2026-12-28), in the air, on the ground without a jump, and on a jump's own tick. Jumping every other tick gets
// there and no further.
inline constexpr double kMostInAir = .407, kMostOnGround = .5004, kMostInJump = .698;
// The most speed a player arrives anywhere with: an air tick leaves the most, 0.91 of it.
inline constexpr double kFastest = .3704;

struct Face;

// One straight piece of the boundary of a top or underside's cover, facing ±x or ±z: the line `coordinate` on `axis`
// (0 X, 2 Z), from `lo` to `hi` along the other horizontal axis. A table face's edges also hold the side faces along
// them, in table order: `sides` face the edge's way on its line with a cover rectangle overlapping it (at any height:
// a block above can hide a side's top, as a roof over a step); `walls` face back across it on its line, overlapping
// it (blocked() keeps those at a height).
struct Edge {
    int axis = 0;
    std::int64_t sign = 0;
    double coordinate{}, lo{}, hi{};
    std::vector<const Face*> sides, walls;
};

// One face of the scene's face table: a connected player-space contact face in one direction, clipped by every solid.
// Names are unique per scene: the member blocks' ids, sorted and joined by '+', then " under" (Y-) or " X+", " X-",
// " Z+", " Z-" for sides (none for tops), then "#1", "#2", ... when one direction has several faces of that name (a
// top cut fully across), ordered by plane, then the cover's lowest world X, Z and Y. The table builds the properties
// after `closed` once; they point into the table, which never changes.
struct Face {
    std::string name;
    std::string id;                     // "surface:<geometry key of axis, sign, plane, cover>"
    std::int64_t axis = 0;              // 0 X, 1 Y, 2 Z
    std::int64_t sign = 0;              // the outward normal's sign along `axis`
    double plane{};                     // the expanded boxes' plane
    std::vector<std::int64_t> members;  // sorted solid indices
    // Tangent rectangles [u0, v0, u1, v1]: the clipped component's maximal rectangles, player space. They may overlap;
    // a point strictly inside the face is strictly inside one of them.
    std::vector<Rect> cover;
    std::vector<Rect> regions;          // the placement options: each cover rectangle less kSolverMargin on horizontal
                                        // tangent axes, sorted; they may overlap. Empty for a face too narrow to stand inside
    // Each cover rectangle's [u0, v0, u1, v1] edge: closed where another block hides the face beyond the edge (a point
    // exactly there touches the face: feet on b5 at the height of b6 above it), open at a member's own edge.
    std::vector<std::array<bool, 4>> closed;
    std::vector<Edge> edges;              // a top or underside's: edges(face) with its sides and walls
    std::vector<FaceSide> ways;           // a top or underside's: ways_off(face)
    std::vector<const Face*> touching;    // the faces, of any direction, whose cover touches this one's (player space)
    // A top's: the other tops with regions a ground step from it or an air step off it can end on, in table order. As
    // high as this top or lower by less than kRestFall (a step from over neither, which that tick's drop makes meet the
    // other's side), or higher by at most a tick's terminal fall plus the step height (an air step's landing tick starts
    // at most one tick's fall above the top, and steps up at most kStepHeight from there), with a cover within 0.4 + 0.7
    // of this top's (a ground step's decision point is up to one air tick off the top, then a jump tick). The
    // generators' own height and reach tests stay exact; this only skips tops no step can reach.
    std::vector<const Face*> step_neighbours;
    // An edge of a top over missing floor, stood up as a wall so low that only feet on the top meet it
    // (SceneGeometry::floor_edges). It is crossed between two ticks' starts, not run into: floor is needed only where a
    // grounded tick starts.
    bool floor_edge = false;
};

enum class FaceTableKind { ceiling, landing, reach, walk_off };

// A take-off from a launch top: a jump, or a walk-off (a run tick off the top, then its fall).
enum class Takeoff { jump, walk_off };

// How far a take-off carries the player horizontally from its launch top's regions within `airtime`: the jump tick or
// the run tick, then an air tick per later input. The landing input's X/Z move comes after its Y phase lands, so the
// air tick it stands for is the landing that ended the prefix. Airtime counts every input from the jump input or the
// walk-off input (grounded, so it moves as a run tick, but already falling) through the landing input.
double reach_radius(Takeoff takeoff, std::int64_t airtime);
// The airtime a grind's underside has to be within reach by. The player is under it behind the jump tick's X/Z moves, where a
// ceiling hit on that tick needs them under it before, in its Y phase.
inline constexpr std::int64_t kGrindAirtime = 2;
// The horizontal distance between two horizontal rectangles [x0, z0, x1, z1], 0 when they meet, and the least between two
// sets of them (infinite when either is empty): the face table's measure of reach between faces.
double apart(const Region& a, const Region& b);
double gap(const std::vector<Region>& a, const std::vector<Region>& b);
// Whether `face`'s cover lies within reach_radius(takeoff, airtime) of the `launch` top's regions (never for a launch
// too narrow to stand in): the face table's test, which the transfer table applies to each of its landings.
bool within_reach(const Face& launch, const Face& face, Takeoff takeoff, std::int64_t airtime);

// The faces a flight from a launch top can meet, by kind: docs/design/OBSTACLE_RELEVANCE.md. Each face of `landing`,
// `walk_off` and `ceiling` is within reach_radius at its own airtime: a plain jump's landing on it, a walk-off's, or a
// plain jump's hit on it, plus one, and for an underside met on the jump tick itself kGrindAirtime.
struct FaceTable {
    std::set<std::string> reach, landing, ceiling, walk_off;
    std::array<std::vector<const Face*>, 6> reach_faces;  // `reach` by direction (2 * axis + (sign > 0)), table order
    // The ticks `reach` covers: a jump's descent through the lowest top, plus one. A side can be met on any tick of
    // the flight, so `reach` and the scene check use the longest.
    std::int64_t flight = 0;
    const std::set<std::string>& of(FaceTableKind kind) const;
};

// Where a flight takes off: a top and the feet's height over it. A launch from a top stands at its plane (supported).
// A retained-height step (blip-up, corner blip, corner blip-up, step over) ends grounded above a real face with nothing
// under the feet: a pretend face, which the player leaves on the next input by a jump, a walk-off or a ground step,
// never runs along. Its face is the one the player ends within a tick of: a blip-up's higher top, a step over's lower
// one, a corner case's lower face (whose step neighbours hold the higher top).
struct Launch {
    std::string face;
    double feet{};
    bool supported = true;
    bool operator<(const Launch& o) const {
        return std::tie(face, feet, supported) < std::tie(o.face, o.feet, o.supported);
    }
    bool operator==(const Launch& o) const {
        return face == o.face && feet == o.feet && supported == o.supported;
    }
};

// The pretend face a retained-height case leaves (its recorded plane is the retained height); none for any other case.
// The search reads it from the case event, the scene check from the case contact, so the two agree.
std::optional<Launch> retained_launch(MovementCase movement_case, const std::optional<std::string>& face,
                                      const std::optional<std::string>& lower_face, double plane);

// The boundary of a top or underside's cover as maximal edges, ordered by axis, sign, coordinate, then lo (no sides or
// walls: the table adds them).
std::vector<Edge> edges(const Face& face);
// The parts of a table edge walled off for feet at `y`: its walls with a cover rectangle at that height (at_height),
// as sorted disjoint [lo, hi] intervals along the edge.
std::vector<std::array<double, 2>> blocked(const Edge& edge, double y);
// The parts of an edge not walled off at feet height `y`, wider than kEdgeTolerance.
std::vector<std::array<double, 2>> open_parts(const Edge& edge, double y);

// Whether feet in [y_lo, y_hi] are at the height of a side face's cover rectangle: a closed edge counts (where another
// block hides the face, feet exactly at the edge are at its height: a player on b5 moving into b6 above it), an open
// one does not (feet on a block's top are not at its sides' height).
bool at_height(const Face& side, std::size_t rectangle, double y_lo, double y_hi);
// A side face's cover rectangle as {height lo, height hi, lo, hi along its horizontal tangent}.
std::array<double, 4> side_extent(const Face& side, std::size_t rectangle);

// A top or underside's cover rectangle as the box of feet positions whose body reaches its plane: from a player's
// height below a top's plane up to it, from an underside's plane up a player's height.
NumBox contact_region(const Face& face, std::size_t rectangle);

// Whether a region [u0, v0, u1, v1] on the face's tangent axes (degenerate on an axis for a point) touches the face:
// on each axis it overlaps a cover rectangle's open interval or meets one of its closed edges. With every edge open
// this is Minecraft's strict box overlap.
bool overlaps(const Face& face, const std::array<double, 4>& region);
// The lowest index of the cover rectangles whose closed rectangle holds (u, v) on the face's tangent axes; fails if
// none does.
std::size_t cover_rectangle(const Face& face, double u, double v);

// The free sides around `cover` (some of the face's cover rectangles), each region [x0, z0, x1, z1] (infinite where
// unbounded). A side face has its own side (beyond its plane), a side past each end of the cover along its horizontal
// tangent and one in each gap between the cover's pieces; a top or underside has the free rectangles around the cover.
std::vector<FaceSide> face_sides(const Face& face, const std::vector<Rect>& cover);
// The ways past a side face for feet in [y_lo, y_hi], in order along it: past its low end and its high end (one bound
// each) and through each gap between (two), over its cover rectangles at that height. A bound is closed where another
// block hides the face beyond it (Face::closed); an opening closed on every bound is none. Empty where the face is not
// at that height.
std::vector<FaceSide> openings(const Face& side, double y_lo, double y_hi);
// The edges of a top or underside on whose line `region` [x0, z0, x1, z1] lies outside the face, overlapping them.
std::vector<const Edge*> touched_edges(const Face& face, const Rect& region);
// Whether `rectangle` (one of the face's rectangles) borders `edge` where `region` lies beyond it: the rectangle's side
// facing the edge's way lies on the edge's line, and the three overlap along it.
bool borders(const Edge& edge, const Rect& rectangle, const Rect& region);
// The ways off a top or underside: its free sides (face_sides of its whole cover) that touch an edge where it is open
// at the face's plane (its edges are there), each cut back along that edge where its open part ends at a wall; a notch
// is one way. A face of the face table has them (Face::ways).
std::vector<FaceSide> ways_off(const Face& face);

class SceneGeometry {
public:
    explicit SceneGeometry(const std::vector<Box>& solids);  // collision solids; boxes are their expanded boxes; no
                                                              // face table
    // The same, with the face table named by each solid's block id.
    SceneGeometry(const std::vector<Box>& solids, std::vector<std::string> block_ids);
    // Built once and never changed; faces point at one another, so the table moves but is never copied.
    SceneGeometry(const SceneGeometry&) = delete;
    SceneGeometry& operator=(const SceneGeometry&) = delete;
    SceneGeometry(SceneGeometry&&) = default;
    SceneGeometry& operator=(SceneGeometry&&) = default;

    const std::vector<NumBox>& boxes() const { return boxes_; }  // the solids' expanded boxes, by solid (Face::members)
    // What keeps the game from lifting the player to `top` for a step up on a tick wanted from `from` to `to`: the box with the
    // lowest underside, `feet` or higher, over the rectangle between the two; null when there is room. It rises over all of that at
    // once, so an underside inside another box counts, which the face table leaves out as no player gets there.
    const NumBox* lowest_over(double feet, double top, const std::array<double, 2>& from, const std::array<double, 2>& to) const;
    // The face table (requires block ids): every face of a direction, and those with regions to stand or press on.
    const std::vector<Face>& faces(int axis, std::int64_t sign) const;
    const std::vector<const Face*>& contact_faces(int axis, std::int64_t sign) const;
    // The reachable-faces table of a launch top, built for every top with the face table (no launch: an empty table);
    // fails on a name that is no top.
    const FaceTable& reachable(const std::optional<std::string>& launch) const;
    // The table of a launch: for a launch standing on its face, or one at its plane, the table above (the same object,
    // whatever feet a supported launch carries); a pretend face off the plane builds one from its feet on first use.
    const FaceTable& reachable(const Launch& launch) const;
    Launch launch_on(const std::string& top) const;  // standing on a top at its plane; fails on a name that is no top
    // The plain jump's (`jumping`) or the walk-off's free vertical trace from rest at `feet` (no contacts, 200 inputs,
    // the vertical threshold): simulated once per height, and every reader (the reach tables, the transfer table, the
    // approach, the run tick) reads this one.
    const std::shared_ptr<const Trace>& free_trace(double feet, bool jumping) const;
    const Face& face(const std::string& name) const;     // fails on an unknown name
    const Face* find_face(const std::string& name) const;  // nullptr for an unknown name
    // The parts of the box around a top's cover that the cover leaves out, where the player has no floor. `edges`: a low
    // wall on each edge of the top beside one, facing the floor (Face::floor_edge), closed at an end with no floor
    // beyond. `tops`: one top per connected part, its edges only those with floor beyond, for a player who lands there.
    // Found by name like any face, but in no list, reach table or table id: only a repair that asks for missing floor
    // (RepairOptions::missing_floor) meets them. Null for a top that is one rectangle.
    struct MissingFloor {
        std::vector<Face> edges, tops;
    };
    const MissingFloor* missing_floor(const std::string& top) const;
    const Face* face_by_id(const std::string& id) const;
    // The top face holding a block's top. Anchors, the start and the goal are declared as blocks and are assumed to
    // sit on different faces, each face possibly merged but never split; same-face anchors may be supported later.
    const Face& block_top(const std::string& block) const;
    // The scene's start face and goal face: a search's `startFace` and `goalFace` (a frame's or a transfer's), else the
    // start and goal blocks' tops.
    const Face& start_face(const Scene& scene) const;
    const Face& goal_face(const Scene& scene) const;
    std::vector<Face> all_faces() const;  // every face, by direction (X-, X+, Y-, Y+, Z-, Z+), as reports list them
    std::string table_id() const;         // "faces:" + the digest of all_faces: the geometry frames and goals name
    // The members' contact options on `axis` facing `sign`, their regions shrunk by `clearance`.
    std::vector<ContactOption> contact_options(int axis, std::int64_t sign, double clearance,
                                               std::vector<std::int64_t> members) const;

private:
    void build_faces();
    void build_properties();  // each face's edges with their sides and walls, and its touching faces
    void build_missing_floor();
    void build_reach();       // each top's step neighbours and reachable-faces table (spatial/reach.cpp)
    // The reachable-faces table of a flight from `launch` with the feet at `feet`, given the plain jump's and the
    // walk-off's vertical replays from those feet.
    FaceTable table_at(const Face& launch, double feet, const Trace& jump, const Trace& fall) const;

    // Every face in table order with its cover's horizontal projection.
    struct Projected {
        const Face* face;
        std::vector<Region> cover;
    };

    std::vector<NumBox> boxes_;
    std::vector<std::string> block_ids_;
    bool table_ = false;  // built with block ids (a scene of no solids has an empty table)
    std::string table_id_;
    std::array<std::vector<Face>, 6> faces_;                       // by direction: 2 * axis + (sign > 0)
    std::array<std::vector<const Face*>, 6> contact_faces_;        // into faces_
    std::map<std::string, std::pair<std::size_t, std::size_t>> by_name_, by_id_;  // (direction, index)
    std::map<std::string, FaceTable> reach_;                       // by launch top
    std::map<std::string, MissingFloor> missing_floor_;            // by top
    std::map<std::string, const Face*> missing_by_name_;           // into missing_floor_
    std::vector<Projected> projected_;                             // every face, for table_at
    double lowest_top_ = 0.;                                       // the lowest top's plane, for table_at
    // Pretend faces' tables by (face, feet), built on first use (the search is single-threaded; nodes stay put).
    mutable std::map<std::pair<std::string, double>, FaceTable> raised_;
    mutable std::map<std::pair<double, bool>, std::shared_ptr<const Trace>> free_;  // free_trace's, by (feet, jumping)
};

// The scene's geometry with its face table: collisionScene solids, each named by the block whose solidIndex it is.
// Decoding a scene calls it once.
std::shared_ptr<const SceneGeometry> build_scene_geometry(const Scene& scene);
// The scene's face table (Scene::geometry); fails when the scene has none.
const SceneGeometry& scene_geometry(const Scene& scene);

}  // namespace pkc
