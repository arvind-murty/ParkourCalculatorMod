# Scene surfaces

[surfaces.hpp](../../native/cpp/include/pkc/spatial/surfaces.hpp) holds `SceneGeometry`: the scene's collision solids
expanded into player space (half the player's width on X and Z, the body height below), the face table
below with each face's properties (edges, touching faces, step neighbours), and each launch's
[reachable-faces table](OBSTACLE_RELEVANCE.md). `face_sides` gives the free sides around a face's cover, which
[avoidance](AVOIDANCE_PASSAGES.md) builds on. `build_scene_geometry(scene)` builds it
from a normalized scene's `collisionScene` solids, naming each solid by the block whose `solidIndex` it is (a scene
block is one box, so one solid). Decoding a collision scene builds it once and stores it on the scene
(`Scene::geometry`, shared by the scene's copies, never saved); everything reads it there through
`scene_geometry(scene)`. `prepare_scene` checks once that every solid lies inside the collision scene's bounds. The
table is never copied: faces point at one another.

## Faces

A face is one connected contact surface of the expanded solids in one direction (axis X, Y or Z, outward sign -1 or
+1): a top (Y+), an underside (Y-) or a side. `sign` is the face's outward normal, minus the motion direction: a
landing uses a top, a ceiling hit an underside. Faces are built once per scene over every solid by the same algorithm
as `contact_options` below. Each holds:

- `name`, unique in the scene; `id`, `surface:<geometry key of axis, sign, plane, cover>`;
- `axis`, `sign`, `plane` and the sorted member solids (building data: only the table and block tops read them);
- `cover`: the face's connected component, clipped by every solid that crosses the plane and not eroded, as its
  maximal rectangles `[u0, v0, u1, v1]` in tangent coordinates (X: Y, Z; Y: X, Z; Z: X, Y). They may overlap; a
  point strictly inside the face is strictly inside one of them (split into disjoint strips, a point on the line
  between two strips would be strictly inside neither);
- `regions`: the placement options, each cover rectangle less the solver clearance (`kSolverMargin`) on its
  horizontal tangent axes, sorted. They are the eroded face's largest rectangles (a rectangle inside the eroded face
  grows back to one inside the face), so a convex face has one and an L-shaped face its two whole arms, overlapping in
  the corner: generation makes each its own program (a move onto the face is one program per reachable rectangle,
  its rows in the profile), so a choice is between the largest options, never between pieces of one. A piece thinner than
  0.006 on a side is dropped, as a canonical cover's strips are. The cover's union is eroded, so the seam between
  touching members stays inside one region and every edge keeps the clearance, one a neighbour clips included (every
  solve constraint stays that far inside what it plans). A side face's vertical extent
  is not eroded. A face too narrow to stand inside has empty `regions` and is still a face;
- `closed`: per cover rectangle, whether each of its `[u0, v0, u1, v1]` edges is closed. An edge where another block
  hides the face is closed (a point exactly there touches the face: feet on a block at the height of a wall resting
  beside it, or pressed against that wall over the block's top); a member's own edge is open (feet on a block's top
  are not at its sides' height, nor beside it on its top). An own edge and a hidden edge facing the same way never
  share a line: they differ by the half-width or the body height.

Coplanar faces merge when their player-space rectangles are less than the minimum free width (0.012) apart, so flush
neighbours of one height share one top. A top cut fully across by a block resting on it is two faces with the same
members; a notch that leaves it connected keeps one face of several rectangles. Coverage bounds do not clip faces.

Names: the member blocks' ids, sorted by code point and joined by `+` (`b19+b20`); then ` under` for an underside or
` X+`, ` X-`, ` Z+`, ` Z-` for a side (outward normal), nothing for a top; then, when one direction has several faces
of that name, `#1`, `#2`, ... on every one of them, ordered by plane, then the cover's lowest world X, Z and Y
(`b0#1`, `b0#2`). Block ids contain no space, `+` or `#` (the scene input refuses them), so names never collide.

Lookups: `faces(axis, sign)` (every face), `contact_faces(axis, sign)` (those with `regions`, which the generators
offer), `face(name)`, `find_face(name)`, `face_by_id(id)` and `block_top(block)` (the top of a block the scene input
declares: an anchor, the start or the goal). `all_faces()` lists the table for reports (`spatial/surface_records.hpp`
writes every field but the members: a name already joins its blocks' ids), and `table_id()` is its digest.

## Edges, sides and walls

The solver reads a face's geometry from the table only (blocks are read in the scene input and while building it).
The table stores each face's properties once, when it is built, and they point into it:
- `Face::edges`: a top's or underside's cover boundary as maximal straight edges facing ±x/±z (`edges(face)` builds
  them). A seam between flush members is no edge; a neighbour's cut is one.
- `Edge::sides`: the side faces facing the edge's way on its line whose cover overlaps it. A step's, blip's or
  grind's entry edge needs a side exposed at the feet (a cover rectangle spanning that height, just inside the face's
  plane); a convex corner is an X edge and a Z edge meeting at a cover vertex, each with a side there at that height.
  A side's run (corner tangent rows) is its edge.
- `Edge::walls` and `blocked(edge, y)`: the side faces facing back across the edge on its line, and the parts of the
  edge they wall off for feet at `y` (a cover rectangle at that height, `at_height`: a closed height edge counts, so a
  block resting on a top walls its edge); `open_parts(edge, y)` is the rest of the edge. `ways_off` reads it.
- `ways_off(face)`: the ways to leave a top or underside: the free rectangles around its whole cover (`face_sides`)
  that touch an edge (`touched_edges`) where it is open at the face's plane (its edges are there), each cut back along
  that edge where its open part ends at a wall. A notch touched by several edges is one way. A neighbour that clips the
  face stands at its plane along the whole clipped edge, so a clipped edge is no way; a wall ends part-way along an edge
  only where a neighbour touches the face without clipping it. Other faces inside a way are not checked: a hit there is
  repaired. The face table works them out once a face (`Face::ways`).
  `leave_sets(face, ways, next, midpoint)` (constraints/contacts) orders them toward the region the player must reach
  next by each way's `way_class` (forward, side or backward, `leave_class` over the lines it crosses; the transfer
  table's landing groups use `leave_class` over the lines a way crosses from the launch rectangle the player leaves,
  the same classes on a face of one rectangle), `open_ways` keeps every way of the first set with one in reach, and
  `way_rows` gives a way's rows; the run-off walk-off leaves its launch face this way, and the repair a hit top or underside (a low ceiling over a
  step's take-off included). Stepping entries (a step's, slab boost's, blip's, blip-up's and grind's) come in by a way
  instead: each way that shares an edge exposed at the feet with the rectangle entered (`borders`), that edge's row first.
- `Face::touching`: faces whose covers touch in player space (encounter groups grow through them).
- `SceneGeometry::missing_floor`: for a top that is no plain rectangle, the low walls on its edges beside the parts of its
  box with no floor, and those parts as tops ([missing floor](AVOIDANCE_PASSAGES.md#missing-floor)). They are found by
  name but are in no list, reach table or table id.
- `contact_region(face, rectangle)`: a cover rectangle as the feet positions whose body reaches the plane.
- `overlaps(face, region)`: whether a region of tangent coordinates (a point, or a swept rectangle) touches the face:
  on each axis it overlaps a cover rectangle's open interval or meets a closed edge (all edges open: Minecraft's
  strict box overlap). `cover_rectangle(face, u, v)`: the lowest index of the rectangles holding a point.
Lines and lengths closer than `kEdgeTolerance` (0.006, the table's touching gap) are one: player-space coordinates of
different blocks differ by float noise.

`contact_options(axis, sign, clearance, members)` is the table's algorithm over chosen member solids, kept for ladder
geometry, which has no face table.

## Collision on faces

The scene check ([static_collision.cpp](../../native/cpp/src/scene/static_collision.cpp)) replays a candidate on the
face table: the player is its feet point and an obstacle is a face's cover, so the body is never expanded. Per tick it
moves the point Y, then X, then Z; each move stops at the nearest face facing against it, at or ahead of the point, that
`overlaps` the point, and the point then lies exactly on that face's plane. One of the two step rises moves the region of
the whole horizontal move at once, which can reach into a box from outside. So that one stops under the expanded boxes
themselves (`SceneGeometry::lowest_over`), also under one inside another's box, which is no face. The point
is inside an obstacle when the nearest top or underside at or below it holding its (x, z) is an underside (leaving a block
downward crosses its underside; an underside wins a tie with a top on its plane) and none is at its height (standing on a top or with the head at an underside is outside):
the start check and the sneak edge test (the feet moved by the step and one block down). Minecraft's rules otherwise stay: the step-up alternatives, sneak
edge steps, ladder carry and the scene bounds (each query region's body inside them).

Each tick's moves collide only with the reachable faces of the launch face, the top the current flight left
([obstacle relevance](OBSTACLE_RELEVANCE.md): `reach` by direction, trusting the per-tick speed limits): the top
under a grounded start (a cover rectangle holds the start point at its plane; a grounded start off a ladder with no
such top throws), then each top a move ends on (its last downward Y clip). A blip-up, corner blip or corner blip-up
ends grounded on no top: its case contact names the pretend face it leaves (`retained_launch`, the face and retained
height the search reads from the case event), whose table is measured from that height. A move whose own Y move lands on another top is redone with that top's reachable faces added: an
air step in that move rises at most 0.6 above the landing tick's start, and when that is above the launch face's
jump peak the start lies within 0.6 of the flight's apex, where a tick falls at most 0.31, so the lower top's reach
(its plane plus the jump rise) covers it. Without a launch face (an airborne start, and from a ladder tick to the next
landing) a tick collides with every face. An airborne tick past the launch table's `flight` throws: no flight in its
reach lasts longer. The start check and the sneak edge test read the same faces: every top or underside below a
grounded player's feet lies below the jump's peak and within one move of the launch face, so it is in its reach.

A scene contact names its face. Each generation type keeps its existing check, on faces: a landing's, ceiling hit's or
wall contact's last clip on its axis is on its face; a step ends on its face (a cover rectangle holds the final
point), and so does a normal step or slab boost, stepped to the case's plane, whichever side the move met: a lower block's
in front of the top makes the game step too; any other movement case (blip, blip-up, the corner cases, grind and step over)
stepped, a horizontal clip that triggered the step is on a side face along one of its face's edges, at that edge, and the
stepped height is the case's plane. A wall, ceiling, landing or step contact naming a face of another axis, side or plane is invalid. Ladder
geometry has no face table: its contacts carry their blocks' boxes and keep the blocks' check (the clip point in front
of one of the boxes, expanded, on the contact's plane). A collision in the reply names the face it met and the cover
rectangle holding where the move stopped; the repair tree keys its hits by them.

## Faces, not a merged box

Movement events name their face from the table (`face`; a flight case also its lower landing's `lowerFace`); a merged
face is never passed as a fictitious AABB or through an arbitrary first member. Plane-only dedup does not preserve
coverage, so a program's key includes the face and its rectangle's rows. A point-player physical face and its player-expanded
contact domain are not interchangeable: body expansion can bridge a physical gap between two faces, and nearby solids
can clip the player-valid region further.
