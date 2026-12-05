# Scene surfaces

[surfaces.hpp](../../native/cpp/include/pkc/spatial/surfaces.hpp) holds `SceneGeometry`: the scene's collision solids
expanded into player space (half the player's width on X and Z, the body height below), the faces of the face table
below, the touching groups of blocks, and the free sides [avoidance](AVOIDANCE_PASSAGES.md) builds around a hit
face's blocks. `scene_geometry(scene)` builds it
from a normalized scene's `collisionScene` solids, naming each solid by the block whose `solidIndex` it is (a scene
block is one box, so one solid). The gate, the generators' scene and the anchor scene each hold one.

## Faces

A face is one connected contact surface of the expanded solids in one direction (axis X, Y or Z, outward sign -1 or
+1): a top (Y+), an underside (Y-) or a side. `sign` is the face's outward normal, minus the motion direction: a
landing uses a top, a ceiling hit an underside. Faces are built once per scene over every solid by the same algorithm
as `contact_options` below. Each holds:

- `name`, unique in the scene; `id`, `surface:<geometry key of axis, sign, plane, cover>`;
- `axis`, `sign`, `plane` and the sorted member solids (with their raw `boxes`, used only by exact collision);
- `cover`: the face's connected component in tangent rectangles `[u0, v0, u1, v1]` (X: Y, Z; Y: X, Z; Z: X, Y),
  clipped by every solid that crosses the plane, not eroded;
- `regions`: the cover less the solver clearance (`kSolverMargin`) on its horizontal tangent axes. The cover's union
  is eroded, so the seam between touching members stays inside one region and every edge keeps the clearance, one a
  neighbour clips included (every solve constraint stays that far inside what it plans). A side face's vertical extent
  is not eroded. A face too narrow to stand inside has empty `regions` and is still a face;
- `closed` (side faces): per cover rectangle, whether its lower and upper height edges are closed. An edge where
  another block hides the face is closed (feet exactly there are at the face's height); a member's own bottom or top
  is open.

Coplanar faces merge when their player-space rectangles are less than the minimum free width (0.012) apart, so flush
neighbours of one height share one top. A top cut fully across by a block resting on it is two faces with the same
members; a notch that leaves it connected keeps one face of several rectangles. Coverage bounds do not clip faces.

Names: the member blocks' ids, sorted by code point and joined by `+` (`b19+b20`); then ` under` for an underside or
` X+`, ` X-`, ` Z+`, ` Z-` for a side (outward normal), nothing for a top; then, when one direction has several faces
of that name, `#1`, `#2`, ... on every one of them, ordered by plane, then the cover's lowest world X, Z and Y
(`b0#1`, `b0#2`). Block ids contain no space, `+` or `#` (the scene input refuses them), so names never collide.

Lookups: `faces(axis, sign)` (every face), `contact_faces(axis, sign)` (those with `regions`, which the generators
offer), `face(name)`, `find_face(name)`, `face_by_id(id)`, `faces_of(solid, axis, sign)` and `block_id(solid)`.
`faces_value()` serializes the table (members as block ids) for reports.

## Edges, sides and walls

The solver reads a face's geometry from the table only (blocks are read in the scene input and while building it):
- `edges(face)`: a top's or underside's cover boundary as maximal straight edges facing ±x/±z. A seam between flush
  members is no edge; a neighbour's cut is one.
- `SceneGeometry::sides(face, edge)`: the side faces facing the edge's way on its line whose cover overlaps it. Steps,
  blips, grinds and take-off ceilings test a side exposed at the feet (a cover rectangle spanning that height, just
  inside the face's plane); a convex corner is an X edge and a Z edge meeting at a cover vertex, each with a side there
  at that height. A side's run (corner tangent rows, corner ledges) is its edge.
- `SceneGeometry::blocked(edge, y)`: the parts of an edge walled off for feet at `y`, by side faces facing back across it
  whose cover rectangle is at that height (`at_height`: a closed height edge counts, so a block resting on a top walls
  its edge). Walk-offs use it for open sides and for whether a cover fills its bounding box.
- `SceneGeometry::touching_faces(face)`: faces whose covers touch in player space (encounter groups grow through them).
- `contact_region(face, rectangle)`: a cover rectangle as the feet positions whose body reaches the plane.
Lines and lengths closer than `kEdgeTolerance` (0.006, the table's touching gap) are one: player-space coordinates of
different blocks differ by float noise.

`contact_options(axis, sign, clearance, members)` is the table's algorithm over chosen member solids, kept for ladder
geometry, which has no face table.

## Solve scope

A solve scope's `modeledFaces` names faces; omitted, it models every solid. Given, its `solidIndices` (read only by
exact collision) are the named faces' members, contact checks keep only checks on named faces, and every selected
contact before `through` must name one.

## Members, not a merged box

Movement events name their face from the table (`face`; a flight case also its lower landing's `lowerFace`) and,
with full-scene checks, carry the member `boxes` of a contact for exact collision; a merged face is never passed as a
fictitious AABB or through an arbitrary first member. Plane-only dedup does not preserve coverage, so combination keys
include the face and regions. A point-player physical face and its player-expanded contact domain are not
interchangeable: body expansion can bridge a physical gap between two faces, and nearby solids can clip the
player-valid region further.
