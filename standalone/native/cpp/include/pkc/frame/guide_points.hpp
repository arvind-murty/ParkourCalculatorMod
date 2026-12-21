// Guide points: the faces a route's X and Z rows bind, read off what built each row.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/numerics/model.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/validation/numerical.hpp"

namespace pkc::frame {

// A row binds when its slack is at most the search's side slack.
inline constexpr double kTightSlack = 1e-3;

using Point = std::array<double, 2>;  // [x, z]

// A route ground contact: the tick of its region rows, that region [x lo, z lo, x hi, z hi] and the top face.
struct GroundContact {
    std::int64_t tick = 0;
    Region region{};
    std::optional<std::string> face;
};

// The route's ground contacts (contact events onto a top face) in route order.
// Stale (owner, 2026-12-20: research only, left as is): it reads a contact's own regions, which generated contacts no
// longer carry (their programs' rows hold their rectangles), so it finds none on records made since.
std::vector<GroundContact> ground_contacts(const Route& route);

enum class GuideKind { obstacle, support, ceiling, wall, start, unmapped };
enum class GuideSide { lo, hi };  // the row bounds the player from below (GE) or above (LE)

// One single-tick X or Z inequality row as a guide point; its coordinate is the row's rhs. `face` is the one face the
// row is about; an obstacle point has `corners`, a tight point its `slack`.
struct GuidePoint {
    std::int64_t tick = 0;
    Axis axis = Axis::x;
    GuideSide side = GuideSide::lo;
    double coordinate{};
    std::optional<std::string> name;
    GuideKind kind = GuideKind::unmapped;
    std::optional<std::string> face;
    std::optional<std::vector<Point>> corners;
    std::optional<double> slack;
};

// Every single-tick X or Z inequality row of `problem` (compiled from `route`) as a guide point, before any solve: the
// rows that can turn tight. One per distinct row, in wall order. The kind and face come from the row's name, never
// from geometry near it:
// - obstacle: a row that holds the player off a face: 'avoidance:<face>' (a hit face) and 'walk_off:<face>' (the
//   launch top), with the face's corners on the row's side (face_corners over its whole cover).
// - support, ceiling or wall: a region row ('contact:region') of a route contact event on a top face (a landing or a
//   step), an underside or a side face, with the event's face.
// - start: a start region row ('initial:0:<axis>:lo|hi'), with the start face.
// - unmapped otherwise (named movement cases, unnamed route rows, a contact's avoidance rows), with no face.
// Stale for support, ceiling and wall rows (research only, left as is): it matches them to a contact by the contact's
// own regions, which generated contacts no longer carry, so on records made since they are unmapped.
std::vector<GuidePoint> guide_points(const Scene& scene, const SceneGeometry& geometry, const Route& route,
                                     const Problem& problem);

// A route contact as a guide: its kind (support, ceiling or wall), the tick of its first region rows, that region
// [x lo, z lo, x hi, z hi] (absent where a side is unbounded), its face and its point.
struct ContactGuide {
    GuideKind kind = GuideKind::support;
    std::int64_t tick = 0;
    std::array<std::optional<double>, 4> region;
    std::optional<std::string> face;
    Point point{};
};

// The route's contacts as distinct guide points, in tick order: each contact event (a landing or step on a top face,
// an underside, a side face) with its point: the region's point nearest the next contact's point, the last one's
// nearest `beyond` (the guide point past the sequence), over the region's rectangles as the search places it
// (pkc::contact_point, unclipped). A landing's point is the edge of its region toward where the
// route goes next.
// Stale (owner, 2026-12-20: research only, left as is): it reads a contact's own regions, which generated contacts no
// longer carry (their programs' rows hold their rectangles), so it finds none on records made since; an older record's
// regions have no rows in its profile, so contact_point fails on them.
std::vector<ContactGuide> contact_guides(const Route& route, const Point& beyond);

// The guide points whose rows are tight at `replay` (a replay of the witness on `problem`), with the witness's
// vertical positions `y`, each with its slack. An obstacle point keeps the corners of its face at the witness's height
// that the player is at or past, or reaches before the next tick, whichever tick it binds at; a face pressed only along
// its middle keeps none.
std::vector<GuidePoint> tight_guide_points(const Scene& scene, const SceneGeometry& geometry, const Route& route,
                                           const Problem& problem, const Candidate& replay,
                                           const std::vector<double>& y);

// The cover rectangles of a side face at the height of feet at `feet` (at_height).
std::vector<std::size_t> rectangles_at(const Face& face, double feet);

// The corners [x, z] a player passes `face` around. A side face: the two ends of its cover rectangles `rectangles`
// (every one when empty) along its horizontal tangent, at its plane; with a `row` across the face (past one of its
// ends or in a gap), only the rectangle ends on the row's line within kEdgeTolerance. A top or underside: with `row`
// (an X or Z row holding the player beyond the face's edge), the two ends of its edges on the row's line within
// kEdgeTolerance; else the corners of the rectangles. Empty when nothing matches.
std::vector<Point> face_corners(const Face& face, const std::vector<std::size_t>& rectangles,
                                const std::optional<ConstraintRow>& row = std::nullopt);

}  // namespace pkc::frame
