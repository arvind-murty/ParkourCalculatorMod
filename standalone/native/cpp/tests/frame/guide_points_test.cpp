#include "pkc/frame/guide_points.hpp"

#include <cmath>
#include <filesystem>
#include <set>
#include <string>

#include <gtest/gtest.h>

#include "pkc/scene/normalize.hpp"
#include "pkc/search/application.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/validation/numerical.hpp"
#include "codec.hpp"
#include "frame/records.hpp"
#include "search/dfs_state_records.hpp"
#include "support/numerics.hpp"
#include "support/search.hpp"
#include "support/spatial.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using frame::GuideKind;
using frame::GuidePoint;
using test::json;
using test::key;

#define REQUIRE_WORKER() \
    if (!std::filesystem::exists(test::worker())) GTEST_SKIP() << "No pkc_numerics_worker for the solve"

// A jump from the start onto the goal past a pillar floating in its straight line: the route goes around the pillar.
Object pillar_request() {
    Object request = test::flat_request();
    put(request, "blocks", json(R"([{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]},
                                    {"id": "pillar", "boxes": [[3.8, 1, -0.4, 4.2, 4, 0.4]]},
                                    {"id": "goal", "boxes": [[5, 0, -1, 6, 1, 1]]}])"));
    return request;
}

std::optional<RouteBest> solved_best(const Object& request) {
    const Value fixture = object({{"request", object(request)}, {"anchorSearch", json("{}")},
                                  {"settings", json(R"({"seconds": 20, "max_solver_calls": 40})")}});
    SolveCaseOptions options;
    options.worker = test::worker();
    const Value best = key(key(to_value(solve_case(fixture, options)), "result"), "best");
    if (is_null(best)) return std::nullopt;
    return codec::from_value<Incumbent>(best, "best").witness;
}

std::string text_of(const GuidePoint& point) { return canonical_json(codec::encode(point)); }

// The witness replayed on its rebuilt problem, as the independent replay does.
Candidate replayed(const Problem& problem, const Candidate& witness) {
    return witness.model == CandidateModel::relaxed_disk ? validate_controls(problem, witness.controls.value())
                                                         : validate(problem, witness.yaw);
}

// The low (`lo`) or high bound of a top face's cover on `axis`.
double cover_bound(const Face& face, Axis axis, bool lo) {
    const std::size_t u = axis == Axis::x ? 0 : 1;
    double out = lo ? INFINITY : -INFINITY;
    for (const Rect& r : face.cover) out = lo ? std::min(out, r[u]) : std::max(out, r[u + 2]);
    return out;
}

// Every row of the solved route maps to a guide point before the solve, by its name, and the tight ones sit on their
// faces: a support or start point on its top face's edge on the row's side, an obstacle point's tight corners (the
// pillar, which the route passes) at corners of the pillar's expanded box.
// Disabled: guide_points is stale research code (owner, 2026-12-20: left as is); it maps contact rows by the contacts'
// own regions, which generated contacts no longer carry.
TEST(TightGuidePointTests, DISABLED_SupportPointsLieOnTheirFaceAndObstaclePointsOnACorner) {
    REQUIRE_WORKER();
    const Scene scene = prepare_scene(object(pillar_request()));
    const SceneGeometry& geometry = scene_geometry(scene);
    const std::optional<RouteBest> best = solved_best(pillar_request());
    ASSERT_TRUE(best);
    const WitnessProblem rebuilt = witness_problem(scene, *best);
    ASSERT_TRUE(rebuilt.problem);
    const Candidate replay = replayed(*rebuilt.problem, best->candidate);
    ASSERT_EQ(replay.positions, best->candidate.positions);
    const std::vector<GuidePoint> before = frame::guide_points(scene, geometry, rebuilt.route, *rebuilt.problem);
    const std::vector<GuidePoint> points = frame::tight_guide_points(scene, geometry, rebuilt.route, *rebuilt.problem,
                                                                     replay, best->candidate.y.value());
    // The guide point of a row, without what only the solve decides: its slack and which corners are tight.
    auto row_point = [](GuidePoint point) {
        point.slack.reset();
        point.corners.reset();
        return text_of(point);
    };
    std::set<std::string> rows;
    for (const GuidePoint& point : before) {
        // Unmapped rows are the movement cases' own, unnamed route rows and a contact's avoidance rows.
        if (point.kind == GuideKind::unmapped) {
            const std::string name = point.name.value_or("route");
            EXPECT_TRUE(name == "route" || name.rfind("case:", 0) == 0 || name.rfind("contact:avoid", 0) == 0 ||
                        name == "contact:reverse")
                << text_of(point);
        }
        rows.insert(row_point(point));
    }
    const Face &west = geometry.face("pillar X-"), &east = geometry.face("pillar X+"),
               &south = geometry.face("pillar Z-"), &north = geometry.face("pillar Z+");
    int corners = 0;
    for (const GuidePoint& point : points) {
        EXPECT_EQ(1u, rows.count(row_point(point))) << text_of(point);
        if (point.kind == GuideKind::obstacle) {
            for (const auto& [x, z] : point.corners.value()) {
                EXPECT_TRUE((x == west.plane || x == east.plane) && (z == south.plane || z == north.plane))
                    << text_of(point);
                ++corners;
            }
            continue;
        }
        if (point.kind != GuideKind::support && point.kind != GuideKind::start) continue;
        const Face& face = geometry.face(point.face.value());
        EXPECT_LE(std::fabs(cover_bound(face, point.axis, point.side == frame::GuideSide::lo) - point.coordinate),
                  1e-3)
            << text_of(point);
    }
    // The route passes the pillar round one of its corners.
    EXPECT_GT(corners, 0) << canonical_json(codec::encode(points));
}

// Two jumps, start -> mid -> goal, the goal off to +Z: each landing's point is the edge of its region toward the next
// point, the last one's toward the point past the route.
// Disabled: contact_guides is stale research code (owner, 2026-12-20: left as is); generated contacts no longer carry
// the regions it reads.
TEST(ContactGuideTests, DISABLED_EachLandingPointsAtTheEdgeTowardTheNextPoint) {
    REQUIRE_WORKER();
    Object request = test::flat_request();
    put(request, "blocks", json(R"([{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]},
                                    {"id": "mid", "boxes": [[5, 0, -1, 6, 1, 1]]},
                                    {"id": "goal", "boxes": [[8, 0, 1, 9, 1, 3]]}])"));
    const Scene scene = prepare_scene(object(request));
    const std::optional<RouteBest> best = solved_best(request);
    ASSERT_TRUE(best);
    const WitnessProblem rebuilt = witness_problem(scene, *best);
    const std::vector<frame::ContactGuide> guides = frame::contact_guides(rebuilt.route, {20.0, 2.5});
    std::vector<const frame::ContactGuide*> landings;
    for (const frame::ContactGuide& guide : guides)
        if (guide.kind == GuideKind::support && guide.face != "start") landings.push_back(&guide);
    ASSERT_EQ(2u, landings.size()) << canonical_json(codec::encode(guides));
    EXPECT_EQ("mid", landings[0]->face);
    EXPECT_EQ("goal", landings[1]->face);
    for (std::size_t i = 1; i < guides.size(); ++i) EXPECT_LE(guides[i - 1].tick, guides[i].tick);
    // The goal's point: its x+ edge, at z 2.5 (inside its z extent).
    EXPECT_EQ(landings[1]->region[2], landings[1]->point[0]);
    EXPECT_EQ(2.5, landings[1]->point[1]);
    // Mid's point: its x+ edge and its z+ edge, the corner toward the goal's point.
    EXPECT_EQ(landings[0]->region[2], landings[0]->point[0]);
    EXPECT_EQ(landings[0]->region[3], landings[0]->point[1]);
}

ConstraintRow row(ConstraintMode mode, Comparison cmp, double rhs) {
    ConstraintRow r;
    r.mode = mode;
    r.cmp = cmp;
    r.rhs = rhs;
    r.t1 = 1;
    return r;
}

// A side face's corners are its two ends at its plane; a row across it meets it at one end; a top face's corners on a
// walk-off row are the ends of its edge on the row's line.
TEST(FaceCornerTests, SideEndsEndsAcrossAndTopEdges) {
    const Scene scene = prepare_scene(object(pillar_request()));
    const SceneGeometry& geometry = scene_geometry(scene);
    const Face &west = geometry.face("pillar X-"), &south = geometry.face("pillar Z-"),
               &north = geometry.face("pillar Z+");
    EXPECT_EQ((std::vector<frame::Point>{{west.plane, south.plane}, {west.plane, north.plane}}),
              frame::face_corners(west, {}, row(ConstraintMode::x, Comparison::less_equal, west.plane - 1e-4)));
    EXPECT_EQ((std::vector<frame::Point>{{west.plane, north.plane}}),
              frame::face_corners(west, {}, row(ConstraintMode::z, Comparison::greater_equal, north.plane + 1e-4)));
    EXPECT_TRUE(frame::face_corners(west, {}, row(ConstraintMode::z, Comparison::greater_equal, north.plane + 0.5))
                    .empty());
    const Face& start = geometry.block_top("start");
    const double edge = cover_bound(start, Axis::x, false);
    const std::vector<frame::Point> walk_off =
        frame::face_corners(start, {}, row(ConstraintMode::x, Comparison::greater_equal, edge + 1e-4));
    ASSERT_EQ(2u, walk_off.size());
    EXPECT_EQ(edge, walk_off[0][0]);
    EXPECT_EQ(cover_bound(start, Axis::z, true), walk_off[0][1]);
    EXPECT_EQ(cover_bound(start, Axis::z, false), walk_off[1][1]);
}

// Tall b0 (z 0-1) and b2 (z 3-4) with low b1 between them (x 0-1) are one X+ face, with a gap above b1 between b0's
// part (z to 1.3) and b2's (z from 2.7). At feet 1.42 each of a gap corner's two rows meets the face at its own wall's
// end: z >= 1.3001 at b0's, z <= 2.6999 at b2's.
TEST(FaceCornerTests, EachRowOfAGapMeetsItsOwnWallsEnd) {
    const SceneGeometry geometry(test::boxes_of(json("[[0, 0, 0, 1, 4, 1], [0, 0, 1, 1, 1, 3], [0, 0, 3, 1, 4, 4]]")),
                                 {"b0", "b1", "b2"});
    const Face& face = geometry.face("b0+b1+b2 X+");
    const Face &near = geometry.face("b0 Z+"), &far = geometry.face("b2 Z-");
    const std::vector<std::size_t> at = frame::rectangles_at(face, 1.42);
    EXPECT_EQ((std::vector<frame::Point>{{face.plane, near.plane}}),
              frame::face_corners(face, at, row(ConstraintMode::z, Comparison::greater_equal, near.plane + 1e-4)));
    EXPECT_EQ((std::vector<frame::Point>{{face.plane, far.plane}}),
              frame::face_corners(face, at, row(ConstraintMode::z, Comparison::less_equal, far.plane - 1e-4)));
}

}  // namespace
}  // namespace pkc
