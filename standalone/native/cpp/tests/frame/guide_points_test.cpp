#include "pkc/frame/guide_points.hpp"

#include <cmath>
#include <filesystem>
#include <set>
#include <string>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/search/application.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/validation/numerical.hpp"
#include "schema.hpp"
#include "support/numerics.hpp"
#include "support/search.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::number;

#define REQUIRE_WORKER() \
    if (!std::filesystem::exists(test::worker())) GTEST_SKIP() << "No pkc_numerics_worker for the solve"

// A jump from the start onto the goal past a pillar floating in its straight line: the route goes around the pillar.
Value pillar_scene() {
    Object request = test::flat_request();
    put(request, "blocks", json(R"([{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]},
                                    {"id": "pillar", "boxes": [[3.8, 1, -0.4, 4.2, 4, 0.4]]},
                                    {"id": "goal", "boxes": [[5, 0, -1, 6, 1, 1]]}])"));
    return prepare_scene(object(request));
}

Value solved_best(const Value& scene) {
    const Value fixture = object({{"request", scene}, {"anchorSearch", json("{}")},
                                  {"settings", json(R"({"seconds": 20, "max_solver_calls": 40})")}});
    SolveCaseOptions options;
    options.worker = test::worker();
    return key(key(solve_case(fixture, options), "result"), "best");
}

// The expanded box of the scene block `id`.
NumBox expanded(const Value& scene, const Value& id) {
    for (const Value& b : items(key(scene, "blocks")))
        if (json_equal(key(b, "id"), id))
            return SceneGeometry(array({items(key(key(scene, "collisionScene"), "solids"))
                                            .at(static_cast<std::size_t>(as_int(key(b, "solidIndex"))))}))
                .boxes()
                .at(0);
    ADD_FAILURE() << dumps(id, false, true);
    return {};
}

// Every row of the solved route maps to a guide point before the solve, and the tight ones sit on their blocks: a
// support point on its block's expanded face on the row's side, an obstacle point's tight corners (the pillar, which
// the route passes) at corners of the pillar's expanded box.
TEST(TightGuidePointTests, SupportPointsLieOnTheirFaceAndObstaclePointsOnACorner) {
    REQUIRE_WORKER();
    const Value scene = pillar_scene();
    const Value best = solved_best(scene);
    ASSERT_FALSE(is_null(best));
    const Value rebuilt = witness_problem(scene, best);
    const Value candidate = key(best, "candidate");
    const Value replay = validate(key(rebuilt, "problem"), key(candidate, "yaw"));
    ASSERT_TRUE(json_equal(key(replay, "positions"), key(candidate, "positions")));
    const Value points = frame::tight_guide_points(scene, key(rebuilt, "route"), key(rebuilt, "plan"),
                                                   key(rebuilt, "problem"), replay, key(candidate, "y"));
    const Value before = frame::guide_points(scene, key(rebuilt, "route"), key(rebuilt, "plan"), key(rebuilt, "problem"));
    // The guide points of a row, without what only the solve decides: its slack and which corners are tight.
    auto row_point = [](const Value& point) {
        Object out;
        for (const auto& [k, v] : fields(point))
            if (k != "slack" && k != "corners") out.emplace_back(k, v);
        return dumps(object(std::move(out)), false, true);
    };
    std::set<std::string> rows;
    for (const Value& point : items(before)) {
        ASSERT_NE("unmapped", as_text(key(point, "kind"))) << dumps(point, false, true);
        rows.insert(row_point(point));
    }
    std::set<std::string> kinds;
    int corners = 0;
    for (const Value& point : items(points)) {
        EXPECT_EQ(1u, rows.count(row_point(point))) << dumps(point, false, true);
        const std::string kind = as_text(key(point, "kind"));
        kinds.insert(kind);
        ASSERT_NE("unmapped", kind) << dumps(point, false, true);
        const Array& blocks = items(key(point, "blocks"));
        ASSERT_EQ(1u, blocks.size()) << dumps(point, false, true);
        const NumBox box = expanded(scene, blocks.at(0));
        if (kind == "obstacle") {
            for (const Value& corner : items(key(point, "corners"))) {
                const double x = number(items(corner).at(0)), z = number(items(corner).at(1));
                EXPECT_TRUE((x == box[0].value || x == box[3].value) && (z == box[2].value || z == box[5].value))
                    << dumps(point, false, true);
                ++corners;
            }
            continue;
        }
        const int a = as_text(key(point, "axis")) == "X" ? 0 : 2;
        const double face = (as_text(key(point, "side")) == "lo" ? box[a] : box[a + 3]).value;
        EXPECT_LE(std::fabs(face - number(key(point, "coordinate"))), 1e-3) << dumps(point, false, true);
    }
    // The route passes the pillar round one of its corners.
    EXPECT_GT(corners, 0) << dumps(points, false, true);
}

// Two jumps, start -> mid -> goal, the goal off to +Z: each landing's point is the edge of its region toward the next
// point, the last one's toward the point past the route.
TEST(ContactGuideTests, EachLandingPointsAtTheEdgeTowardTheNextPoint) {
    REQUIRE_WORKER();
    Object request = test::flat_request();
    put(request, "blocks", json(R"([{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]},
                                    {"id": "mid", "boxes": [[5, 0, -1, 6, 1, 1]]},
                                    {"id": "goal", "boxes": [[8, 0, 1, 9, 1, 3]]}])"));
    const Value scene = prepare_scene(object(request));
    const Value best = solved_best(scene);
    ASSERT_FALSE(is_null(best));
    const Value rebuilt = witness_problem(scene, best);
    const Value beyond = json("[20.0, 2.5]");
    const Array guides = items(frame::contact_guides(scene, key(rebuilt, "route"), key(rebuilt, "plan"), beyond));
    // The take-off's floor comes first, then the landings.
    std::vector<const Value*> landings;
    for (const Value& guide : guides)
        if (as_text(key(guide, "kind")) == "support" && !json_equal(key(guide, "blocks"), json(R"(["start"])")))
            landings.push_back(&guide);
    ASSERT_EQ(2u, landings.size()) << dumps(array(guides), false, true);
    EXPECT_TRUE(json_equal(key(*landings[0], "blocks"), json(R"(["mid"])")));
    EXPECT_TRUE(json_equal(key(*landings[1], "blocks"), json(R"(["goal"])")));
    for (std::size_t i = 1; i < guides.size(); ++i)
        EXPECT_LE(as_int(key(guides[i - 1], "tick")), as_int(key(guides[i], "tick")));
    auto point = [](const Value& guide, int axis) { return number(items(key(guide, "point"))[axis]); };
    auto bound = [](const Value& guide, int side) { return number(items(key(guide, "region"))[side]); };
    // The goal's point: its x+ edge, at z 2.5 (inside its z extent).
    EXPECT_EQ(bound(*landings[1], 2), point(*landings[1], 0));
    EXPECT_EQ(2.5, point(*landings[1], 1));
    // Mid's point: its x+ edge and its z+ edge, the corner toward the goal's point.
    EXPECT_EQ(bound(*landings[0], 2), point(*landings[0], 0));
    EXPECT_EQ(bound(*landings[0], 3), point(*landings[0], 1));
}

// A side of the pillar is its expanded face on that axis, ending at the corners of its expanded box; a plane off the
// face is no side.
TEST(SideCornerTests, ASideEndsAtThePillarsExpandedCorners) {
    const Value scene = pillar_scene();
    const NumBox box = expanded(scene, text("pillar"));
    const std::int64_t solid = 1;
    const Value west = frame::side_corners(scene, solid, "X", false, box[0].value - 1e-4);
    EXPECT_TRUE(json_equal(array({array({real(box[0].value), real(box[2].value)}),
                                  array({real(box[0].value), real(box[5].value)})}),
                           west))
        << dumps(west, false, true);
    const Value north = frame::side_corners(scene, solid, "Z", true, box[5].value + 1e-4);
    EXPECT_TRUE(json_equal(array({array({real(box[0].value), real(box[5].value)}),
                                  array({real(box[3].value), real(box[5].value)})}),
                           north))
        << dumps(north, false, true);
    EXPECT_TRUE(is_null(frame::side_corners(scene, solid, "X", false, box[0].value - 0.5)));
}

// The corners of a box b, in x then z order.
std::set<std::pair<double, double>> box_corners(const NumBox& b) {
    return {{b[0].value, b[2].value}, {b[0].value, b[5].value}, {b[3].value, b[2].value}, {b[3].value, b[5].value}};
}

std::set<std::pair<double, double>> corner_set(const Value& corners) {
    std::set<std::pair<double, double>> out;
    for (const Value& c : items(corners)) out.emplace(number(items(c)[0]), number(items(c)[1]));
    return out;
}

TEST(ClusterCornerTests, ALoneSolidsCornersAreItsExpandedBoxsAndEndEverySide) {
    const Value scene = pillar_scene();
    const NumBox box = expanded(scene, text("pillar"));
    const Value corners = frame::cluster_corners(scene, 1, 2.);
    EXPECT_EQ(box_corners(box), corner_set(corners));
    for (const auto& [axis, lo, plane] : {std::tuple{"X", false, box[0].value}, std::tuple{"X", true, box[3].value},
                                          std::tuple{"Z", false, box[2].value}, std::tuple{"Z", true, box[5].value}})
        for (const Value& end : items(frame::side_corners(scene, 1, axis, lo, plane)))
            EXPECT_EQ(1u, corner_set(corners).count({number(items(end)[0]), number(items(end)[1])}));
}

// Touching blocks are one cluster: an L of two blocks has the L's five outer corners, not the boxes' eight or the
// bounding box's four.
TEST(ClusterCornerTests, AnLShapedClusterHasItsOuterCornersOnly) {
    Object request = test::flat_request();
    put(request, "blocks", json(R"([{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]},
                                    {"id": "goal", "boxes": [[12, 0, -1, 13, 1, 1]]},
                                    {"id": "long", "boxes": [[6, 1, 0, 8, 2, 1]]},
                                    {"id": "arm", "boxes": [[6, 1, 1, 7, 2, 2]]}])"));
    const Value scene = prepare_scene(object(request));
    const NumBox a = expanded(scene, text("long")), b = expanded(scene, text("arm"));
    std::int64_t solid = -1;
    for (const Value& block : items(key(scene, "blocks")))
        if (json_equal(key(block, "id"), text("long"))) solid = as_int(key(block, "solidIndex"));
    const std::set<std::pair<double, double>> expected{
        {a[0].value, a[2].value}, {a[3].value, a[2].value}, {a[3].value, a[5].value}, {b[3].value, b[5].value},
        {b[0].value, b[5].value}};
    EXPECT_EQ(expected, corner_set(frame::cluster_corners(scene, solid, 1.5)));
}

}  // namespace
}  // namespace pkc
