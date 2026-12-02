#include "pkc/frame/guide_points.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <set>
#include <string>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/movement/contact_combinations.hpp"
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

constexpr std::int64_t kPillar = 1;  // the pillar's solid index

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

// Every row of the solved route maps to a guide point before the solve, and the tight ones sit on the scene's merged
// faces they name: a support point on an edge of its top face's region, an obstacle point's tight corners (the
// pillar's sides, which the route passes) at ends of those faces' regions.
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
    const SceneGeometry geometry(key(key(scene, "collisionScene"), "solids"));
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
        const Array& ids = items(key(point, "faces"));
        ASSERT_FALSE(ids.empty()) << dumps(point, false, true);
        auto named = [&](const FaceOption& option) {
            return std::any_of(ids.begin(), ids.end(), [&](const Value& id) { return as_text(id) == option.surface; });
        };
        const bool x = as_text(key(point, "axis")) == "X", lo = as_text(key(point, "side")) == "lo";
        if (kind == "obstacle") {
            // Its faces are the pillar's sides it holds the player beyond; a tight corner is an end of one of their
            // regions along the other horizontal axis, on its plane.
            for (const FaceOption& option : scene_contact_options(scene, geometry, x ? 0 : 2, lo ? 1 : -1))
                if (named(option)) EXPECT_TRUE(option.members == std::vector<std::int64_t>{kPillar}) << option.surface;
            for (const Value& corner : items(key(point, "corners"))) {
                bool end = false;
                for (const FaceOption& option : scene_contact_options(scene, geometry, x ? 0 : 2, lo ? 1 : -1)) {
                    if (!named(option)) continue;
                    for (const Value& r : option.regions) {  // (Y, Z) on an X face, (X, Y) on a Z face
                        const Array& rect = items(r);
                        const Value plane = option.plane;
                        for (const Value& e : x ? Array{rect[1], rect[3]} : Array{rect[0], rect[2]})
                            end = end || json_equal(corner, x ? array({plane, e}) : array({e, plane}));
                    }
                }
                EXPECT_TRUE(end) << dumps(point, false, true);
                ++corners;
            }
            continue;
        }
        // A support point's coordinate is an edge of its top face's region on the row's side.
        bool edge = false;
        for (const FaceOption& option : scene_contact_options(scene, geometry, 1, 1)) {
            if (!named(option)) continue;
            for (const Value& r : option.regions) {  // [x lo, z lo, x hi, z hi]
                const Array& rect = items(r);
                edge = edge || std::fabs(number(rect.at((x ? 0 : 1) + (lo ? 0 : 2))) - number(key(point, "coordinate"))) <= 1e-3;
            }
        }
        EXPECT_TRUE(edge) << dumps(point, false, true);
    }
    // The route passes the pillar round one of its corners.
    EXPECT_GT(corners, 0) << dumps(points, false, true);
}

// A side of the pillar is its expanded face on that axis, ending at the corners of its expanded box; a plane off the
// face is no side.
TEST(SideCornerTests, ASideEndsAtThePillarsExpandedCorners) {
    const Value scene = pillar_scene();
    const NumBox box = expanded(scene, text("pillar"));
    const std::int64_t solid = kPillar;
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

}  // namespace
}  // namespace pkc
