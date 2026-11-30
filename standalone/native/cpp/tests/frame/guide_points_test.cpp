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

// Every guide point of the solved route lies on a face of the blocks it names: a support point on its block's own
// expanded face on the row's side, an obstacle point on the obstacle's opposite face, which the player passes.
TEST(TightGuidePointTests, EachGuidePointLiesOnAFaceOfItsBlocks) {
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
    ASSERT_FALSE(items(points).empty());
    std::set<std::string> kinds;
    for (const Value& point : items(points)) {
        const std::string kind = as_text(key(point, "kind"));
        kinds.insert(kind);
        EXPECT_NE("unmapped", kind) << dumps(point, false, true);
        const bool x = as_text(key(point, "axis")) == "X", lo = as_text(key(point, "side")) == "lo";
        const double coordinate = number(key(point, "coordinate"));
        for (const Value& name : items(key(point, "blocks"))) {
            bool on_face = false;
            for (const Value& b : items(key(scene, "blocks"))) {
                if (!json_equal(key(b, "id"), name)) continue;
                const SceneGeometry geometry(array({items(key(key(scene, "collisionScene"), "solids"))
                                                        .at(static_cast<std::size_t>(as_int(key(b, "solidIndex"))))}));
                const NumBox& box = geometry.boxes().at(0);
                const int a = x ? 0 : 2;
                const bool min_face = kind == "support" ? lo : !lo;
                on_face = on_face || std::fabs((min_face ? box[a] : box[a + 3]).value - coordinate) <= 1e-2;
            }
            EXPECT_TRUE(on_face) << dumps(point, false, true);
        }
    }
    // The route passes the pillar at its face.
    EXPECT_TRUE(kinds.count("obstacle")) << dumps(points, false, true);
}

}  // namespace
}  // namespace pkc
