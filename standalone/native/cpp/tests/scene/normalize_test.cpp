#include "pkc/scene/normalize.hpp"

#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/scene/geometry.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/spatial.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

using Step = std::variant<std::string, std::size_t>;

// root with the value at `path` replaced.
Value assign(const Value& root, const std::vector<Step>& path, const Value& replacement, std::size_t depth = 0) {
    if (depth == path.size()) return replacement;
    if (const auto* name = std::get_if<std::string>(&path[depth])) {
        Object o = fields(root);
        put(o, *name, depth + 1 == path.size() ? replacement : assign(at(o, *name), path, replacement, depth + 1));
        return object(o);
    }
    Array a = items(root);
    const std::size_t i = std::get<std::size_t>(path[depth]);
    a.at(i) = assign(a[i], path, replacement, depth + 1);
    return array(a);
}

const Value& path_of(const Value& root, const std::vector<Step>& path) {
    const Value* v = &root;
    for (const Step& s : path)
        v = std::holds_alternative<std::string>(s) ? &key(*v, std::get<std::string>(s))
                                                   : &items(*v).at(std::get<std::size_t>(s));
    return *v;
}

Value scene() { return test::fixture("movement/obstacle-wide-neo.json"); }

TEST(ObstacleGeometryTests, CollisionBoxesDeriveSupportsAndSurviveNormalizationWithoutMutation) {
    const Value request = scene();
    const Value original = scene();
    const Value result = to_value(prepare_scene(request));
    EXPECT_TRUE(json_eq(original, request));
    EXPECT_TRUE(json_eq(to_value(prepare_scene(result)), result));
    EXPECT_TRUE(json_eq(path_of(request, {"blocks", std::size_t{1}, "boxes", std::size_t{0}}),
                      path_of(result, {"collisionScene", "solids", std::size_t{1}})));
    EXPECT_TRUE(json_eq(json("4"), path_of(result, {"blocks", std::size_t{1}, "top"})));
    EXPECT_TRUE(json_eq(json("1"), path_of(result, {"blocks", std::size_t{1}, "solidIndex"})));
}

TEST(ObstacleGeometryTests, RetiredLimitsAreDroppedAndUnknownFieldsAreRefused) {
    Object request = fields(scene());
    put(request, "movementSearch", json(R"({"types": ["normal"]})"));
    const Value plain = to_value(prepare_scene(object(request)));
    Object older = request;
    put(older, "maxJumps", integer_value(1));
    put(older, "maxPrefixes", integer_value(1));
    put(older, "maxTotalRunTicks", integer_value(0));
    put(older, "movementSearch",
        json(R"({"types": ["normal"], "maxPrefixes": 1, "maxQueuedPrefixes": 1, "maxChoicesPerType": 1})"));
    EXPECT_TRUE(json_eq(plain, to_value(prepare_scene(object(older)))));
    put(older, "movementSearch", json(R"({"types": ["normal"], "maxPrograms": 1})"));
    EXPECT_THROW(prepare_scene(object(older)), std::invalid_argument);
    put(request, "maxPrograms", integer_value(1));
    EXPECT_THROW(prepare_scene(object(request)), std::invalid_argument);
}

// A block is one box, and face names join block ids with '+' and add " X+" and "#n", so those ids are refused.
TEST(ObstacleGeometryTests, BlocksAreOneBoxWithIdsFreeOfFaceNameCharacters) {
    Value request = scene();
    Array boxes = items(path_of(request, {"blocks", std::size_t{1}, "boxes"}));
    boxes.push_back(json("[5, 0, 0.25, 6, 4, 0.75]"));
    try {
        prepare_scene(assign(request, {"blocks", std::size_t{1}, "boxes"}, array(boxes)));
        ADD_FAILURE() << "a two-box block was accepted";
    } catch (const std::invalid_argument& e) {
        EXPECT_NE(std::string::npos, std::string(e.what()).find("'wall' has 2 boxes")) << e.what();
    }
    for (const std::string id : {"a wall", "a+wall", "wall#0"}) {
        SCOPED_TRACE(id);
        try {
            prepare_scene(assign(request, {"blocks", std::size_t{1}, "id"}, text(id)));
            ADD_FAILURE() << "a reserved id was accepted";
        } catch (const std::invalid_argument& e) {
            EXPECT_NE(std::string::npos, std::string(e.what()).find("'" + id + "'")) << e.what();
        }
    }
}

TEST(ObstacleGeometryTests, AHundredBlockSceneIsPreparedWithItsFaceTable) {
    Value request = scene();
    Array blocks = items(key(request, "blocks"));
    for (int k = static_cast<int>(blocks.size()); k < 100; ++k) {  // separate 1x1x1 blocks on a grid below the scene
        const double x = -9 + 2 * (k % 10), z = -9 + 2 * (k / 10);
        blocks.push_back(object({{"id", text("pad" + std::to_string(k))},
                                 {"boxes", array({array({real(x), real(-8.), real(z), real(x + 1), real(-7.), real(z + 1)})})}}));
    }
    request = assign(request, {"blocks"}, array(blocks));
    const Scene prepared = prepare_scene(request);
    EXPECT_EQ(100u, prepared.blocks.size());
    const SceneGeometry& geometry = scene_geometry(prepared);
    EXPECT_EQ(1u, geometry.reachable(geometry.block_top("pad99").name).reach.count("pad99"));
}

TEST(ObstacleGeometryTests, GeometryRequiresVerticalBoundsCoverageAndConsistentSupports) {
    for (const std::string change : {"missing_bottom", "outside", "bad_support", "unsupported_medium", "incoming_hit"}) {
        SCOPED_TRACE(change);
        Value request = scene();
        if (change == "missing_bottom") {
            request = assign(request, {"blocks", std::size_t{1}, "boxes"}, json("[[1, 2, 3, 4]]"));
        } else if (change == "outside") {
            request = assign(request, {"geometryBounds", std::size_t{3}}, json("1"));
        } else if (change == "incoming_hit") {
            request = assign(request, {"initial", "previousHorizontalCollision"}, json("true"));
        } else {
            request = to_value(prepare_scene(request));
            if (change == "bad_support")
                request = assign(request, {"blocks", std::size_t{1}, "top"}, json("1"));
            else
                request = assign(request, {"collisionScene", "fluids"}, json("[[0, 0, 0]]"));
        }
        EXPECT_THROW(prepare_scene(request), std::invalid_argument);
    }
}

TEST(ObstacleGeometryTests, AGroundedStartMovesAtTheRestCarry) {
    // The fixture starts at rest; a grounded start at any other vertical velocity is a state the game never produces.
    const Scene rested = prepare_scene(scene());
    EXPECT_EQ(-kGravity * kYDrag, rested.initial.velocity[1]);
    for (const char* velocity : {"[0, 0, 0]", "[0, -0.0784, 0]", "[0, 0.42, 0]"}) {
        SCOPED_TRACE(velocity);
        EXPECT_THROW(prepare_scene(assign(scene(), {"initial", "velocity"}, json(velocity))), std::invalid_argument);
    }
}

TEST(ObstacleGeometryTests, BodyClearanceUsesTheHeadAndTheActualBottom) {
    const double half_width = f32(0.6) / 2, body_height = f32(1.8);  // HALF_WIDTH, BODY_HEIGHT
    const Value box = test::value_of(expanded_box(test::box_of(json("[1, 0, 1, 2, 4, 2]"))));
    const Value expected = array({Value{1 - half_width}, Value{-body_height}, Value{1 - half_width},
                                  Value{2 + half_width}, Value{std::int64_t{4}}, Value{2 + half_width}});
    EXPECT_TRUE(json_eq(expected, box));
}

}  // namespace
}  // namespace pkc
