#include "pkc/scene/static_collision.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/compiler.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

const double kHalfWidth = f32(0.6) / 2;  // half the player's width

using test::deadline_after;
using test::check_budget;
using test::compile;
using test::scene_check;

bool feasible(const Value& checked) { return is_truthy(key(checked, "feasible")); }

Value r(double v) { return real(v); }
Value i(std::int64_t v) { return integer_value(v); }
Value point(const Value& x, const Value& y, const Value& z) { return array({x, y, z}); }

Value contact(std::int64_t state, std::int64_t axis, double plane, const Value& box) {
    return object({{"state", integer_value(state)}, {"axis", integer_value(axis)}, {"plane", real(plane)},
                   {"direction", integer_value(1)}, {"box", box}});
}

Value box_scene(const Value& solids) {
    Object scene = fields(json(R"({"version": 1, "profile": "minecraft-1.8.9", "bounds": [-5, -5, -5, 5, 10, 5]})"));
    put(scene, "solids", solids);
    return object(scene);
}

TEST(SharedContactTests, HitCancelsSprintWithCarriedAirFactor) {
    const Value route = json(R"({"sharedMovement": true, "inputs": {"forward": 0.98, "strafe": 0, "sprint": true,
                                 "incomingSprint": true, "force45": true}})");
    Object plan = fields(json(R"({"grounded": [false, false, false, false, false], "jump": [false, false, false, false, false],
                                  "sceneContacts": [{"state": 1, "axis": 0}]})"));
    const Value compiled = compile(route, object(plan), 5);
    const Value movement = key(compiled, "movement");
    EXPECT_TRUE(json_eq(json("[true, false, true, true, true]"), key(movement, "sprinting")));
    EXPECT_TRUE(json_eq(json("[true, true, false, true, true]"), key(movement, "airSprinting")));
    const Value magnitude = key(compiled, "magnitude");
    EXPECT_LT(num(items(magnitude).at(2)).value, num(items(magnitude).at(1)).value);
    put(plan, "sceneContacts", array({}));
    const Value avoided = compile(route, object(plan), 5);
    const Value avoided_movement = key(avoided, "movement");
    bool all = true;
    for (const Value& s : items(key(avoided_movement, "sprinting"))) all = all && is_truthy(s);
    EXPECT_TRUE(all);
}

// A grounded route that runs past its face's player-space edge is rejected by the replay's per-tick ground check, so the
// start, like every face, needs no support rows of its own; on an L-shaped face the missing corner is not support. Each
// tick sweeps Y first, so the tick after leaving the face is the one that falls.
TEST(SharedContactTests, ReplayRejectsGroundedTicksOffTheFace) {
    const double fall = -0.0784000015258789;  // the grounded vertical move, clipped back to the top
    auto run = [&](const Value& scene, double x0, double z0, double dx, double dz) {
        Array positions, movement;
        for (int t = 0; t <= 3; ++t) positions.push_back(point(r(x0 + t * dx), i(1), r(z0 + t * dz)));
        for (int t = 0; t < 3; ++t) movement.push_back(point(r(dx), r(fall), r(dz)));
        return feasible(scene_check(scene, array(positions), array(movement), json("[true, true, true, true]"), 5));
    };
    const Value block = box_scene(json("[[0, 0, 0, 1, 1, 1]]"));
    EXPECT_TRUE(run(block, .2, .5, .3, 0));    // ends at x 1.1, inside the expanded edge 1.3
    EXPECT_FALSE(run(block, .2, .5, .6, 0));   // x 1.4 at tick 2, past the edge 1.3, so tick 3 falls
    const Value l_shape = box_scene(json("[[0, 0, 0, 2, 1, 1], [0, 0, 1, 1, 1, 2]]"));
    EXPECT_TRUE(run(l_shape, .2, 1.5, .3, 0));    // along the arm at z 1.5, ends at x 1.1
    EXPECT_FALSE(run(l_shape, .5, 1.6, .5, .1));  // into the missing corner (x 1.5, z 1.8) at tick 2
}

TEST(SharedContactTests, RawWallClipAndOutwardFollowingMovement) {
    const Value box = json("[1, 0, -1, 2, 5, 1]");
    const Value scene = box_scene(array({box}));
    const double plane = 1 - kHalfWidth;
    const Value positions = array({point(r(.5), i(2), i(0)), point(r(plane), i(2), i(0)), point(r(plane - .1), i(2), i(0))});
    const Value movement = json("[[0.4, 0, 0], [-0.1, 0, 0]]");
    const Value contacts = array({contact(1, 0, plane, box)});
    const Value ground = json("[false, false, false]");
    const Value checked = scene_check(scene, positions, movement, ground, 5, contacts);
    EXPECT_TRUE(feasible(checked)) << canonical_json(checked);
    EXPECT_FALSE(feasible(scene_check(scene, positions, movement, ground, 5)));
    const Value touch = array({point(r(plane - .5), i(0), i(0)), point(r(-.1), i(0), i(0))});
    EXPECT_FALSE(feasible(scene_check(scene, positions, touch, ground, 5, contacts)));
    const Value late = array({contact(2, 0, plane, box)});
    EXPECT_FALSE(feasible(scene_check(scene, positions, movement, ground, 5, late)));
}

TEST(SharedContactTests, FiniteFaceAndNearerWallRejectSelectedHit) {
    const Value box = json("[1, 0, -1, 2, 5, 1]");
    const double plane = 1 - kHalfWidth;
    const Value contacts = array({contact(1, 0, plane, box)});
    const Value ground = json("[false, false]");
    Value checked = scene_check(box_scene(array({box})), array({point(r(.5), i(2), i(3)), point(r(plane), i(2), i(3))}),
                                json("[[0.4, 0, 0]]"), ground, 5, contacts);
    EXPECT_FALSE(feasible(checked));
    checked = scene_check(box_scene(array({json("[0.9, 0, -1, 1, 5, 1]"), box})), array({point(r(.5), i(2), i(0)), point(r(plane), i(2), i(0))}),
                          json("[[0.4, 0, 0]]"), ground, 5, contacts);
    EXPECT_FALSE(feasible(checked));
}

TEST(SharedContactTests, PairedContactsUseNewXForZAndRepeatedHitIsRejected) {
    const Value xwall = json("[1, 0, -1, 2, 5, 2]"), zwall = json("[0.9, 0, 1, 2, 5, 2]");
    const Value scene = box_scene(array({xwall, zwall}));
    const double plane = 1 - kHalfWidth;
    const Value contacts = array({contact(1, 0, plane, xwall), contact(1, 2, plane, zwall)});
    Array positions{point(r(.5), i(2), r(.5)), point(r(plane), i(2), r(plane)), point(r(plane - .1), i(2), r(plane - .1))};
    const Value ground = json("[false, false, false]");
    Value checked = scene_check(scene, array(positions), json("[[0.4, 0, 0.4], [-0.1, 0, -0.1]]"), ground, 5, contacts);
    EXPECT_TRUE(feasible(checked)) << canonical_json(checked);
    positions[2] = positions[1];
    checked = scene_check(scene, array(positions), json("[[0.4, 0, 0.4], [0.1, 0, 0.1]]"), ground, 5, contacts);
    EXPECT_FALSE(feasible(checked));
}

using test::almost_equal;
using test::replaced;
using test::coefficient_request;

// The coefficient compile of a route and plan.
Value compile(const Value& route, const Value& plan) { return compile_coefficients(coefficient_request(route, plan)); }

// The compiler's scene check (5 s budget) with `contract`.
Value check(const Value& scene, const Value& positions, const Value& movement, const Value& ground,
            const Value& contacts, const Object& contract = {}) {
    for (const auto& [name, _] : contract)
        if (name != "sneak" && name != "ladderTicks" && name != "velocities" && name != "friction")
            throw std::invalid_argument("Unsupported scene contract");
    Object message{{"action", text("sceneCheck")}, {"scene", scene},        {"positions", positions},
                   {"movement", movement},         {"expectedGround", ground}, {"contacts", contacts}};
    for (const auto& [name, v] : contract) put(message, name, v);
    return check_scene(object(message), 5.);
}

// ---- ladder scene checks and the ladder coefficient compile; tests/coefficients_test.cpp holds the recorded replies.

TEST(LadderBridgeTests, SharedCompilerRealizesSneakAndRepeatedWallSprintLoss) {
    const Value route = json(R"({"sharedMovement": true, "inputs": {"forward": 0.98, "strafe": 0, "sprint": true,
                                 "incomingSprint": true, "force45": true}})");
    const Value plan = json(R"({"grounded": [false, false, false, false], "jump": [false, false, false, false],
                                "sneak": [false, true, false, false], "ladderTicks": [true, true, true, true, true],
                                "sceneContacts": [{"state": 1, "axis": 0}, {"state": 2, "axis": 0}, {"state": 3, "axis": 0}]})");
    const Value result = compile(route, plan);
    const Value movement = key(result, "movement");
    EXPECT_TRUE(almost_equal(num(items(key(movement, "moveForward")).at(1)).value, .3 * .98));
    EXPECT_TRUE(json_eq(json("[true, false, false, false]"), key(movement, "sprinting")));
    EXPECT_TRUE(json_eq(json("[true, true, false, false]"), key(movement, "airSprinting")));
}

TEST(LadderBridgeTests, SceneChecksOccupancySneakAndActualClimbVelocity) {
    const double plane = 1 - kHalfWidth;
    const Value box = json("[1, 0, -1, 2, 5, 2]");
    Object scene_fields = fields(json(R"({"version": 1, "profile": "minecraft-1.8.9", "bounds": [-5, -5, -5, 5, 10, 5],
                                          "ladders": [[0, 1, 0], [0, 2, 0]]})"));
    put(scene_fields, "solids", array({box}));
    const Value scene = object(scene_fields);
    const Value positions = array({json("[0.6, 2, 0.5]"), array({real(plane), integer_value(2), real(.5)})});
    const Value contacts = array({object({{"state", integer_value(1)}, {"axis", integer_value(0)}, {"plane", real(plane)},
                                          {"direction", integer_value(1)}, {"boxes", array({box})}})});
    const Value contract = object({{"ladderTicks", json("[true, true]")},
                                   {"sneak", json("[true]")},
                                   {"velocities", array({json("[0, 0, 0]"), array({integer_value(0),
                                                                                   real((.2 - .08) * .9800000190734863),
                                                                                   integer_value(0)})})},
                                   {"friction", json("[0.91]")}});
    const Value ground = json("[false, false]");
    const Value checked = check(scene, positions, json("[[0.15, 0, 0]]"), ground, contacts, fields(contract));
    EXPECT_TRUE(feasible(checked)) << canonical_json(checked);
    Value wrong = replaced(contract, {"velocities", "1", "1"}, integer_value(0));
    EXPECT_FALSE(feasible(check(scene, positions, json("[[0.15, 0, 0]]"), ground, contacts, fields(wrong))));
    wrong = replaced(contract, {"ladderTicks", "1"}, boolean(false));
    EXPECT_FALSE(feasible(check(scene, positions, json("[[0.15, 0, 0]]"), ground, contacts, fields(wrong))));
    EXPECT_FALSE(feasible(check(scene, positions, json("[[0.3, 0, 0]]"), ground, contacts, fields(contract))));
}

TEST(LadderBridgeTests, CoplanarClimbPartsRequireTheDeclaredFacePlaneAndOverlap) {
    const Value lower = json("[1, 0, -1, 2, 2, 2]"), upper = json("[1, 2, -1, 2, 4, 2]");
    Object scene_fields = fields(json(R"({"version": 1, "profile": "minecraft-1.8.9", "bounds": [-5, -5, -5, 5, 10, 5]})"));
    put(scene_fields, "solids", array({lower, upper}));
    const Value scene = object(scene_fields);
    const double plane = 1 - kHalfWidth;
    const Value positions = array({json("[0.6, 1.8, 0.5]"), array({real(plane), real(1.8), real(.5)})});
    const Value movement = json("[[0.15, 0, 0]]");
    const Value contact = object({{"state", integer_value(1)}, {"axis", integer_value(0)}, {"plane", real(plane)},
                                  {"direction", integer_value(1)}, {"boxes", array({upper})}});
    const Value ground = json("[false, false]");
    const Value checked = check(scene, positions, movement, ground, array({contact}));
    EXPECT_TRUE(feasible(checked)) << canonical_json(checked);
    const Value wrongs = json("[[2, 2, -1, 3, 4, 2], [1, 4, -1, 2, 5, 2], [1, 2, 3, 2, 4, 4]]");
    for (const Value& wrong : items(wrongs)) {
        SCOPED_TRACE(canonical_json(wrong));
        const Value changed = object(with(fields(contact), "boxes", array({wrong})));
        EXPECT_FALSE(feasible(check(scene, positions, movement, ground, array({changed}))));
    }
}

}  // namespace
}  // namespace pkc
