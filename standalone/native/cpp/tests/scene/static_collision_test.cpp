#include "pkc/scene/static_collision.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "codec.hpp"
#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/constraints/variants.hpp"
#include "pkc/vertical.hpp"
#include "scene/static_collision_internal.hpp"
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
using test::scene_check;

bool feasible(const Value& checked) { return is_truthy(key(checked, "feasible")); }

Value r(double v) { return real(v); }
Value i(std::int64_t v) { return integer_value(v); }
Value point(const Value& x, const Value& y, const Value& z) { return array({x, y, z}); }

// A contact moving + along `axis` onto `face` (scene_check names solid i "s<i>").
Value contact(std::int64_t state, std::int64_t axis, double plane, const std::string& face) {
    return object({{"state", integer_value(state)}, {"axis", integer_value(axis)}, {"plane", real(plane)},
                   {"direction", integer_value(1)}, {"face", text(face)}});
}

Value box_scene(const Value& solids) {
    Object scene = fields(json(R"({"version": 1, "profile": "minecraft-1.8.9", "bounds": [-5, -5, -5, 5, 10, 5]})"));
    put(scene, "solids", solids);
    return object(scene);
}

// A shared-movement request over `ticks` airborne ticks, sprinting in, with sprint held and force45.
CoefficientRequest airborne_request(std::size_t ticks) {
    CoefficientRequest request{std::vector<bool>(ticks, false), std::vector<bool>(ticks, false),
                               InputPolicy{.98, 0., true, true, true}, true, {}, {}, false};
    return request;
}

TEST(SharedContactTests, HitCancelsSprintWithCarriedAirFactor) {
    CoefficientRequest request = airborne_request(5);
    request.contacts = {{1, 0}};
    const Coefficients compiled = compile_coefficients(request);
    EXPECT_EQ((std::vector<bool>{true, false, true, true, true}), compiled.movement.value().sprinting);
    EXPECT_EQ((std::vector<bool>{true, true, false, true, true}), compiled.movement.value().air_sprinting);
    EXPECT_LT(compiled.magnitude.at(2), compiled.magnitude.at(1));
    request.contacts.clear();
    const std::vector<bool> sprinting = compile_coefficients(request).movement.value().sprinting;
    EXPECT_TRUE(std::all_of(sprinting.begin(), sprinting.end(), [](bool s) { return s; }));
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

// The corner of a slab half a block high, at x -0.3 and z 2.3 in player space. A walk past it stays on the floor at full
// speed whichever side it meets first (owner, 2026-12-29); a jump's or a landing's X side is a corner case of its own.
TEST(SharedContactTests, AWalkPastALowCornerIsNoStep) {
    const double fall = -0.0784000015258789;
    // One tick from (x, from, z) by d along both axes, wanted to end at height `to`; on the ground, it plans the floor.
    auto tick = [&](const char* solids, double x, double z, double d, double from, double dy, double to, bool lands, bool leaves) {
        const Value floor = object({{"state", i(1)}, {"axis", i(1)}, {"plane", r(1)}, {"direction", i(-1)}, {"face", text("s0")}});
        return feasible(scene_check(box_scene(json(solids)), array({point(r(x), r(from), r(z)), point(r(x + d), r(to), r(z + d))}),
                                    array({point(r(d), r(dy), r(d))}), array({boolean(leaves), boolean(lands)}), 5,
                                    lands ? array({floor}) : array({})));
    };
    const char* slab = "[[-5, 0, -5, 5, 1, 5], [0, 1, 0, 2, 1.5, 2]]";
    EXPECT_TRUE(tick(slab, -.4, 2.2, .2, 1, fall, 1, true, true));    // the X side first
    EXPECT_TRUE(tick(slab, -.2, 2.4, -.2, 1, fall, 1, true, true));   // the Z side, which the X move clears
    EXPECT_FALSE(tick(slab, -.4, 2., .2, 1, fall, 1, true, true));    // ends over the slab: up on it, not on the floor
    EXPECT_FALSE(tick(slab, -.4, 2.2, .2, 1, .42, 1.42, false, true));   // a jump: its rise is cancelled
    EXPECT_TRUE(tick(slab, -.2, 2.4, -.2, 1, .42, 1.42, false, true));   // past the Z side: an ordinary jump
    EXPECT_FALSE(tick(slab, -.4, 2.2, .2, 1.1, -.3, 1, true, false));    // a landing: it keeps the height, a corner blip
    // Too tall to step onto, or no room to rise: the X side stops the player.
    EXPECT_FALSE(tick("[[-5, 0, -5, 5, 1, 5], [0, 1, 0, 2, 2, 2]]", -.4, 2.2, .2, 1, fall, 1, true, true));
    EXPECT_FALSE(tick("[[-5, 0, -5, 5, 1, 5], [0, 1, 0, 2, 1.5, 2], [-2, 2.9, 0, 2, 3.5, 4]]", -.4, 2.2, .2, 1, fall, 1, true, true));
}

// A lower block's side in front of a top starts the step onto it as well (owner, 2026-12-30): the player ends on the top.
TEST(SharedContactTests, AStepIsOntoTheTopItEndsOnWhicheverSideItMeets) {
    // Runs off the start's X- edge (x -0.3) and steps by `d` onto s2 (X+ side at -0.7375), s1 (at -0.6125) in front of it.
    auto step = [&](double low, double top, double dy, double d, double z, const char* kind) {
        const Value scene = box_scene(array({json("[0, 0, -2, 2, 1, 2]"), array({r(-1.2875), r(0), r(-.125), r(-.9125), r(low), r(.125)}),
                                             array({r(-1.5375), r(0), r(-1), r(-1.0375), r(top), r(1)})}));
        const Value floor = object({{"state", i(1)}, {"axis", i(1)}, {"plane", r(1)}, {"direction", i(-1)}, {"face", text("s0")}});
        const Value end = object({{"state", i(2)}, {"axis", i(1)}, {"plane", r(top)}, {"direction", i(-1)}, {"face", text("s2")}, {"movementCase", text(kind)}});
        const double fall = -0.0784000015258789;
        return feasible(scene_check(scene, array({point(r(-.27), r(1), r(z)), point(r(-.54), r(1), r(z)), point(r(-.54 - d), r(top), r(z))}),
                                    array({point(r(-.27), r(fall), r(0)), point(r(-d), r(dy), r(0))}),
                                    array({boolean(true), boolean(true), boolean(dy < 0)}), 5, array({floor, end})));
    };
    const double fall = -0.0784000015258789;
    for (const double z : {0., .7}) {  // toward s1, and beside it
        EXPECT_TRUE(step(.9375, 1.375, fall, .275, z, "normal_step")) << z;
        EXPECT_TRUE(step(1.45, 1.5, .42, .275, z, "slab_boost")) << z;
        EXPECT_FALSE(step(.9375, 1.375, fall, .15, z, "normal_step")) << z;  // short of the top
    }
}

// What the repair takes for a walk past a corner is what the replay lets past its X side.
TEST(SharedContactTests, WalksPastSaysWhatTheReplayDoes) {
    const std::array<double, 2> from{-.4, 2.2}, to{-.2, 2.4};
    ContactEvent floor;
    floor.axis = Axis::y, floor.direction = -1, floor.offset = 0, floor.plane = 1., floor.role = ContactRole::landing;
    const VariantProfile run{{true, true}, {floor}, {}, {}};
    const auto geometry_of = [](const Value& solids) {
        std::vector<Box> boxes;
        std::vector<std::string> ids;
        for (const Value& v : items(solids)) {
            boxes.push_back(codec::from_value<Box>(v, "box"));
            ids.push_back("s" + std::to_string(ids.size()));
        }
        return SceneGeometry(boxes, ids);
    };
    const auto lets_past = [&](const Value& solids) {
        const Value on = object({{"state", i(1)}, {"axis", i(1)}, {"plane", r(1)}, {"direction", i(-1)}, {"face", text("s0")}});
        return feasible(scene_check(box_scene(solids), array({point(r(from[0]), r(1), r(from[1])), point(r(to[0]), r(1), r(to[1]))}),
                                    json("[[0.2, -0.0784000015258789, 0.2]]"), json("[true, true]"), 5, array({on})));
    };
    struct Case {
        const char* what;
        double top;
        const char* ceiling;  // what is over the block, or nothing
        bool past;
    };
    for (const Case& c : std::vector<Case>{{"half a block high", 1.5, "", true},
                                           {"too high to step onto", 1.7, "", false},
                                           {"a ceiling over the start only", 1.5, ", [-2, 2.9, 0, -0.65, 3.5, 4]", false},
                                           {"a ceiling over the block only", 1.5, ", [0, 2.9, 0, 2, 3.5, 2]", false},
                                           {"a ceiling with room for the step", 1.5, ", [-2, 3.31, 0, 2, 4, 4]", true},
                                           {"a low ceiling elsewhere", 1.5, ", [-4, 2.9, -4, -2, 3.5, -2]", true}}) {
        SCOPED_TRACE(c.what);
        const Value solids = json("[[-5, 0, -5, 5, 1, 5], [0, 1, 0, 2, " + std::to_string(c.top) + ", 2]" + c.ceiling + "]");
        const SceneGeometry geometry = geometry_of(solids);
        EXPECT_EQ(c.past, lets_past(solids));
        EXPECT_EQ(c.past, walks_past(geometry, run, 0, 1., c.top, from, to));
    }
    // Only a run tick: a jump or a landing at the same corner is a case of its own (above), and so is a planned step.
    const SceneGeometry open = geometry_of(json("[[-5, 0, -5, 5, 1, 5], [0, 1, 0, 2, 1.5, 2]]"));
    EXPECT_FALSE(walks_past(open, {{true, false}, {}, {}, {}}, 0, 1., 1.5, from, to));
    EXPECT_FALSE(walks_past(open, {{false, true}, {floor}, {}, {}}, 0, 1.1, 1.5, from, to));
    EXPECT_FALSE(walks_past(open, {{true, true}, {floor}, {CaseEvent{}}, {}}, 0, 1., 1.5, from, to));
}

TEST(SharedContactTests, RawWallClipAndOutwardFollowingMovement) {
    const Value box = json("[1, 0, -1, 2, 5, 1]");
    const Value scene = box_scene(array({box}));
    const double plane = 1 - kHalfWidth;
    const Value positions = array({point(r(.5), i(2), i(0)), point(r(plane), i(2), i(0)), point(r(plane - .1), i(2), i(0))});
    const Value movement = json("[[0.4, 0, 0], [-0.1, 0, 0]]");
    const Value contacts = array({contact(1, 0, plane, "s0 X-")});
    const Value ground = json("[false, false, false]");
    const Value checked = scene_check(scene, positions, movement, ground, 5, contacts);
    EXPECT_TRUE(feasible(checked)) << canonical_json(checked);
    EXPECT_FALSE(feasible(scene_check(scene, positions, movement, ground, 5)));
    const Value touch = array({point(r(plane - .5), i(0), i(0)), point(r(-.1), i(0), i(0))});
    EXPECT_FALSE(feasible(scene_check(scene, positions, touch, ground, 5, contacts)));
    const Value late = array({contact(2, 0, plane, "s0 X-")});
    EXPECT_FALSE(feasible(scene_check(scene, positions, movement, ground, 5, late)));
}

TEST(SharedContactTests, FiniteFaceAndNearerWallRejectSelectedHit) {
    const Value box = json("[1, 0, -1, 2, 5, 1]");
    const double plane = 1 - kHalfWidth;
    const Value ground = json("[false, false]");
    Value checked = scene_check(box_scene(array({box})), array({point(r(.5), i(2), i(3)), point(r(plane), i(2), i(3))}),
                                json("[[0.4, 0, 0]]"), ground, 5, array({contact(1, 0, plane, "s0 X-")}));
    EXPECT_FALSE(feasible(checked));
    // The nearer wall s0 hides s1's whole X- face, so the contact names no face of the table: its plane decides.
    checked = scene_check(box_scene(array({json("[0.9, 0, -1, 1, 5, 1]"), box})), array({point(r(.5), i(2), i(0)), point(r(plane), i(2), i(0))}),
                          json("[[0.4, 0, 0]]"), ground, 5, array({contact(1, 0, plane, "s1 X-")}));
    EXPECT_FALSE(feasible(checked));
}

TEST(SharedContactTests, PairedContactsUseNewXForZAndRepeatedHitIsRejected) {
    // xwall hides zwall's Z- face beyond x 0.7: the player pressed against xwall at x 0.7 meets that hidden edge.
    const Value xwall = json("[1, 0, -1, 2, 5, 2]"), zwall = json("[0.9, 0, 1, 2, 5, 2]");
    const Value scene = box_scene(array({xwall, zwall}));
    const double plane = 1 - kHalfWidth;
    const Value contacts = array({contact(1, 0, plane, "s0 X-"), contact(1, 2, plane, "s1 Z-")});
    Array positions{point(r(.5), i(2), r(.5)), point(r(plane), i(2), r(plane)), point(r(plane - .1), i(2), r(plane - .1))};
    const Value ground = json("[false, false, false]");
    Value checked = scene_check(scene, array(positions), json("[[0.4, 0, 0.4], [-0.1, 0, -0.1]]"), ground, 5, contacts);
    EXPECT_TRUE(feasible(checked)) << canonical_json(checked);
    positions[2] = positions[1];
    checked = scene_check(scene, array(positions), json("[[0.4, 0, 0.4], [0.1, 0, 0.1]]"), ground, 5, contacts);
    EXPECT_FALSE(feasible(checked));
}

// The player is its feet point against the faces' player-space covers. A cover edge another block hides is closed (the
// point there collides, as Minecraft's boxes overlap) and a block's own outer edge is open (the point touches).
TEST(SharedContactTests, HiddenCoverEdgesCollideAndOuterEdgesTouch) {
    const double fall = -0.0784000015258789, wall = 1 - kHalfWidth;
    // Floor A x 0-1, floor B x 1-2, wall W on B: W's X- face starts at height 1, A's top ends at x 0.7.
    const Value scene = box_scene(json("[[0, 0, 0, 1, 1, 1], [1, 0, 0, 2, 1, 1], [1, 1, 0, 2, 3, 1]]"));
    // Standing on A, a move into W stops at its face; pressed against W, A still holds the feet.
    const Value into = array({point(r(.5), i(1), r(.5)), point(r(wall), i(1), r(.5)), point(r(wall), i(1), r(.5))});
    const Value movement = array({point(r(.4), r(fall), i(0)), point(r(.1), r(fall), i(0))});
    const Value contacts = array({contact(1, 0, wall, "s2 X-"), contact(2, 0, wall, "s2 X-")});
    const Value checked = scene_check(scene, into, movement, json("[true, true, true]"), 5, contacts);
    EXPECT_TRUE(feasible(checked)) << canonical_json(checked);
    // A lone block's top edge is its own: feet exactly at its expanded edge (x 1 + the half-width) are off it and fall.
    const Value block = box_scene(json("[[0, 0, 0, 1, 1, 1]]"));
    const Value edge = array({point(r(1 + kHalfWidth), i(1), r(.5)), point(r(1 + kHalfWidth), r(1 + fall), r(.5))});
    const Value off = scene_check(block, edge, array({point(i(0), r(fall), i(0))}), json("[true, false]"), 5);
    EXPECT_TRUE(feasible(off)) << canonical_json(off);
    // Two tops of an L-shaped face meet along x 1.3 inside the face: a fall there lands.
    const Value l_shape = box_scene(json("[[0, 0, 0, 2, 1, 1], [0, 0, 1, 1, 1, 2]]"));
    const Value seam = array({point(r(1.3), r(1.5), r(1.2)), point(r(1.3), i(1), r(1.2))});
    EXPECT_TRUE(feasible(scene_check(l_shape, seam, json("[[0, -0.6, 0]]"), json("[false, true]"), 5,
                                     json(R"([{"state": 1, "axis": 1, "direction": -1, "plane": 1, "face": "s0+s1"}])"))));
}

// Two closed trapdoors X+ of the player, a block over the first with its underside 2 above the floor and a top trapdoor over the second
// with its own at 1.8125, which lies inside the low one's box in player space. Under that one the game lifts the player by .0125 only,
// from in front of the first too when the tick goes on under it, and not into the gap below the block. Where the ticks end is what
// Entity.moveEntity of Minecraft 1.8.9 gives.
TEST(SharedContactTests, AStepRisesNoFartherThanUnderABlockAnywhereOverTheWay) {
    const std::vector<Box> low{{-1, 0, -1, 3, 1, 3}, {1, 1, 0, 2, 1.1875, 1}, {1, 1, 1, 2, 1.1875, 2}, {1, 3, 0, 2, 4, 1}}, top{{1, 2.8125, 1, 2, 3, 2}};
    const auto moved = [&](bool ceiling, double x, double z) {
        std::vector<Box> solids = low;
        if (ceiling) solids.push_back(top.front());
        std::vector<std::string> ids;
        for (std::size_t s = 0; s < solids.size(); ++s) ids.push_back("s" + std::to_string(s));
        const SceneGeometry geometry(solids, ids);
        CollisionScene boxes;
        boxes.profile = "minecraft-1.8.9", boxes.solids = solids, boxes.bounds = {-5, -5, -5, 5, 10, 5}, boxes.step_height = f32(.6);
        const StaticScene scene(geometry, boxes);
        return scene.move({.65, 1, .65}, {x, -.0784, z}, true, false, scene.every_face());
    };
    struct Tick {
        bool ceiling;
        double by_x, by_z, x, y, z;
    };
    for (const Tick& t : {Tick{false, .15, .1, .8, 1.1875, .75}, Tick{true, .15, .02, .8, 1.1875, .67}, Tick{true, .15, .1, .7, 1, .75}, Tick{true, .3, .2, .7, 1, .85}}) {
        const Motion end = moved(t.ceiling, t.by_x, t.by_z);
        EXPECT_NEAR(t.x, end.position[0], 1e-6) << t.by_x << " " << t.by_z;
        EXPECT_NEAR(t.y, end.position[1], 1e-6) << t.by_x << " " << t.by_z;
        EXPECT_NEAR(t.z, end.position[2], 1e-6) << t.by_x << " " << t.by_z;
        EXPECT_EQ(t.y > 1, end.stepped) << t.by_x << " " << t.by_z;
    }
}

// The start must be outside every obstacle: standing on a top or with the head at an underside is outside, a point
// 0.01 into a block's expanded box is inside.
TEST(SharedContactTests, AStartOnAFaceIsOutsideAndOneInsideIsRejected) {
    const Value scene = box_scene(json("[[0, 0, 0, 1, 1, 1], [0, 2.8, 0, 1, 3.8, 1]]"));
    const Value stay = json("[[0, -0.0784000015258789, 0]]"), ground = json("[true, true]");
    EXPECT_TRUE(feasible(scene_check(scene, json("[[0.5, 1, 0.5], [0.5, 1, 0.5]]"), stay, ground, 5)));
    EXPECT_THROW(scene_check(scene, json("[[0.5, 0.99, 0.5], [0.5, 0.99, 0.5]]"), stay, ground, 5), std::invalid_argument);
    EXPECT_THROW(scene_check(scene, json("[[1.29, 0.5, 0.5], [1.29, 0.5, 0.5]]"), stay, ground, 5), std::invalid_argument);
}

using test::almost_equal;
using test::replaced;

// The compiler's scene check (5 s budget) with `contract`, on the scene's face table (solid i named "s<i>").
Value check(const Value& scene, const Value& positions, const Value& movement, const Value& ground,
            const Value& contacts, const Object& contract = {}) {
    for (const auto& [name, _] : contract)
        if (name != "sneak" && name != "ladderTicks" && name != "velocities" && name != "friction")
            throw std::invalid_argument("Unsupported scene contract");
    Object message{{"action", text("sceneCheck")}, {"scene", scene},        {"positions", positions},
                   {"movement", movement},         {"expectedGround", ground}, {"contacts", contacts}};
    for (const auto& [name, v] : contract) put(message, name, v);
    return check_scene(test::face_table(scene), object(message), 5.);
}

// ---- ladder scene checks and the ladder coefficient compile; tests/coefficients_test.cpp holds the recorded replies.

TEST(LadderBridgeTests, SharedCompilerRealizesSneakAndRepeatedWallSprintLoss) {
    CoefficientRequest request = airborne_request(4);
    request.sneak = {false, true, false, false};
    for (int state : {1, 2, 3})
        request.contacts.push_back({state, 0});
    const CompiledMovement movement = compile_coefficients(request).movement.value();
    EXPECT_TRUE(almost_equal(movement.move_forward.at(1), .3 * .98));
    EXPECT_EQ((std::vector<bool>{true, false, false, false}), movement.sprinting);
    EXPECT_EQ((std::vector<bool>{true, true, false, false}), movement.air_sprinting);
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

// Coplanar wall parts are one merged face; a contact naming another face of that plane (apart from where the player
// meets the wall) does not match, and one naming a face of another plane or side is invalid.
TEST(SharedContactTests, CoplanarWallPartsAreOneFaceTheContactMustName) {
    const Value lower = json("[1, 0, -1, 2, 2, 2]"), upper = json("[1, 2, -1, 2, 4, 2]"), apart = json("[1, 6, -1, 2, 8, 2]");
    Object scene_fields = fields(json(R"({"version": 1, "profile": "minecraft-1.8.9", "bounds": [-5, -5, -5, 5, 10, 5]})"));
    put(scene_fields, "solids", array({lower, upper, apart, json("[3, 0, -1, 4, 4, 2]")}));
    const Value scene = object(scene_fields);
    const double plane = 1 - kHalfWidth;
    const Value positions = array({json("[0.6, 1.8, 0.5]"), array({real(plane), real(1.8), real(.5)})});
    const Value movement = json("[[0.15, 0, 0]]");
    const Value ground = json("[false, false]");
    const Value checked = check(scene, positions, movement, ground, array({contact(1, 0, plane, "s0+s1 X-")}));
    EXPECT_TRUE(feasible(checked)) << canonical_json(checked);
    EXPECT_FALSE(feasible(check(scene, positions, movement, ground, array({contact(1, 0, plane, "s2 X-")}))));
    for (const char* wrong : {"s3 X-", "s0+s1 X+"}) {
        SCOPED_TRACE(wrong);
        EXPECT_THROW(check(scene, positions, movement, ground, array({contact(1, 0, plane, wrong)})), std::invalid_argument);
    }
}

TEST(LaunchReachTests, AnAirStepCollidesWithTheLowerTopsReachableFaces) {
    // A jump from s0 (top 0) lands on s1 (top 1) just past the apex and blips onto s2 (top 1.5) in the landing tick's
    // move. s2's top lies above s0's jump peak, so only s1's reachable faces hold it; the check must still step onto it.
    const Value scene = box_scene(json("[[-3, -1, -2, 0, 0, 2], [0.8, 0, -2, 1.6, 1, 2], [1.6, 0, -2, 2.6, 1.5, 2]]"));
    const SceneGeometry geometry = test::face_table(scene);
    EXPECT_EQ(0u, geometry.reachable(std::string("s0")).reach.count("s2"));
    EXPECT_EQ(1u, geometry.reachable(std::string("s1")).reach.count("s2"));
    // The positions as every face gives them: a sprint jump along +x at 0.2 a tick.
    const StaticScene whole(geometry, &scene);
    Vector at = whole.start({-.4, 0., 0.}, whole.every_face());
    Array positions{array({real(at[0]), real(at[1]), real(at[2])})}, movement, ground{boolean(true)};
    double vy = kJumpVelocity;
    bool on_ground = true, stepped = false;
    while (!stepped) {
        ASSERT_LT(movement.size(), 12u);
        const Motion hit = whole.move(at, {.2, vy, 0.}, on_ground, false, whole.every_face());
        movement.push_back(array({real(.2), real(vy), real(0.)}));
        at = hit.position;
        on_ground = hit.on_ground;
        stepped = hit.stepped;
        positions.push_back(array({real(at[0]), real(at[1]), real(at[2])}));
        ground.push_back(boolean(on_ground));
        vy = (vy - kGravity) * kYDrag;
    }
    EXPECT_EQ(1.5, at[1]);
    const Value blip = object({{"state", integer_value(static_cast<std::int64_t>(movement.size()))},
                               {"axis", integer_value(1)}, {"plane", real(1.5)}, {"direction", integer_value(-1)},
                               {"face", text("s2")}, {"movementCase", text("blip")}});
    const Value checked = check(scene, array(positions), array(movement), array(ground), array({blip}));
    EXPECT_TRUE(feasible(checked)) << canonical_json(checked);
}

// A grounded start off a ladder stands on a top: one in open air is a caller bug. An airborne start there has no launch
// face and collides with every face.
TEST(LaunchReachTests, AGroundedStartNeedsATopUnderItAndAnAirborneOneDoesNot) {
    const Value scene = box_scene(json("[[0, 0, 0, 1, 1, 1]]"));
    const Value positions = json("[[3, 2, 3], [3, 1.92, 3]]"), movement = json("[[0, -0.08, 0]]");
    try {
        scene_check(scene, positions, movement, json("[true, true]"), 5);
        FAIL() << "a grounded start in open air was accepted";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string(error.what()).find("Scene check: no top under the start point"), std::string::npos)
            << error.what();
    }
    EXPECT_TRUE(feasible(scene_check(scene, positions, movement, json("[false, false]"), 5)));
}

}  // namespace
}  // namespace pkc
