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
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kHalfWidth = f32(0.6) / 2;  // scene/route.HALF_WIDTH

std::chrono::steady_clock::time_point deadline_after(double seconds) {
    return std::chrono::steady_clock::now() +
           std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds));
}

// PythonCompiler._exchange's budget check after a reply.
void check_budget(std::chrono::steady_clock::time_point deadline) {
    if (std::chrono::steady_clock::now() > deadline) throw Timeout("Movement coefficient compilation exceeded the budget");
}

// PythonCompiler.compile under PKC_NATIVE_CORE: compile_request(coefficient_request(route, plan)).
Value compile(const Value& route, const Value& plan, double seconds) {
    const auto deadline = deadline_after(seconds);
    const Object& r = fields(route);
    const Object& p = fields(plan);
    Object message{{"grounded", at(p, "grounded")}, {"jump", at(p, "jump")}, {"inputs", at(r, "inputs")}};
    if (py_truthy(get_or_null(r, "sharedMovement"))) {
        put(message, "sharedMovement", boolean(true));
        const Value* contacts = get(p, "sceneContacts");
        put(message, "contacts", contacts ? *contacts : array({}));
        for (const char* name : {"sneak", "ladderTicks", "vertical"})
            if (const Value* v = get(p, name)) put(message, name, *v);
    }
    const Value result = compile_coefficients(object(message));
    check_budget(deadline);
    return result;
}

// PythonCompiler.check_scene under PKC_NATIVE_CORE.
Value scene_check(const Value& scene, const Value& positions, const Value& movement, const Value& ground, double seconds,
                  const Value& contacts = kNull) {
    const auto deadline = deadline_after(seconds);
    const Value result = check_scene(object({{"action", text("sceneCheck")}, {"scene", scene}, {"positions", positions},
                                             {"movement", movement}, {"expectedGround", ground},
                                             {"contacts", py_truthy(contacts) ? contacts : array({})}}),
                                     seconds);
    check_budget(deadline);
    return result;
}

bool feasible(const Value& checked) { return py_truthy(key(checked, "feasible")); }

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
    EXPECT_TRUE(py_eq(json("[true, false, true, true, true]"), key(movement, "sprinting")));
    EXPECT_TRUE(py_eq(json("[true, true, false, true, true]"), key(movement, "airSprinting")));
    const Value magnitude = key(compiled, "magnitude");
    EXPECT_LT(num(items(magnitude).at(2)).value, num(items(magnitude).at(1)).value);
    put(plan, "sceneContacts", array({}));
    const Value avoided = compile(route, object(plan), 5);
    const Value avoided_movement = key(avoided, "movement");
    bool all = true;
    for (const Value& s : items(key(avoided_movement, "sprinting"))) all = all && py_truthy(s);
    EXPECT_TRUE(all);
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

bool almost_equal(double first, double second) { return std::round((first - second) * 1e7) == 0.; }  // places=7

// copy.deepcopy(value) with value[path...] = replacement; a segment of digits indexes a list.
Value replaced(const Value& root, const std::vector<std::string>& path, std::size_t depth, const Value& replacement) {
    if (depth == path.size()) return replacement;
    const std::string& segment = path[depth];
    if (is_list(root)) {
        Array out = items(root);
        Value& slot = out.at(std::stoul(segment));
        slot = replaced(slot, path, depth + 1, replacement);
        return array(out);
    }
    Object out = fields(root);
    put(out, segment, replaced(at(out, segment), path, depth + 1, replacement));
    return object(out);
}
Value replaced(const Value& root, const std::vector<std::string>& path, const Value& replacement) {
    return replaced(root, path, 0, replacement);
}

// bridge/compiler.coefficient_request.
Value coefficient_request(const Value& route, const Value& plan) {
    const Object& r = fields(route);
    const Object& p = fields(plan);
    Object message{{"grounded", at(p, "grounded")}, {"jump", at(p, "jump")}, {"inputs", at(r, "inputs")}};
    if (py_truthy(get_or_null(r, "sharedMovement"))) {
        put(message, "sharedMovement", boolean(true));
        const Value* contacts = get(p, "sceneContacts");
        put(message, "contacts", contacts ? *contacts : array({}));
        for (const char* name : {"sneak", "ladderTicks", "vertical"})
            if (const Value* v = get(p, name)) put(message, name, *v);
    }
    return object(message);
}

// bridge/python_compiler.PythonCompiler.compile under the native core: the coefficient compile of the request.
Value compile(const Value& route, const Value& plan) { return compile_coefficients(coefficient_request(route, plan)); }

// PythonCompiler.check_scene(scene, positions, movement, ground, 5, contacts=..., **contract).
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

bool feasible(const Value& checked) { return py_truthy(key(checked, "feasible")); }

// ---- LadderBridgeTests (tests/unit/movement/test_ladder_bridge.py). The coefficient compile check lives here with the
// scene checks of its class; tests/coefficients_test.cpp holds the recorded-reply parity tests.

TEST(LadderBridgeTests, SharedCompilerRealizesSneakAndRepeatedWallSprintLoss) {
    const Value route = json(R"({"sharedMovement": true, "inputs": {"forward": 0.98, "strafe": 0, "sprint": true,
                                 "incomingSprint": true, "force45": true}})");
    const Value plan = json(R"({"grounded": [false, false, false, false], "jump": [false, false, false, false],
                                "sneak": [false, true, false, false], "ladderTicks": [true, true, true, true, true],
                                "sceneContacts": [{"state": 1, "axis": 0}, {"state": 2, "axis": 0}, {"state": 3, "axis": 0}]})");
    const Value result = compile(route, plan);
    const Value movement = key(result, "movement");
    EXPECT_TRUE(almost_equal(num(items(key(movement, "moveForward")).at(1)).value, .3 * .98));
    EXPECT_TRUE(py_eq(json("[true, false, false, false]"), key(movement, "sprinting")));
    EXPECT_TRUE(py_eq(json("[true, true, false, false]"), key(movement, "airSprinting")));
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
