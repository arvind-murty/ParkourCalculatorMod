#include "pkc/scene/static_collision.hpp"

#include <chrono>
#include <string>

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

}  // namespace
}  // namespace pkc
