#include "pkc/search/ordered_route.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/vertical.hpp"
#include "search/application_internal.hpp"
#include "search/ordered_route_internal.hpp"
#include "schema.hpp"
#include "support/compiler.hpp"
#include "support/search.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

const double kHalfWidth = f32(0.6) / 2;  // half the player's width

Value filled(double v, std::int64_t n) { return array(Array(static_cast<std::size_t>(n), real(v))); }

// tests/support/acceptance.NoMovementCompiler.compile.
Value no_movement_compile(const Value&, const Value& plan, double) {
    const std::int64_t ticks = std::get<std::int64_t>(key(plan, "ticks").data);
    return object({{"magnitude", filled(0.0, ticks)}, {"friction", filled(.91, ticks)}, {"base", filled(0.0, ticks)}});
}

using test::route;
using test::with_field;

TEST(AcceptanceTests, NumericalRowToleranceCannotMakeANonoverlappingLandingValid) {
    const Value request = with_field(
        route(), "blocks",
        array({json(R"({"bounds": [0, 1, 0, 1], "top": 1})"),
               object({{"bounds", array({real(.5 + kHalfWidth + 5e-8), integer_value(2), integer_value(0), integer_value(1)})},
                       {"top", integer_value(1)}})}));
    SolveHooks hooks;
    hooks.compile = no_movement_compile;
    // Every numerical solve returns this.
    hooks.solve = [](const Value&, double, bool, const std::function<void(const Value&)>&) {
        return object({{"status", text("feasible")}, {"feasible", boolean(true)},
                       {"candidate", object({{"yaw", filled(0.0, 12)}})}});
    };
    RouteSearch search;
    search.retries = 0;
    const Value result = find_route(request, hooks, search);
    EXPECT_TRUE(json_eq(json(R"("unknown")"), key(result, "status")));
    EXPECT_TRUE(is_null(key(result, "best")));
    const Value attempts = key(result, "attempts");
    const Value diagnostics = key(items(attempts).at(0), "diagnostics");
    EXPECT_TRUE(is_truthy(key(items(diagnostics).at(0), "supportFailures")));
}

TEST(AcceptanceTests, CompilerFailureIsReportedAsTheOneAttempt) {
    SolveHooks hooks;
    hooks.compile = [](const Value&, const Value&, double) -> Value { throw std::runtime_error("test compiler failed"); };
    const Value result = find_route(route(), hooks, RouteSearch{});
    EXPECT_TRUE(json_eq(json(R"("error")"), key(result, "status")));
    const Value attempts = key(result, "attempts");
    EXPECT_EQ(1u, items(attempts).size());
    ASSERT_FALSE(items(attempts).empty());
    EXPECT_NE(std::string::npos, as_text(key(items(attempts).at(0), "error")).find("test compiler failed"));
}

// ---- integration: routes of the recorded movement fixtures

using test::worker;
using test::coefficient_request;
using test::check_budget;
using test::deadline_after;
using test::compile;

// The route's footprints within `seconds`.
Value footprints(const Value& route, double seconds) {
    const auto deadline = deadline_after(seconds);
    const Value result = route_footprints(key(route, "blocks"), false);
    check_budget(deadline);
    return result;
}

using test::scene_check;
using test::route_compiler;

Value movement_fixture(const std::string& name) { return test::fixture("movement/" + name); }

double at_number(const Value& list, std::size_t i) { return num(items(list).at(i)).value; }

bool supported(const Value& blocks, std::int64_t block, double x, double z) {
    return supports(fields(items(blocks).at(static_cast<std::size_t>(block))), x, z);
}

TEST(OrderedRouteIntegrationTests, SharedSceneBridgeDetectsSweptWallsAndReleasesBelowTheBottom) {
    const Value geometry = json(R"({"version": 1, "profile": "minecraft-1.8.9", "bounds": [-5, -5, -5, 10, 10, 10],
                                    "solids": [[1, 0, -3, 2, 5, 3]], "stepHeight": 0.6})");
    const Value blocked = scene_check(geometry, json("[[0.5, 1, 0.5], [3.5, 1, 0.5]]"), json("[[3, 0, 0]]"),
                                      json("[false, false]"), 2);
    const Value clear = scene_check(geometry, json("[[0.5, -2, 0.5], [3.5, -2, 0.5]]"), json("[[3, 0, 0]]"),
                                    json("[false, false]"), 2);
    EXPECT_FALSE(is_truthy(key(blocked, "feasible")));
    const Value clips = key(blocked, "clips");
    ASSERT_FALSE(items(clips).empty());
    EXPECT_TRUE(json_eq(json("0"), key(items(clips).at(0), "axis")));
    EXPECT_TRUE(json_eq(text("s0 X-"), key(items(clips).at(0), "face")));  // the wall's face toward the move
    EXPECT_TRUE(is_truthy(key(clear, "feasible"))) << canonical_json(clear);
}

// A run tick, then a jump: the program's grounded and jump flags reach the compiled friction and magnitude.
TEST(OrderedRouteIntegrationTests, JavaCompilesGroundJumpAndAirWithTheExistingModel) {
    Array grounded(14, boolean(false)), jump(13, boolean(false));
    grounded[0] = grounded[1] = grounded[13] = jump[1] = boolean(true);
    const Value r = prepare_route(with_field(
        route(), "profile", object({{"duration", integer_value(13)}, {"grounded", array(grounded)}, {"jump", array(jump)},
                                    {"landingPhase", text("pre")}, {"contacts", array({})}})));
    const Value coefficients = compile(r, schedule(r), 3);
    const Value friction = key(coefficients, "friction"), magnitude = key(coefficients, "magnitude");
    EXPECT_EQ(at_number(friction, 0), at_number(friction, 1));
    EXPECT_LT(at_number(friction, 0), at_number(friction, 2));
    EXPECT_GT(at_number(magnitude, 1), at_number(magnitude, 0));
    EXPECT_GT(at_number(magnitude, 0), at_number(magnitude, 2));
}

TEST(OrderedRouteIntegrationTests, JavaReusesTheModFootprintDeriver) {
    Object r = fields(prepare_route(route()));
    const Value derived = footprints(object(r), 3);
    Array blocks = items(at(r, "blocks"));
    blocks.at(1) = json(R"({"centerBounds": [4, 4.5, 0, 1], "top": 1})");
    put(r, "blocks", array(blocks));
    const Value supplied = footprints(object(r), 3);
    const Value first = items(derived).at(0);
    const double lo = at_number(first, 0), hi = at_number(first, 1);
    const Value route_blocks = at(r, "blocks");
    const double inf = std::numeric_limits<double>::infinity();
    EXPECT_TRUE(supported(route_blocks, 0, lo, .5));
    EXPECT_FALSE(supported(route_blocks, 0, std::nextafter(lo, -inf), .5));
    EXPECT_TRUE(supported(route_blocks, 0, hi, .5));
    EXPECT_FALSE(supported(route_blocks, 0, std::nextafter(hi, inf), .5));
    EXPECT_TRUE(json_eq(json("[4, 4.5, 0, 1]"), items(supplied).at(1)));
}

// The compiler with check_scene taking the scene contract, as check_geometry calls it.
SolveHooks geometry_compiler() {
    SolveHooks hooks = route_compiler();
    hooks.check_scene = [](const SceneGeometry& faces, const Value& geometry, const Value& positions,
                           const Value& movement, const Value& ground, double seconds, const Value& contacts,
                           const Object& contract) {
        for (const auto& [name, _] : contract)
            if (name != "sneak" && name != "ladderTicks" && name != "velocities" && name != "friction" &&
                name != "modeledFaces")
                throw std::invalid_argument("Unsupported scene contract");
        const auto deadline = deadline_after(seconds);
        Object message{{"action", text("sceneCheck")}, {"scene", geometry},        {"positions", positions},
                       {"movement", movement},         {"expectedGround", ground},
                       {"contacts", is_truthy(contacts) ? contacts : array({})}};
        for (const auto& [name, v] : contract) put(message, name, v);
        const Value result = check_scene(faces, object(message), seconds);
        check_budget(deadline);
        return result;
    };
    return hooks;
}

// The checkpoint route of the named movement fixture (empty anchor search, 60 s, the IPOPT worker) with ceiling hits
// and intentional wall hits off.
Value anchor_route(const std::string& name, const std::function<Value(const Value&)>& change = nullptr) {
    Object request = fields(movement_fixture(name));
    put(request, "ceilingHits", boolean(false));
    put(request, "maxWallHits", integer_value(0));
    Value changed = object(request);
    if (change) changed = change(changed);
    SolveCaseOptions options;
    options.worker = worker();
    Run run{options};
    Settings settings;
    settings.seconds = 60;
    return find_checkpoint_route(run, changed, json(R"({"anchorSearch": {}})"), settings, kNull, kNull);
}

TEST(OrderedRouteIntegrationTests, WallAndCeilingThePlayerCannotPassBetweenAreOneObstacle) {
    REQUIRE_WORKER();
    const Value result = anchor_route("obstacle-interleaved.json");
    ASSERT_TRUE(json_eq(json(R"("feasible")"), key(result, "status"))) << canonical_json(key(result, "termination"));
    const Value best = key(result, "best");
    EXPECT_TRUE(json_eq(json("12"), key(key(best, "plan"), "ticks")));
    EXPECT_TRUE(is_truthy(key(key(best, "geometryCheck"), "feasible")));
}

TEST(OrderedRouteIntegrationTests, FullObstacleGeometryFindsCrossAndWideNeosAndChecksBothModels) {
    REQUIRE_WORKER();
    // wide_goal: the goal's first box narrowed to z .4 to .6 and the initial x velocity .1.
    const auto wide_goal = [](const Value& request_value) {
        Object request = fields(request_value);
        Array blocks = items(at(request, "blocks"));
        bool found = false;
        for (Value& b : blocks) {
            if (!json_equal(key(b, "id"), at(request, "goalBlock"))) continue;
            Object target = fields(b);
            Array boxes = items(at(target, "boxes"));
            Array box = items(boxes.at(0));
            box.at(2) = real(.4);
            box.at(5) = real(.6);
            boxes.at(0) = array(box);
            put(target, "boxes", array(boxes));
            b = object(target);
            found = true;
            break;
        }
        if (!found) throw std::runtime_error("no goal block");
        put(request, "blocks", array(blocks));
        Object initial = fields(at(request, "initial"));
        Array velocity = items(at(initial, "velocity"));
        velocity.at(0) = real(.1);
        put(initial, "velocity", array(velocity));
        put(request, "initial", object(initial));
        return object(request);
    };
    const SolveHooks compiler = geometry_compiler();
    const std::vector<std::pair<std::string, std::function<Value(const Value&)>>> cases = {
        {"obstacle-cross-neo.json", nullptr}, {"obstacle-wide-neo.json", wide_goal}};
    for (const auto& [fixture, change] : cases) {
        SCOPED_TRACE(fixture);
        const Value result = anchor_route(fixture, change);
        // the next fixture still runs
        if (!json_equal(text("feasible"), key(result, "status"))) {
            ADD_FAILURE() << "status " << canonical_json(key(result, "status")) << ": "
                          << canonical_json(key(result, "termination"));
            continue;
        }
        const Value best = key(result, "best");
        const Value plan = key(best, "plan");
        EXPECT_TRUE(json_eq(json("12"), key(plan, "ticks")));
        EXPECT_TRUE(is_truthy(key(key(best, "geometryCheck"), "feasible")));
        const Value scene = prepare_scene(key(result, "effectiveRequest"));
        const Value coefficients = compile(key(best, "route"), plan, 2);
        const Value candidate = key(best, "candidate");
        const Value initial = key(scene, "initial");
        Object request = fields(coefficients);
        put(request, "version", integer_value(1));
        put(request, "ticks", key(plan, "ticks"));
        put(request, "position", every_other(key(initial, "position")));
        put(request, "velocity", every_other(key(initial, "velocity")));
        put(request, "yaw", key(candidate, "yaw"));
        put(request, "walls", key(plan, "walls"));
        put(request, "vertical", key(best, "vertical"));
        put(request, "objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", key(plan, "ticks")}}));
        const Value problem = prepare_problem(object(request));
        EXPECT_TRUE(is_truthy(key(validate(problem, key(candidate, "yaw")), "feasible")));
        const Value vertical = validate_vertical_schedule(key(best, "route"), key(best, "profile"), plan);
        EXPECT_TRUE(is_truthy(key(check_geometry(scene_geometry(scene), key(scene, "collisionScene"), fields(plan),
                                                 fields(candidate), fields(vertical), compiler, 3, kNull),
                                  "feasible")));
        bool f_wall = false;
        for (const Value& w : items(key(problem, "walls"))) f_wall = f_wall || json_equal(key(w, "mode"), text("F"));
        EXPECT_FALSE(f_wall);
    }
}

TEST(OrderedRouteIntegrationTests, CeilingCanBePassedUnderAndASealedWallIsNeverAccepted) {
    REQUIRE_WORKER();
    const Value under = anchor_route("obstacle-under-ceiling.json");
    const Value blocked = anchor_route("obstacle-blocked.json");
    ASSERT_TRUE(json_eq(json(R"("feasible")"), key(under, "status"))) << canonical_json(key(under, "termination"));
    const Value best = key(under, "best");
    EXPECT_TRUE(is_truthy(key(key(best, "geometryCheck"), "feasible")));
    EXPECT_TRUE(json_eq(json("12"), key(key(best, "plan"), "ticks")));
    EXPECT_TRUE(json_eq(json(R"("unknown")"), key(blocked, "status")));
    EXPECT_TRUE(is_null(key(blocked, "best")));
}

// ---- find_route publishes checked candidates

TEST(OrderedRouteTests, PublishesEachCheckedIncumbent) {
    const Value request = with_field(route(), "blocks",
                                     json(R"([{"bounds": [0, 1, 0, 1], "top": 1}, {"bounds": [0, 1, 0, 1], "top": 1}])"));
    std::vector<Value> seen;
    SolveHooks hooks;
    hooks.compile = no_movement_compile;
    hooks.solve = [](const Value& problem, double, bool, const std::function<void(const Value&)>& on_incumbent) {
        const Value candidate = validate(problem, key(problem, "yaw"));
        on_incumbent(candidate);
        return object({{"status", text("feasible")}, {"feasible", boolean(true)}, {"candidate", candidate}});
    };
    RouteSearch search;
    search.on_candidate = [&](const Value& best) { seen.push_back(best); };
    const Value result = find_route(request, hooks, search);
    EXPECT_TRUE(json_eq(text("feasible"), key(result, "status")));
    ASSERT_EQ(1u, seen.size());
    EXPECT_TRUE(json_eq(json("12"), key(key(seen[0], "plan"), "ticks")));
    EXPECT_TRUE(json_eq(json("[0.5, 0.5]"), items(key(key(seen[0], "candidate"), "positions")).at(0)));  // position[::2]
}

TEST(OrderedRouteTests, CustomProjectionControlsFallbackDirection) {
    Object problem = fields(json(R"({"yaw": [0], "base": [0], "objective": {"axis": "X", "sense": "MAX", "customYaw": 0}})"));
    EXPECT_TRUE(json_eq(json("[10.0]"), objective_seed(problem)));
    put(problem, "objective", json(R"({"axis": "X", "sense": "MAX", "customYaw": -180})"));
    EXPECT_TRUE(json_eq(json("[-10.0]"), objective_seed(problem)));
}

}  // namespace
}  // namespace pkc
