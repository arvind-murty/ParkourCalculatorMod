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
#include "pkc/spatial/surfaces.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/vertical.hpp"
#include "search/application_internal.hpp"
#include "search/application_records.hpp"
#include "search/ordered_route_internal.hpp"
#include "schema.hpp"
#include "scene/records.hpp"
#include "support/compiler.hpp"
#include "support/movement.hpp"
#include "support/search.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

const double kHalfWidth = f32(0.6) / 2;  // half the player's width

// tests/support/acceptance.NoMovementCompiler.compile.
Coefficients no_movement_compile(const CoefficientRequest& request, double) {
    const std::size_t ticks = request.jump.size();
    return {std::vector<double>(ticks, 0.), std::vector<double>(ticks, .91), std::vector<double>(ticks, 0.),
            std::nullopt, "no movement"};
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
    hooks.solve = [](const Problem&, double, bool, const std::function<void(const Candidate&)>&) {
        NumericalResult result;
        result.status = NumericalStatus::feasible;
        result.feasible = true;
        result.candidate.emplace().yaw = std::vector<double>(12, 0.0);
        return result;
    };
    RouteSearch search;
    search.retries = 0;
    const Value result = to_value(find_route(prepare_route(request), hooks, search));
    EXPECT_TRUE(json_eq(json(R"("unknown")"), key(result, "status")));
    EXPECT_TRUE(is_null(key(result, "best")));
    const Value attempts = key(result, "attempts");
    const Value diagnostics = key(items(attempts).at(0), "diagnostics");
    EXPECT_TRUE(is_truthy(key(items(diagnostics).at(0), "supportFailures")));
}

TEST(AcceptanceTests, CompilerFailureIsReportedAsTheOneAttempt) {
    SolveHooks hooks;
    hooks.compile = [](const CoefficientRequest&, double) -> Coefficients {
        throw std::runtime_error("test compiler failed");
    };
    const Value result = to_value(find_route(prepare_route(route()), hooks, RouteSearch{}));
    EXPECT_TRUE(json_eq(json(R"("error")"), key(result, "status")));
    const Value attempts = key(result, "attempts");
    EXPECT_EQ(1u, items(attempts).size());
    ASSERT_FALSE(items(attempts).empty());
    EXPECT_NE(std::string::npos, as_text(key(items(attempts).at(0), "error")).find("test compiler failed"));
}

// ---- integration: routes of the recorded movement fixtures

using test::worker;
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

double at_number(const Value& list, std::size_t i) { return num(items(list).at(i)); }

bool supported(const Value& blocks, std::int64_t block, double x, double z) {
    return supports(test::route_block(items(blocks).at(static_cast<std::size_t>(block))), x, z);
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
    const Route r = prepare_route(with_field(
        route(), "profile",
        codec::encode(test::evidence_profile(object({{"duration", integer_value(13)}, {"grounded", array(grounded)},
                                                     {"jump", array(jump)}, {"landingPhase", text("pre")},
                                                     {"contacts", array({})}})))));
    const Coefficients coefficients = compile(r, schedule(r), 3);
    const std::vector<double>&friction = coefficients.friction, &magnitude = coefficients.magnitude;
    EXPECT_EQ(friction.at(0), friction.at(1));
    EXPECT_LT(friction.at(0), friction.at(2));
    EXPECT_GT(magnitude.at(1), magnitude.at(0));
    EXPECT_GT(magnitude.at(0), magnitude.at(2));
}

TEST(OrderedRouteIntegrationTests, JavaReusesTheModFootprintDeriver) {
    Object r = fields(to_value(prepare_route(route())));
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
    const Value fixture = object({{"request", changed}, {"settings", json(R"({"seconds": 60})")}});
    const SearchTask task = prepare_search_task(fixture);
    const Settings settings = prepare_search_settings(fixture, options, task);
    return to_value(find_checkpoint_route(run, task, settings, {}), settings);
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
    const SolveHooks compiler = route_compiler();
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
        const Scene scene = codec::from_value<SearchTask>(key(result, "task"), "task").scene;
        const Route route = route_from_value(key(best, "route"));
        const Plan typed_plan = plan_from_value(plan);
        const Coefficients coefficients = compile(route, typed_plan, 2);
        const Value candidate = key(best, "candidate");
        const Value initial = to_value(scene.initial);
        Object request = fields(codec::encode(coefficients));
        put(request, "version", integer_value(1));
        put(request, "ticks", key(plan, "ticks"));
        put(request, "position", test::every_other(key(initial, "position")));
        put(request, "velocity", test::every_other(key(initial, "velocity")));
        put(request, "yaw", key(candidate, "yaw"));
        put(request, "walls", key(plan, "walls"));
        put(request, "vertical", key(best, "vertical"));
        put(request, "objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", key(plan, "ticks")}}));
        const Problem problem = prepare_problem(object(request));
        EXPECT_TRUE(is_truthy(key(to_value(validate(problem, nums(key(candidate, "yaw")))), "feasible")));
        const RouteProfile profile = codec::from_value<RouteProfile>(key(best, "profile"), "profile");
        const VerticalCheck vertical = validate_vertical_schedule(route, profile.profile, typed_plan);
        EXPECT_TRUE(check_geometry(scene_geometry(scene), scene.collision_scene.value(), typed_plan,
                                   candidate_from_value(candidate), vertical, compiler, 3, nullptr)
                        .feasible);
        bool f_wall = false;
        for (const ConstraintRow& w : problem.walls) f_wall = f_wall || w.mode == ConstraintMode::facing;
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
    hooks.solve = [](const Problem& problem, double, bool, const std::function<void(const Candidate&)>& on_incumbent) {
        const Candidate candidate = validate(problem, problem.yaw);
        on_incumbent(candidate);
        NumericalResult result;
        result.status = NumericalStatus::feasible;
        result.feasible = true;
        result.candidate = candidate;
        return result;
    };
    RouteSearch search;
    search.on_candidate = [&](const RouteBest& best) { seen.push_back(to_value(best)); };
    const Value result = to_value(find_route(prepare_route(request), hooks, search));
    EXPECT_TRUE(json_eq(text("feasible"), key(result, "status"))) << canonical_json(result);
    ASSERT_EQ(1u, seen.size());
    EXPECT_TRUE(json_eq(json("12"), key(key(seen[0], "plan"), "ticks")));
    EXPECT_TRUE(json_eq(json("[0.5, 0.5]"), items(key(key(seen[0], "candidate"), "positions")).at(0)));  // position[::2]
}

TEST(OrderedRouteTests, CustomProjectionControlsFallbackDirection) {
    Problem problem;
    problem.yaw = {0.};
    problem.base = {0.};
    problem.objective.axis = Axis::x;
    problem.objective.sense = ObjectiveSense::maximize;
    problem.objective.custom_yaw = 0.;
    EXPECT_TRUE(json_eq(json("[10.0]"), numbers(objective_seed(problem))));
    problem.objective.custom_yaw = -180.;
    EXPECT_TRUE(json_eq(json("[-10.0]"), numbers(objective_seed(problem))));
}

TEST(OrderedRouteTests, CandidateRankRejectsOutOfRangePlanTicks) {
    RouteBest best;
    best.candidate.objective = 1.;
    best.plan.ticks = 0;
    EXPECT_THROW(candidate_rank(best, ObjectiveSense::maximize), std::invalid_argument);
    best.plan.ticks = 100001;
    EXPECT_THROW(candidate_rank(best, ObjectiveSense::minimize), std::invalid_argument);
    best.plan.ticks = 100000;
    EXPECT_EQ(100000, std::get<0>(candidate_rank(best, ObjectiveSense::minimize)));
}

}  // namespace
}  // namespace pkc
