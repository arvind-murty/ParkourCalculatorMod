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
#include "support/repair.hpp"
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

TEST(AcceptanceTests, NumericalRowToleranceCannotMakeANonoverlappingLandingValid) {
    const Value route = object(
        {{"version", integer_value(1)},
         {"initial", json(R"({"position": [0.5, 1, 0.5], "velocity": [0, 0, 0], "yaw": 0})")},
         {"blocks", array({json(R"({"bounds": [0, 1, 0, 1], "top": 1})"),
                           object({{"bounds", array({real(.5 + kHalfWidth + 5e-8), integer_value(2), integer_value(0),
                                                     integer_value(1)})},
                                   {"top", integer_value(1)}})})},
         {"airtimes", json("[12]")}, {"runBounds", json("[[0, 0]]")}, {"maxTotalRunTicks", integer_value(0)}});
    SolveHooks hooks;
    hooks.compile = no_movement_compile;
    // Every numerical solve returns this.
    hooks.solve = [](const Problem&, double, bool, const std::function<void(const Candidate&)>&) {
        NumericalResult result;
        result.status = "feasible";
        result.feasible = true;
        result.candidate.value.emplace().yaw = std::vector<Num>(12, flt(0.0));
        return result;
    };
    RouteSearch search;
    search.retries = 0;
    const Value result = to_value(find_route(route, hooks, search));
    EXPECT_TRUE(json_eq(json(R"("unknown")"), key(result, "status")));
    EXPECT_TRUE(is_null(key(result, "best")));
    const Value attempts = key(result, "attempts");
    const Value diagnostics = key(items(attempts).at(0), "diagnostics");
    EXPECT_TRUE(is_truthy(key(items(diagnostics).at(0), "supportFailures")));
}

TEST(AcceptanceTests, CompilerFailureIsReportedWithoutSearchingMoreTicks) {
    const Value route = json(R"({"version": 1, "initial": {"position": [0.5, 1, 0.5], "velocity": [0, 0, 0]},
                                 "blocks": [{"bounds": [0, 1, 0, 1], "top": 1}, {"bounds": [2, 3, 0, 1], "top": 1}],
                                 "airtimes": [12]})");
    SolveHooks hooks;
    hooks.compile = [](const Value&, const Value&, double) -> Value { throw std::runtime_error("test compiler failed"); };
    const Value result = to_value(find_route(route, hooks, RouteSearch{}));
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

// The route's footprints (standing or not) within `seconds`.
Value footprints(const Value& route, double seconds, bool standing) {
    const auto deadline = deadline_after(seconds);
    const Value result = route_footprints(key(route, "blocks"), standing);
    check_budget(deadline);
    return result;
}

using test::scene_check;
using test::route_compiler;

Value movement_fixture(const std::string& name) { return test::fixture("movement/" + name); }

double at_number(const Value& list, std::size_t i) { return num(items(list).at(i)).value; }

bool supported(const Value& blocks, std::int64_t block, double x, double z, const std::string& kind = "landing") {
    return supports(test::route_block(items(blocks).at(static_cast<std::size_t>(block))), x, z, kind);
}

Value slice(const Value& list, std::size_t from, std::size_t to) {
    const Array& all = items(list);
    to = std::min(to, all.size());
    from = std::min(from, to);
    return array(Array(all.begin() + static_cast<std::ptrdiff_t>(from), all.begin() + static_cast<std::ptrdiff_t>(to)));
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
    const Value solids = key(geometry, "solids");
    EXPECT_TRUE(json_eq(items(solids).at(0), key(items(clips).at(0), "box")));
    EXPECT_TRUE(is_truthy(key(clear, "feasible"))) << canonical_json(clear);
}

TEST(OrderedRouteIntegrationTests, JavaCompilesGroundJumpAndAirWithTheExistingModel) {
    const Route r = prepare_route(movement_fixture("one-required-run-tick.json"));
    const Value plan = to_value(schedule(r, {1}));
    const Value coefficients = compile(to_value(r), plan, 3);
    const Value friction = key(coefficients, "friction"), magnitude = key(coefficients, "magnitude");
    EXPECT_EQ(at_number(friction, 0), at_number(friction, 1));
    EXPECT_LT(at_number(friction, 0), at_number(friction, 2));
    EXPECT_GT(at_number(magnitude, 1), at_number(magnitude, 0));
    EXPECT_GT(at_number(magnitude, 0), at_number(magnitude, 2));
}

TEST(OrderedRouteIntegrationTests, JavaReusesTheModFootprintDeriver) {
    Object r = fields(to_value(prepare_route(movement_fixture("one-required-run-tick.json"))));
    const Value derived = footprints(object(r), 3, false);
    Array blocks = items(at(r, "blocks"));
    blocks.at(1) = json(R"({"centerBounds": [4, 4.5, 0, 1], "top": 1})");
    put(r, "blocks", array(blocks));
    const Value supplied = footprints(object(r), 3, false);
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

TEST(OrderedRouteIntegrationTests, KnownRoutesZeroOneAndBacktracking) {
    REQUIRE_WORKER();
    for (const auto& [name, expected] : std::vector<std::pair<std::string, std::string>>{
             {"two-jumps.json", "[0, 0]"}, {"one-required-run-tick.json", "[1]"}, {"backtrack.json", "[2, 0]"},
             {"turning-two-jumps.json", "[0, 0]"}}) {
        SCOPED_TRACE(name);
        const Value request = movement_fixture(name);
        const Value original = request;
        RouteSearch search;
        search.seconds = 25;
        search.candidate_seconds = 3;
        search.retries = 0;
        const Value result = to_value(find_route(request, route_compiler(), search));
        EXPECT_TRUE(json_eq(json(R"("feasible")"), key(result, "status"))) << canonical_json(result);
        const Value best = key(result, "best");
        EXPECT_TRUE(json_eq(json(expected), key(best, "allocation")));
        // find_route takes the request by const reference, so this mutation check passes by construction.
        EXPECT_TRUE(json_eq(original, request));
        const Value plan = key(best, "plan"), candidate = key(best, "candidate");
        const Value positions = key(candidate, "positions"), blocks = key(request, "blocks");
        for (const Value& check : items(key(plan, "supportChecks"))) {
            const Array& row = items(check);
            const Value position = items(positions).at(static_cast<std::size_t>(as_int(row.at(0))));
            EXPECT_TRUE(supported(blocks, as_int(row.at(1)), at_number(position, 0), at_number(position, 1)));
        }
        if (name == "backtrack.json") EXPECT_GE(num(key(result, "backtracks")).value, 2);
        if (name == "turning-two-jumps.json") {
            const Value yaw = key(candidate, "yaw");
            ASSERT_FALSE(items(yaw).empty());
            double lo = std::numeric_limits<double>::infinity(), hi = -lo;
            for (const Value& y : items(yaw)) {
                lo = std::min(lo, num(y).value);
                hi = std::max(hi, num(y).value);
            }
            EXPECT_GT(hi - lo, 30);
        }
    }
}

TEST(OrderedRouteIntegrationTests, LinkcraftSectionKeepsRunoffAndFindsWithoutRecordedFacings) {
    REQUIRE_WORKER();
    const Value request = movement_fixture("linkcraft11-j5-j9.json");
    const Value source = key(request, "source"), initial = key(request, "initial");
    EXPECT_FALSE(is_truthy(key(source, "recordedFacingsUsed")));
    EXPECT_TRUE(json_eq(json("0"), key(initial, "yaw")));
    EXPECT_TRUE(json_eq(json("[]"), key(request, "constraints")));
    EXPECT_FALSE(is_truthy(key(source, "authoredScalarRulesUsed")));
    EXPECT_TRUE(json_eq(json("[0, 0, 0, 0, 0, 1]"), key(source, "recordedAllocation")));
    RouteSearch search;
    search.seconds = 30;
    search.candidate_seconds = 3;
    search.retries = 1;
    const Value result = to_value(find_route(request, route_compiler(), search));
    ASSERT_TRUE(json_eq(json(R"("feasible")"), key(result, "status"))) << canonical_json(result);
    const Value best = key(result, "best");
    EXPECT_TRUE(json_eq(json("[0, 0, 0, 0, 0, 0]"), key(best, "allocation")));
    const Value plan = key(best, "plan");
    EXPECT_TRUE(json_eq(json("24"), key(plan, "ticks")));
    const Value events = key(plan, "events");
    const Value event = items(events).at(1);
    EXPECT_TRUE(json_eq(json(R"("walk_off")"), key(event, "kind")));
    const std::size_t departure = static_cast<std::size_t>(as_int(key(event, "jump")));
    EXPECT_TRUE(json_eq(json("[true, false, false, false]"), slice(key(plan, "grounded"), departure, departure + 4)));
    const Value jumps = slice(key(plan, "jump"), departure, departure + 4);
    bool any_jump = false;
    for (const Value& j : items(jumps)) any_jump = any_jump || is_truthy(j);
    EXPECT_FALSE(any_jump);
    const Value candidate = key(best, "candidate");
    const Value position = items(key(candidate, "positions")).at(departure);
    EXPECT_FALSE(supported(key(request, "blocks"), 1, at_number(position, 0), at_number(position, 1)));
    const Value coefficients = compile(to_value(prepare_route(request)), plan, 3);
    const Value magnitude = key(coefficients, "magnitude");
    EXPECT_LT(at_number(magnitude, departure), .14);
    EXPECT_GT(at_number(magnitude, 0), .32);
    EXPECT_TRUE(json_eq(json(R"("continuous_horizontal_declared_regions_with_supplied_airtimes")"),
                      key(result, "validationLevel")));
    EXPECT_TRUE(json_eq(json(R"("not_run")"), key(result, "gameReplay")));
}

// The compiler with check_scene taking the scene contract, as check_geometry calls it.
SolveHooks geometry_compiler() {
    SolveHooks hooks = route_compiler();
    hooks.check_scene = [](const Value& geometry, const Value& positions, const Value& movement, const Value& ground,
                           double seconds, const Value& contacts, const Object& contract) {
        for (const auto& [name, _] : contract)
            if (name != "sneak" && name != "ladderTicks" && name != "velocities" && name != "friction")
                throw std::invalid_argument("Unsupported scene contract");
        const auto deadline = deadline_after(seconds);
        Object message{{"action", text("sceneCheck")}, {"scene", geometry},        {"positions", positions},
                       {"movement", movement},         {"expectedGround", ground},
                       {"contacts", is_truthy(contacts) ? contacts : array({})}};
        for (const auto& [name, v] : contract) put(message, name, v);
        const Value result = check_scene(object(message), seconds);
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
        const Scene scene = prepare_scene(key(result, "effectiveRequest"));
        const Value coefficients = compile(key(best, "route"), plan, 2);
        const Value candidate = key(best, "candidate");
        const Value initial = to_value(scene.initial);
        Object request = fields(coefficients);
        put(request, "version", integer_value(1));
        put(request, "ticks", key(plan, "ticks"));
        put(request, "position", every_other(key(initial, "position")));
        put(request, "velocity", every_other(key(initial, "velocity")));
        put(request, "yaw", key(candidate, "yaw"));
        put(request, "walls", key(plan, "walls"));
        put(request, "vertical", key(best, "vertical"));
        put(request, "objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", key(plan, "ticks")}}));
        const Problem problem = prepare_problem(object(request));
        EXPECT_TRUE(is_truthy(key(to_value(validate(problem, key(candidate, "yaw"))), "feasible")));
        const Value vertical = to_value(validate_vertical_schedule(route_from_value(key(best, "route")), key(best, "profiles"), plan_from_value(plan)));
        EXPECT_TRUE(is_truthy(key(check_geometry(to_value(scene.collision_scene.value()), fields(plan), fields(candidate),
                                                 fields(vertical), compiler, 3),
                                  "feasible")));
        bool f_wall = false;
        for (const ConstraintRow& w : problem.walls) f_wall = f_wall || w.mode == "F";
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

// ---- the run-allocation search (the schedule tests are in scene/route_test.cpp)

using test::route;

using Allocation = std::vector<std::int64_t>;
using Evaluate = std::function<Value(const Allocation&, const std::string&, const Value&, double)>;

Value outcome(const std::string& status) {
    return object({{"status", text(status)}, {"candidate", json(R"({"yaw": [], "positions": [[0.5, 0.5]]})")}});
}

// The allocation search over the prepared `r` with a 60 s budget.
Value allocations(const Value& r, const Evaluate& evaluate, bool improve = false, bool rank_equal_cost = false,
                  bool cancelled = false) {
    SolveHooks hooks;
    if (cancelled) hooks.cancelled = [] { return true; };
    const RouteEvaluate typed = [&](const Allocation& allocation, const std::string& stage, const Candidate* parent,
                                    double seconds) {
        const Value result = evaluate(allocation, stage, parent ? to_value(*parent) : kNull, seconds);
        RouteProbe probe{as_text(key(result, "status")), std::nullopt, std::nullopt, {}};
        for (const auto& [name, field] : fields(result))
            if (name == "candidate") {
                probe.candidate = test::candidate(field);
                probe.plan = Plan{};
            } else if (name != "status") {
                probe.details.emplace_back(name, field);
            }
        return probe;
    };
    return to_value(search_allocations(prepare_route(r), typed, 60, improve, rank_equal_cost, hooks));
}

TEST(OrderedRouteTests, EqualRunAllocationsRemainAvailableForObjectiveOptimization) {
    const Evaluate evaluate = [](const Allocation& allocation, const std::string& stage, const Value&, double) {
        if (allocation == Allocation{0, 0} && stage == "jump") return outcome("unknown");
        const std::int64_t value = allocation == Allocation{1, 0} ? 10 : 1;
        std::int64_t sum = 0;
        for (std::int64_t a : allocation) sum += a;
        return object({{"status", text("feasible")},
                       {"candidate", object({{"yaw", json("[]")}, {"positions", json("[]")}, {"objective", integer_value(value)}})},
                       {"plan", object({{"ticks", integer_value(24 + sum)}})}});
    };
    const Value result = allocations(route(), evaluate, true, true);
    EXPECT_TRUE(json_eq(json("1"), key(key(result, "best"), "cost")));
    EXPECT_TRUE(json_eq(json("[1, 0]"), key(key(result, "best"), "allocation")));
    EXPECT_TRUE(json_eq(json("10"), key(key(key(result, "best"), "candidate"), "objective")));
}

TEST(OrderedRouteTests, IncrementsTheFirstFailingJumpAndBacktracksAtSupportLimit) {
    std::vector<std::pair<Allocation, std::string>> calls;
    const Evaluate evaluate = [&](const Allocation& allocation, const std::string& stage, const Value&, double) {
        calls.emplace_back(allocation, stage);
        if (stage == "run") return outcome(allocation == Allocation{0, 2} ? "blocked" : "feasible");
        if (allocation == Allocation{0} || allocation == Allocation{1} || allocation == Allocation{1, 0})
            return outcome("feasible");
        return outcome("unknown");
    };
    const Value result = allocations(route(), evaluate);
    EXPECT_TRUE(json_eq(json("[1, 0]"), key(key(result, "best"), "allocation")));
    const std::vector<std::pair<Allocation, std::string>> expected{
        {{0}, "jump"}, {{0, 0}, "jump"}, {{0, 1}, "run"}, {{0, 1}, "jump"},
        {{0, 2}, "run"}, {{1}, "run"}, {{1}, "jump"}, {{1, 0}, "jump"}};
    EXPECT_EQ(expected, calls);
    EXPECT_TRUE(json_eq(json("1"), key(result, "backtracks")));
    EXPECT_FALSE(is_truthy(key(result, "minimumProven")));
    EXPECT_TRUE(is_truthy(key(result, "unresolved")));
}

TEST(OrderedRouteTests, UnknownRunBacktracksWithoutClaimingPhysicalInfeasibility) {
    const Evaluate evaluate = [](const Allocation& allocation, const std::string& stage, const Value&, double) {
        if (allocation == Allocation{0}) return outcome("unknown");
        return outcome(stage == "run" ? "unknown" : "feasible");
    };
    const Value result = allocations(route(1), evaluate);
    EXPECT_TRUE(json_eq(json(R"("unknown")"), key(result, "status")));
    Array tried;
    for (const Value& a : items(key(result, "attempts"))) tried.push_back(key(a, "allocation"));
    EXPECT_TRUE(json_eq(json("[[0], [1]]"), array(tried)));
    EXPECT_EQ(2u, items(key(result, "unresolved")).size());
    EXPECT_FALSE(is_truthy(key(result, "minimumProven")));
}

TEST(OrderedRouteTests, ImproveCanTradeAPriorTickForFewerLaterTicks) {
    Value r = route();
    Array bounds = items(key(r, "runBounds"));
    bounds[1] = json("[0, 3]");
    r = object(with(fields(r), "runBounds", array(bounds)));
    const Evaluate evaluate = [](const Allocation& allocation, const std::string& stage, const Value&, double) {
        if (stage == "run" || allocation.size() == 1) return outcome("feasible");
        return outcome(allocation == Allocation{0, 3} || allocation == Allocation{1, 0} ? "feasible" : "unknown");
    };
    const Value first = allocations(r, evaluate);
    const Value better = allocations(r, evaluate, true);
    EXPECT_TRUE(json_eq(json("[0, 3]"), key(key(first, "best"), "allocation")));
    EXPECT_TRUE(json_eq(json("[1, 0]"), key(key(better, "best"), "allocation")));
}

TEST(OrderedRouteTests, ZeroRunWitnessAttainsNonnegativeLowerBound) {
    const Value result = allocations(route(), [](const Allocation&, const std::string&, const Value&, double) {
        return outcome("feasible");
    });
    EXPECT_TRUE(json_eq(json("[0, 0]"), key(key(result, "best"), "allocation")));
    EXPECT_TRUE(is_truthy(key(result, "minimumProven")));
}

TEST(OrderedRouteTests, LimitsAndCancelDoNotLeaveAPartialRoute) {
    const Value r = object(with(fields(route()), "maxTotalRunTicks", integer_value(0)));
    Value result = allocations(r, [](const Allocation&, const std::string&, const Value&, double) { return outcome("unknown"); });
    EXPECT_TRUE(is_null(key(result, "best")));
    EXPECT_EQ(1u, items(key(result, "attempts")).size());
    result = allocations(
        r,
        [](const Allocation&, const std::string&, const Value&, double) {
            ADD_FAILURE() << "cancelled search evaluated";
            return outcome("unknown");
        },
        false, false, true);
    EXPECT_TRUE(json_eq(json(R"("cancelled")"), key(result, "status")));
}

TEST(OrderedRouteTests, ErrorStopsInsteadOfBecomingAnImpossibleSchedule) {
    const Value result = allocations(route(), [](const Allocation&, const std::string&, const Value&, double) {
        return json(R"({"status": "error", "error": "missing runtime"})");
    });
    EXPECT_TRUE(json_eq(json(R"("error")"), key(result, "status")));
    EXPECT_TRUE(json_eq(json("[]"), key(result, "unresolved")));
}

// ---- find_route publishes only complete plans

TEST(OrderedRouteTests, OnlyCompletePlansPublishOuterIncumbents) {
    // route(2): three equal blocks, runBounds [[1, 1], [1, 1]] and maxTotalRunTicks 2.
    const Value request = json(R"({"version": 1, "initial": {"position": [0.5, 1, 0.5], "velocity": [0, 0, 0], "yaw": -90},
                                   "blocks": [{"bounds": [0, 1, 0, 1], "top": 1}, {"bounds": [0, 1, 0, 1], "top": 1},
                                              {"bounds": [0, 1, 0, 1], "top": 1}],
                                   "airtimes": [12, 12], "runBounds": [[1, 1], [1, 1]], "maxTotalRunTicks": 2})");
    std::vector<Value> seen;
    SolveHooks hooks;
    hooks.compile = no_movement_compile;
    hooks.solve = [](const Problem& problem, double, bool, const std::function<void(const Candidate&)>& on_incumbent) {
        const Candidate candidate = validate(problem, numbers(problem.yaw));
        on_incumbent(candidate);
        NumericalResult result;
        result.status = "feasible";
        result.feasible = true;
        result.candidate.value = candidate;
        return result;
    };
    RouteSearch search;
    search.on_candidate = [&](const RouteBest& best) { seen.push_back(to_value(best)); };
    const Value result = to_value(find_route(request, hooks, search));
    EXPECT_TRUE(json_eq(text("feasible"), key(result, "status")));
    Array ticks;
    for (const Value& p : seen) ticks.push_back(key(key(p, "plan"), "ticks"));
    EXPECT_TRUE(json_eq(json("[26]"), array(ticks)));
    ASSERT_FALSE(seen.empty());
    EXPECT_TRUE(json_eq(json("[1, 1]"), key(seen[0], "allocation")));
    EXPECT_TRUE(json_eq(json("[0.5, 0.5]"), items(key(key(seen[0], "candidate"), "positions")).at(0)));  // position[::2]
}


TEST(OrderedRouteTests, CustomProjectionControlsFallbackDirection) {
    Problem problem;
    problem.yaw = {whole(0)};
    problem.base = {whole(0)};
    problem.objective.axis = "X";
    problem.objective.sense = "MAX";
    problem.objective.custom_yaw = whole(0);
    EXPECT_TRUE(json_eq(json("[10.0]"), numbers(objective_seed(problem))));
    problem.objective.custom_yaw = whole(-180);
    EXPECT_TRUE(json_eq(json("[-10.0]"), numbers(objective_seed(problem))));
}

}  // namespace
}  // namespace pkc
