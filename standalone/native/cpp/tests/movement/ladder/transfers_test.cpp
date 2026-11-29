#include "pkc/movement/ladder/transfers.hpp"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "pkc/movement/ladder/episodes.hpp"
#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/scene/ladders.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "gate_internal.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "support/compiler.hpp"
#include "support/ladder.hpp"
#include "tools/executable.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY

using test::is;

using test::recorded;
using test::file_sha256;
using test::worker;
using test::coefficient_request;
using test::compiler;

using test::ladder_route;
using test::solve_branches;

bool any_between(const Value& list, std::size_t from, std::size_t before_end) {  // any(list[from:-before_end])
    const Array& all = items(list);
    for (std::size_t t = from; t + before_end < all.size(); ++t)
        if (py_truthy(all[t])) return true;
    return false;
}

std::int64_t count_true(const Value& list) {  // sum(list)
    std::int64_t n = 0;
    for (const Value& v : items(list)) n += py_truthy(v);
    return n;
}

using test::replaced;
using test::head;
using test::first_where;
using test::Airborne;
using test::airborne_case;

// ---- LongLadderChainTests (tests/unit/movement/test_long_ladder_chains.py; Python skips it without PKC_IPOPT_PYTHON,
// this one runs no IPOPT)

TEST(LongLadderChainTests, SavedColdThreeAndPrescribedFiveClimbsRevalidateFullScene) {
    const std::vector<std::tuple<std::string, std::size_t, std::int64_t>> cases{{"three-climbing-ladders", 3, 50},
                                                                                 {"five-climbing-ladders", 5, 99}};
    for (const auto& [name, count, ticks] : cases) {
        SCOPED_TRACE(name);
        const Value e = read_json(recorded("experiments/contact-combinations/" + name + ".json"));
        EXPECT_EQ(as_text(key(e, "fixtureSha256")), file_sha256(recorded(as_text(key(e, "fixture")))));
        const Value p = prepare_problem(key(e, "problem"));
        const Value c = validate(p, key(key(e, "candidate"), "yaw"));
        EXPECT_TRUE(py_truthy(key(c, "feasible")));
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), "positions"), key(c, "positions")));
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), "velocity"), key(c, "velocity")));
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), "y"), key(c, "y")));
        EXPECT_TRUE(py_eq(integer_value(ticks), key(key(e, "plan"), "ticks")));
        const Value& events = key(key(e, "route"), "ladderEvents");
        EXPECT_EQ(count, items(events).size());
        bool climbs = true;
        for (const Value& v : items(events)) climbs = climbs && count_true(key(key(v, "schedule"), "hit")) >= 2;
        EXPECT_TRUE(climbs);
        EXPECT_FALSE(any_between(key(c, "onGround"), 1, 1));
        EXPECT_EQ(1, count_true(key(key(e, "plan"), "jump")));
        const Object vertical{{"vertical", key(p, "vertical")}, {"y", key(c, "y")}, {"vy", key(c, "vy")},
                              {"onGround", key(c, "onGround")}};
        EXPECT_TRUE(py_truthy(key(check_geometry(key(e, "geometry"), fields(key(e, "plan")), fields(key(e, "candidate")),
                                                 vertical, compiler(), 5),
                                  "feasible")));
    }
}

// Disabled: native compile_program rejects ladder events (src/gate.cpp, "native gate preparation does not support
// ladder events"), and ladder_route cannot copy the profile verbatim yet (see there); deferred item N1 fixes both,
// and its Python test stays in the suite until then.
TEST(LongLadderChainTests, DISABLED_FreshSolvesStartInsideFirstLadderWithoutTurningBackToItsCentre) {
    REQUIRE_WORKER();
    const std::vector<std::tuple<std::string, std::size_t, std::int64_t>> cases{{"three-climbing-ladders", 3, 50},
                                                                                 {"five-climbing-ladders", 5, 99}};
    for (const auto& [name, count, ticks] : cases) {
        SCOPED_TRACE(name);
        const Value e = read_json(recorded("experiments/contact-combinations/" + name + ".json"));
        const Value request = read_json(recorded(as_text(key(e, "fixture"))));
        const Value scene = prepare_scene(request);
        const double start_z = num(items(key(key(scene, "initial"), "position")).at(2)).value;
        EXPECT_GT(start_z, .5);
        EXPECT_TRUE(py_eq(integer_value(0),
                          key(key(items(key(key(e, "route"), "ladderEvents")).at(0), "schedule"), "entryState")));
        const std::string goal = as_text(key(scene, "goalBlock"));
        // Evidence saved before the profile rename names the input count `airtime`.
        Object profile;
        for (const auto& [k, v] : fields(items(key(e, "profiles")).at(0))) profile.emplace_back(k == "airtime" ? "duration" : k, v);
        const Value compiled = ladder_route(scene, object(profile), key(key(e, "route"), "ladderEvents"), goal);
        const Value checks = array(floor_checks(scene, {"start", goal}, items(key(compiled, "profiles")), nullptr));
        const Value r = solve_branches(compiled, checks, key(scene, "collisionScene"), 45, 10);
        EXPECT_TRUE(py_eq(text("feasible"), key(r, "status"))) << canonical_json(r);
        const Value& b = key(r, "best");
        EXPECT_TRUE(py_eq(integer_value(ticks), key(key(b, "plan"), "ticks")));
        EXPECT_EQ(count, items(key(key(b, "route"), "ladderEvents")).size());
        EXPECT_TRUE(py_truthy(key(key(b, "geometryCheck"), "feasible")));
        EXPECT_GT(num(items(items(key(key(b, "candidate"), "positions")).at(1)).at(1)).value, start_z);
        EXPECT_EQ(1, count_true(key(key(b, "plan"), "jump")));
        EXPECT_FALSE(any_between(key(key(b, "candidate"), "onGround"), 1, 1));
    }
}

// ---- MovementCompositionTests (tests/unit/movement/test_movement_composition.py)

TEST(MovementCompositionTests, DirectTransferSeamPreservesBothRegionsAndEntryHit) {
    Array events;
    const std::vector<std::tuple<const char*, std::int64_t, std::int64_t>> regions{{"a", 1, 3}, {"b", 3, 6}};
    for (const auto& [region, e, x] : regions) {
        Array hit;
        for (std::int64_t t = 0; t < 8; ++t) hit.push_back(boolean(e - 1 <= t && t < x - 1));
        const Value s = object({{"entryState", integer_value(e)}, {"exitState", integer_value(x)}, {"exitKind", text("side")},
                                {"ticks", integer_value(8)}, {"hit", array(hit)}, {"sneak", array(Array(8, boolean(false)))}});
        events.push_back(object({{"schedule", s}, {"column", object({{"id", text(region)}})}}));
    }
    const Array units = movement_program(8, events);
    Array spans;
    for (const Value& u : units) spans.push_back(array({key(u, "start"), key(u, "end")}));
    EXPECT_TRUE(py_eq(json("[[0, 2], [2, 6], [6, 8]]"), array(spans)));
    const UnitMasks masks = compile_units(8, units);
    EXPECT_EQ((std::vector<bool>{false, true, true, true, true, true, false, false, false}), masks.ladder_ticks);
    EXPECT_EQ((std::vector<bool>{true, true, true, true, true, false, false, false}), masks.hit);
}

TEST(MovementCompositionTests, EndpointStopsKeepTheirUnitAndChangeActualYCarry) {
    const Value fixture = read_json(recorded("fixtures/ladder-schedule-generator.json"));
    Object request = fields(fixture);
    put(request, "finishAtExit", boolean(true));
    put(request, "maxSchedules", integer_value(2000));
    const Value generated = generate_ladder_schedules(object(request));
    std::vector<std::pair<std::pair<bool, bool>, Value>> variants;  // the dict: first-insertion key order, last value
    for (const Value& s : items(key(generated, "schedules"))) {
        if (!py_equal(key(s, "climbWindow"), json("[0, 6]"))) continue;
        bool sneaking = false;
        for (const Value& v : items(key(s, "sneak"))) sneaking = sneaking || py_truthy(v);
        if (sneaking) continue;
        const std::pair<bool, bool> k{py_truthy(key(s, "beginningStop")), py_truthy(key(s, "endStop"))};
        auto found = std::find_if(variants.begin(), variants.end(), [&](const auto& entry) { return entry.first == k; });
        if (found == variants.end()) variants.emplace_back(k, s);
        else found->second = s;
    }
    std::set<std::pair<bool, bool>> keys;
    for (const auto& [k, s] : variants) keys.insert(k);
    EXPECT_EQ((std::set<std::pair<bool, bool>>{{false, false}, {true, false}, {false, true}, {true, true}}), keys);
    const auto baseline_entry = std::find_if(variants.begin(), variants.end(),
                                             [](const auto& entry) { return entry.first == std::pair{false, false}; });
    ASSERT_NE(variants.end(), baseline_entry);  // variants[False, False]
    const Value baseline = baseline_entry->second;
    const auto last = [](const Value& list) -> const Value& {
        const Array& all = items(list);
        if (all.empty()) throw std::out_of_range("IndexError");
        return all.back();
    };
    for (const auto& [k, s] : variants) {
        SCOPED_TRACE(std::string("beginningStop=") + (k.first ? "1" : "0") + " endStop=" + (k.second ? "1" : "0"));
        Array types;
        for (const Value& u : items(key(s, "movementUnits"))) types.push_back(key(u, "type"));
        EXPECT_TRUE(py_eq(json(R"(["ladder_climb"])"), array(types)));
        EXPECT_TRUE(py_eq(integer_value(7), key(s, "ticks")));
        EXPECT_TRUE(py_eq(integer_value(2), items(key(key(s, "trace"), "position")).at(0)));
        EXPECT_TRUE(py_eq(real(kRestCarry), items(key(key(s, "trace"), "velocity")).at(0)));
        EXPECT_TRUE(py_eq(key(s, "stopInputs"), key(items(key(s, "movementUnits")).at(0), "stopInputs")));
        if (k != std::pair{false, false})
            EXPECT_LT(num(last(key(key(s, "trace"), "position"))).value, num(last(key(key(baseline, "trace"), "position"))).value);
        if (k.second) {
            EXPECT_FALSE(py_truthy(items(key(key(s, "trace"), "climbRefreshed")).at(5)));
            EXPECT_FALSE(py_equal(items(key(key(s, "trace"), "velocity")).at(6), items(key(key(baseline, "trace"), "velocity")).at(6)));
        }
    }
}

TEST(MovementCompositionTests, ActualExtraWallContactCannotRestartClimbing) {
    const Airborne c = airborne_case();
    Value event = items(key(c.program, "ladderEvents")).at(1);
    for (std::size_t t = 14; t < 18; ++t) {
        event = replaced(event, {"schedule", "hit", std::to_string(t)}, boolean(false));
        event = replaced(event, {"schedule", "trace", "climbRefreshed", std::to_string(t)}, boolean(false));
    }
    EXPECT_THROW(movement_program(as_int(key(key(event, "schedule"), "ticks")), {event}), std::invalid_argument);
}

// iter_chain_programs' result as chain_programs returns it: the report with the programs sorted by duration (stable).
Value chain_programs(const Value& first, const Array& regions, const Value& target, const ChainOptions& options,
                     const ContactStops& stops) {
    const Value result = iter_chain_programs(first, regions, {}, target, options, stops);
    Array programs = items(key(result, "programs"));
    std::stable_sort(programs.begin(), programs.end(), [](const Value& a, const Value& b) {
        return as_int(key(key(a, "profile"), "duration")) < as_int(key(key(b, "profile"), "duration"));
    });
    return object(with(fields(key(result, "report")), "programs", array(programs)));
}

Value chain_programs(const Value& first, const Value& target, const ChainOptions& options, const ContactStops& stops) {
    return chain_programs(first, {}, target, options, stops);
}

// The Python test runs the Python chain (PKC_NATIVE_CORE='') and patches its internals for its prefix-cap half; by the
// user's decision its cancel, deadline and max_pending=0 assertions run on the native iter_chain_programs here, and the
// patch-dependent rest (from `extension = compose_ladder_episodes(...)` on) waits for the fakes design.
TEST(MovementCompositionTests, ChainCancellationAndPrefixCapAreExplicit) {
    const Airborne c = airborne_case();
    const Value first = items(key(c.program, "ladderEvents")).at(0);
    const Value target = json(R"({"top": 3, "bounds": [0, 1, 2, 3]})");
    ContactStops cancelled;
    cancelled.cancelled = [] { return true; };  // a set cancel_event
    Value r = chain_programs(first, target, ChainOptions{}, cancelled);
    EXPECT_TRUE(py_eq(text("cancelled"), key(r, "termination")));
    EXPECT_TRUE(py_eq(json("[]"), key(r, "programs")));
    ContactStops expired;
    expired.deadline_passed = [] { return true; };  // deadline=time.monotonic()-1
    r = chain_programs(first, target, ChainOptions{}, expired);
    EXPECT_TRUE(py_eq(text("deadline"), key(r, "termination")));
    ChainOptions no_pending;
    no_pending.max_pending = 0;
    EXPECT_THROW(chain_programs(first, target, no_pending, {}), std::invalid_argument);
}

// The Python test runs the Python chain (PKC_NATIVE_CORE='') with append_ladder_programs replaced by `extend`, which is
// ChainOptions::append_programs here. It also replaces scene.ladders.movement_contexts with [episodes[0]['wall']]; the
// fake ignores the wall, so what that patch fixes is one wall per region, which the real movement_contexts gives these
// columns without solids (checked first).
TEST(MovementCompositionTests, ChainQueueCanExtendThroughFiveAirbornePrefixes) {
    const Value evidence = read_json(recorded("experiments/contact-combinations/five-airborne-ladders.json"));
    const Value episodes = key(evidence, "episodes");
    ASSERT_EQ(5u, items(episodes).size());
    std::vector<Value> prefixes;
    EpisodeOptions compose;
    compose.max_inputs = 100;
    for (std::size_t n = 1; n <= 5; ++n) {
        prefixes.push_back(compose_ladder_episodes(integer_value(20), kNull, head(episodes, n), compose));
        ASSERT_FALSE(is_null(prefixes.back())) << n;
    }
    Array columns;
    for (const Value& e : items(episodes)) columns.push_back(key(e, "column"));
    for (const Value& column : columns)
        ASSERT_EQ(1u, items(movement_contexts(column, json("[]"), true)).size()) << canonical_json(key(column, "id"));
    const Value first = items(key(prefixes[0], "ladderEvents")).at(0);
    ChainOptions options;
    options.max_inputs = 100;
    options.max_interactions = 5;
    options.append_programs = [&](const Value& prefix, const Value& column, const Value&, const AppendOptions&,
                                  const ContactStops&) {
        const std::size_t n = items(key(prefix, "episodes")).size();
        const bool next = py_equal(key(column, "id"), key(columns.at(n), "id"));
        return object({{"programs", next ? array({prefixes.at(n)}) : json("[]")}, {"generated", integer_value(1)}});
    };
    const Value r = chain_programs(first, columns, json(R"({"top": 8, "bounds": [-1, 1, 9, 15]})"), options, {});
    const auto five = [](const Value& p) { return items(key(p, "episodes")).size() == 5; };
    const Array& programs = items(key(r, "programs"));
    ASSERT_TRUE(std::any_of(programs.begin(), programs.end(), five));
    const Value final_program = first_where(key(r, "programs"), five);
    EXPECT_TRUE(py_eq(integer_value(58), key(key(final_program, "profile"), "duration")));
    EXPECT_EQ(1, count_true(key(key(final_program, "profile"), "jump")));
    EXPECT_FALSE(any_between(key(key(final_program, "profile"), "grounded"), 1, 1));
    EXPECT_TRUE(py_eq(integer_value(5), key(r, "expandedPrefixes")));
}

TEST(MovementCompositionTests, AppendReoptimizesACompletePrefixInsteadOfRequiringAFloor) {
    const Airborne c = airborne_case();
    const Value prefix = open_program(items(key(c.program, "ladderEvents")).at(0));
    const Value& second = items(c.episodes).at(1);
    AppendOptions options;
    options.toward = json("[0.7, 2.5]");
    options.max_inputs = 48;
    options.max_entry = 6;
    options.max_programs = 64;
    const Value result = append_ladder_programs(prefix, key(second, "column"), key(second, "wall"), options, {});
    EXPECT_TRUE(py_truthy(key(result, "programs")));
    EXPECT_TRUE(py_truthy(key(result, "unprobedEntries")));
    const Value next_prefix = first_where(key(result, "programs"), [](const Value& p) {
        const Array& episodes = items(key(p, "episodes"));
        if (episodes.empty()) throw std::out_of_range("IndexError");
        return py_equal(key(episodes.back(), "entryState"), integer_value(11)) && is(key(episodes.back(), "exitKind"), "top");
    });
    EXPECT_TRUE(py_eq(text("airborne"), key(next_prefix, "terminal")));
    EXPECT_TRUE(py_eq(integer_value(1), key(items(key(next_prefix, "episodes")).at(0), "entryState")));
    EXPECT_TRUE(py_eq(key(key(prefix, "trace"), "position"), head(key(key(next_prefix, "trace"), "position"), 7)));
    EXPECT_TRUE(py_eq(key(key(prefix, "trace"), "velocity"), head(key(key(next_prefix, "trace"), "velocity"), 7)));
    EXPECT_EQ(1, count_true(key(key(next_prefix, "profile"), "jump")));
    EXPECT_FALSE(any_between(key(key(next_prefix, "profile"), "grounded"), 1, 0));
}

TEST(MovementCompositionTests, RealAppendGeneratorRepeatsAcrossFiveClimbingRegions) {
    const Airborne c = airborne_case();
    Value prefix = open_program(items(key(c.program, "ladderEvents")).at(0));
    for (std::int64_t i = 1; i < 5; ++i) {
        SCOPED_TRACE(i);
        const Value column = object({{"id", text("climb:" + std::to_string(i))}, {"x", integer_value(0)},
                                     {"z", integer_value(2 * i)}, {"minY", integer_value(0)}, {"maxY", integer_value(i + 2)}});
        const Value wall = replaced(key(items(key(c.program, "ladderEvents")).at(1), "wall"), {"parts"},
                                    array({object({{"solidIndex", integer_value(i)},
                                                   {"box", array({integer_value(1), integer_value(0), integer_value(2 * i),
                                                                  integer_value(2), integer_value(i + 2),
                                                                  integer_value(2 * i + 1)})}})}));
        AppendOptions options;
        options.toward = json("[0.7, 9]");
        options.max_inputs = 110;
        options.max_entry = 6;
        options.max_programs = 64;
        const Value result = append_ladder_programs(prefix, column, wall, options, {});
        const std::int64_t duration = as_int(key(key(prefix, "profile"), "duration"));
        Array choices;
        for (const Value& p : items(key(result, "programs"))) {
            const Array& episodes = items(key(p, "episodes"));
            if (episodes.empty()) throw std::out_of_range("IndexError");
            if (py_equal(key(episodes.back(), "entryState"), integer_value(duration + 5)) &&
                is(key(episodes.back(), "exitKind"), "top"))
                choices.push_back(p);
        }
        ASSERT_FALSE(choices.empty()) << "count " << i + 1 << " generation "
                                      << canonical_json(get_or_null(fields(result), "generation"));
        const Value next_prefix = choices.at(0);
        const std::size_t cut = static_cast<std::size_t>(duration);
        EXPECT_TRUE(py_eq(key(key(prefix, "trace"), "position"), head(key(key(next_prefix, "trace"), "position"), cut + 1)));
        EXPECT_TRUE(py_eq(key(key(prefix, "trace"), "velocity"), head(key(key(next_prefix, "trace"), "velocity"), cut + 1)));
        prefix = next_prefix;
    }
    EXPECT_EQ(5u, items(key(prefix, "episodes")).size());
    EXPECT_TRUE(py_eq(text("airborne"), key(prefix, "terminal")));
    EXPECT_EQ(1, count_true(key(key(prefix, "profile"), "jump")));
    EXPECT_FALSE(any_between(key(key(prefix, "profile"), "grounded"), 1, 0));
    Array exits;
    for (const Value& e : items(key(prefix, "episodes"))) exits.push_back(key(e, "exitState"));
    EXPECT_TRUE(py_eq(json("[6, 25, 43, 62, 81]"), array(exits)));
}

// Disabled: native compile_program rejects ladder events (src/gate.cpp, "native gate preparation does not support
// ladder events"), and ladder_route cannot copy the profile verbatim yet (see there); deferred item N1 fixes both,
// and its Python test stays in the suite until then.
TEST(MovementCompositionTests, DISABLED_UnitsRetimeTogetherWithRunsHitsAndSneak) {
    const Airborne c = airborne_case();
    Object route = fields(key(ladder_route(c.scene, key(c.program, "profile"), key(c.program, "ladderEvents"), "b"), "route"));
    put(route, "maxTotalRunTicks", integer_value(2));
    put(route, "runBounds", json("[[0, 2]]"));
    const Value prepared = prepare_route(object(route));
    const Value a = schedule(prepared, {0}), b = schedule(prepared, {2});
    const Array& before_units = items(key(a, "movementUnits"));
    const Array& after_units = items(key(b, "movementUnits"));
    ASSERT_FALSE(after_units.empty());  // b['movementUnits'][0]
    EXPECT_TRUE(py_eq(json(R"({"type": "normal", "start": 0, "end": 2, "grounded": true})"), after_units[0]));
    for (std::size_t i = 0; i < before_units.size() && i + 1 < after_units.size(); ++i) {
        SCOPED_TRACE(i);
        const Value& before = before_units[i];
        const Value& after = after_units[i + 1];
        EXPECT_TRUE(py_eq(key(before, "type"), key(after, "type")));
        EXPECT_TRUE(py_eq(integer_value(as_int(key(before, "start")) + 2), key(after, "start")));
        EXPECT_TRUE(py_eq(integer_value(as_int(key(before, "end")) + 2), key(after, "end")));
        for (const char* name : {"hitWindow", "occupiedStates", "hitInputs", "stopInputs", "sneakInputs"})
            if (const Value* ticks = get(fields(before), name)) {
                Array shifted;
                for (const Value& t : items(*ticks)) shifted.push_back(integer_value(as_int(t) + 2));
                EXPECT_TRUE(py_eq(array(shifted), key(after, name))) << name;
            }
    }
}

// Disabled: native compile_program rejects ladder events (src/gate.cpp, "native gate preparation does not support
// ladder events"), and ladder_route cannot copy the profile verbatim yet (see there); deferred item N1 fixes both,
// and its Python test stays in the suite until then.
TEST(MovementCompositionTests, DISABLED_LegacySavedRouteWithoutUnitsReconstructsTheSameProgram) {
    const Airborne c = airborne_case();
    const Value route = prepare_route(key(ladder_route(c.scene, key(c.program, "profile"), key(c.program, "ladderEvents"), "b"), "route"));
    const Value expected = key(schedule(route, {0}), "movementUnits");
    Object legacy = fields(route);
    if (!get(legacy, "movementUnits")) throw std::invalid_argument("KeyError: 'movementUnits'");  // del route['movementUnits']
    erase(legacy, "movementUnits");
    EXPECT_TRUE(py_eq(expected, key(schedule(object(legacy), {0}), "movementUnits")));
}

// ---- MovementCompositionIntegrationTests (Python skips it without PKC_IPOPT_PYTHON)

// Disabled: native compile_program rejects ladder events (src/gate.cpp, "native gate preparation does not support
// ladder events"), and ladder_route cannot copy the profile verbatim yet (see there); deferred item N1 fixes both,
// and its Python test stays in the suite until then.
TEST(MovementCompositionIntegrationTests, DISABLED_FiveAirborneLaddersAndBottomExitSolveFromEpisodeContracts) {
    REQUIRE_WORKER();
    const std::vector<std::pair<std::string, std::size_t>> cases{{"five-airborne-ladders", 5}, {"ladder-bottom-exit", 1}};
    for (const auto& [name, count] : cases) {
        SCOPED_TRACE(name);
        const Value e = read_json(recorded("experiments/contact-combinations/" + name + ".json"));
        const std::string fixture = recorded(as_text(key(e, "fixture")));
        EXPECT_EQ(as_text(key(e, "fixtureSha256")), file_sha256(fixture));
        const Value scene = prepare_scene(read_json(fixture));
        const Array& blocks = items(key(scene, "blocks"));
        ASSERT_FALSE(blocks.empty());  // scene['blocks'][-1]
        EpisodeOptions options;
        options.max_inputs = 100;
        options.initial_velocity = real(kRestCarry);
        const Value p = compose_ladder_episodes(items(key(key(scene, "initial"), "position")).at(1), key(blocks.back(), "top"),
                                                key(e, "episodes"), options);
        const Value compiled = ladder_route(scene, key(p, "profile"), key(p, "ladderEvents"), "goal");
        const Value checks = array(floor_checks(scene, {"start", "goal"}, items(key(compiled, "profiles")), nullptr));
        const Value r = solve_branches(compiled, checks, key(scene, "collisionScene"), 30, 5);
        EXPECT_TRUE(py_eq(text("feasible"), key(r, "status"))) << canonical_json(r);
        const Value& b = key(r, "best");
        EXPECT_TRUE(py_truthy(key(key(b, "geometryCheck"), "feasible")));
        EXPECT_EQ(count, items(key(key(b, "route"), "ladderEvents")).size());
        EXPECT_FALSE(any_between(key(key(b, "candidate"), "onGround"), 1, 1));
        EXPECT_EQ(1, count_true(key(key(b, "plan"), "jump")));
        if (name == "ladder-bottom-exit") {
            const Value& s = key(items(key(key(b, "route"), "ladderEvents")).at(0), "schedule");
            EXPECT_TRUE(py_eq(text("bottom"), key(s, "exitKind")));
            const std::int64_t exit = as_int(key(s, "exitState"));
            const Value& y = key(key(b, "candidate"), "y");
            EXPECT_GE(num(items(y).at(static_cast<std::size_t>(exit - 1))).value, 20);
            EXPECT_LT(num(items(y).at(static_cast<std::size_t>(exit))).value, 20);
        }
        const Value problem = prepare_problem(key(e, "problem"));
        const Value candidate = validate(problem, key(key(e, "candidate"), "yaw"));
        EXPECT_TRUE(py_truthy(key(candidate, "feasible")));
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), "positions"), key(candidate, "positions")));
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), "velocity"), key(candidate, "velocity")));
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), "y"), key(candidate, "y")));
        const Object vertical{{"vertical", key(problem, "vertical")}, {"y", key(candidate, "y")},
                              {"vy", key(candidate, "vy")}, {"onGround", key(candidate, "onGround")}};
        EXPECT_TRUE(py_truthy(key(check_geometry(key(e, "geometry"), fields(key(e, "plan")), fields(key(e, "candidate")),
                                                 vertical, compiler(), 5),
                                  "feasible")));
    }
}

}  // namespace
}  // namespace pkc
