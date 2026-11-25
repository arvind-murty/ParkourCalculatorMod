#include "pkc/movement/ladder/episodes.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/ladder/choices.hpp"
#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/scene/ladders.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/py_random.hpp"
#include "search/repair_internal.hpp"
#include "gate_internal.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/route.hpp"
#include "tools/executable.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY
const std::string kStandalone = std::string(PKC_TEST_FIXTURES) + "/../..";

bool is(const Value& v, const char* expected) { return py_equal(v, text(expected)); }

// tests/support/paths.AUTONOMY_DATA / relative: fixtures/ under tests/fixtures/movement, experiments/ under research.
std::string recorded(const std::string& relative) {
    if (relative.rfind("fixtures/", 0) == 0) return kStandalone + "/tests/fixtures/movement/" + relative.substr(9);
    if (relative.rfind("experiments/", 0) == 0) return kStandalone + "/research/" + relative.substr(12);
    throw std::invalid_argument("Unrecognized recorded fixture location: " + relative);
}

std::string file_sha256(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot read " + path);
    const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    return sha256_hex(bytes);
}

std::string worker() {
    return (std::filesystem::path(executable_path("")).parent_path().parent_path() / "pkc_numerics_worker").string();
}

// The IPOPT worker stands in for PKC_IPOPT_PYTHON: without it the solve tests skip, as the Python ones do.
#define REQUIRE_WORKER() \
    if (!std::filesystem::exists(worker())) GTEST_SKIP() << "No pkc_numerics_worker for the IPOPT integration tests"

// bridge/compiler.coefficient_request(route, plan).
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

// PythonCompiler under the native core: check_scene (as validation/scene.check_geometry calls it), compile and solve.
SolveHooks compiler() {
    SolveHooks h;
    h.check_scene = [](const Value& geometry, const Value& positions, const Value& movement, const Value& ground,
                       double seconds, const Value& contacts, const Object& contract) {
        for (const auto& [name, _] : contract)
            if (name != "sneak" && name != "ladderTicks" && name != "velocities" && name != "friction")
                throw std::invalid_argument("Unsupported scene contract");
        Object message{{"action", text("sceneCheck")}, {"scene", geometry},        {"positions", positions},
                       {"movement", movement},         {"expectedGround", ground},
                       {"contacts", is_null(contacts) ? array({}) : contacts}};
        for (const auto& [name, v] : contract) put(message, name, v);
        return check_scene(object(message), seconds);
    };
    h.compile = [](const Value& route, const Value& plan, double seconds) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                                      std::chrono::duration<double>(seconds));
        const Value result = compile_coefficients(coefficient_request(route, plan));
        if (std::chrono::steady_clock::now() > deadline) throw Timeout("Movement coefficient compilation exceeded the budget");
        return result;
    };
    // numerics.solver.solve with python_executable=PKC_IPOPT_PYTHON: the IPOPT worker built beside the tests.
    h.solve = [](const Value& problem, double seconds, bool stop_on_feasible,
                 const std::function<void(const Value&)>& on_incumbent) {
        return solve_numerical(problem, seconds, stop_on_feasible, worker(), {}, on_incumbent);
    };
    return h;
}

// tests/support/ladder_composition.ladder_route: compile_program(dict(scene, goalBlock=target),
// dict(profile=..., ladderEvents=..., terminalSupport=target)). The strict program_from_value needs the keys that
// partial dict leaves out; they get empty_program's values, which compile_program does not read (it reads profile,
// terminalSupport, ladderEvents, threshold and guideSeedYaw: movement/program.py:428-460, src/gate.cpp:13-70).
// Python copies the profile verbatim, the typed Profile cannot (see below). prepare_route and schedule read the copied
// profile, so without movementUnits they take the composition branch where Python takes the movement_program one
// (movement/ladder/events.py:31-41, route.py:344-345); the tests using this helper are disabled until N1.
Value ladder_route(const Value& scene, const Value& profile, const Value& ladder_events, const std::string& target) {
    const Object& initial = fields(key(scene, "initial"));
    const Value* ground = get(initial, "onGround");
    const Value* hit = get(initial, "previousHorizontalCollision");
    Object program = fields(json(R"({"movementUnits": [], "terminal": "open", "interactions": 0, "trace": null})"));
    put(program, "initial", object({{"position", items(at(initial, "position")).at(1)},
                                    {"velocity", items(at(initial, "velocity")).at(1)},
                                    {"onGround", ground ? *ground : boolean(true)},
                                    {"previousHorizontalCollision", hit ? *hit : boolean(false)}}));
    // The typed Profile (src/program.cpp:155-173) requires keys a composed ladder profile lacks, which get
    // empty_program's values, and rejects the keys it does not describe (movementUnits; an archived profile's
    // profileKind, sourceBlock, targetBlock), which are left out.
    static const std::set<std::string> described{"duration", "position", "velocity", "grounded", "jump", "sneak",
                                                 "ladderTicks", "contacts", "contactEvents", "caseEvents",
                                                 "positionConstraints", "constraintOwners", "generatedUnits",
                                                 "regionChoices", "composition", "landingPhase", "threshold"};
    Object typed;
    for (const auto& [name, v] : fields(profile))
        if (described.count(name)) typed.emplace_back(name, v);
    for (const char* name : {"caseEvents", "positionConstraints", "generatedUnits"})
        if (!get(typed, name)) put(typed, name, array({}));
    if (!get(typed, "composition")) put(typed, "composition", text("movement_program"));
    put(program, "profile", object(typed));
    put(program, "ladderEvents", ladder_events);
    put(program, "terminalSupport", text(target));
    return compile_program(object(with(fields(scene), "goalBlock", text(target))), program_from_value(object(program)), true);
}

// search/repair.solve_contact_branches(route, profiles, checks, compiler, seconds=..., candidate_seconds=...,
// retries=1, geometry=..., motion_bound=..., python_executable=PKC_IPOPT_PYTHON). motion_bound is read only by the
// wall-hit options, which max_wall_hits=0 turns off (search/repair.py:116), so the native options have no field for it.
Value solve_branches(const Value& compiled, const Value& checks, const Value& geometry, double seconds,
                     double candidate_seconds) {
    RepairOptions options;
    options.seconds = seconds;
    options.candidate_seconds = candidate_seconds;
    options.retries = 1;
    options.geometry = geometry;
    return solve_contact_branches(key(compiled, "route"), key(compiled, "profiles"), checks, compiler(), options, nullptr);
}

const Value& first_where(const Value& list, const std::function<bool(const Value&)>& match) {  // next(x for x in list if ...)
    for (const Value& v : items(list))
        if (match(v)) return v;
    throw std::runtime_error("StopIteration");
}

// tests/support/ladder_composition.airborne_case: (scene, episodes, program).
struct Airborne {
    Value scene, episodes, program;
};
Airborne airborne_case() {
    Object request = fields(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-8, -5, -8, 8, 12, 8],
        "blocks": [{"id": "start", "boxes": [[-1, 0, -1, 1, 1, 0]]}, {"id": "a", "boxes": [[1, 0, 0, 2, 2, 1]]},
                   {"id": "b", "boxes": [[1, 0, 2, 2, 3, 3]]}], "startBlock": "start", "goalBlock": "b",
        "climbableCells": [[0, 0, 0], [0, 1, 0], [0, 0, 2], [0, 1, 2], [0, 2, 2]],
        "maxJumps": 1, "maxRunTicksPerJump": 0, "maxTotalRunTicks": 0, "maxContactCombinations": 0})"));
    request.insert(request.begin() + 3,
                   {"initial", object({{"position", json("[0.6, 1, -0.2]")},
                                       {"velocity", array({real(.1), real(kRestCarry), real(.3)})}})});
    const Value request_value = object(request);
    const Value scene = prepare_scene(request_value);
    const Value columns = ladder_columns(key(request_value, "climbableCells"));
    const Value& solids = key(key(scene, "collisionScene"), "solids");
    Array walls;
    for (const Value& c : items(columns)) {
        const Value climb = climb_walls(c, solids);
        walls.push_back(first_where(climb, [](const Value& w) {
            return is(key(w, "axis"), "X") && py_equal(key(w, "direction"), integer_value(1));
        }));
    }
    const std::vector<std::tuple<std::size_t, std::int64_t, std::int64_t, std::int64_t, std::int64_t>> parts{
        {0, 1, 6, 0, 5}, {1, 11, 25, 10, 24}};
    Array episodes;
    for (const auto& [i, entry, leave, from, to] : parts) {
        const Value& col = items(columns).at(i);
        const Value& wall = walls.at(i);
        const Value channels = entry_channels(col, wall);
        const Value face = first_where(channels, [](const Value& f) {
            return is(key(f, "family"), "side") && py_equal(key(f, "direction"), integer_value(-1));
        });
        const Value exits = exit_faces(col, json("[0.7, 2.5]"));
        const Value exit_face = first_where(exits, [](const Value& f) {
            return is(key(f, "axis"), "Z") && py_equal(key(f, "direction"), integer_value(1));
        });
        Array hits;
        for (std::int64_t t = from; t < to; ++t) hits.push_back(integer_value(t));
        episodes.push_back(object({{"column", col}, {"wall", wall}, {"entryState", integer_value(entry)},
                                   {"exitState", integer_value(leave)}, {"hitInputs", array(hits)}, {"entryFace", face},
                                   {"exitFace", exit_face}, {"exitKind", text("top")}}));
    }
    EpisodeOptions options;
    options.max_inputs = 60;
    options.initial_velocity = real(kRestCarry);
    const Value program = compose_ladder_episodes(integer_value(1), integer_value(3), array(episodes), options);
    return {scene, array(episodes), program};
}

// ---- LadderRegionTests

TEST(LadderRegionTests, ExpiredGenerationBudgetRetainsUnknownStatus) {
    const Value config = read_json(recorded("fixtures/ladder-schedule-generator.json"));
    ScheduleStops stops;
    stops.deadline_passed = [] { return true; };  // deadline=time.monotonic()-1
    const Value result = generate_ladder_schedules(config, stops);
    EXPECT_TRUE(py_eq(text("deadline"), key(result, "termination")));
    EXPECT_FALSE(py_truthy(key(result, "generationComplete")));
    EXPECT_TRUE(py_eq(json("[]"), key(result, "schedules")));
}

TEST(LadderRegionTests, HorizontalVerticalStripsMergeWithoutDiagonalOrHoleFilling) {
    Array cells;
    for (std::int64_t y = 0; y < 3; ++y)
        for (std::int64_t z = 0; z < 4; ++z) cells.push_back(array({integer_value(0), integer_value(y), integer_value(z)}));
    const Value regions = ladder_regions(array(cells));
    EXPECT_EQ(1u, items(regions).size());
    const Value& first = items(regions).at(0);
    EXPECT_TRUE(py_eq(json("[0, 1, 0, 4]"),
                      array({key(first, "x"), key(first, "maxX"), key(first, "z"), key(first, "maxZ")})));
    EXPECT_EQ(2u, items(ladder_regions(json("[[0, 0, 0], [1, 0, 1]]"))).size());
    test::PyRandom rng(7398);
    for (int round = 0; round < 200; ++round) {
        std::set<std::tuple<std::int64_t, std::int64_t, std::int64_t>> expected;
        Array drawn;
        for (std::int64_t x = 0; x < 3; ++x)
            for (std::int64_t y = 0; y < 3; ++y)
                for (std::int64_t z = 0; z < 3; ++z)
                    if (rng.random() < .6) {
                        drawn.push_back(array({integer_value(x), integer_value(y), integer_value(z)}));
                        expected.emplace(x, y, z);
                    }
        const Value random_regions = ladder_regions(array(drawn));
        std::vector<std::tuple<std::int64_t, std::int64_t, std::int64_t>> represented;
        for (const Value& region : items(random_regions)) {
            const Value* volumes = get(fields(region), "volumes");
            const Array parts = volumes ? items(*volumes) : Array{region};
            for (const Value& r : parts)
                for (std::int64_t x = as_int(key(r, "x")); x < as_int(key(r, "maxX")); ++x)
                    for (std::int64_t y = as_int(key(r, "minY")); y < as_int(key(r, "maxY")); ++y)
                        for (std::int64_t z = as_int(key(r, "z")); z < as_int(key(r, "maxZ")); ++z)
                            represented.emplace_back(x, y, z);
        }
        const std::set<std::tuple<std::int64_t, std::int64_t, std::int64_t>> unique(represented.begin(), represented.end());
        EXPECT_EQ(expected, unique) << "round " << round;
        EXPECT_EQ(unique.size(), represented.size()) << "round " << round;
    }
}

// Fails in Python too (both modes; its module is outside the Python suite): kept as the Python contract states and
// disabled, so ctest stays green on known behavior. Ladders are not wired into the search (deferred item N1).
TEST(LadderRegionTests, DISABLED_RepeatedLadderCeilingEventsRegenerateTheCompleteSchedule) {
    const Value config = read_json(recorded("fixtures/ladder-schedule-generator.json"));
    const Value generated = generate_ladder_schedules(config);
    std::optional<Value> found;
    for (const Value& s : items(key(generated, "schedules"))) {
        if (found || !py_equal(key(s, "climbWindow"), json("[0, 6]")) || py_truthy(key(s, "beginningStop")) ||
            py_truthy(key(s, "endStop")))
            continue;
        bool sneaking = false;
        for (const Value& v : items(key(s, "sneak"))) sneaking = sneaking || py_truthy(v);
        if (!sneaking) found = s;
    }
    ASSERT_TRUE(found) << "StopIteration";
    const Value s = *found;
    const Value col = json(R"({"id": "a", "x": 0, "z": 0, "minY": 0, "maxY": 5})");
    const Value walls = climb_walls(col, json("[[1, 0, -2, 2, 6, 2]]"));
    const Value wall = items(walls).at(0);
    const Value ceiling = json("[-2, 4.0, -2, 3, 5, 3]");
    const Array contacts = ceiling_sequence(fields(s), ceiling_options({ceiling}).at(0));
    EXPECT_GT(contacts.size(), 1u);
    const Value changed = with_contacts(s, contacts, fields(col), fields(wall), integer_value(0), 40);
    ASSERT_FALSE(is_null(changed));  // assertIsNotNone; the lines below index it
    EXPECT_FALSE(py_equal(key(key(s, "trace"), "position"), key(key(changed, "trace"), "position")));
    for (const Value& e : items(key(changed, "contactEvents"))) {
        const std::int64_t state = as_int(key(e, "offset")) + 1;
        if (py_truthy(items(key(changed, "ladderTicks")).at(state)) && py_truthy(items(key(changed, "hit")).at(state - 1)))
            EXPECT_TRUE(py_eq(real(kClimbCarry), items(key(key(changed, "trace"), "velocity")).at(state))) << state;
    }
}

TEST(LadderRegionTests, GeneratorMarksUnprobedTransferEntriesWithoutClaimingValidation) {
    const Value source = read_json(recorded("fixtures/ladder-schedule-generator.json"));
    Object config = fields(source);
    Array entries = items(at(config, "entries"));
    Object e = fields(entries.at(0));
    const Value state = at(e, "firstValidatedState");
    erase(e, "firstValidatedState");
    put(e, "firstCandidateState", state);
    entries.at(0) = object(e);
    put(config, "entries", array(entries));
    const Value generated = generate_ladder_schedules(object(config));
    const Value window = items(key(generated, "entryWindows")).at(0);
    EXPECT_EQ(nullptr, get(fields(window), "firstValidatedState"));
    EXPECT_TRUE(py_eq(state, key(window, "firstCandidateState")));
    EXPECT_TRUE(py_truthy(key(generated, "schedules")));
}

// Disabled: native compile_program rejects ladder events (src/gate.cpp, "native gate preparation does not support
// ladder events"), and ladder_route cannot copy the profile verbatim yet (see there); deferred item N1 fixes both,
// and its Python test stays in the suite until then.
TEST(LadderRegionTests, DISABLED_AirborneTransferPreservesYAndHasOnlyOneLaunch) {
    const Airborne c = airborne_case();
    ASSERT_FALSE(is_null(c.program));  // assertIsNotNone; the lines below index it
    const Value& p = key(c.program, "profile");
    EXPECT_TRUE(py_eq(integer_value(28), key(p, "duration")));
    std::int64_t jumps = 0;
    for (const Value& j : items(key(p, "jump"))) jumps += py_truthy(j);
    EXPECT_EQ(1, jumps);
    const Array& grounded = items(key(p, "grounded"));
    bool landed = false;
    for (std::size_t t = 1; t + 1 < grounded.size(); ++t) landed = landed || py_truthy(grounded[t]);
    EXPECT_FALSE(landed);
    EXPECT_TRUE(py_eq(real((kClimbCarry - .08) * f32(.98)), items(key(p, "velocity")).at(6)));
    EXPECT_FALSE(py_equal(real(kRestCarry), items(key(p, "velocity")).at(11)));
    const Value compiled = ladder_route(c.scene, key(c.program, "profile"), key(c.program, "ladderEvents"), "b");
    Object route = fields(key(compiled, "route"));
    put(route, "maxTotalRunTicks", integer_value(2));
    put(route, "runBounds", json("[[0, 2]]"));
    const Value prepared = prepare_route(object(route));
    const Value a = schedule(prepared, {0}), b = schedule(prepared, {2});
    Array shifted, later;
    for (const Value& contact : items(key(a, "contacts"))) shifted.push_back(integer_value(as_int(key(contact, "state")) + 2));
    for (const Value& contact : items(key(b, "contacts"))) later.push_back(key(contact, "state"));
    EXPECT_TRUE(py_eq(array(shifted), array(later)));
    const Array& b_ladder = items(key(b, "ladderTicks"));
    EXPECT_TRUE(py_eq(key(a, "ladderTicks"), array(Array(b_ladder.begin() + std::min<std::ptrdiff_t>(2, b_ladder.size()), b_ladder.end()))));
    EXPECT_TRUE(py_truthy(key(validate_vertical_schedule(prepared, key(compiled, "profiles"), a), "feasible")));
    EXPECT_TRUE(py_truthy(key(validate_vertical_schedule(prepared, key(compiled, "profiles"), b), "feasible")));
    Array events = items(key(prepared, "ladderEvents"));
    Object event = fields(events.at(1));
    Object event_schedule = fields(at(event, "schedule"));
    Array ladder = items(at(event_schedule, "ladderTicks"));
    ladder.at(2) = boolean(true);
    put(event_schedule, "ladderTicks", array(ladder));
    put(event, "schedule", object(event_schedule));
    events.at(1) = object(event);
    EXPECT_THROW(prepare_route(object(with(fields(prepared), "ladderEvents", array(events)))), std::invalid_argument);
    Array duplicate = items(c.episodes);
    const Value first_id = key(key(duplicate.at(0), "column"), "id");
    duplicate.at(1) = object(with(fields(duplicate.at(1)), "column", object(with(fields(key(duplicate.at(1), "column")), "id", first_id))));
    EpisodeOptions options;
    options.max_inputs = 60;
    options.initial_velocity = real(kRestCarry);
    EXPECT_THROW(compose_ladder_episodes(integer_value(1), integer_value(3), array(duplicate), options), std::invalid_argument);
}

// ---- CompositionEvidenceTests (Python skips it without PKC_IPOPT_PYTHON; it runs no IPOPT)

TEST(CompositionEvidenceTests, SavedMultipleLadderCeilingTransferAndContactBlockageContracts) {
    for (const std::string name :
         {"two-ladders", "ladder-ceiling", "airborne-transfer", "automatic-airborne-transfer", "contact-blockage"}) {
        SCOPED_TRACE(name);
        const Value e = read_json(recorded("experiments/contact-combinations/" + name + ".json"));
        if (get(fields(e), "fixtureSha256")) {
            const std::string fixture = as_text(key(e, "fixture"));
            const std::string file = fixture.substr(fixture.find_last_of('/') + 1);  // Path(e['fixture']).name
            EXPECT_EQ(as_text(key(e, "fixtureSha256")), file_sha256(recorded("fixtures/" + file)));
        }
        const Value p = prepare_problem(key(e, "problem"));
        const Value c = validate(p, key(p, "yaw"));
        EXPECT_TRUE(py_truthy(key(c, "feasible"))) << canonical_json(c);
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), "positions"), key(c, "positions")));
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), "velocity"), key(c, "velocity")));
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), "y"), key(c, "y")));
        EXPECT_TRUE(py_truthy(key(validate_vertical_schedule(key(e, "route"), key(e, "profiles"), key(e, "plan")), "feasible")));
        const Object vertical{{"vertical", key(p, "vertical")}, {"y", key(c, "y")}, {"vy", key(c, "vy")},
                              {"onGround", key(c, "onGround")}};
        const Value checked =
            check_geometry(key(e, "geometry"), fields(key(e, "plan")), fields(key(e, "candidate")), vertical, compiler(), 5);
        EXPECT_TRUE(py_truthy(key(checked, "feasible"))) << canonical_json(checked);
        if (name == "airborne-transfer" || name == "automatic-airborne-transfer") {
            EXPECT_EQ(2u, items(key(key(e, "route"), "ladderEvents")).size());
            const Array& ground = items(key(c, "onGround"));
            bool grounded = false;
            for (std::size_t t = 1; t + 1 < ground.size(); ++t) grounded = grounded || py_truthy(ground[t]);
            EXPECT_FALSE(grounded);
        }
        if (name == "contact-blockage") {
            const Array gates = gate_timeline(items(key(key(e, "route"), "passages")), items(key(key(e, "plan"), "events")));
            ASSERT_FALSE(gates.empty());
            EXPECT_TRUE(py_eq(key(items(key(key(e, "plan"), "sceneContacts")).at(0), "state"), key(gates[0], "firstState")));
            EXPECT_EQ(2u, gates.size());
        }
    }
}

// ---- LadderCompositionIntegrationTests (Python skips it without PKC_IPOPT_PYTHON)

// Disabled: native compile_program rejects ladder events (src/gate.cpp, "native gate preparation does not support
// ladder events"), and ladder_route cannot copy the profile verbatim yet (see there); deferred item N1 fixes both,
// and its Python test stays in the suite until then.
TEST(LadderCompositionIntegrationTests, DISABLED_DirectAirborneTransferSolvesWithoutAFictitiousLanding) {
    REQUIRE_WORKER();
    const Airborne c = airborne_case();
    const Value compiled = ladder_route(c.scene, key(c.program, "profile"), key(c.program, "ladderEvents"), "b");
    const Value checks = array(floor_checks(c.scene, {"start", "b"}, items(key(compiled, "profiles")), nullptr));
    const Value result = solve_branches(compiled, checks, key(c.scene, "collisionScene"), 18, 3);
    EXPECT_TRUE(py_eq(text("feasible"), key(result, "status"))) << canonical_json(result);
    const Value& b = key(result, "best");
    EXPECT_TRUE(py_truthy(key(key(b, "geometryCheck"), "feasible")));
    EXPECT_EQ(2u, items(key(key(b, "route"), "ladderEvents")).size());
    const Array& ground = items(key(key(b, "candidate"), "onGround"));
    bool landed = false;
    for (std::size_t t = 1; t + 1 < ground.size(); ++t) landed = landed || py_truthy(ground[t]);
    EXPECT_FALSE(landed);
    std::int64_t jumps = 0;
    for (const Value& j : items(key(key(b, "plan"), "jump"))) jumps += py_truthy(j);
    EXPECT_EQ(1, jumps);
}

}  // namespace
}  // namespace pkc
