#include "pkc/scene/ladders.hpp"

#include <cmath>
#include <fstream>
#include <functional>
#include <iterator>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "pkc/movement/ladder/episodes.hpp"
#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/movement/ladder/transfers.hpp"
#include "pkc/movement/unit_generation.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY
const std::string kStandalone = std::string(PKC_TEST_FIXTURES) + "/../..";

bool almost_equal(double first, double second) { return std::round((first - second) * 1e7) == 0.; }  // places=7
bool is(const Value& v, const char* expected) { return py_equal(v, text(expected)); }
bool any_of(const Value& list) {
    for (const Value& v : items(list))
        if (py_truthy(v)) return true;
    return false;
}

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

// PythonCompiler.check_scene under the native core, as validation/scene.check_geometry calls it.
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
    return h;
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

// ---- LadderGeometryTests (tests/unit/movement/test_ladder_bridge.py)

TEST(LadderGeometryTests, ColumnsPreserveHolesAndSignedFrontSideChannels) {
    const Value columns = ladder_columns(json("[[0, 0, 0], [0, 1, 0], [0, 3, 0], [1, 1, 0]]"));
    Array heights;
    for (const Value& c : items(columns)) heights.push_back(array({key(c, "minY"), key(c, "maxY")}));
    EXPECT_TRUE(py_eq(json("[[0, 2], [3, 4], [1, 2]]"), array(heights)));
    const Value walls = climb_walls(items(columns).at(0), json("[[1, 0, 0, 2, 4, 1]]"));
    EXPECT_EQ(1u, items(walls).size());
    const Value channels = entry_channels(items(columns).at(0), items(walls).at(0));
    Array labels;
    for (const Value& c : items(channels)) labels.push_back(array({key(c, "family"), key(c, "axis"), key(c, "direction")}));
    EXPECT_TRUE(py_eq(json(R"([["front", "X", -1], ["side", "Z", -1], ["side", "Z", 1]])"), array(labels)));
}

// ---- HangingVineTests (tests/unit/movement/test_hanging_vines.py)

std::pair<Value, Value> falling_context() {
    const Value column = json(R"({"id": "vines", "x": 0, "z": 0, "minY": 0, "maxY": 5})");
    const Value contexts = movement_contexts(column, json("[]"), true);
    return {column, items(contexts).at(0)};
}

TEST(HangingVineTests, FallingRegionDoesNotRequireAWallOrHideRealWallChoices) {
    const auto [column, fall] = falling_context();
    EXPECT_TRUE(py_eq(text("fall_only"), key(fall, "mode")));
    EXPECT_TRUE(py_eq(json("[]"), key(fall, "parts")));
    const Value choices = movement_contexts(column, json("[[1, 0, 0, 2, 5, 1]]"), true);
    bool wall = false;
    for (const Value& c : items(choices))
        wall = wall || (!py_equal(get_or_null(fields(c), "mode"), text("fall_only")) && py_truthy(key(c, "parts")));
    EXPECT_TRUE(wall);
    ASSERT_FALSE(items(choices).empty());  // choices[-1]
    EXPECT_TRUE(py_eq(fall, items(choices).back()));
    EXPECT_TRUE(py_eq(json("[]"), movement_contexts(column, json("[]"), false)));
}

TEST(HangingVineTests, AllFourHorizontalEntryFacesRemainAvailable) {
    const auto [column, fall] = falling_context();
    const Value faces = entry_channels(column, fall);
    std::set<std::pair<std::string, std::int64_t>> sides;
    std::set<std::string> channels;
    for (const Value& f : items(faces)) {
        sides.emplace(as_text(key(f, "axis")), as_int(key(f, "direction")));
        channels.insert(as_text(key(f, "channel")));
    }
    EXPECT_EQ((std::set<std::pair<std::string, std::int64_t>>{{"X", -1}, {"X", 1}, {"Z", -1}, {"Z", 1}}), sides);
    EXPECT_EQ(4u, channels.size());
}

TEST(HangingVineTests, WallFreeGenerationKeepsAllSneakMasksWithoutPhantomClimbing) {
    const Value request = json(R"({"version": 1, "initial": {"position": 1.2, "velocity": -0.8}, "region": {"minY": 0, "maxY": 5},
        "entries": [{"family": "side", "firstCandidateState": 0}], "finishAtExit": true,
        "exitKinds": ["side"], "exitStates": [2], "maxInputs": 2, "entryDelay": 0, "allowPrimaryClimb": false})");
    const Value generated = generate_ladder_schedules(request);
    const Value& schedules = key(generated, "schedules");
    std::set<std::vector<bool>> masks;
    for (const Value& s : items(schedules)) {
        std::vector<bool> mask;
        for (const Value& v : items(key(s, "sneak"))) {  // compared as Python compares tuples: True == 1, never 2
            const bool* b = std::get_if<bool>(&v.data);
            const std::int64_t* i = std::get_if<std::int64_t>(&v.data);
            ASSERT_TRUE(b || (i && (*i == 0 || *i == 1))) << dumps(v, true, true);
            mask.push_back(b ? *b : *i == 1);
        }
        masks.insert(mask);
    }
    EXPECT_EQ((std::set<std::vector<bool>>{{false, false}, {true, false}, {false, true}, {true, true}}), masks);
    for (const Value& s : items(schedules)) {
        EXPECT_FALSE(any_of(key(s, "hit")));
        Array types;
        for (const Value& u : items(key(s, "movementUnits"))) types.push_back(key(u, "type"));
        EXPECT_TRUE(py_eq(json(R"(["ladder_fall"])"), array(types)));
        EXPECT_FALSE(any_of(key(key(s, "trace"), "climbRefreshed")));
    }
    const Value& still = first_where(schedules, [](const Value& s) { return !any_of(key(s, "sneak")); });
    const Array& position = items(key(key(still, "trace"), "position"));
    ASSERT_FALSE(position.empty());  // position[-1]
    EXPECT_TRUE(almost_equal(num(position.back()).value, .9));
    EXPECT_THROW(generate_ladder_schedules(object(with(fields(request), "allowPrimaryClimb", integer_value(1)))),
                 std::invalid_argument);
}

TEST(HangingVineTests, ASeparatelySelectedRealContactCanStillRefreshClimbing) {
    Object cfg = fields(json(R"({"ticks": 8, "entryState": 1, "exitState": 6, "exitKind": "side", "allowPrimaryClimb": false,
                                 "contactEvents": [{"axis": "Z", "offset": 2}]})"));
    const Array choices = generate_unit_programs(cfg);
    EXPECT_FALSE(choices.empty());
    bool no_hits = true, refreshed = true;
    for (const Value& c : choices) {
        no_hits = no_hits && !any_of(key(c, "hit"));
        refreshed = refreshed && compile_units(8, items(key(c, "units"))).hit.at(2);
    }
    EXPECT_TRUE(no_hits);
    EXPECT_TRUE(refreshed);
    put(cfg, "contactEvents", json("[]"));
    put(cfg, "exitKind", text("top"));
    EXPECT_TRUE(generate_unit_programs(cfg).empty());
}

TEST(HangingVineTests, FallingConstraintsDoNotCreateAWallPlaneOrCollision) {
    const auto [column, fall] = falling_context();
    const Value s = json(R"({"entryState": 1, "exitState": 3, "exitKind": "side", "hit": [false, false, false, false],
                             "ladderTicks": [false, true, true, false, false],
                             "trace": {"position": [1.2, 1.1, 1.0, 0.9, 0.8]}})");
    const Value channels = entry_channels(column, fall);
    const Value result = schedule_constraints(s, column, fall, items(channels).at(0),
                                              json(R"({"axis": "Z", "direction": 1, "plane": 1})"), integer_value(0));
    const Array& parts = items(result);
    ASSERT_EQ(3u, parts.size());  // rows, hits, scene = ...
    EXPECT_TRUE(py_eq(json("[]"), parts[1]));
    EXPECT_TRUE(py_eq(json("[]"), parts[2]));
    bool avoid = false;
    for (const Value& r : items(parts[0])) avoid = avoid || py_equal(get_or_null(fields(r), "name"), text("ladder:wall_avoid"));
    EXPECT_FALSE(avoid);
    Object hit_first = fields(s);
    put(hit_first, "hit", json("[true, false, false, false]"));
    try {
        schedule_constraints(object(hit_first), column, fall, items(channels).at(0), kNull, integer_value(0));
        ADD_FAILURE() << "ValueError not raised";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string::npos, std::string(error.what()).find("finite wall")) << error.what();
    }
}

TEST(HangingVineTests, AppendCanAddAWallFreeFallingRegionToAnAirbornePrefix) {
    const Airborne c = airborne_case();
    const Value prefix = open_program(items(key(c.program, "ladderEvents")).at(0));
    const Value column = key(items(c.episodes).at(1), "column");
    const Value contexts = movement_contexts(column, json("[]"), true);
    const Value fall = items(contexts).at(0);
    AppendOptions options;
    options.toward = json("[0.5, 2.5]");
    options.max_inputs = 48;
    options.max_entry = 6;
    options.max_programs = 16;
    options.max_contact_variants = 0;
    const Value result = append_ladder_programs(prefix, column, fall, options, {});
    EXPECT_TRUE(py_truthy(key(result, "programs")));
    const std::size_t cut = static_cast<std::size_t>(as_int(key(key(prefix, "profile"), "duration"))) + 1;
    for (const Value& p : items(key(result, "programs"))) {
        const Array& episodes = items(key(p, "episodes"));
        ASSERT_FALSE(episodes.empty());  // episodes[-1]
        EXPECT_TRUE(py_eq(json("[]"), key(episodes.back(), "hitInputs")));
        std::int64_t jumps = 0;
        for (const Value& j : items(key(key(p, "profile"), "jump"))) jumps += py_truthy(j);
        EXPECT_EQ(1, jumps);
        const Array& position = items(key(key(p, "trace"), "position"));
        EXPECT_TRUE(py_eq(key(key(prefix, "trace"), "position"),
                          array(Array(position.begin(), position.begin() + static_cast<std::ptrdiff_t>(std::min(cut, position.size()))))));
    }
}

// ---- HangingVineIntegrationTests (Python skips it without PKC_IPOPT_PYTHON; it runs no IPOPT)

TEST(HangingVineIntegrationTests, SavedWallFreeCandidateRevalidatesScalarPhysicsAndScene) {
    const Value e = read_json(recorded("experiments/contact-combinations/hanging-vines.json"));
    EXPECT_EQ(as_text(key(e, "fixtureSha256")), file_sha256(recorded(as_text(key(e, "fixture")))));
    const Value problem = prepare_problem(key(e, "problem"));
    const Value candidate = validate(problem, key(key(e, "candidate"), "yaw"));
    EXPECT_TRUE(py_truthy(key(candidate, "feasible")));
    for (const char* field : {"positions", "velocity", "y", "vy", "onGround"})
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), field), key(candidate, field))) << field;
    const Object vertical{{"vertical", key(problem, "vertical")}, {"y", key(candidate, "y")}, {"vy", key(candidate, "vy")},
                          {"onGround", key(candidate, "onGround")}};
    EXPECT_TRUE(py_truthy(key(check_geometry(key(e, "geometry"), fields(key(e, "plan")), fields(key(e, "candidate")), vertical,
                                             compiler(), 5),
                              "feasible")));
}

}  // namespace
}  // namespace pkc
