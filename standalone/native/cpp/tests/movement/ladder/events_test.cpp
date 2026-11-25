#include "pkc/movement/ladder/events.hpp"

#include <fstream>
#include <iterator>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/movement/ladder/settings.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/scene/ladders.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/validation/vertical.hpp"
#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const std::string kStandalone = std::string(PKC_TEST_FIXTURES) + "/../..";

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

// copy.deepcopy(value) with value[path...] = replacement; a segment of digits indexes a list.
Value replaced(const Value& root, const std::vector<std::string>& path, std::size_t depth, const Value& replacement) {
    if (depth == path.size()) return replacement;
    if (is_list(root)) {
        Array out = items(root);
        Value& slot = out.at(std::stoul(path[depth]));
        slot = replaced(slot, path, depth + 1, replacement);
        return array(out);
    }
    Object out = fields(root);
    put(out, path[depth], replaced(at(out, path[depth]), path, depth + 1, replacement));
    return object(out);
}
Value replaced(const Value& root, const std::vector<std::string>& path, const Value& replacement) {
    return replaced(root, path, 0, replacement);
}
const Value& at_path(const Value& root, const std::vector<std::string>& path) {
    const Value* v = &root;
    for (const std::string& segment : path) v = is_list(*v) ? &items(*v).at(std::stoul(segment)) : &at(fields(*v), segment);
    return *v;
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

bool any_of(const Value& list) {
    for (const Value& v : items(list))
        if (py_truthy(v)) return true;
    return false;
}
Value slice_from(const Value& list, std::size_t from) {  // list[from:]
    const Array& all = items(list);
    return from >= all.size() ? array({}) : array(Array(all.begin() + static_cast<std::ptrdiff_t>(from), all.end()));
}

// ---- ClimbableContractTests (tests/unit/movement/test_climbable_search.py)

TEST(ClimbableContractTests, InvalidCellsSettingsAndConflictingMetadataAreRejected) {
    const Value r = read_json(recorded("fixtures/ladder-top.json"));
    const Value cases = json("[[[0, 1.5, 0]], [[true, 1, 0]], [[0, 1]], {}, null]");
    for (const Value& v : items(cases)) {
        SCOPED_TRACE(canonical_json(v));
        EXPECT_THROW(prepare_scene(object(with(fields(r), "climbableCells", v))), std::invalid_argument);
    }
    EXPECT_THROW(ladder_settings(fields(json(R"({"ladderSearch": {"maxInteractions": 201}})"))), std::invalid_argument);
    EXPECT_TRUE(py_eq(integer_value(13),
                      key(ladder_settings(fields(json(R"({"ladderSearch": {"maxInteractions": 13}})"))), "maxInteractions")));
    const Value scene = prepare_scene(r);
    EXPECT_THROW(prepare_scene(replaced(scene, {"collisionScene", "ladders"}, json("[[9, 9, 9]]"))), std::invalid_argument);
}

TEST(ClimbableContractTests, LadderEventsRetimeKeysHitsMembershipAndYTogether) {
    const Value request = read_json(recorded("fixtures/ladder-schedule-generator.json"));
    const Value generated = generate_ladder_schedules(request);
    std::optional<Value> found;
    for (const Value& s : items(key(generated, "schedules")))
        if (!found && py_equal(key(s, "climbWindow"), json("[0, 6]")) && py_truthy(key(s, "endStop")) &&
            !py_truthy(key(s, "beginningStop")) && !any_of(key(s, "sneak")))
            found = s;
    ASSERT_TRUE(found) << "StopIteration";
    const Value& s = *found;
    const Value column = json(R"({"x": 0, "z": 0, "minY": 0, "maxY": 5})");
    const Value walls = climb_walls(column, json("[[1, 0, -1, 2, 5, 2]]"));
    const Value wall = items(walls).at(0);
    const Value channels = entry_channels(column, wall);
    const Value event = object({{"leg", integer_value(0)}, {"schedule", s}, {"column", column}, {"wall", wall},
                                {"entryFace", items(channels).at(0)},
                                {"exitFace", json(R"({"axis": "Z", "direction": 1, "plane": 1})")}});
    Object route = fields(json(R"({"version": 1, "initial": {"position": [-0.5, 2, 0.5], "velocity": [0, -0.0784000015258789, 0]},
        "blocks": [{"bounds": [-1, 0, 0, 1], "top": 2}, {"bounds": [0, 1, 1, 2], "top": 0}], "sharedMovement": true})"));
    put(route, "airtimes", array({key(s, "ticks")}));
    put(route, "ladderEvents", array({event}));
    const Value r = prepare_route(object(route));
    const Value a = schedule(r, {0}), b = schedule(r, {2});
    Array shifted, later;
    for (const Value& c : items(key(a, "contacts"))) shifted.push_back(integer_value(as_int(key(c, "state")) + 2));
    for (const Value& c : items(key(b, "contacts"))) later.push_back(key(c, "state"));
    EXPECT_TRUE(py_eq(array(shifted), array(later)));
    EXPECT_TRUE(py_eq(slice_from(key(b, "ladderTicks"), 2), key(a, "ladderTicks")));
    EXPECT_TRUE(py_eq(slice_from(key(b, "sneak"), 2), key(a, "sneak")));
    bool fixed = false, reverse = false;
    for (const Value& w : items(key(b, "walls"))) {
        fixed = fixed || py_equal(key(w, "mode"), text("F"));
        reverse = reverse || as_text(key(w, "name")).find("reverse") != std::string::npos;
    }
    EXPECT_FALSE(fixed);
    EXPECT_FALSE(reverse);
}

TEST(ClimbableContractTests, FiniteWallMustOverlapTheActualClimbHeight) {
    const Value config = read_json(recorded("fixtures/ladder-schedule-generator.json"));
    const Value generated = generate_ladder_schedules(config);
    std::optional<Value> found;
    for (const Value& s : items(key(generated, "schedules"))) {
        std::int64_t hits = 0;
        for (const Value& h : items(key(s, "hit"))) hits += py_truthy(h);
        if (!found && hits >= 3) found = s;
    }
    ASSERT_TRUE(found) << "StopIteration";
    const Value column = json(R"({"x": 0, "z": 0, "minY": 0, "maxY": 5})");
    const Value walls = climb_walls(column, json("[[1, -1, -1, 2, 0.1, 2]]"));
    const Value wall = items(walls).at(0);
    const Value channels = entry_channels(column, wall);
    EXPECT_THROW(schedule_constraints(*found, column, wall, items(channels).at(0), kNull, integer_value(0)),
                 std::invalid_argument);
}

// ---- SavedLadderEvidenceTests

Value check(const Value& evidence) {
    const Value& candidate = key(evidence, "candidate");
    const Value problem = prepare_problem(key(evidence, "problem"));
    const Object vertical{{"vertical", key(problem, "vertical")}, {"y", key(candidate, "y")},
                          {"vy", key(candidate, "vy")}, {"onGround", key(candidate, "onGround")}};
    return check_geometry(key(evidence, "geometry"), fields(key(evidence, "plan")), fields(candidate), vertical, compiler(), 5);
}

TEST(SavedLadderEvidenceTests, SavedCandidatesRevalidateScalarYAndWholeSceneContracts) {
    for (const std::string name :
         {"ladder-top", "ladder-side-entry", "ladder-side-landing", "ladder-thin-top", "ladder-prefix-suffix"}) {
        SCOPED_TRACE(name);
        const Value e = read_json(recorded("experiments/ladder-search/" + name + ".json"));
        const std::string fixture = as_text(key(e, "fixture"));
        const std::string file = fixture.substr(fixture.find_last_of('/') + 1);  // Path(e['fixture']).name
        EXPECT_EQ(as_text(key(e, "fixtureSha256")), file_sha256(recorded("fixtures/" + file)));
        const Value problem = prepare_problem(key(e, "problem"));
        const Value candidate = validate(problem, key(problem, "yaw"));
        EXPECT_TRUE(py_truthy(key(candidate, "feasible"))) << canonical_json(candidate);
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), "positions"), key(candidate, "positions")));
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), "velocity"), key(candidate, "velocity")));
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), "y"), key(candidate, "y")));
        EXPECT_TRUE(py_truthy(key(validate_vertical_schedule(key(e, "route"), key(e, "profiles"), key(e, "plan")), "feasible")));
        EXPECT_TRUE(py_truthy(key(check(e), "feasible")));
    }
}

TEST(SavedLadderEvidenceTests, SharedAcceptanceRejectsMissingExtraAndMistimedHitsOccupancyAndCarry) {
    const Value source = read_json(recorded("experiments/ladder-search/ladder-top.json"));
    std::vector<Value> mutations;
    const Array& contacts = items(at_path(source, {"plan", "sceneContacts"}));
    (void)contacts.at(0);  // sceneContacts.pop(0) raises IndexError on an empty list
    {
        Array changed(contacts.begin() + 1, contacts.end());  // sceneContacts.pop(0)
        mutations.push_back(replaced(source, {"plan", "sceneContacts"}, array(changed)));
    }
    {
        const Value first = contacts.at(0);
        Array changed = contacts;
        changed.insert(changed.begin(),
                       object(with(fields(first), "state", integer_value(as_int(key(first, "state")) - 1))));
        mutations.push_back(replaced(source, {"plan", "sceneContacts"}, array(changed)));
    }
    mutations.push_back(replaced(source, {"plan", "sceneContacts", "0", "state"},
                                 integer_value(as_int(key(contacts.at(0), "state")) - 1)));
    mutations.push_back(replaced(source, {"plan", "ladderTicks", std::to_string(as_int(at_path(source, {"summary", "entryState"})))},
                                 boolean(false)));
    mutations.push_back(replaced(source, {"candidate", "vy", std::to_string(as_int(key(contacts.at(0), "state")))},
                                 integer_value(0)));
    for (std::size_t index = 0; index < mutations.size(); ++index) {
        SCOPED_TRACE("mutation=" + std::to_string(index));
        EXPECT_FALSE(py_truthy(key(check(mutations[index]), "feasible")));
    }
}

}  // namespace
}  // namespace pkc
