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
#include "support/ladder.hpp"
#include "support/movement.hpp"
#include "support/compiler.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;


using test::recorded;
using test::fixture_path;
using test::file_sha256;
using test::replaced;
const Value& at_path(const Value& root, const std::vector<std::string>& path) {
    const Value* v = &root;
    for (const std::string& segment : path) v = is_list(*v) ? &items(*v).at(std::stoul(segment)) : &at(fields(*v), segment);
    return *v;
}

using test::compiler;

// ---- climbable cell settings

TEST(ClimbableContractTests, InvalidCellsSettingsAndConflictingMetadataAreRejected) {
    const Value r = read_json(recorded("fixtures/ladder-top.json"));
    const Value cases = json("[[[0, 1.5, 0]], [[true, 1, 0]], [[0, 1]], {}, null]");
    for (const Value& v : items(cases)) {
        SCOPED_TRACE(canonical_json(v));
        EXPECT_THROW(prepare_scene(object(with(fields(r), "climbableCells", v))), std::invalid_argument);
    }
    const Value too_many = json(R"({"maxInteractions": 201})"), thirteen = json(R"({"maxInteractions": 13})");
    EXPECT_THROW(ladder_settings(&too_many), std::invalid_argument);
    EXPECT_EQ(13, ladder_settings(&thirteen).max_interactions);
    const Scene scene = prepare_scene(r);
    EXPECT_THROW(prepare_scene(replaced(to_value(scene), {"collisionScene", "ladders"}, json("[[9, 9, 9]]"))),
                 std::invalid_argument);
}

TEST(ClimbableContractTests, FiniteWallMustOverlapTheActualClimbHeight) {
    const Value config = read_json(recorded("fixtures/ladder-schedule-generator.json"));
    const Value generated = test::generate_ladder_schedules(config);
    std::optional<Value> found;
    for (const Value& s : items(key(generated, "schedules"))) {
        std::int64_t hits = 0;
        for (const Value& h : items(key(s, "hit"))) hits += is_truthy(h);
        if (!found && hits >= 3) found = s;
    }
    ASSERT_TRUE(found) << "not found";
    const Value column = json(R"j({"id": "(0, 0, 0)", "x": 0, "z": 0, "minY": 0, "maxY": 5})j");
    const Value walls = test::climb_walls(column, json("[[1, -1, -1, 2, 0.1, 2]]"));
    const Value wall = items(walls).at(0);
    const Value channels = test::entry_channels(column, wall);
    EXPECT_THROW(test::schedule_constraints(*found, column, wall, items(channels).at(0), kNull, integer_value(0)),
                 std::invalid_argument);
}

// ---- SavedLadderEvidenceTests

Value check(const Value& evidence) {
    const Value& candidate = key(evidence, "candidate");
    const Problem prepared = prepare_problem(key(evidence, "problem"));
    const Value problem = to_value(prepared);
    const Object vertical{{"vertical", key(problem, "vertical")}, {"y", key(candidate, "y")},
                          {"vy", key(candidate, "vy")}, {"onGround", key(candidate, "onGround")}};
    return test::geometry_check(key(evidence, "geometry"), test::evidence_plan(key(evidence, "plan")),
                                fields(candidate), vertical, compiler(), 5);
}

TEST(SavedLadderEvidenceTests, SavedCandidatesRevalidateScalarYAndWholeSceneContracts) {
    for (const std::string name :
         {"ladder-top", "ladder-side-entry", "ladder-side-landing", "ladder-thin-top", "ladder-prefix-suffix"}) {
        SCOPED_TRACE(name);
        const Value e = read_json(fixture_path("ladder-search/" + name + ".json"));
        const std::string fixture = as_text(key(e, "fixture"));
        const std::string file = fixture.substr(fixture.find_last_of('/') + 1);  // the fixture's file name
        EXPECT_EQ(as_text(key(e, "fixtureSha256")), file_sha256(recorded("fixtures/" + file)));
        const Problem prepared = prepare_problem(key(e, "problem"));
        const Value problem = to_value(prepared);
        const Value candidate = to_value(validate(prepared, nums(key(problem, "yaw"))));
        EXPECT_TRUE(is_truthy(key(candidate, "feasible"))) << canonical_json(candidate);
        EXPECT_TRUE(json_eq(key(key(e, "candidate"), "positions"), key(candidate, "positions")));
        EXPECT_TRUE(json_eq(key(key(e, "candidate"), "velocity"), key(candidate, "velocity")));
        EXPECT_TRUE(json_eq(key(key(e, "candidate"), "y"), key(candidate, "y")));
        // The evidence predates plans carrying movement units and the current ladder event record; the vertical check
        // reads neither.
        const Plan saved_plan = plan_from_value(test::with_field(key(e, "plan"), "movementUnits", array({})));
        const Route saved_route = route_from_value(test::with_field(key(e, "route"), "ladderEvents", array({})));
        const std::vector<LegProfile> saved_profiles = test::leg_profiles(key(e, "profiles"));
        EXPECT_TRUE(validate_vertical_schedule(saved_route, saved_profiles, saved_plan).feasible);
        EXPECT_TRUE(is_truthy(key(check(e), "feasible")));
    }
}

TEST(SavedLadderEvidenceTests, SharedAcceptanceRejectsMissingExtraAndMistimedHitsOccupancyAndCarry) {
    const Value source = read_json(fixture_path("ladder-search/ladder-top.json"));
    std::vector<Value> mutations;
    const Array& contacts = items(at_path(source, {"plan", "sceneContacts"}));
    (void)contacts.at(0);  // throws on an empty sceneContacts
    {
        Array changed(contacts.begin() + 1, contacts.end());  // without the first scene contact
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
        EXPECT_FALSE(is_truthy(key(check(mutations[index]), "feasible")));
    }
}

}  // namespace
}  // namespace pkc
