#include "pkc/scene/ladders.hpp"

#include <algorithm>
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
#include "support/movement.hpp"
#include "support/compiler.hpp"
#include "support/ladder.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;


using test::almost_equal;
using test::is;
using test::any_of;
using test::recorded;
using test::fixture_path;
using test::file_sha256;
using test::compiler;

using test::first_where;
using test::Airborne;
using test::airborne_case;

// ---- ladder geometry

TEST(LadderGeometryTests, ColumnsPreserveHolesAndSignedFrontSideChannels) {
    const Value columns = test::ladder_columns(json("[[0, 0, 0], [0, 1, 0], [0, 3, 0], [1, 1, 0]]"));
    Array heights;
    for (const Value& c : items(columns)) heights.push_back(array({key(c, "minY"), key(c, "maxY")}));
    EXPECT_TRUE(json_eq(json("[[0, 2], [3, 4], [1, 2]]"), array(heights)));
    const Value walls = test::climb_walls(items(columns).at(0), json("[[1, 0, 0, 2, 4, 1]]"));
    EXPECT_EQ(1u, items(walls).size());
    const Value channels = test::entry_channels(items(columns).at(0), items(walls).at(0));
    Array labels;
    for (const Value& c : items(channels)) labels.push_back(array({key(c, "family"), key(c, "axis"), key(c, "direction")}));
    EXPECT_TRUE(json_eq(json(R"([["front", "X", -1], ["side", "Z", -1], ["side", "Z", 1]])"), array(labels)));
}

// ---- hanging vines

std::pair<Value, Value> falling_context() {
    const Value column = json(R"({"id": "vines", "x": 0, "z": 0, "minY": 0, "maxY": 5})");
    const Value contexts = test::movement_contexts(column, json("[]"), true);
    return {column, items(contexts).at(0)};
}

TEST(HangingVineTests, FallingRegionDoesNotRequireAWallOrHideRealWallChoices) {
    const auto [column, fall] = falling_context();
    EXPECT_TRUE(json_eq(text("fall_only"), key(fall, "mode")));
    EXPECT_TRUE(json_eq(json("[]"), key(fall, "parts")));
    const Value choices = test::movement_contexts(column, json("[[1, 0, 0, 2, 5, 1]]"), true);
    bool wall = false;
    for (const Value& c : items(choices))
        wall = wall || (!json_equal(get_or_null(fields(c), "mode"), text("fall_only")) && is_truthy(key(c, "parts")));
    EXPECT_TRUE(wall);
    ASSERT_FALSE(items(choices).empty());  // choices[-1]
    EXPECT_TRUE(json_eq(fall, items(choices).back()));
    EXPECT_TRUE(json_eq(json("[]"), test::movement_contexts(column, json("[]"), false)));
}

TEST(HangingVineTests, AllFourHorizontalEntryFacesRemainAvailable) {
    const auto [column, fall] = falling_context();
    const Value faces = test::entry_channels(column, fall);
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
    const Value generated = test::generate_ladder_schedules(request);
    const Value& schedules = key(generated, "schedules");
    std::set<std::vector<bool>> masks;
    for (const Value& s : items(schedules)) {
        std::vector<bool> mask;
        for (const Value& v : items(key(s, "sneak"))) {  // true or 1 counts as true, never 2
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
        EXPECT_TRUE(json_eq(json(R"(["ladder_fall"])"), array(types)));
        EXPECT_FALSE(any_of(key(key(s, "trace"), "climbRefreshed")));
    }
    const Value& still = first_where(schedules, [](const Value& s) { return !any_of(key(s, "sneak")); });
    const Array& position = items(key(key(still, "trace"), "position"));
    ASSERT_FALSE(position.empty());  // position[-1]
    EXPECT_TRUE(almost_equal(num(position.back()).value, .9));
    EXPECT_THROW(test::generate_ladder_schedules(object(with(fields(request), "allowPrimaryClimb", integer_value(1)))),
                 std::invalid_argument);
}

TEST(HangingVineTests, ASeparatelySelectedRealContactCanStillRefreshClimbing) {
    UnitContext cfg;
    cfg.ticks = 8;
    cfg.entry_state = 1;
    cfg.exit_state = 6;
    cfg.exit_kind = LadderExitKind::side;
    cfg.allow_primary_climb = false;
    cfg.contact_events.emplace_back();
    cfg.contact_events[0].axis = Axis::z;
    cfg.contact_events[0].offset = 2;
    const std::vector<UnitVariant> choices = generate_unit_programs(cfg);
    EXPECT_FALSE(choices.empty());
    bool no_hits = true, refreshed = true;
    for (const UnitVariant& c : choices) {
        no_hits = no_hits && std::find(c.hit.begin(), c.hit.end(), true) == c.hit.end();
        refreshed = refreshed && compile_units(8, c.units).hit.at(2);
    }
    EXPECT_TRUE(no_hits);
    EXPECT_TRUE(refreshed);
    cfg.contact_events.clear();
    cfg.exit_kind = LadderExitKind::top;
    EXPECT_TRUE(generate_unit_programs(cfg).empty());
}

TEST(HangingVineTests, FallingConstraintsDoNotCreateAWallPlaneOrCollision) {
    const auto [column, fall] = falling_context();
    const Value s = json(R"({"entryState": 1, "exitState": 3, "exitKind": "side", "hit": [false, false, false, false],
                             "ladderTicks": [false, true, true, false, false],
                             "trace": {"position": [1.2, 1.1, 1.0, 0.9, 0.8]}})");
    const Value channels = test::entry_channels(column, fall);
    const Value result = test::schedule_constraints(s, column, fall, items(channels).at(0),
                                              json(R"({"axis": "Z", "direction": 1, "plane": 1})"), integer_value(0));
    const Array& parts = items(result);
    ASSERT_EQ(3u, parts.size());  // rows, hits, scene = ...
    EXPECT_TRUE(json_eq(json("[]"), parts[1]));
    EXPECT_TRUE(json_eq(json("[]"), parts[2]));
    bool avoid = false;
    for (const Value& r : items(parts[0])) avoid = avoid || json_equal(get_or_null(fields(r), "name"), text("ladder:wall_avoid"));
    EXPECT_FALSE(avoid);
    Object hit_first = fields(s);
    put(hit_first, "hit", json("[true, false, false, false]"));
    try {
        test::schedule_constraints(object(hit_first), column, fall, items(channels).at(0), kNull, integer_value(0));
        ADD_FAILURE() << "no std::invalid_argument thrown";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string::npos, std::string(error.what()).find("finite wall")) << error.what();
    }
}

TEST(HangingVineTests, AppendCanAddAWallFreeFallingRegionToAnAirbornePrefix) {
    const Airborne c = airborne_case();
    const Value prefix = test::open_program(items(key(c.program, "ladderEvents")).at(0));
    const Value column = key(items(c.episodes).at(1), "column");
    const Value contexts = test::movement_contexts(column, json("[]"), true);
    const Value fall = items(contexts).at(0);
    AppendOptions options;
    options.toward = {flt(0.5), flt(2.5)};
    options.max_inputs = 48;
    options.max_entry = 6;
    options.max_programs = 16;
    options.max_contact_variants = 0;
    const Value result = test::append_ladder_programs(prefix, column, fall, options, {});
    EXPECT_TRUE(is_truthy(key(result, "programs")));
    const std::size_t cut = static_cast<std::size_t>(as_int(key(key(prefix, "profile"), "duration"))) + 1;
    for (const Value& p : items(key(result, "programs"))) {
        const Array& episodes = items(key(p, "episodes"));
        ASSERT_FALSE(episodes.empty());  // episodes[-1]
        EXPECT_TRUE(json_eq(json("[]"), key(episodes.back(), "hitInputs")));
        std::int64_t jumps = 0;
        for (const Value& j : items(key(key(p, "profile"), "jump"))) jumps += is_truthy(j);
        EXPECT_EQ(1, jumps);
        const Array& position = items(key(key(p, "trace"), "position"));
        EXPECT_TRUE(json_eq(key(key(prefix, "trace"), "position"),
                          array(Array(position.begin(), position.begin() + static_cast<std::ptrdiff_t>(std::min(cut, position.size()))))));
    }
}

// ---- a saved hanging-vine candidate (no IPOPT)

TEST(HangingVineIntegrationTests, SavedWallFreeCandidateRevalidatesScalarPhysicsAndScene) {
    const Value e = read_json(fixture_path("contact-combinations/hanging-vines.json"));
    EXPECT_EQ(as_text(key(e, "fixtureSha256")), file_sha256(recorded(as_text(key(e, "fixture")))));
    const Problem prepared = prepare_problem(key(e, "problem"));
    const Value problem = to_value(prepared);
    const Value candidate = to_value(validate(prepared, nums(key(key(e, "candidate"), "yaw"))));
    EXPECT_TRUE(is_truthy(key(candidate, "feasible")));
    for (const char* field : {"positions", "velocity", "y", "vy", "onGround"})
        EXPECT_TRUE(json_eq(key(key(e, "candidate"), field), key(candidate, field))) << field;
    const Object vertical{{"vertical", key(problem, "vertical")}, {"y", key(candidate, "y")}, {"vy", key(candidate, "vy")},
                          {"onGround", key(candidate, "onGround")}};
    EXPECT_TRUE(is_truthy(key(test::geometry_check(key(e, "geometry"), test::evidence_plan(key(e, "plan")),
                                                   fields(key(e, "candidate")), vertical,
                                             compiler(), 5),
                              "feasible")));
}

}  // namespace
}  // namespace pkc
