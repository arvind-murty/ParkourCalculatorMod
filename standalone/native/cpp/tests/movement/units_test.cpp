#include "pkc/movement/units.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/movement/ladder/episodes.hpp"
#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/movement/unit_generation.hpp"
#include "pkc/scene/ladders.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/ladder.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY

bool almost_equal(double first, double second) { return std::round((first - second) * 1e7) == 0.; }  // places=7
using test::is;
using test::any_of;
std::vector<bool> bools(const Value& list) {
    std::vector<bool> out;
    for (const Value& v : items(list)) out.push_back(py_truthy(v));
    return out;
}
using test::head;
const Value& last(const Value& list) {  // list[-1]
    const Array& all = items(list);
    if (all.empty()) throw std::out_of_range("IndexError");
    return all.back();
}
Array types_of(const Array& units) {
    Array out;
    for (const Value& u : units) out.push_back(key(u, "type"));
    return out;
}

using test::first_where;

// compose_ladder_episodes' keyword arguments as the Python binding passes them (initial_velocity=REST_CARRY).
EpisodeOptions episode_options(std::int64_t max_inputs) {
    EpisodeOptions options;
    options.max_inputs = max_inputs;
    options.initial_velocity = real(kRestCarry);
    return options;
}

using test::Airborne;
using test::airborne_case;

// The module's schedule(first, end, entry=1, leave=8, kind='side', stops=()).
Object schedule(std::optional<std::int64_t> first = std::nullopt, std::int64_t end = 0, const std::string& kind = "side",
                const std::vector<std::int64_t>& stops = {}) {
    Array hit;
    for (std::int64_t t = 0; t < 10; ++t)
        hit.push_back(boolean(first && *first <= t && t < end && std::find(stops.begin(), stops.end(), t) == stops.end()));
    return {{"entryState", integer_value(1)},
            {"exitState", integer_value(8)},
            {"exitKind", text(kind)},
            {"ticks", integer_value(10)},
            {"hit", array(hit)},
            {"sneak", array(Array(10, boolean(false)))},
            {"climbWindow", first ? array({integer_value(*first), integer_value(end)}) : kNull}};
}

// ---- MovementUnitTests (tests/unit/movement/test_movement_units.py)

TEST(MovementUnitTests, ExactlyFivePhaseSequencesAndTopRule) {
    const std::vector<std::pair<std::optional<std::int64_t>, std::int64_t>> cases{
        {std::nullopt, 0}, {0, 7}, {2, 7}, {0, 5}, {2, 5}};
    const std::vector<Value> expected{json(R"(["ladder_fall"])"), json(R"(["ladder_climb"])"),
                                      json(R"(["ladder_fall", "ladder_climb"])"), json(R"(["ladder_climb", "ladder_fall"])"),
                                      json(R"(["ladder_fall", "ladder_climb", "ladder_fall"])")};
    for (std::size_t i = 0; i < cases.size(); ++i)
        for (const char* kind : {"side", "bottom", "top"}) {
            SCOPED_TRACE(std::to_string(i) + " " + kind);
            const Object s = schedule(cases[i].first, cases[i].second, kind);
            if (std::string(kind) == "top" && !is(items(expected[i]).back(), "ladder_climb"))
                EXPECT_THROW(ladder_units(s, kNull), std::invalid_argument);
            else
                EXPECT_TRUE(py_eq(expected[i], array(types_of(ladder_units(s, kNull)))));
        }
}

TEST(MovementUnitTests, AllEndpointVariantsRemainOwnedByClimbing) {
    for (const Value& variant : climb_variants(0, 7, 10)) {
        Object s = schedule(0, 7);
        for (const auto& [name, v] : fields(variant)) put(s, name, v);
        const Array units = ladder_units(s, kNull);
        EXPECT_TRUE(py_eq(json(R"(["ladder_climb"])"), array(types_of(units))));
        EXPECT_TRUE(py_eq(key(variant, "stopInputs"), key(units.at(0), "stopInputs")));
        EXPECT_TRUE(py_eq(integer_value(8), key(units.at(0), "end")));
    }
    EXPECT_THROW(ladder_units(schedule(0, 7, "side", {3}), kNull), std::invalid_argument);
}

TEST(MovementUnitTests, ExhaustiveHitMasksAllowOneContiguousClimbAndEndpointStops) {
    for (std::uint32_t bits = 0; bits < (1u << 7); ++bits) {  // itertools.product((False, True), repeat=7)
        std::vector<bool> mask(7);
        for (std::size_t i = 0; i < 7; ++i) mask[i] = (bits >> (6 - i)) & 1u;
        Object s = schedule();
        Array hit;
        for (const bool m : mask) hit.push_back(boolean(m));
        for (int i = 0; i < 3; ++i) hit.push_back(boolean(false));
        put(s, "hit", array(hit));
        std::vector<std::size_t> indices;
        for (std::size_t i = 0; i < mask.size(); ++i)
            if (mask[i]) indices.push_back(i);
        bool valid = indices.empty();
        if (!valid) {
            valid = true;
            for (std::size_t k = 0; k < indices.size(); ++k) valid = valid && indices[k] == indices.front() + k;
        }
        if (valid) {
            std::size_t climbs = 0;
            for (const Value& u : ladder_units(s, kNull)) climbs += is(key(u, "type"), "ladder_climb");
            EXPECT_LE(climbs, 1u) << bits;
        } else {
            EXPECT_THROW(ladder_units(s, kNull), std::invalid_argument) << bits;
        }
    }
}

TEST(MovementUnitTests, OpenBottomExitUsesRealFallCapAndNoLanding) {
    const Value request = json(R"({"version": 1, "initial": {"position": 0.1, "velocity": -0.8},
        "region": {"minY": 0, "maxY": 2}, "entries": [{"family": "front", "firstCandidateState": 0}],
        "exitKinds": ["bottom"], "exitStates": [1], "entryDelay": 0, "finishAtExit": true, "maxInputs": 6})");
    const Value result = generate_ladder_schedules(request);
    EXPECT_TRUE(py_truthy(key(result, "schedules")));
    for (const Value& s : items(key(result, "schedules"))) {
        EXPECT_TRUE(py_eq(integer_value(1), key(s, "ticks")));
        EXPECT_TRUE(almost_equal(num(last(key(key(s, "trace"), "position"))).value, -.05));
        EXPECT_TRUE(py_eq(json("[-0.15]"), key(key(s, "trace"), "movement")));
        EXPECT_TRUE(py_eq(text("airborne"), key(s, "terminal")));
        EXPECT_FALSE(any_of(key(key(s, "trace"), "onGround")));
        EXPECT_TRUE(py_eq(json(R"(["ladder_fall"])"), array(types_of(items(key(s, "movementUnits"))))));
    }
    const Object& region = fields(key(request, "region"));
    EXPECT_FALSE(exit_matches("bottom", 0, region));
    EXPECT_TRUE(exit_matches("side", 0, region));
    EXPECT_THROW(exit_matches("unknown", 0, region), std::invalid_argument);
}

TEST(MovementUnitTests, OpenPrefixDoesNotRequireAReachableProvisionalFloor) {
    const Airborne c = airborne_case();
    const Value first_episode = array({items(c.episodes).at(0)});
    const Value prefix = compose_ladder_episodes(integer_value(1), kNull, first_episode, episode_options(60));
    EXPECT_TRUE(py_eq(text("airborne"), key(prefix, "terminal")));
    EXPECT_TRUE(py_eq(integer_value(6), key(key(prefix, "profile"), "duration")));
    EXPECT_TRUE(py_eq(head(key(key(c.program, "trace"), "position"), 7), key(key(prefix, "trace"), "position")));
    EXPECT_TRUE(py_eq(head(key(key(c.program, "trace"), "velocity"), 7), key(key(prefix, "trace"), "velocity")));
    EXPECT_FALSE(py_truthy(last(key(key(prefix, "trace"), "onGround"))));
    std::int64_t jumps = 0;
    for (const Value& j : items(key(key(prefix, "profile"), "jump"))) jumps += py_truthy(j);
    EXPECT_EQ(1, jumps);
    EXPECT_TRUE(is_null(compose_ladder_episodes(integer_value(1), integer_value(100), first_episode, episode_options(60))));
}

TEST(MovementUnitTests, OpenTerminalRejectsARealFloorContactInsteadOfLabelingItAirborne) {
    const Value request = json(R"({"version": 1, "initial": {"position": 0.1, "velocity": -0.8}, "region": {"minY": 0, "maxY": 2},
        "entries": [{"family": "front", "firstCandidateState": 0}], "exitKinds": ["side"],
        "exitStates": [1], "entryDelay": 0, "finishAtExit": true, "maxInputs": 1,
        "contactVariants": [[{"leg": 0, "offset": 0, "axis": "Y", "direction": -1, "plane": 0,
                              "boxes": [[0, -1, 0, 1, 0, 1]], "surface": null,
                              "regions": [[-0.299999, -0.299999, 1.299999, 1.299999]], "role": "landing"}]]})");
    const Value result = generate_ladder_schedules(request);
    EXPECT_TRUE(py_eq(json("[]"), key(result, "schedules")));
    const Value* rejected = get(fields(key(key(result, "stats"), "rejected")), "airborne_terminal_required");
    EXPECT_GT(rejected ? as_int(*rejected) : 0, 0);
}

TEST(MovementUnitTests, UnitMaterializationMatchesFivePhaseOccupancyAndContacts) {
    const std::vector<std::pair<std::optional<std::int64_t>, std::int64_t>> cases{
        {std::nullopt, 0}, {0, 7}, {2, 7}, {0, 5}, {2, 5}};
    for (const auto& [first, end] : cases) {
        const Object s = schedule(first, end);
        const Value event = object({{"schedule", object(s)}, {"column", json(R"({"id": "a"})")}});
        const Array units = movement_program(10, {event});
        const UnitMasks compiled = compile_units(10, units);
        EXPECT_EQ((std::vector<bool>{false, true, true, true, true, true, true, true, false, false, false}),
                  compiled.ladder_ticks);
        EXPECT_EQ(bools(at(s, "hit")), compiled.hit);
        Array broken = units;
        broken.at(0) = object(with(fields(broken.at(0)), "start", integer_value(1)));
        EXPECT_THROW(compile_units(10, broken), std::invalid_argument);
    }
}

TEST(MovementUnitTests, TwoEpisodeCompositionCarriesUnitsAndSharedMasks) {
    const Airborne c = airborne_case();
    const Array& units = items(key(c.program, "movementUnits"));
    EXPECT_TRUE(py_eq(json(R"(["ladder_climb", "normal", "ladder_climb", "normal"])"), array(types_of(units))));
    const UnitMasks masks = compile_units(as_int(key(key(c.program, "profile"), "duration")), units);
    EXPECT_EQ(bools(key(key(c.program, "profile"), "ladderTicks")), masks.ladder_ticks);
    EXPECT_EQ(bools(key(key(c.program, "trace"), "hit")), masks.hit);
    EXPECT_FALSE(py_equal(real(kRestCarry), items(key(key(c.program, "trace"), "velocity")).at(11)));
}

}  // namespace
}  // namespace pkc
