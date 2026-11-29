#include "pkc/movement/unit_generation.hpp"

#include <algorithm>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/movement/units.hpp"
#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

using test::any_of;

// The module's context(**options).
Object context(const Object& options = {}) {
    Object c = fields(json(R"({"ticks": 10, "entryState": 1, "exitState": 8, "exitKind": "side", "contactEvents": []})"));
    for (const auto& [name, v] : options) put(c, name, v);
    return c;
}

// ---- MovementGenerationTests (tests/unit/movement/test_movement_generation.py)

// The Python test also checked that each registered generator was called; native has no registry.
TEST(MovementGenerationTests, ComposerUsesRegisteredGeneratorsAndEmitsExactFiveGrammars) {
    const Array choices = generate_unit_programs(context());
    std::set<std::vector<std::string>> grammars;
    for (const Value& c : choices) {
        std::vector<std::string> types;
        for (const Value& u : items(key(c, "units")))
            if (as_text(key(u, "type")) != "normal") types.push_back(as_text(key(u, "type")));
        grammars.insert(types);
    }
    const std::set<std::vector<std::string>> expected{{"ladder_fall"},
                                                      {"ladder_climb"},
                                                      {"ladder_fall", "ladder_climb"},
                                                      {"ladder_climb", "ladder_fall"},
                                                      {"ladder_fall", "ladder_climb", "ladder_fall"}};
    EXPECT_EQ(expected, grammars);
    std::vector<bool> ladder_ticks(11, false);
    std::fill(ladder_ticks.begin() + 1, ladder_ticks.begin() + 8, true);
    for (const Value& c : choices) {
        const UnitMasks masks = compile_units(10, items(key(c, "units")));
        EXPECT_EQ(ladder_ticks, masks.ladder_ticks);
        std::vector<bool> hit;
        for (const Value& h : items(key(c, "hit"))) hit.push_back(py_truthy(h));
        EXPECT_EQ(hit, masks.hit);
    }
}

TEST(MovementGenerationTests, FrontEntryHitHasNoForcedFallingPhase) {
    const Array choices = generate_unit_programs(context());
    std::optional<Value> found;
    for (const Value& c : choices)
        if (!found && py_equal(key(c, "climbWindow"), json("[0, 7]")) && py_truthy(items(key(c, "hit")).at(0))) found = c;
    ASSERT_TRUE(found) << "StopIteration";
    const Value& c = *found;
    const Value& first = items(key(c, "units")).at(0);
    EXPECT_TRUE(py_eq(text("ladder_climb"), key(first, "type")));
    EXPECT_TRUE(py_eq(integer_value(1), items(key(first, "occupiedStates")).at(0)));
    EXPECT_TRUE(py_truthy(items(key(c, "hit")).at(0)));
    EXPECT_FALSE(compile_units(10, items(key(c, "units"))).ladder_ticks.at(0));
}

TEST(MovementGenerationTests, AllFourStopVariantsAreInternalAndOmitLastRefreshHit) {
    std::vector<Value> choices;
    for (const Value& c : generate_unit_programs(context()))
        if (py_equal(key(c, "climbWindow"), json("[0, 7]"))) choices.push_back(c);
    std::set<std::pair<bool, bool>> stops;
    for (const Value& c : choices) stops.emplace(py_truthy(key(c, "beginningStop")), py_truthy(key(c, "endStop")));
    EXPECT_EQ((std::set<std::pair<bool, bool>>{{false, false}, {true, false}, {false, true}, {true, true}}), stops);
    for (const Value& c : choices) {
        Array types;
        for (const Value& u : items(key(c, "units"))) types.push_back(key(u, "type"));
        EXPECT_TRUE(py_eq(json(R"(["ladder_climb", "normal"])"), array(types)));
        const Value& unit = items(key(c, "units")).at(0);
        EXPECT_TRUE(py_eq(integer_value(8), key(unit, "end")));
        EXPECT_EQ(!py_truthy(key(c, "endStop")), py_truthy(items(key(c, "hit")).at(6)));
        EXPECT_FALSE(py_truthy(items(key(c, "hit")).at(7)));
        EXPECT_TRUE(py_eq(key(c, "stopInputs"), key(unit, "stopInputs")));
    }
}

TEST(MovementGenerationTests, TopEndsClimbingAndBottomCanEndInEitherPhase) {
    for (const char* kind : {"top", "bottom", "side"}) {
        std::set<std::string> ends;
        for (const Value& c : generate_unit_programs(context({{"exitKind", text(kind)}}))) {
            const Array& units = items(key(c, "units"));
            std::optional<std::string> last;
            for (auto u = units.rbegin(); u != units.rend() && !last; ++u)
                if (as_text(key(*u, "type")) != "normal") last = as_text(key(*u, "type"));
            if (!last) throw std::runtime_error("StopIteration");
            ends.insert(*last);
        }
        const std::set<std::string> expected = std::string(kind) == "top"
                                                   ? std::set<std::string>{"ladder_climb"}
                                                   : std::set<std::string>{"ladder_climb", "ladder_fall"};
        EXPECT_EQ(expected, ends) << kind;
    }
}

TEST(MovementGenerationTests, ForcedContactsAreOwnedByClimbingAndCannotRestartIt) {
    const Object cfg = context({{"contactEvents", json(R"([{"axis": "Z", "offset": 2}, {"axis": "X", "offset": 5}])")}});
    const Array choices = generate_unit_programs(cfg);
    EXPECT_FALSE(choices.empty());
    for (const Value& c : choices) {
        std::vector<std::int64_t> hits;
        const std::vector<bool> hit = compile_units(10, items(key(c, "units"))).hit;
        for (std::size_t t = 0; t < hit.size(); ++t)
            if (hit[t]) hits.push_back(static_cast<std::int64_t>(t));
        EXPECT_NE(hits.end(), std::find(hits.begin(), hits.end(), 2));
        EXPECT_NE(hits.end(), std::find(hits.begin(), hits.end(), 5));
        ASSERT_FALSE(hits.empty());  // min(hits) and max(hits)
        std::vector<std::int64_t> run;
        for (std::int64_t t = hits.front(); t < hits.back() + 1; ++t) run.push_back(t);
        EXPECT_EQ(run, hits);
    }
}

TEST(MovementGenerationTests, SneakDomainKeepsFallingAndEndpointStopAndFirstClamp) {
    const Object cfg = context();
    std::optional<Value> found;
    for (const Value& c : generate_unit_programs(cfg))
        if (!found && py_equal(key(c, "climbWindow"), json("[0, 7]")) && py_truthy(key(c, "beginningStop")) &&
            py_truthy(key(c, "endStop")))
            found = c;
    ASSERT_TRUE(found) << "StopIteration";
    const Value& choice = *found;
    std::vector<std::int64_t> primary;  // sorted(set of hit inputs), as movement/generation.sneak_domain passes it
    const Array& hit = items(key(choice, "hit"));
    for (std::size_t t = 0; t < hit.size(); ++t)
        if (py_truthy(hit[t])) primary.push_back(static_cast<std::int64_t>(t));
    EXPECT_EQ((std::vector<std::int64_t>{0, 1, 6, 7, 8, 9}), sneak_domain(items(key(choice, "units")), cfg, primary));
    const Array materialized = materialize_generated_units(items(key(choice, "units")), 9, Array(9, boolean(true)));
    ASSERT_FALSE(materialized.empty());  // materialized[-1]
    EXPECT_TRUE(py_eq(integer_value(9), key(materialized.back(), "end")));
    EXPECT_EQ(std::vector<bool>(9, true), compile_units(9, materialized).sneak);
}

TEST(MovementGenerationTests, GeneratedUnitsAreCompiledAndInvalidEditsAreRejected) {
    const Value request = json(R"({"version": 1, "initial": {"position": 0.5, "velocity": 0}, "region": {"minY": 0, "maxY": 4},
        "entries": [{"family": "front", "firstCandidateState": 1}], "finishAtExit": true,
        "maxInputs": 8, "entryDelay": 0, "exitStates": [6], "exitKinds": ["side"]})");
    const Value generated = generate_ladder_schedules(request);
    std::optional<Value> found;
    for (const Value& s : items(key(generated, "schedules")))
        if (!found && any_of(key(s, "hit"))) found = s;
    ASSERT_TRUE(found) << "StopIteration";
    const Value& s = *found;
    const Value event = object({{"schedule", s}, {"column", json(R"({"id": "a"})")}});
    const std::int64_t ticks = as_int(key(s, "ticks"));
    const Array units = movement_program(ticks, {event});
    std::vector<bool> expected;
    for (const Value& h : items(key(s, "hit"))) expected.push_back(py_truthy(h));
    EXPECT_EQ(expected, compile_units(ticks, units).hit);
    Array schedule_units = items(key(s, "movementUnits"));
    bool edited = false;
    for (Value& u : schedule_units)
        if (!edited && py_equal(key(u, "type"), text("ladder_climb"))) {
            u = object(with(fields(u), "hitInputs", array({})));
            edited = true;
        }
    if (!edited) throw std::runtime_error("StopIteration");
    const Value broken = object(with(fields(event), "schedule", object(with(fields(s), "movementUnits", array(schedule_units)))));
    try {
        movement_program(ticks, {broken});
        ADD_FAILURE() << "ValueError not raised";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string::npos, std::string(error.what()).find("disagree")) << error.what();
    }
}

TEST(MovementGenerationTests, UnknownTypeIsRejected) {
    EXPECT_THROW(generate_unit_choices("water", context(), {}), std::invalid_argument);
}

}  // namespace
}  // namespace pkc
