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
#include "support/ladder.hpp"
#include "support/movement.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

using test::any_of;

// The module's context(**options).
UnitContext context(LadderExitKind exit_kind = LadderExitKind::side, std::vector<ContactEvent> events = {}) {
    UnitContext c;
    c.ticks = 10;
    c.entry_state = 1;
    c.exit_state = 8;
    c.exit_kind = exit_kind;
    c.contact_events = std::move(events);
    return c;
}

bool window_is(const UnitVariant& c, std::int64_t first, std::int64_t end) {
    return c.climb_window.value && *c.climb_window.value == ClimbWindow{first, end};
}

TEST(MovementGenerationTests, ComposerUsesRegisteredGeneratorsAndEmitsExactFiveGrammars) {
    const std::vector<UnitVariant> choices = generate_unit_programs(context());
    std::set<std::vector<MovementType>> grammars;
    for (const UnitVariant& c : choices) {
        std::vector<MovementType> types;
        for (const MovementUnit& u : c.units)
            if (u.type != MovementType::normal) types.push_back(u.type);
        grammars.insert(types);
    }
    const std::set<std::vector<MovementType>> expected{
        {MovementType::ladder_fall}, {MovementType::ladder_climb},
        {MovementType::ladder_fall, MovementType::ladder_climb},
        {MovementType::ladder_climb, MovementType::ladder_fall},
        {MovementType::ladder_fall, MovementType::ladder_climb, MovementType::ladder_fall}};
    EXPECT_EQ(expected, grammars);
    std::vector<bool> ladder_ticks(11, false);
    std::fill(ladder_ticks.begin() + 1, ladder_ticks.begin() + 8, true);
    for (const UnitVariant& c : choices) {
        const UnitMasks masks = compile_units(10, c.units);
        EXPECT_EQ(ladder_ticks, masks.ladder_ticks);
        EXPECT_EQ(c.hit, masks.hit);
    }
}

TEST(MovementGenerationTests, FrontEntryHitHasNoForcedFallingPhase) {
    std::optional<UnitVariant> found;
    for (const UnitVariant& c : generate_unit_programs(context()))
        if (!found && window_is(c, 0, 7) && c.hit.at(0)) found = c;
    ASSERT_TRUE(found) << "not found";
    const MovementUnit& first = found->units.at(0);
    EXPECT_EQ(MovementType::ladder_climb, first.type);
    EXPECT_EQ(1, first.occupied_states.value().at(0));
    EXPECT_FALSE(compile_units(10, found->units).ladder_ticks.at(0));
}

TEST(MovementGenerationTests, AllFourStopVariantsAreInternalAndOmitLastRefreshHit) {
    std::vector<UnitVariant> choices;
    for (const UnitVariant& c : generate_unit_programs(context()))
        if (window_is(c, 0, 7)) choices.push_back(c);
    std::set<std::pair<bool, bool>> stops;
    for (const UnitVariant& c : choices) stops.emplace(c.beginning_stop, c.end_stop);
    EXPECT_EQ((std::set<std::pair<bool, bool>>{{false, false}, {true, false}, {false, true}, {true, true}}), stops);
    for (const UnitVariant& c : choices) {
        std::vector<MovementType> types;
        for (const MovementUnit& u : c.units) types.push_back(u.type);
        EXPECT_EQ((std::vector<MovementType>{MovementType::ladder_climb, MovementType::normal}), types);
        const MovementUnit& unit = c.units.at(0);
        EXPECT_EQ(8, unit.end);
        EXPECT_EQ(!c.end_stop, c.hit.at(6));
        EXPECT_FALSE(c.hit.at(7));
        EXPECT_EQ(c.stop_inputs, unit.stop_inputs.value());
    }
}

TEST(MovementGenerationTests, TopEndsClimbingAndBottomCanEndInEitherPhase) {
    for (const LadderExitKind kind : {LadderExitKind::top, LadderExitKind::bottom, LadderExitKind::side}) {
        std::set<MovementType> ends;
        for (const UnitVariant& c : generate_unit_programs(context(kind))) {
            std::optional<MovementType> last;
            for (auto u = c.units.rbegin(); u != c.units.rend() && !last; ++u)
                if (u->type != MovementType::normal) last = u->type;
            if (!last) throw std::runtime_error("not found");
            ends.insert(*last);
        }
        const std::set<MovementType> expected = kind == LadderExitKind::top
                                                   ? std::set<MovementType>{MovementType::ladder_climb}
                                                   : std::set<MovementType>{MovementType::ladder_climb,
                                                                            MovementType::ladder_fall};
        EXPECT_EQ(expected, ends) << static_cast<int>(kind);
    }
}

ContactEvent horizontal(Axis axis, std::int64_t offset) {
    ContactEvent e;
    e.axis = axis;
    e.offset = offset;
    return e;
}

TEST(MovementGenerationTests, ForcedContactsAreOwnedByClimbingAndCannotRestartIt) {
    const std::vector<UnitVariant> choices =
        generate_unit_programs(context(LadderExitKind::side, {horizontal(Axis::z, 2), horizontal(Axis::x, 5)}));
    EXPECT_FALSE(choices.empty());
    for (const UnitVariant& c : choices) {
        std::vector<std::int64_t> hits;
        const std::vector<bool> hit = compile_units(10, c.units).hit;
        for (std::size_t t = 0; t < hit.size(); ++t)
            if (hit[t]) hits.push_back(static_cast<std::int64_t>(t));
        EXPECT_NE(hits.end(), std::find(hits.begin(), hits.end(), 2));
        EXPECT_NE(hits.end(), std::find(hits.begin(), hits.end(), 5));
        ASSERT_FALSE(hits.empty());
        std::vector<std::int64_t> run;
        for (std::int64_t t = hits.front(); t < hits.back() + 1; ++t) run.push_back(t);
        EXPECT_EQ(run, hits);
    }
}

TEST(MovementGenerationTests, SneakDomainKeepsFallingAndEndpointStopAndFirstClamp) {
    const UnitContext cfg = context();
    std::optional<UnitVariant> found;
    for (const UnitVariant& c : generate_unit_programs(cfg))
        if (!found && window_is(c, 0, 7) && c.beginning_stop && c.end_stop) found = c;
    ASSERT_TRUE(found) << "not found";
    std::vector<std::int64_t> primary;  // the distinct hit inputs, sorted, as sneak_domain takes them
    for (std::size_t t = 0; t < found->hit.size(); ++t)
        if (found->hit[t]) primary.push_back(static_cast<std::int64_t>(t));
    EXPECT_EQ((std::vector<std::int64_t>{0, 1, 6, 7, 8, 9}), sneak_domain(found->units, cfg, primary));
    const std::vector<MovementUnit> materialized =
        materialize_generated_units(found->units, 9, std::vector<bool>(9, true));
    ASSERT_FALSE(materialized.empty());  // materialized[-1]
    EXPECT_EQ(9, materialized.back().end);
    EXPECT_EQ(std::vector<bool>(9, true), compile_units(9, materialized).sneak);
}

TEST(MovementGenerationTests, GeneratedUnitsAreCompiledAndInvalidEditsAreRejected) {
    const Value request = json(R"({"version": 1, "initial": {"position": 0.5, "velocity": 0}, "region": {"minY": 0, "maxY": 4},
        "entries": [{"family": "front", "firstCandidateState": 1}], "finishAtExit": true,
        "maxInputs": 8, "entryDelay": 0, "exitStates": [6], "exitKinds": ["side"]})");
    const Value generated = test::generate_ladder_schedules(request);
    std::optional<Value> found;
    for (const Value& s : items(key(generated, "schedules")))
        if (!found && any_of(key(s, "hit"))) found = s;
    ASSERT_TRUE(found) << "not found";
    const Value& s = *found;
    const Value event = object({{"schedule", s}, {"column", json(R"({"id": "a"})")}});
    const std::int64_t ticks = as_int(key(s, "ticks"));
    const Array units = test::movement_program(ticks, {event});
    std::vector<bool> expected;
    for (const Value& h : items(key(s, "hit"))) expected.push_back(is_truthy(h));
    EXPECT_EQ(expected, test::compile_units(ticks, units).hit);
    Array schedule_units = items(key(s, "movementUnits"));
    bool edited = false;
    for (Value& u : schedule_units)
        if (!edited && json_equal(key(u, "type"), text("ladder_climb"))) {
            u = object(with(fields(u), "hitInputs", array({})));
            edited = true;
        }
    if (!edited) throw std::runtime_error("not found");
    const Value broken = object(with(fields(event), "schedule", object(with(fields(s), "movementUnits", array(schedule_units)))));
    try {
        test::movement_program(ticks, {broken});
        ADD_FAILURE() << "no std::invalid_argument thrown";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string::npos, std::string(error.what()).find("disagree")) << error.what();
    }
}

TEST(MovementGenerationTests, OwnedEffectCannotGenerateStandaloneUnits) {
    EXPECT_THROW(generate_unit_choices(MovementType::ladder_ceiling, context(), {}), std::invalid_argument);
}

}  // namespace
}  // namespace pkc
