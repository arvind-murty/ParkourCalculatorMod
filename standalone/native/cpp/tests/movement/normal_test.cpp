#include "pkc/movement/normal.hpp"

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/movement/ladder/choices.hpp"
#include "pkc/program.hpp"
#include "pkc/vertical.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY, which has no native constant

// The test's initial(y=1).
ScalarState initial(std::int64_t y = 1) {
    ScalarState s;
    s.position = whole(y);
    s.velocity = flt(kRestCarry);
    s.on_ground = true;
    s.previous_horizontal_collision = false;
    return s;
}

Value scalar_value(const ScalarState& s) {
    return object({{"position", value(s.position)}, {"velocity", value(s.velocity)}, {"onGround", boolean(s.on_ground)},
                   {"previousHorizontalCollision", boolean(s.previous_horizontal_collision)}});
}

// movement/program.empty_program(initial) with its default threshold; the native one is private to
// search/application.cpp, so the test builds the Python's dict (scalar_initial included).
Program empty_program(const Value& initial_value) {
    const Object& i = fields(initial_value);
    const Value* ground = get(i, "onGround");
    const Value* hit = get(i, "previousHorizontalCollision");
    const bool vector = is_list(at(i, "position"));
    const Value scalar = object({{"position", vector ? items(at(i, "position")).at(1) : at(i, "position")},
                                 {"velocity", vector ? items(at(i, "velocity")).at(1) : at(i, "velocity")},
                                 {"onGround", ground ? *ground : boolean(vector)},
                                 {"previousHorizontalCollision", hit ? *hit : boolean(false)}});
    const Object& s = fields(scalar);
    Object profile = fields(json(R"({"duration": 0, "jump": [], "sneak": [], "ladderTicks": [false], "contacts": [],
        "contactEvents": [], "caseEvents": [], "positionConstraints": [], "generatedUnits": [],
        "composition": "movement_program", "landingPhase": "post"})"));
    put(profile, "position", array({at(s, "position")}));
    put(profile, "velocity", array({at(s, "velocity")}));
    put(profile, "grounded", array({at(s, "onGround")}));
    Object program = fields(json(R"({"ladderEvents": [], "movementUnits": [], "terminal": "open",
        "terminalSupport": null, "interactions": 0, "trace": null})"));
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program_from_value(object(program));
}

GenerationContext state_context(const Program& program) {  // dict(state=boundary_state(program))
    GenerationContext c;
    c.state = boundary_state(program);
    return c;
}

std::vector<VerticalContact> floor_contact() {  // vertical=[dict(state=1, plane=1, direction=-1)]
    VerticalContact c;
    c.state = 1;
    c.plane = whole(1);
    c.direction = -1;
    return {c};
}

ChoiceParts supported(const std::string& support) {
    ChoiceParts parts;
    parts.vertical = floor_contact();
    parts.support = support;
    return parts;
}

Value profile_field(const Program& program, const char* name) {
    const Value p = to_value(program);
    const Value profile = key(p, "profile");
    return key(profile, name);
}

Value types(const Value& units) {
    Array out;
    for (const Value& u : items(units)) out.push_back(key(u, "type"));
    return array(out);
}

std::string read_bytes(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot read " + path);
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}

TEST(GenericCompositionTests, RepeatedSupportedUnitsDoNotStopReplayAtFirstLanding) {
    Program program = empty_program(scalar_value(initial()));
    for (std::int64_t t = 0; t < 7; ++t) {
        const GenerationContext context = state_context(program);
        const auto choice = event_choice(context, "normal", context.state, 1, false, supported("floor"));
        ASSERT_TRUE(choice.has_value());
        auto child = append_choice(program, *choice);
        ASSERT_TRUE(child.has_value());
        program = *child;
        EXPECT_EQ(t + 1, program.profile.duration);
    }
    EXPECT_TRUE(py_eq(json("[1, 1, 1, 1, 1, 1, 1, 1]"), profile_field(program, "position")));
    EXPECT_TRUE(py_eq(json("[true, true, true, true, true, true, true, true]"), profile_field(program, "grounded")));
    EXPECT_TRUE(py_eq(array(Array(8, real(kRestCarry))), profile_field(program, "velocity")));
}

TEST(GenericCompositionTests, UnboundedRepeatedEventTypesShareTheSameAppendContract) {
    Program program = empty_program(scalar_value(initial()));
    for (std::int64_t index = 0; index < 5; ++index) {
        const GenerationContext context = state_context(program);
        const Num y = context.state.position;
        CaseEvent event;
        event.movement_case = "normal_step";
        event.input = 0;
        event.plane = add(y, flt(.5));
        event.boxes = {{whole(0), y, whole(0), whole(1), add(y, flt(.5)), whole(1)}};
        event.anchors = {{"hit", 1}};
        const auto choice = named_choice(context, "stepping", context.state, event, false, {}, {}, std::to_string(index), {});
        ASSERT_TRUE(choice.has_value());
        auto child = append_choice(program, *choice);
        ASSERT_TRUE(child.has_value());
        program = *child;
    }
    EXPECT_TRUE(py_eq(json("[1, 1.5, 2, 2.5, 3, 3.5]"), profile_field(program, "position")));
    const Value p = to_value(program);
    EXPECT_TRUE(py_eq(json(R"(["stepping", "stepping", "stepping", "stepping", "stepping"])"), types(key(p, "movementUnits"))));
    Array hits, states;
    const Value case_events = profile_field(program, "caseEvents"), contacts = profile_field(program, "contacts");
    for (const Value& e : items(case_events)) {
        const Value anchors = key(e, "anchors");
        hits.push_back(key(anchors, "hit"));
    }
    for (const Value& c : items(contacts)) states.push_back(key(c, "state"));
    EXPECT_TRUE(py_eq(json("[1, 2, 3, 4, 5]"), array(hits)));
    EXPECT_TRUE(py_eq(json("[1, 2, 3, 4, 5]"), array(states)));
}

TEST(GenericCompositionTests, GrindCanEndInAirThenChooseAnotherMovementType) {
    Program program = empty_program(scalar_value(initial()));
    GenerationContext context = state_context(program);
    CaseEvent grind;
    grind.movement_case = "grind";
    grind.input = 0;
    grind.plane = whole(1);
    grind.clearance = flt(.1);
    grind.boxes = {{whole(1), flt(2.9), whole(0), whole(2), whole(4), whole(1)}};
    grind.anchors = {{"jump", 1}};
    auto choice = named_choice(context, "ceiling", context.state, grind, true, {}, {}, std::nullopt, {});
    ASSERT_TRUE(choice.has_value());
    auto child = append_choice(program, *choice);
    ASSERT_TRUE(child.has_value());
    program = *child;
    EXPECT_FALSE(boundary_state(program).on_ground);
    EXPECT_FALSE(program.terminal_support.value.has_value());
    context = state_context(program);
    choice = event_choice(context, "normal", context.state, 1, false, supported("floor"));
    ASSERT_TRUE(choice.has_value());
    child = append_choice(program, *choice);
    ASSERT_TRUE(child.has_value());
    program = *child;
    context = state_context(program);
    choice = event_choice(context, "normal", context.state, 1, true, ChoiceParts{});
    ASSERT_TRUE(choice.has_value());
    child = append_choice(program, *choice);
    ASSERT_TRUE(child.has_value());
    program = *child;
    // assertAlmostEqual: round(a - b, 7) == 0.
    EXPECT_LT(std::abs(program.profile.position.back().value - (1 + f32(.42))), 0.5e-7);
    EXPECT_TRUE(py_eq(json("[true, false, true]"), profile_field(program, "jump")));
    const Value p = to_value(program);
    EXPECT_TRUE(py_eq(json(R"(["ceiling", "normal", "normal"])"), types(key(p, "movementUnits"))));
}

TEST(GenericCompositionTests, WrongBoundaryAndHorizonAreRejectedWithoutMutatingPrefix) {
    const Program program = empty_program(scalar_value(initial()));
    const Value saved = to_value(program);
    GenerationContext context;
    context.state = initial();
    const auto choice = event_choice(context, "normal", initial(), 1, true, ChoiceParts{});
    ASSERT_TRUE(choice.has_value());
    MovementChoice bad = *choice;
    bad.initial.velocity = whole(1);
    EXPECT_THROW(append_choice(program, bad), std::invalid_argument);
    EXPECT_FALSE(append_choice(program, *choice, 0).has_value());
    // append_choice takes the program by const reference, so this mutation check passes by construction.
    EXPECT_TRUE(py_eq(saved, to_value(program)));
}

TEST(GenericOpenGenerationTests, FiveExistingLadderEpisodesUseTheGenericComposer) {
    const Value evidence = loads(read_bytes(std::string(PKC_TEST_FIXTURES) +
                                            "/../../research/contact-combinations/five-airborne-ladders.json"));
    const Value route = key(evidence, "route");
    Program program = empty_program(key(route, "initial"));
    std::int64_t cut = 0;
    for (const Value& event : items(key(route, "ladderEvents"))) {
        const Value choice = ladder_event_choice(event, cut);
        ASSERT_FALSE(is_null(choice));  // append_choice(program, None) raises in Python
        auto child = append_choice(program, choice_from_value(choice));
        ASSERT_TRUE(child.has_value());
        program = *child;
        cut = program.profile.duration;
    }
    EXPECT_EQ(5u, program.ladder_events.size());
    const Value candidate = key(evidence, "candidate");
    const Array& y = items(key(candidate, "y"));
    ASSERT_LE(static_cast<std::size_t>(cut + 1), y.size());
    EXPECT_TRUE(py_eq(array(Array(y.begin(), y.begin() + cut + 1)), profile_field(program, "position")));
    EXPECT_FALSE(program.profile.grounded.back());
}

}  // namespace
}  // namespace pkc
