#include "pkc/heuristics/stepping.hpp"

#include <algorithm>
#include <cstdint>
#include <map>
#include <string>
#include <utility>

#include <gtest/gtest.h>

#include "pkc/program.hpp"
#include "support/movement.hpp"

namespace pkc {
namespace {

// Whether the program has a row named `name` at `state`.
bool has_row(const Program& program, const std::string& name, std::int64_t state) {
    const auto& rows = program.profile.position_constraints;
    return std::any_of(rows.begin(), rows.end(), [&](const ConstraintRow& r) { return r.name == name && r.t1 == state; });
}

TEST(SteppingTests, EachCaseHasItsLandingAndItsPositionAfter) {
    // The flight cases touch down on their lower face; the position after is where the case's own rows put the player
    // at its contact, which ends the program its move builds.
    const std::map<std::string, std::pair<bool, After>> cases{  // a landing, the position after
        {"normal_step", {false, After::top}},           {"slab_boost", {false, After::top}},
        {"blip", {true, After::top}},                   {"blip_up", {true, After::top}},
        {"corner_blip", {true, After::corner}},         {"corner_blip_up", {true, After::corner}},
        {"corner_jump_cancel", {false, After::corner}}, {"grind", {false, After::underside}}};
    const std::map<After, std::string> after_rows{
        {After::top, "case:region"}, {After::corner, "case:cross_x"}, {After::underside, "case:finite"}};
    for (const auto& [name, expected] : cases) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const CaseEvent& event = program.profile.case_events.back();
        const Stepping s = stepping(event);
        EXPECT_EQ(expected.second, s.after);
        EXPECT_EQ(event.face, s.face);
        EXPECT_EQ(program.profile.duration, s.state);
        EXPECT_TRUE(has_row(program, after_rows.at(s.after), s.state));
        ASSERT_EQ(expected.first, s.landing.has_value());
        if (!s.landing) continue;
        EXPECT_EQ(event.lower_face.value(), s.landing->face);
        EXPECT_EQ(event.input, s.landing->input);
        EXPECT_TRUE(has_row(program, "case:lower_landing", s.landing->input));
    }
}

}  // namespace
}  // namespace pkc
