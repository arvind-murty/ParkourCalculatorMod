#include "pkc/heuristics/stepping.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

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
    // at its contact, which ends the program its move builds, except a slab boost's: its one air tick lands on the top
    // after it.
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
        EXPECT_EQ(program.profile.duration - (name == "slab_boost" ? 1 : 0), s.state);
        EXPECT_TRUE(has_row(program, after_rows.at(s.after), s.state));
        ASSERT_EQ(expected.first, s.landing.has_value());
        if (!s.landing) continue;
        EXPECT_EQ(event.lower_face.value(), s.landing->face);
        EXPECT_EQ(event.input, s.landing->input);
        EXPECT_TRUE(has_row(program, "case:lower_landing", s.landing->input));
    }
}

TEST(SteppingTests, EachCasesRowsBoundItsPositionAfter) {
    // The row bounding each side [x0, z0, x1, z1] of the position after, at input + 1: a top's `case:region`, an
    // underside's `case:finite`, a corner's X edge `case:cross_x` and Z edge `case:outside`, open on both far sides (its
    // tangent `case:finite` rows left out). The fixtures' corners go round toward -x and -z.
    using Names = std::array<const char*, 4>;  // nullptr: no row bounds that side
    const Names top{"case:region", "case:region", "case:region", "case:region"};
    const Names corner{nullptr, nullptr, "case:cross_x", "case:outside"};
    const std::map<std::string, Names> bounds{
        {"normal_step", top}, {"slab_boost", top}, {"blip", top}, {"blip_up", top}, {"corner_blip", corner},
        {"corner_blip_up", corner}, {"corner_jump_cancel", corner},
        {"grind", {"case:finite", "case:finite", "case:finite", "case:finite"}}};
    for (const auto& entry : bounds) {
        const std::string& name = entry.first;
        const Names& names = entry.second;  // a structured binding can't be captured below before C++20
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const std::int64_t state = stepping(program.profile.case_events.back()).state;
        const auto& rows = program.profile.position_constraints;
        const Region r = rows_region(after_rows(program.profile.case_events.back(), rows));
        for (std::size_t i = 0; i < 4; ++i) {
            SCOPED_TRACE(i);
            const ConstraintMode mode = i % 2 == 0 ? ConstraintMode::x : ConstraintMode::z;
            const Comparison cmp = i < 2 ? Comparison::greater_equal : Comparison::less_equal;
            const auto row = std::find_if(rows.begin(), rows.end(), [&](const ConstraintRow& c) {
                return names[i] && c.name == names[i] && c.t1 == state && c.mode == mode && c.cmp == cmp;
            });
            if (!names[i]) EXPECT_TRUE(std::isinf(r[i]));
            else if (row == rows.end()) ADD_FAILURE() << "no " << names[i] << " row";
            else EXPECT_EQ(row->rhs, r[i]);
        }
    }
}

TEST(SteppingTests, EachFlightCasesLandingRowsHoldItOverItsLowerFace) {
    // A flight case's `case:lower_landing` rows at its landing input; a ground case has none.
    const std::map<std::string, bool> lands{{"normal_step", false},        {"slab_boost", false},
                                            {"blip", true},                {"blip_up", true},
                                            {"corner_blip", true},         {"corner_blip_up", true},
                                            {"corner_jump_cancel", false}, {"grind", false}};
    for (const auto& [name, on_lower] : lands) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const CaseEvent& event = program.profile.case_events.back();
        std::vector<ConstraintRow> expected;
        for (const ConstraintRow& r : program.profile.position_constraints)
            if (r.name == "case:lower_landing" && r.t1 == event.input) expected.push_back(r);
        EXPECT_EQ(on_lower, !expected.empty());
        EXPECT_EQ(expected, landing_rows(event, program.profile.position_constraints));
    }
}

TEST(SteppingTests, RegionRowsNameEachFacesPositionAfter) {
    // The names generation writes and the readers pick: a top's and an underside's position after, a lower landing.
    EXPECT_EQ(std::string("case:region"), region_rows(After::top));
    EXPECT_EQ(std::string("case:finite"), region_rows(After::underside));
    EXPECT_EQ(std::string("case:lower_landing"), kLandingRows);
}

TEST(SteppingTests, RowsRegionClosesOnlyOpenSides) {
    // x >= 1 and z <= 2 bound two sides; the reach's x and z give the other two.
    const std::vector<ConstraintRow> rows{ConstraintRow{Comparison::greater_equal, ConstraintMode::x, "a", 1., 3},
                                          ConstraintRow{Comparison::less_equal, ConstraintMode::z, "b", 2., 3}};
    SpaceBox reach;
    reach.x = {-5., 7.};
    reach.y = {0., 1.};
    reach.z = {-6., 8.};
    EXPECT_EQ((Region{1., -6., 7., 2.}), rows_region(rows, reach));
    EXPECT_EQ((Region{1., -INFINITY, INFINITY, 2.}), rows_region(rows));
}

}  // namespace
}  // namespace pkc
