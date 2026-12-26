#include "pkc/heuristics/stepping.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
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
    // at its contact, which ends the program its move builds, except a slab boost's (its one air tick lands on the top
    // after it) and a grind's or corner jump cancel's (its whole move lands later, the case its start).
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
        if (name == "grind" || name == "corner_jump_cancel") {
            EXPECT_LT(s.state, program.profile.duration);
            EXPECT_TRUE(program.profile.grounded.back());
        } else {
            EXPECT_EQ(program.profile.duration - (name == "slab_boost" ? 1 : 0), s.state);
        }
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
    // underside's `case:finite`, a corner's Z edge `case:outside` and, along that edge, its tangent `case:finite` rows
    // (at the corner's end the X edge's `case:cross_x` lies on the same line, the tangent a rounding tighter): open only on
    // its far Z side. The fixtures' corners go round toward -x and -z.
    using Names = std::array<const char*, 4>;  // nullptr: no row bounds that side
    const Names top{"case:region", "case:region", "case:region", "case:region"};
    const Names corner{"case:finite", nullptr, "case:finite", "case:outside"};
    // A corner passing its Z edge toward +z instead: open on that far side.
    const Names plus_z{"case:finite", "case:outside", "case:finite", nullptr};
    const std::map<std::string, Names> bounds{
        {"normal_step", top}, {"slab_boost", top}, {"blip", top}, {"blip_up", top}, {"corner_blip", corner},
        {"corner_blip_up", corner}, {"corner_jump_cancel", corner},
        {"grind", {"case:finite", "case:finite", "case:finite", "case:finite"}}};
    for (const auto& entry : bounds) {
        const std::string& name = entry.first;
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const std::int64_t state = stepping(program.profile.case_events.back()).state;
        const auto& rows = program.profile.position_constraints;
        // The corner jump cancel stepping_program keeps (its first whole move in reach) passes its corner's Z edge
        // the way its own Z outside row says.
        const bool toward_plus_z = name == "corner_jump_cancel" &&
                                   std::any_of(rows.begin(), rows.end(), [&](const ConstraintRow& c) {
                                       return c.name == std::string("case:outside") && c.t1 == state &&
                                              c.mode == ConstraintMode::z && c.cmp == Comparison::greater_equal;
                                   });
        const Names& names = toward_plus_z ? plus_z : entry.second;  // captured below: no structured binding
        // A grind's or corner jump cancel's whole move lands on its jump tick in these fixtures, so its landing's
        // `contact:region` rows share the state: the case's own rows bound its position after.
        std::vector<ConstraintRow> own;
        for (const ConstraintRow& c : after_rows(program.profile.case_events.back(), rows))
            if (c.name && c.name->rfind("case:", 0) == 0) own.push_back(c);
        const Region r = rows_region(own);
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
    // A flight case's rows at its landing input: every horizontal row of that state alone, its `case:lower_landing`
    // rows over the lower face and the case's own (a blip's wall_avoid side, a blip-up's outside side, a corner's X edge
    // outside and tangent rows); a ground case has none.
    const std::map<std::string, std::optional<std::set<std::string>>> lands{
        {"normal_step", std::nullopt},
        {"slab_boost", std::nullopt},
        {"blip", std::set<std::string>{"case:lower_landing", "blip:wall_avoid"}},
        {"blip_up", std::set<std::string>{"case:lower_landing", "blip_up:outside"}},
        {"corner_blip", std::set<std::string>{"case:lower_landing", "case:outside", "case:finite"}},
        {"corner_blip_up", std::set<std::string>{"case:lower_landing", "case:outside", "case:finite"}},
        {"corner_jump_cancel", std::nullopt},
        {"grind", std::nullopt}};
    for (const auto& [name, names] : lands) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const CaseEvent& event = program.profile.case_events.back();
        const std::vector<ConstraintRow> rows = landing_rows(event, program.profile.position_constraints);
        if (!names) {
            EXPECT_TRUE(rows.empty());
            continue;
        }
        std::vector<ConstraintRow> expected;
        for (const ConstraintRow& r : program.profile.position_constraints)
            if (r.t1 == event.input && (!r.t2 || r.t2 == r.t1) &&
                (r.mode == ConstraintMode::x || r.mode == ConstraintMode::z))
                expected.push_back(r);
        EXPECT_EQ(expected, rows);
        std::set<std::string> found;
        for (const ConstraintRow& r : rows) found.insert(r.name.value_or(""));
        EXPECT_EQ(*names, found);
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

TEST(SteppingTests, AFaceClippedToReachKeepsItsPartInTheBoxsXAndZ) {
    // [x0, z0, x1, z1] against a reach box's x and z; its height plays no part.
    const SpaceBox reach{{1., 3.}, {-50., 50.}, {0., 2.}};
    EXPECT_EQ((std::optional<Region>{Region{1., .5, 2., 2.}}), within(Region{0., .5, 2., 4.}, reach));
    EXPECT_EQ((std::optional<Region>{Region{3., 0., 3., 1.}}), within(Region{3., 0., 5., 1.}, reach));  // touching
    EXPECT_FALSE(within(Region{3.1, 0., 5., 1.}, reach));                                               // a miss
    const Region open{-INFINITY, 1., INFINITY, INFINITY};  // rows with open sides: the box closes them
    EXPECT_EQ((std::optional<Region>{Region{1., 1., 3., 2.}}), within(open, reach));
}

}  // namespace
}  // namespace pkc
