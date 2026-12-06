#include "pkc/scene/route.hpp"

#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/program.hpp"
#include "schema.hpp"
#include "support/search.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

Array walls_named(const Value& plan, const std::string& name) {
    Array out;
    for (const Value& w : items(key(plan, "walls")))
        if (as_text(key(w, "name")) == name) out.push_back(w);
    return out;
}

Array walls_starting(const Value& plan, const std::string& prefix) {
    Array out;
    for (const Value& w : items(key(plan, "walls")))
        if (as_text(key(w, "name")).rfind(prefix, 0) == 0) out.push_back(w);
    return out;
}

using test::route;
using test::with_field;

Value true_indices(const Value& flags) {
    Array out;
    const Array& all = items(flags);
    for (std::size_t i = 0; i < all.size(); ++i)
        if (is_truthy(all[i])) out.push_back(integer_value(static_cast<std::int64_t>(i)));
    return array(out);
}

TEST(ScheduleTests, AuthoredRegionsAreNotExpandedTwice) {
    RouteBlock block;
    block.center_bounds = Region{2., 2.4, -0.3, 1.3};
    block.top = .5;
    EXPECT_EQ(2., center_bounds(block)[0]);
}

// The program's flags are the plan's; the start is checked and bounded at tick 0, the final landing (pre-collision
// phase: the state before it lands) is checked but has no rows: its contact or named case bounds its region.
TEST(ScheduleTests, ProgramFlagsAndTheFinalLandingCheckedWithoutRows) {
    const Value plan = to_value(schedule(prepare_route(route())));
    EXPECT_TRUE(json_eq(json("12"), key(plan, "ticks")));
    EXPECT_TRUE(json_eq(json("[0]"), true_indices(key(plan, "grounded"))));
    EXPECT_TRUE(json_eq(json("[0]"), true_indices(key(plan, "jump"))));
    EXPECT_TRUE(json_eq(json(R"([[0, 0, "initial"], [11, 1, "landing"]])"), key(plan, "supportChecks")));
    EXPECT_EQ(4u, walls_starting(plan, "initial:0:").size());
    EXPECT_TRUE(walls_starting(plan, "landing:").empty());
    bool any_f = false;
    for (const Value& w : items(key(plan, "walls"))) any_f = any_f || as_text(key(w, "mode")) == "F";
    EXPECT_FALSE(any_f);
}

TEST(ScheduleTests, RouteConstraintsAreWallsAtTheirTicks) {
    const Route r =
        prepare_route(with_field(route(), "constraints", json(R"([{"t1": 2, "mode": "Z", "cmp": "LE", "rhs": 1}])")));
    const Array walls = walls_named(to_value(schedule(r)), "route");
    ASSERT_EQ(1u, walls.size());
    EXPECT_TRUE(json_eq(json(R"({"mode": "Z", "t1": 2, "cmp": "LE", "rhs": 1, "name": "route"})"), walls[0]));
    EXPECT_THROW(prepare_route(with_field(route(), "constraints", json(R"([{"t1": 13, "mode": "Z", "cmp": "LE", "rhs": 1}])"))),
                 std::invalid_argument);
}

TEST(ScheduleTests, DiagonalPolicyOnlyChangesGuessesNotFacingConstraints) {
    const Route r = prepare_route(with_field(route(), "inputs", json(R"({"force45": true})")));
    const Plan p = schedule(r);
    std::vector<double> expected(12, -45.);
    expected[0] = -90.;  // the jump input keeps the plain facing
    EXPECT_EQ(expected, initial_guess(r, p, nullptr));
    bool facing = false;
    for (const ConstraintRow& w : p.walls) facing = facing || w.mode == ConstraintMode::facing;
    EXPECT_FALSE(facing);
}

TEST(ScheduleTests, CandidatesHaveIndependentArraysAndSourceIsUnchanged) {
    const Value source = route();
    const Value original = test::json(dumps(source, false, false));
    const Route r = prepare_route(source);
    const Value first = to_value(schedule(r)), second = to_value(schedule(r));
    // The edits of `first` go to copies of its arrays.
    Array grounded = items(key(first, "grounded"));
    grounded[0] = boolean(false);
    Array walls = items(key(first, "walls"));
    walls[0] = with_field(walls[0], "rhs", integer_value(999));
    EXPECT_TRUE(is_truthy(items(key(second, "grounded"))[0]));
    EXPECT_FALSE(json_equal(key(items(key(second, "walls"))[0], "rhs"), integer_value(999)));
    EXPECT_TRUE(json_eq(original, source));
}

TEST(ScheduleTests, InitialOverlapAndInconsistentProfilesAreRejected) {
    Value r = route();
    Array position = items(key(key(r, "initial"), "position"));
    position[0] = integer_value(3);
    r = with_field(r, "initial", with_field(key(r, "initial"), "position", array(position)));
    EXPECT_THROW(prepare_route(r), std::invalid_argument);
    r = with_field(route(), "profile", with_field(key(route(), "profile"), "duration", integer_value(11)));
    EXPECT_THROW(prepare_route(r), std::invalid_argument);
    r = with_field(route(), "blocks", json(R"([{"bounds": [0, 1, 0, 1], "top": 1}])"));
    EXPECT_THROW(prepare_route(r), std::invalid_argument);
}

TEST(ScheduleTests, UnsupportedPhysicsIsNotSilentlyIgnored) {
    for (const char* field : {"ladderTicks", "ladderPattern", "contacts", "vertical"}) {
        SCOPED_TRACE(field);
        const Value r = with_field(route(), field, json("[]"));
        try {
            prepare_route(r);
            ADD_FAILURE() << "no std::invalid_argument";
        } catch (const std::invalid_argument& error) {
            EXPECT_NE(std::string(error.what()).find("retiming adapter"), std::string::npos) << error.what();
        }
    }
}

// The deprecated route events (docs/design/ROUTE_EVENT_EVALUATION.md) are refused, both when a route is prepared and
// when a route that skipped preparation is scheduled; empty obsolete lists are dropped, not stored.
TEST(ScheduleTests, DeprecatedRouteEventsAreRefusedNotIgnored) {
    const Route prepared = prepare_route(route());
    auto refused = [](const auto& call) {
        try {
            call();
        } catch (const Unsupported& error) {
            return std::string(error.what()).find("deprecated") != std::string::npos;
        }
        return false;
    };
    for (const char* field : {"passages", "hitEvents", "ladderEvents"}) {
        SCOPED_TRACE(field);
        EXPECT_TRUE(refused([&] { prepare_route(with_field(route(), field, json(R"([{"offset": 0}])"))); }));
    }
    for (const char* field : {"passages", "hitEvents"}) {
        const Value encoded = to_value(prepare_route(with_field(route(), field, json("[]"))));
        EXPECT_EQ(get(fields(encoded), field), nullptr);
    }
    Route with_ladder = prepared;
    with_ladder.ladder_events.emplace_back();
    EXPECT_TRUE(refused([&] { schedule(with_ladder); }));
}

}  // namespace
}  // namespace pkc
