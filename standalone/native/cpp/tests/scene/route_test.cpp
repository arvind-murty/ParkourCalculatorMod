#include "pkc/scene/route.hpp"

#include <cmath>
#include <set>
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

std::int64_t count(const Value& list, const std::string& wanted) {
    std::int64_t n = 0;
    for (const Value& v : items(list)) n += as_text(v) == wanted;
    return n;
}

std::vector<std::int64_t> allocation(const Value& list) {
    std::vector<std::int64_t> out;
    for (const Value& v : items(list)) out.push_back(as_int(v));
    return out;
}

Value column(const Value& rows, const std::string& name) {
    Array out;
    for (const Value& row : items(rows)) out.push_back(key(row, name));
    return array(out);
}

Array walls_named(const Value& plan, const std::string& name) {
    Array out;
    for (const Value& w : items(key(plan, "walls")))
        if (as_text(key(w, "name")) == name) out.push_back(w);
    return out;
}

std::set<std::int64_t> t1_set(const Array& walls) {
    std::set<std::int64_t> out;
    for (const Value& w : walls) out.insert(as_int(key(w, "t1")));
    return out;
}

Value t1_list(const Array& walls) {
    Array out;
    for (const Value& w : walls) out.push_back(key(w, "t1"));
    return array(out);
}

int index_of(const Value& list, std::int64_t wanted) {
    const Array& all = items(list);
    for (std::size_t i = 0; i < all.size(); ++i)
        if (json_equal(all[i], integer_value(wanted))) return static_cast<int>(i);
    throw std::invalid_argument("not in list");
}

double rhs(const Value& wall) { return num(key(wall, "rhs")).value; }

Route full_route() { return prepare_route(test::fixture("movement/linkcraft11-j0-j16.json")); }

Value full_route_source() { return key(test::fixture("movement/linkcraft11-j0-j16.json"), "source"); }

Value recorded(const Route& r) {
    return to_value(schedule(r, allocation(key(full_route_source(), "recordedAllocation"))));
}

TEST(ContactScheduleTests, ExternalProvenanceDoesNotEnterTheRoute) {
    Object request = fields(test::fixture("movement/linkcraft11-j0-j16.json"));
    const Value original = to_value(prepare_route(object(request)));
    put(request, "source", json(R"({"description": "different capture"})"));
    EXPECT_TRUE(json_eq(original, to_value(prepare_route(object(request)))));
    EXPECT_TRUE(get(request, "source"));
    EXPECT_FALSE(get(fields(original), "source"));
    put(request, "unknownSetting", boolean(true));
    EXPECT_THROW(prepare_route(object(request)), std::invalid_argument);
}

TEST(ContactScheduleTests, FullRouteKeepsAllJumpsRunoffStepAndRunCost) {
    const Route r = full_route();
    EXPECT_EQ(17, count(key(to_value(r), "kinds"), "jump"));
    EXPECT_EQ(1, count(key(to_value(r), "kinds"), "walk_off"));
    EXPECT_EQ(1, count(key(to_value(r), "kinds"), "step"));
    EXPECT_FALSE(is_truthy(key(full_route_source(), "recordedFacingsUsed")));
    EXPECT_FALSE(is_truthy(key(full_route_source(), "authoredScalarRulesUsed")));
    EXPECT_TRUE(r.constraints.empty());
    const Value p = recorded(r);
    EXPECT_TRUE(json_eq(json("130"), key(p, "ticks")));
    EXPECT_TRUE(json_eq(key(full_route_source(), "departures"), column(key(p, "events"), "jump")));
    EXPECT_TRUE(json_eq(key(full_route_source(), "landings"), column(key(p, "events"), "landing")));
    std::int64_t total = 0;
    for (std::int64_t a : allocation(key(full_route_source(), "recordedAllocation"))) total += a;
    EXPECT_EQ(12, total + count(key(to_value(r), "kinds"), "step"));
    EXPECT_FALSE(is_truthy(items(key(p, "jump")).at(118)));
    EXPECT_TRUE(is_truthy(items(key(p, "grounded")).at(118)));
    EXPECT_TRUE(contains(items(key(p, "supportChecks")), json(R"([119, 17, "landing"])")));
}

TEST(ContactScheduleTests, ReducedJumpMustEnterTargetOnFirstMovement) {
    const Route r = full_route();
    const Value p = recorded(r);
    const int leg = index_of(key(full_route_source(), "jumpIndices"), 10);
    const Array outside = walls_named(p, "contact_outside:" + std::to_string(leg));
    const Array inside = walls_named(p, "contact_enter:" + std::to_string(leg));
    Array described;
    for (const Value& w : outside) described.push_back(array({key(w, "t1"), key(w, "mode"), key(w, "cmp")}));
    EXPECT_TRUE(json_eq(json(R"([[83, "Z", "GE"]])"), array(described)));
    EXPECT_EQ((std::set<std::int64_t>{84}), t1_set(inside));
    std::set<std::string> modes;
    for (const Value& w : inside) modes.insert(as_text(key(w, "mode")));
    EXPECT_EQ((std::set<std::string>{"X", "Z"}), modes);
    EXPECT_TRUE(contains(items(key(p, "supportChecks")),
                         array({integer_value(84), integer_value(leg + 1), text("contact")})));
}

TEST(ContactScheduleTests, StepLandingIsAfterHorizontalMovementWithNoEarlyLanding) {
    const Route r = full_route();
    const Value p = recorded(r);
    const int leg = index_of(key(full_route_source(), "jumpIndices"), 13);
    EXPECT_TRUE(contains(items(key(p, "supportChecks")),
                         array({integer_value(113), integer_value(leg + 1), text("landing")})));
    EXPECT_TRUE(json_eq(json("[111, 112]"), t1_list(walls_named(p, "contact_outside:" + std::to_string(leg)))));
    EXPECT_FALSE(contains(items(key(p, "supportChecks")),
                          array({integer_value(112), integer_value(leg + 1), text("landing")})));
}

TEST(ContactScheduleTests, RunSupportIsNotLimitedToTheLandingRectangle) {
    const Route r = full_route();
    const int leg = index_of(key(full_route_source(), "jumpIndices"), 10);
    const RouteBlock& block = r.blocks.at(leg);
    EXPECT_FALSE(supports(block, 732.8, -1088.2));
    EXPECT_TRUE(supports(block, 732.8, -1088.2, SupportKind::run));
    const Value p = recorded(r);
    const Value run = walls_named(p, "run:" + std::to_string(leg) + ":Z:hi").at(0);
    const Value landing = walls_named(p, "landing:" + std::to_string(leg) + ":Z:hi").at(0);
    EXPECT_GT(rhs(run), rhs(landing) + .9);
}

Array walls_starting(const Value& plan, const std::string& prefix) {
    Array out;
    for (const Value& w : items(key(plan, "walls")))
        if (as_text(key(w, "name")).rfind(prefix, 0) == 0) out.push_back(w);
    return out;
}

using test::almost_equal;

Route runoff_route() {
    return prepare_route(json(R"({"version": 1,
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0.2, -0.0784, 0]},
        "blocks": [{"bounds": [0, 1, 0, 1], "top": 1}, {"bounds": [2, 3, 0, 1], "top": 0.5}],
        "airtimes": [4], "kinds": ["walk_off"], "walkOffExits": [{"axis": "X", "direction": 1}],
        "inputs": {"force45": true},
        "constraints": [{"leg": 0, "offset": 1, "mode": "Z", "cmp": "LE", "rhs": 1}]})"));
}

bool any_truthy(const Value& list) {
    for (const Value& v : items(list))
        if (is_truthy(v)) return true;
    return false;
}

TEST(RunOffTests, DepartureIsGroundedWithoutJumpBoostThenAir) {
    const Route r = runoff_route();
    const Value p = to_value(schedule(r, {1}));
    EXPECT_TRUE(json_eq(json("[true, true, false, false, false]"), key(p, "grounded")));
    EXPECT_FALSE(any_truthy(key(p, "jump")));
    EXPECT_TRUE(contains(items(key(p, "exitChecks")), json("[1, 0]")));
    EXPECT_TRUE(contains(items(key(p, "supportChecks")), json(R"([0, 0, "run"])")));
    EXPECT_TRUE(contains(items(key(p, "supportChecks")), json(R"([4, 1, "landing"])")));
    const Value exit_row = walls_starting(p, "walk_off:").at(0);
    EXPECT_TRUE(json_eq(json(R"([1, "X", "GE"])"), array({key(exit_row, "t1"), key(exit_row, "mode"), key(exit_row, "cmp")})));
    EXPECT_GT(rhs(exit_row), 1.3);
}

TEST(RunOffTests, ZeroDelayAfterAJumpChecksSourceSupportAtThePrecedingState) {
    const Route r = prepare_route(json(R"({"version": 1,
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0, -0.0784, 0]},
        "blocks": [{"bounds": [0, 1, 0, 1], "top": 1},
                   {"bounds": [3, 4, 0, 1], "top": 1, "standingBounds": [2.5, 4.5, 0, 1]},
                   {"bounds": [5, 6, 0, 1], "top": 0.5}],
        "airtimes": [12, 4], "kinds": ["jump", "walk_off"]})"));
    const Value p = to_value(schedule(r, {0, 0}));
    EXPECT_TRUE(contains(items(key(p, "supportChecks")), json(R"([11, 1, "run"])")));
    EXPECT_TRUE(contains(items(key(p, "exitChecks")), json("[12, 1]")));
    EXPECT_FALSE(contains(items(key(p, "supportChecks")), json(R"([12, 1, "run"])")));
    EXPECT_TRUE(json_eq(json("[12]"), t1_list(walls_starting(p, "walk_off:"))));
    EXPECT_EQ((std::set<std::int64_t>{11}), t1_set(walls_starting(p, "run:1:")));
}

TEST(RunOffTests, AddedRunsRetimePrecedingSupportAndCurrentExitTogether) {
    const Route r = runoff_route();
    for (std::int64_t delay : {1, 3}) {
        const Value p = to_value(schedule(r, {delay}));
        EXPECT_TRUE(contains(items(key(p, "supportChecks")),
                             array({integer_value(delay - 1), integer_value(0), text("run")})));
        EXPECT_TRUE(contains(items(key(p, "exitChecks")), array({integer_value(delay), integer_value(0)})));
        EXPECT_TRUE(json_eq(array({integer_value(delay)}), t1_list(walls_starting(p, "walk_off:"))));
    }
}

TEST(RunOffTests, AuthoredRegionsAreNotExpandedTwice) {
    Route r = runoff_route();
    r.blocks[1].bounds.reset();
    r.blocks[1].center_bounds = Region{whole(2), flt(2.4), flt(-0.3), flt(1.3)};
    r.blocks[1].top = flt(0.5);
    const Value p = to_value(schedule(r, {0}));
    const Value row = walls_named(p, "landing:1:X:lo").at(0);
    EXPECT_TRUE(almost_equal(rhs(row), 2.0001));
}

TEST(RunOffTests, DiagonalPolicyOnlyChangesGuessesNotFacingConstraints) {
    const Route r = runoff_route();
    const Value p = to_value(schedule(r, {1}));
    std::vector<double> guess;
    for (const Num& yaw : initial_guess(r, plan_from_value(p), nullptr)) guess.push_back(yaw.value);
    EXPECT_EQ(std::vector<double>(5, -45.), guess);
    bool facing = false;
    for (const Value& w : items(key(p, "walls"))) facing = facing || as_text(key(w, "mode")) == "F";
    EXPECT_FALSE(facing);
    EXPECT_TRUE(json_eq(json("2"), key(walls_named(p, "route:0").at(0), "t1")));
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

bool has_check(const Value& plan, const char* literal) { return contains(items(key(plan, "supportChecks")), json(literal)); }

TEST(ScheduleTests, ImmediateContinuationAndLandingCollisionPhase) {
    const Route r = prepare_route(route());
    const Value plan = to_value(schedule(r, {0, 0}));
    EXPECT_TRUE(json_eq(json("[0, 12]"), column(key(plan, "events"), "jump")));
    EXPECT_TRUE(json_eq(json("[12, 24]"), column(key(plan, "events"), "landing")));
    EXPECT_TRUE(has_check(plan, R"([11, 1, "landing"])"));
    EXPECT_FALSE(has_check(plan, R"([12, 1, "run"])"));
    EXPECT_TRUE(json_eq(json("[0, 12]"), true_indices(key(plan, "grounded"))));
    bool any_f = false;
    for (const Value& w : items(key(plan, "walls"))) any_f = any_f || as_text(key(w, "mode")) == "F";
    EXPECT_FALSE(any_f);
}

TEST(ScheduleTests, RunTicksShiftAllLaterEventsAndRequireGroundSupport) {
    const Route r = prepare_route(route());
    const Value plan = to_value(schedule(r, {1, 2}));
    EXPECT_TRUE(json_eq(json("[1, 15]"), column(key(plan, "events"), "jump")));
    EXPECT_TRUE(json_eq(json("[13, 27]"), column(key(plan, "events"), "landing")));
    EXPECT_TRUE(has_check(plan, R"([13, 1, "run"])"));
    EXPECT_TRUE(has_check(plan, R"([14, 1, "run"])"));
    const Value probe = to_value(schedule(r, {1, 2}, ScheduleStage::run));
    EXPECT_TRUE(json_eq(json("15"), key(probe, "ticks")));
    EXPECT_TRUE(json_eq(json("[1]"), true_indices(key(probe, "jump"))));
}

TEST(ScheduleTests, CandidatesHaveIndependentArraysAndSourceIsUnchanged) {
    const Value source = route();
    const Value original = test::json(dumps(source, false, false));
    const Route r = prepare_route(source);
    const Value first = to_value(schedule(r, {0})), second = to_value(schedule(r, {1}));
    // The edits of `first` go to copies of its arrays.
    Array grounded = items(key(first, "grounded"));
    grounded[0] = boolean(false);
    Array walls = items(key(first, "walls"));
    walls[0] = with_field(walls[0], "rhs", integer_value(999));
    EXPECT_TRUE(is_truthy(items(key(second, "grounded"))[0]));
    EXPECT_FALSE(json_equal(key(items(key(second, "walls"))[0], "rhs"), integer_value(999)));
    EXPECT_TRUE(json_eq(original, source));
}

TEST(ScheduleTests, InitialOverlapAndInvalidAirtimesAreRejected) {
    Value r = route();
    Array position = items(key(key(r, "initial"), "position"));
    position[0] = integer_value(3);
    r = with_field(r, "initial", with_field(key(r, "initial"), "position", array(position)));
    EXPECT_THROW(prepare_route(r), std::invalid_argument);
    r = with_field(route(), "airtimes", json("[12]"));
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

// Unsupported requests stay explicit even when their obsolete saved fields are no longer stored.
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
        EXPECT_TRUE(refused([&] { prepare_route(with_field(route(), field, json(R"([{"leg": 0}])"))); }));
    }
    for (const char* field : {"passages", "hitEvents"}) {
        const Value encoded = to_value(prepare_route(with_field(route(), field, json("[]"))));
        EXPECT_EQ(get(fields(encoded), field), nullptr);
    }
    Route with_ladder = prepared;
    with_ladder.ladder_events.emplace_back();
    EXPECT_TRUE(refused([&] { schedule(with_ladder, {0, 0}); }));
}

}  // namespace
}  // namespace pkc
