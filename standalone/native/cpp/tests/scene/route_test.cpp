#include "pkc/scene/route.hpp"

#include <cmath>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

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

Array column(const Value& rows, const std::string& name) {
    Array out;
    for (const Value& row : items(rows)) out.push_back(key(row, name));
    return out;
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
        if (py_equal(all[i], integer_value(wanted))) return static_cast<int>(i);
    throw std::invalid_argument("not in list");
}

double rhs(const Value& wall) { return num(key(wall, "rhs")).value; }

// tests/unit/movement/test_contacts.FULL_ROUTE.
Value full_route() { return prepare_route(test::fixture("movement/linkcraft11-j0-j16.json")); }

Value recorded(const Value& r) { return schedule(r, allocation(key(key(r, "source"), "recordedAllocation"))); }

TEST(ContactScheduleTests, FullRouteKeepsAllJumpsRunoffStepAndRunCost) {
    const Value r = full_route();
    EXPECT_EQ(17, count(key(r, "kinds"), "jump"));
    EXPECT_EQ(1, count(key(r, "kinds"), "walk_off"));
    EXPECT_EQ(1, count(key(r, "kinds"), "step"));
    EXPECT_FALSE(py_truthy(key(key(r, "source"), "recordedFacingsUsed")));
    EXPECT_FALSE(py_truthy(key(key(r, "source"), "authoredScalarRulesUsed")));
    EXPECT_TRUE(py_eq(json("[]"), key(r, "constraints")));
    const Value p = recorded(r);
    EXPECT_TRUE(py_eq(json("130"), key(p, "ticks")));
    EXPECT_TRUE(py_eq(key(key(r, "source"), "departures"), array(column(key(p, "events"), "jump"))));
    EXPECT_TRUE(py_eq(key(key(r, "source"), "landings"), array(column(key(p, "events"), "landing"))));
    std::int64_t total = 0;
    for (std::int64_t a : allocation(key(key(r, "source"), "recordedAllocation"))) total += a;
    EXPECT_EQ(12, total + count(key(r, "kinds"), "step"));
    EXPECT_FALSE(py_truthy(items(key(p, "jump")).at(118)));
    EXPECT_TRUE(py_truthy(items(key(p, "grounded")).at(118)));
    EXPECT_TRUE(contains(items(key(p, "supportChecks")), json(R"([119, 17, "landing"])")));
}

TEST(ContactScheduleTests, ReducedJumpMustEnterTargetOnFirstMovement) {
    const Value r = full_route();
    const Value p = recorded(r);
    const int leg = index_of(key(key(r, "source"), "jumpIndices"), 10);
    const Array outside = walls_named(p, "contact_outside:" + std::to_string(leg));
    const Array inside = walls_named(p, "contact_enter:" + std::to_string(leg));
    Array described;
    for (const Value& w : outside) described.push_back(array({key(w, "t1"), key(w, "mode"), key(w, "cmp")}));
    EXPECT_TRUE(py_eq(json(R"([[83, "Z", "GE"]])"), array(described)));
    EXPECT_EQ((std::set<std::int64_t>{84}), t1_set(inside));
    std::set<std::string> modes;
    for (const Value& w : inside) modes.insert(as_text(key(w, "mode")));
    EXPECT_EQ((std::set<std::string>{"X", "Z"}), modes);
    EXPECT_TRUE(contains(items(key(p, "supportChecks")),
                         array({integer_value(84), integer_value(leg + 1), text("contact")})));
}

TEST(ContactScheduleTests, StepLandingIsAfterHorizontalMovementWithNoEarlyLanding) {
    const Value r = full_route();
    const Value p = recorded(r);
    const int leg = index_of(key(key(r, "source"), "jumpIndices"), 13);
    EXPECT_TRUE(contains(items(key(p, "supportChecks")),
                         array({integer_value(113), integer_value(leg + 1), text("landing")})));
    EXPECT_TRUE(py_eq(json("[111, 112]"), t1_list(walls_named(p, "contact_outside:" + std::to_string(leg)))));
    EXPECT_FALSE(contains(items(key(p, "supportChecks")),
                          array({integer_value(112), integer_value(leg + 1), text("landing")})));
}

TEST(ContactScheduleTests, RunSupportIsNotLimitedToTheLandingRectangle) {
    const Value r = full_route();
    const int leg = index_of(key(key(r, "source"), "jumpIndices"), 10);
    const Object& block = fields(items(key(r, "blocks")).at(leg));
    EXPECT_FALSE(supports(block, 732.8, -1088.2));
    EXPECT_TRUE(supports(block, 732.8, -1088.2, "run"));
    const Value p = recorded(r);
    const Value run = walls_named(p, "run:" + std::to_string(leg) + ":Z:hi").at(0);
    const Value landing = walls_named(p, "landing:" + std::to_string(leg) + ":Z:hi").at(0);
    EXPECT_GT(rhs(run), rhs(landing) + .9);
}

}  // namespace
}  // namespace pkc
