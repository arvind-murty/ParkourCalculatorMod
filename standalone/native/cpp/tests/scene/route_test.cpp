#include "pkc/scene/route.hpp"

#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

// tests/support/ordered_route.route.
Value route(int jumps = 2) {
    Array blocks, airtimes, run_bounds;
    for (int i = 0; i < jumps + 1; ++i)
        blocks.push_back(object({{"bounds", array({integer_value(3 * i), integer_value(3 * i + 1), integer_value(0),
                                                   integer_value(1)})},
                                 {"top", integer_value(1)}}));
    for (int i = 0; i < jumps; ++i) {
        airtimes.push_back(integer_value(12));
        run_bounds.push_back(json("[0, 2]"));
    }
    return object({{"version", integer_value(1)},
                   {"initial", json(R"({"position": [0.5, 1, 0.5], "velocity": [0, 0, 0], "yaw": -90})")},
                   {"blocks", array(blocks)},
                   {"airtimes", array(airtimes)},
                   {"runBounds", array(run_bounds)},
                   {"maxTotalRunTicks", integer_value(4)}});
}

Value with_field(const Value& row, const std::string& name, Value value) { return object(with(fields(row), name, value)); }

Value column(const Value& rows, const std::string& name) {
    Array out;
    for (const Value& row : items(rows)) out.push_back(key(row, name));
    return array(out);
}

Value true_indices(const Value& flags) {
    Array out;
    const Array& all = items(flags);
    for (std::size_t i = 0; i < all.size(); ++i)
        if (py_truthy(all[i])) out.push_back(integer_value(static_cast<std::int64_t>(i)));
    return array(out);
}

bool has_check(const Value& plan, const char* literal) { return contains(items(key(plan, "supportChecks")), json(literal)); }

TEST(ScheduleTests, ImmediateContinuationAndLandingCollisionPhase) {
    const Value r = prepare_route(route());
    const Value plan = schedule(r, {0, 0});
    EXPECT_TRUE(py_eq(json("[0, 12]"), column(key(plan, "events"), "jump")));
    EXPECT_TRUE(py_eq(json("[12, 24]"), column(key(plan, "events"), "landing")));
    EXPECT_TRUE(has_check(plan, R"([11, 1, "landing"])"));
    EXPECT_FALSE(has_check(plan, R"([12, 1, "run"])"));
    EXPECT_TRUE(py_eq(json("[0, 12]"), true_indices(key(plan, "grounded"))));
    bool any_f = false;
    for (const Value& w : items(key(plan, "walls"))) any_f = any_f || as_text(key(w, "mode")) == "F";
    EXPECT_FALSE(any_f);
}

TEST(ScheduleTests, RunTicksShiftAllLaterEventsAndRequireGroundSupport) {
    const Value r = prepare_route(route());
    const Value plan = schedule(r, {1, 2});
    EXPECT_TRUE(py_eq(json("[1, 15]"), column(key(plan, "events"), "jump")));
    EXPECT_TRUE(py_eq(json("[13, 27]"), column(key(plan, "events"), "landing")));
    EXPECT_TRUE(has_check(plan, R"([13, 1, "run"])"));
    EXPECT_TRUE(has_check(plan, R"([14, 1, "run"])"));
    const Value probe = schedule(r, {1, 2}, "run");
    EXPECT_TRUE(py_eq(json("15"), key(probe, "ticks")));
    EXPECT_TRUE(py_eq(json("[1]"), true_indices(key(probe, "jump"))));
}

TEST(ScheduleTests, CandidatesHaveIndependentArraysAndSourceIsUnchanged) {
    const Value source = route();
    const Value original = test::json(dumps(source, false, false));
    const Value r = prepare_route(source);
    const Value first = schedule(r, {0}), second = schedule(r, {1});
    // Values are immutable in C++, so the Python's in-place edits of `first` become edited copies.
    Array grounded = items(key(first, "grounded"));
    grounded[0] = boolean(false);
    Array walls = items(key(first, "walls"));
    walls[0] = with_field(walls[0], "rhs", integer_value(999));
    const Value edited = with_field(with_field(first, "grounded", array(grounded)), "walls", array(walls));
    EXPECT_FALSE(py_truthy(items(key(edited, "grounded"))[0]));
    EXPECT_TRUE(py_truthy(items(key(second, "grounded"))[0]));
    EXPECT_FALSE(py_equal(key(items(key(second, "walls"))[0], "rhs"), integer_value(999)));
    EXPECT_TRUE(py_eq(original, source));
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

}  // namespace
}  // namespace pkc
