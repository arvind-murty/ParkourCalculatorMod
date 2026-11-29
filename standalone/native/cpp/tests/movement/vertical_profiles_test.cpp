#include "pkc/movement/vertical_profiles.hpp"

#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/py_random.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

using test::number;
using test::flags;
Value repeated(std::size_t n, bool flag) { return array(Array(n, boolean(flag))); }

// trace_ladder_schedule(initial, ladder, sneak, hit, occupied_y_bounds=...) with the other keyword defaults.
Value trace(const Value& initial, const Value& ladder, const Value& sneak, const Value& hit,
            const Value& occupied_y_bounds = kNull) {
    return trace_ladder_schedule(initial, ladder, sneak, hit, kNull, kNull, integer_value(0), kNull, occupied_y_bounds,
                                 true, real(.005));
}

Value prefix(const Value& list, std::size_t n) {
    const Array& all = items(list);
    return array(Array(all.begin(), all.begin() + static_cast<std::ptrdiff_t>(std::min(n, all.size()))));
}

// ---- LadderGenerationSpeedTests (tests/unit/movement/test_ladder_generation_speed.py). Dropped: the first two
// tests' call counts of the Python vertical_move inside the Python trace (their values are checked here), and
// test_generator_emits_identical_candidates_with_full_or_short_circuit_validation, whose inputs never reach the
// occupied-height short-circuit.

const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY

TEST(LadderGenerationSpeedTests, OpenTraceSkipsTheExtraFloorPrediction) {
    const Value result = trace(object({{"position", integer_value(2)}, {"velocity", real(kRestCarry)}}),
                               repeated(11, false), repeated(10, false), repeated(10, false));
    EXPECT_TRUE(py_eq(integer_value(10), key(result, "ticks")));
}

TEST(LadderGenerationSpeedTests, LandingKeepsExactDownwardClipPrediction) {
    const Value result = trace_ladder_schedule(json(R"({"position": 0.15, "velocity": -0.15})"), repeated(4, false),
                                               repeated(3, false), repeated(3, false), kNull, integer_value(0),
                                               integer_value(0), kNull, kNull, true, real(.005));
    EXPECT_TRUE(py_eq(integer_value(2), key(result, "ticks")));
    EXPECT_TRUE(py_eq(json("[false, false, true]"), key(result, "onGround")));
}

TEST(LadderGenerationSpeedTests, InvalidOccupiedHeightStopsAtTheFirstFailure) {
    const Value result = trace(object({{"position", integer_value(1)}, {"velocity", real(kClimbCarry)}}),
                               repeated(101, true), repeated(100, false), repeated(100, true), json("[0, 2]"));
    EXPECT_TRUE(py_eq(text("invalid"), key(result, "status")));
    EXPECT_LT(as_int(key(result, "ticks")), 10);
    const Array& failures = items(key(result, "failures"));
    ASSERT_FALSE(failures.empty());  // failures[-1]
    EXPECT_TRUE(py_eq(object({{"state", key(result, "ticks")}, {"reason", text("occupied_y_outside_region")}}),
                      failures.back()));
    const Array& position = items(key(result, "position"));
    ASSERT_FALSE(position.empty());  // position[-1]
    EXPECT_GE(number(position.back()), 2);
    bool below = true;
    for (std::size_t t = 0; t + 1 < position.size(); ++t) below = below && number(position[t]) < 2;
    EXPECT_TRUE(below);
}

TEST(LadderGenerationSpeedTests, InvalidInitialOccupancyPreservesTheIncomingCarry) {
    const Value result = trace(json(R"({"position": 2, "velocity": 0.1, "previousHorizontalCollision": true})"),
                               json("[true, true]"), json("[false]"), json("[false]"), json("[0, 2]"));
    EXPECT_TRUE(py_eq(integer_value(0), key(result, "ticks")));
    EXPECT_TRUE(py_eq(real(.1), key(key(result, "resume"), "velocity")));
    EXPECT_TRUE(py_truthy(key(key(result, "resume"), "previousHorizontalCollision")));
}

TEST(LadderGenerationSpeedTests, RealTopAndBottomExitsAreNotRejected) {
    const std::vector<std::pair<Value, Value>> cases{
        {object({{"position", real(.95)}, {"velocity", real(kClimbCarry)}}), json("[0, 1]")},
        {json(R"({"position": 0.05, "velocity": -0.8})"), json("[0, 1]")}};
    for (const auto& [initial, bounds] : cases) {
        const Value result = trace(initial, json("[true, false]"), json("[false]"), json("[false]"), bounds);
        EXPECT_TRUE(py_eq(text("simulated"), key(result, "status")));
        EXPECT_TRUE(py_eq(integer_value(1), key(result, "ticks")));
    }
}

TEST(LadderGenerationSpeedTests, RandomValidTracesAreIdenticalAndInvalidTracesStopAtFirstBadState) {
    test::PyRandom rng(7412);
    for (int round = 0; round < 250; ++round) {
        SCOPED_TRACE(round);
        const std::int64_t n = rng.randrange(1, 35);
        std::vector<bool> ladder, sneak, hit;
        for (std::int64_t i = 0; i < n + 1; ++i) ladder.push_back(rng.randbelow(2) != 0);
        for (std::int64_t i = 0; i < n; ++i) sneak.push_back(rng.randbelow(2) != 0);
        for (std::int64_t i = 0; i < n; ++i) hit.push_back(rng.randbelow(2) != 0);
        const double position = rng.uniform(-1, 3);
        const double velocity = rng.uniform(-.8, .42);
        const Value initial = object({{"position", real(position)}, {"velocity", real(velocity)}});
        const Value full = trace(initial, array(flags(ladder)), array(flags(sneak)), array(flags(hit)));
        const Value fast = trace(initial, array(flags(ladder)), array(flags(sneak)), array(flags(hit)), json("[0, 2]"));
        std::optional<std::size_t> bad;
        const Array& ys = items(key(full, "position"));
        for (std::size_t t = 0; t < ys.size() && !bad; ++t) {
            const double y = number(ys[t]);
            if (ladder.at(t) && !(0 <= y && y < 2)) bad = t;
        }
        if (!bad) {
            EXPECT_TRUE(py_eq(full, fast));
        } else {
            EXPECT_TRUE(py_eq(text("invalid"), key(fast, "status")));
            EXPECT_TRUE(py_eq(integer_value(static_cast<std::int64_t>(*bad)), key(fast, "ticks")));
            EXPECT_TRUE(py_eq(prefix(key(full, "position"), *bad + 1), key(fast, "position")));
            EXPECT_TRUE(py_eq(prefix(key(full, "velocity"), *bad + 1), key(fast, "velocity")));
        }
    }
}

}  // namespace
}  // namespace pkc
