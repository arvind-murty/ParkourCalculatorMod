#include "pkc/io/capture.hpp"

#include <cmath>
#include <set>
#include <string>

#include <gtest/gtest.h>

#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

Value read(const std::string& name) { return test::fixture("numerics/" + name); }

Array repeated(std::int64_t n, const Value& item) { return Array(static_cast<std::size_t>(n), item); }

Object problem(std::int64_t ticks = 2) {
    return {{"version", integer_value(1)},
            {"ticks", integer_value(ticks)},
            {"position", json("[0.0, 0.0]")},
            {"velocity", json("[0.1, 0.2]")},
            {"magnitude", array(repeated(ticks, real(0.0)))},
            {"friction", array(repeated(ticks, real(0.5)))},
            {"base", array(repeated(ticks, real(M_PI / 2)))},
            {"yaw", array(repeated(ticks, real(0.0)))},
            {"threshold", real(0.0)},
            {"contacts", json("[]")},
            {"walls", json("[]")},
            {"objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", integer_value(ticks)}})},
            {"seconds", real(2.0)}};
}

TEST(CaptureTests, ClimbSignaturesIncludeEntryAndIdleLadderStates) {
    const Value source = read("real11-ladder-evidence.json.gz");
    const Value original = read("real11-400.json.gz");
    const Value snapshot = array({read("real11-400.json.gz"), read("real11-ladder-evidence.json.gz")});
    const Value result = attach_capture(original, source, std::nullopt);
    EXPECT_TRUE(py_eq(snapshot, array({original, source})));
    std::set<std::int64_t> expected, ladder;
    for (auto [lo, hi] : {std::pair{136, 153}, {189, 194}, {356, 363}, {395, 401}})
        for (std::int64_t t = lo; t < hi; ++t) expected.insert(t);
    const Array& ticks = items(key(result, "ladderTicks"));
    for (std::size_t t = 0; t < ticks.size(); ++t)
        if (py_truthy(ticks[t])) ladder.insert(static_cast<std::int64_t>(t));
    EXPECT_EQ(expected, ladder);
    const Array& climbs = items(key(key(key(result, "source"), "ladderCapture"), "climbStates"));
    EXPECT_FALSE(contains(climbs, integer_value(189)));
    EXPECT_FALSE(contains(climbs, integer_value(361)));
    const Value saved = read("real11-400-ladders.json.gz");
    EXPECT_EQ(fingerprint(saved), fingerprint(result));
}

TEST(CaptureTests, VerticalReferenceReplaysCaptureExactly) {
    for (std::int64_t ticks : {200, 400}) {
        SCOPED_TRACE("ticks=" + std::to_string(ticks));
        const Value request = read("real11-" + std::to_string(ticks) + "-ladders.json.gz");
        const Object& config = fields(key(request, "vertical"));
        const Value evidence = read("real11-ladder-evidence.json.gz");
        const Array& source = items(key(evidence, "debug"));
        const Array& ladder = items(key(request, "ladderTicks"));
        // The native vertical_step takes the config's parsed rows, jumps, sneak and threshold.
        const std::vector<VerticalContactRow> rows = vertical_rows(items(at(config, "contacts")));
        std::vector<std::optional<Num>> jumps;
        for (const Value& j : items(at(config, "jumpVelocity")))
            jumps.push_back(is_null(j) ? std::nullopt : std::optional<Num>(num(j)));
        std::vector<bool> sneak;
        for (const Value& s : items(at(config, "sneak"))) sneak.push_back(std::get<bool>(s.data));
        const Num threshold = num(at(config, "threshold"));
        Num y = num(at(config, "position")), vy = num(at(config, "velocity"));
        bool ground = std::get<bool>(at(config, "onGround").data);
        for (std::int64_t t = 0; t < ticks; ++t) {
            const auto i = static_cast<std::size_t>(t);
            Array errors;
            const StepResult step = vertical_step(rows, jumps, sneak, threshold, t, y, vy,
                                                  std::get<bool>(ladder[i].data), ground, 1e-7, &errors);
            y = step.proposed;
            ground = step.ground;
            vy = vertical_carry(step.carry, std::get<bool>(ladder[i + 1].data),
                                std::get<bool>(key(source[i + 1], "wallCollision").data));
            EXPECT_TRUE(py_eq(json("[]"), array(errors)));
            EXPECT_TRUE(py_eq(items(at(config, "referencePosition"))[i + 1], value(y)));
            EXPECT_TRUE(py_eq(items(at(config, "referenceVelocity"))[i + 1], value(vy)));
            EXPECT_TRUE(py_eq(key(source[i + 1], "onGround"), boolean(ground)));
        }
    }
}

TEST(CaptureTests, MidClimbStartPreservesIncomingVelocityAndPreviousHit) {
    const Value source = read("real11-ladder-evidence.json.gz");
    const Value& state = items(key(source, "debug"))[136];
    Object request = problem(16);
    const Array &pos = items(key(state, "pos")), &vel = items(key(state, "vel"));
    put(request, "position", array({pos[0], pos[2]}));
    put(request, "velocity", array({vel[0], vel[2]}));
    const Value result = attach_capture(object(request), source, 136);
    EXPECT_TRUE(py_truthy(items(key(result, "ladderTicks"))[0]));
    EXPECT_TRUE(py_truthy(key(key(result, "vertical"), "previousHorizontalCollision")));
    EXPECT_TRUE(py_eq(real(kClimbCarry), key(key(result, "vertical"), "velocity")));
}

TEST(CaptureTests, ProfileRangeAndInitialStateMismatchesAreRejected) {
    const Value original = read("real11-200.json.gz");
    const Value source = read("real11-ladder-evidence.json.gz");
    for (const auto& [name, replacement] :
         {std::pair<std::string, Value>{"mcVersion", text("1.12.2")}, {"debug", json("[]")}, {"debug", text("bad")},
          {"angleSolver", kNull}, {"angleSolver", json(R"({"ticks": [null]})")},
          {"angleSolver", json(R"({"ticks": [{"override": {"medium": "LADDER"}}]})")}}) {
        SCOPED_TRACE("key=" + name);
        const Value changed = object(with(fields(source), name, replacement));
        EXPECT_THROW(attach_capture(original, changed, std::nullopt), std::invalid_argument);
    }
    EXPECT_THROW(attach_capture(original, source, 1), std::invalid_argument);
}

TEST(CaptureTests, VerticalReferenceFailureCannotBeAcceptedAsFeasible) {
    Object request = problem(1);
    put(request, "vertical", json(R"({"profile": "minecraft-1.8.9", "position": 0, "velocity": 0,
                                      "onGround": false, "previousHorizontalCollision": false,
                                      "sneak": [false], "jumpVelocity": [null],
                                      "referencePosition": [0, 0.1]})"));
    const Value result = validate(prepare_problem(object(request)), json("[0]"));
    EXPECT_FALSE(py_truthy(key(result, "feasible")));
    EXPECT_TRUE(py_eq(text("Y@1"), key(result, "worstConstraint")));
}

}  // namespace
}  // namespace pkc
