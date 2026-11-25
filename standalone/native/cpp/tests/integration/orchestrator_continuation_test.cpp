// tests/integration/test_orchestrator_continuation's ported tests. They test envelopes.cpp and constraints/variants.cpp,
// whose test files (envelopes_test.cpp, constraints/variants_test.cpp) this port may not edit.
#include <cstddef>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/constraints/variants.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"
#include "schema.hpp"
#include "support/py_random.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

// reachability/intervals.reachable_envelopes(problem, y): the native result plus the `model` it aliases.
Value envelopes(const Value& model, const Value& y = kNull) {
    Object e = fields(reachable_envelopes(model, y, std::nullopt));
    e.emplace_back("model", model);
    return object(std::move(e));
}

bool ruled_out(const Value& result) { return py_truthy(key(result, "ruledOut")); }

Value reals(const std::vector<double>& values) {
    Array out;
    for (double v : values) out.push_back(real(v));
    return array(out);
}

Value wall(const std::string& mode, std::int64_t t1, const std::string& cmp, double rhs) {
    return object({{"mode", text(mode)}, {"t1", integer_value(t1)}, {"cmp", text(cmp)}, {"rhs", real(rhs)}});
}

double number(const Value& v) { return num(v).value; }

TEST(InteractionReachabilityTests, DiagonalDistanceBoundRejectsBoxRelaxationFalsePositive) {
    const Value envelope = envelopes(object({{"ticks", integer_value(1)}, {"position", json("[0.0, 0.0]")},
                                             {"velocity", json("[0.0, 0.0]")}, {"magnitude", json("[1.0]")},
                                             {"friction", json("[0.9]")},
                                             {"walls", array({wall("X", 1, "GE", .9), wall("Z", 1, "GE", .9)})}}));
    const Value contradiction = key(envelope, "contradiction");
    EXPECT_TRUE(py_eq(json(R"("norm_reach_contradiction")"), key(contradiction, "reason")));
}

TEST(InteractionReachabilityTests, AllAccelerationDirectionsAndSweptPhasesRemainInTheEnvelope) {
    test::PyRandom rng(17923);
    for (int iteration = 0; iteration < 40; ++iteration) {
        const std::int64_t n = 12;
        std::vector<double> position, velocity, magnitude, friction, yaw;
        for (int i = 0; i < 2; ++i) position.push_back(rng.uniform(-3, 3));
        for (int i = 0; i < 2; ++i) velocity.push_back(rng.uniform(-.5, .5));
        for (std::int64_t i = 0; i < n; ++i) magnitude.push_back(rng.uniform(.01, .35));
        for (std::int64_t i = 0; i < n; ++i) friction.push_back(rng.uniform(.5, .95));
        for (std::int64_t i = 0; i < n; ++i) yaw.push_back(rng.uniform(-180, 180));
        Object model = fields(prepare_problem(object(
            {{"version", integer_value(1)}, {"ticks", integer_value(n)}, {"position", reals(position)},
             {"velocity", reals(velocity)}, {"magnitude", reals(magnitude)}, {"friction", reals(friction)},
             {"base", reals(std::vector<double>(n, 0.))}, {"yaw", reals(yaw)}, {"threshold", real(0.)},
             {"walls", array({})},
             {"objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", integer_value(n)}})}})));
        const Value candidate = validate(object(model), at(model, "yaw"));
        const Value positions = key(candidate, "positions");
        Array walls = items(at(model, "walls"));
        for (std::int64_t t : {4, 8, 12}) {
            const Array& point = items(items(positions).at(static_cast<std::size_t>(t)));
            for (std::size_t a = 0; a < 2; ++a) {
                const std::string axis = a == 0 ? "X" : "Z";
                const double coordinate = number(point.at(a));
                walls.push_back(wall(axis, t, "GE", coordinate - .01));
                walls.push_back(wall(axis, t, "LE", coordinate + .01));
            }
        }
        put(model, "walls", array(walls));
        const Value envelope = envelopes(object(model), reals(std::vector<double>(n + 1, 2.)));
        EXPECT_TRUE(is_null(key(envelope, "contradiction")));
        EXPECT_FALSE(ruled_out(interaction_reachability(envelope, object({}), true)));
        const Array& states = items(positions);
        const Value phases = key(envelope, "phases");
        for (std::size_t t = 0; t + 1 < states.size(); ++t) {
            const Array &a = items(states[t]), &b = items(states[t + 1]);
            const Value corner = array({b.at(0), a.at(1)});
            const std::vector<std::pair<std::string, std::vector<Value>>> sweeps{
                {"Y", {states[t]}}, {"X", {states[t], corner}}, {"Z", {corner, states[t + 1]}}};
            for (const auto& [phase, points] : sweeps) {
                const Value phase_box = key(items(phases).at(t), phase);
                for (const Value& p : points)
                    for (std::size_t k = 0; k < 2; ++k) {
                        const Value range = key(phase_box, k == 0 ? "X" : "Z");
                        const double lo = number(items(range).at(0)), hi = number(items(range).at(1));
                        const double v = number(items(p).at(k));
                        EXPECT_LE(lo - 1e-7, v);
                        EXPECT_GE(hi + 1e-7, v);
                    }
            }
        }
    }
}

TEST(InteractionReachabilityTests, RequiredAndUnwantedInteractionsUseTheSameQuery) {
    const Value envelope = envelopes(object({{"ticks", integer_value(1)}, {"position", json("[0.0, 0.0]")},
                                             {"velocity", json("[0.0, 0.0]")}, {"magnitude", json("[0.1]")},
                                             {"friction", json("[0.9]")}, {"walls", array({})}}),
                                     json("[1.0, 1.0]"));
    EXPECT_TRUE(ruled_out(interaction_reachability(envelope, array({wall("X", 1, "GE", 3.)}))));
    const Value distant = json(R"({"regions": [{"tick": 0, "phase": "X", "bounds": [3.0, 0.0, -1.0, 4.0, 2.0, 1.0],
                                                "interior": true}]})");
    EXPECT_TRUE(ruled_out(interaction_reachability(envelope, distant)));
    const Value nearby = json(R"({"regions": [{"tick": 0, "phase": "X", "bounds": [-0.2, 0.0, -0.2, 0.2, 2.0, 0.2],
                                               "interior": true}]})");
    EXPECT_FALSE(ruled_out(interaction_reachability(envelope, nearby)));
    EXPECT_FALSE(ruled_out(interaction_reachability(envelope, object({{"alternatives", array({distant, nearby})}}))));
}

TEST(InteractionReachabilityTests, DiskRelaxationRulesOutVelocityPositionCoupling) {
    Object model{{"ticks", integer_value(2)}, {"position", json("[0.0, 0.0]")}, {"velocity", json("[0.0, 0.0]")},
                 {"magnitude", json("[1.0, 0.0]")}, {"friction", json("[1.0, 1.0]")}, {"threshold", real(0.)},
                 {"walls", array({wall("X", 1, "GE", .9), wall("X", 2, "LE", 1.5)})}};
    const Value envelope = envelopes(object(model));
    EXPECT_FALSE(ruled_out(interaction_reachability(envelope, object({}))));
    EXPECT_TRUE(py_eq(json(R"("disk_control_relaxation_infeasible")"),
                      key(interaction_reachability(envelope, object({}), true), "reason")));
    put(model, "walls", array({wall("X", 1, "GE", .9), wall("X", 2, "LE", 2.1)}));
    EXPECT_FALSE(ruled_out(interaction_reachability(envelopes(object(model)), object({}), true)));
}

TEST(InteractionReachabilityTests, SelectedClipsDoNotExcludeTheirFeasibleControls) {
    test::PyRandom rng(37091);
    for (std::int64_t axis : {0, 1}) {
        for (int iteration = 0; iteration < 15; ++iteration) {
            std::vector<double> yaw;
            for (int i = 0; i < 8; ++i) yaw.push_back(rng.uniform(-180, 180));
            Object model = fields(prepare_problem(object(
                {{"version", integer_value(1)}, {"ticks", integer_value(8)}, {"position", json("[0.0, 0.0]")},
                 {"velocity", json("[0.2, -0.1]")}, {"magnitude", reals(std::vector<double>(8, .2))},
                 {"friction", reals(std::vector<double>(8, .91))}, {"base", reals(std::vector<double>(8, 0.))},
                 {"yaw", reals(yaw)}, {"threshold", real(0.)}, {"walls", array({})},
                 {"objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", integer_value(8)}})}})));
            const Value yaws = at(model, "yaw");
            const Value free = validate(object(model), yaws);
            const Value free_positions = key(free, "positions");
            const double a = number(items(items(free_positions).at(3)).at(static_cast<std::size_t>(axis)));
            const double b = number(items(items(free_positions).at(4)).at(static_cast<std::size_t>(axis)));
            put(model, "contacts", array({object({{"state", integer_value(4)}, {"axis", integer_value(axis)},
                                                  {"plane", real((a + b) / 2)},
                                                  {"direction", integer_value(b > a ? 1 : -1)}})}));
            const Value clipped = validate(object(model), yaws);
            EXPECT_TRUE(py_truthy(key(clipped, "feasible")));
            Array walls = items(at(model, "walls"));
            const Value clipped_positions = key(clipped, "positions");
            for (std::size_t t : {4u, 8u}) {
                const Array& point = items(items(clipped_positions).at(t));
                for (std::size_t k = 0; k < 2; ++k) {
                    const std::string name = k == 0 ? "X" : "Z";
                    const double v = number(point.at(k));
                    walls.push_back(wall(name, static_cast<std::int64_t>(t), "LE", v + 1e-5));
                    walls.push_back(wall(name, static_cast<std::int64_t>(t), "GE", v - 1e-5));
                }
            }
            put(model, "walls", array(walls));
            EXPECT_FALSE(ruled_out(interaction_reachability(envelopes(object(model)), object({}), true)));
        }
    }
}

std::vector<Value> take(ConstraintVariants& source, std::size_t n) {  // list(itertools.islice(source, n))
    std::vector<Value> out;
    while (out.size() < n)
        if (std::optional<Value> next = source.next()) out.push_back(*next);
        else break;
    return out;
}

TEST(PersistentGenerationTests, ConstraintGenerationCursorSurvivesANewFacingGuess) {
    // ConstraintVariants' plan argument only rides in its arguments; the native constructor takes none.
    VariantInputs inputs;
    inputs.route = json(R"({"passageCaps": {"horizontal": 2, "vertical": 2, "total": 3}})");
    inputs.profile = json(R"({"duration": 4, "position": [1.0, 1.0, 1.0, 1.0, 1.0]})");
    inputs.geometry = json(R"({"solids": [[0.0, 0.0, -0.2, 1.0, 5.0, 0.2]]})");
    inputs.envelopes = envelopes(json(R"({"ticks": 4, "position": [-2.0, 0.0], "velocity": [1.0, 0.0],
                                          "magnitude": [0.3, 0.3, 0.3, 0.3], "friction": [0.9, 0.9, 0.9, 0.9],
                                          "walls": []})"),
                                 json("[1.0, 1.0, 1.0, 1.0, 1.0]"));
    inputs.scope = json(R"({"through": 4, "solidIndices": [0]})");
    ConstraintVariants source(inputs, std::nullopt, kNull);
    const std::optional<Value> first = source.next();
    ASSERT_TRUE(first.has_value());  // next(source) raises StopIteration in Python
    const Value saved = loads(dumps(source.state(), false, false));
    const std::vector<Value> expected = take(source, 6);
    VariantInputs restored_inputs = inputs;
    restored_inputs.reference = array(Array(5, json("[99.0, 99.0]")));
    ConstraintVariants restored(restored_inputs, std::nullopt, saved);
    const std::vector<Value> actual = take(restored, 6);
    EXPECT_TRUE(py_eq(array(Array(expected.begin(), expected.end())), array(Array(actual.begin(), actual.end()))));
    EXPECT_FALSE(actual.empty());
    ASSERT_FALSE(actual.empty());
    EXPECT_FALSE(py_eq(array({key(*first, "rows"), key(*first, "selectedPassages")}),
                       array({key(actual[0], "rows"), key(actual[0], "selectedPassages")})));
}

}  // namespace
}  // namespace pkc
