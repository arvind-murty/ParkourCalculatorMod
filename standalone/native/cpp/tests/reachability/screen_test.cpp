#include "pkc/reachability/screen.hpp"

#include <cmath>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

Value with_field(const Value& row, const std::string& name, Value value) { return object(with(fields(row), name, value)); }

// reachable_envelopes(problem) as the Python returns it: with its `model` entry, which the native result leaves out.
Value envelopes(const Value& problem) {
    Object e = fields(reachable_envelopes(problem, kNull, std::nullopt));
    e.emplace_back("model", problem);
    return object(std::move(e));
}

// The envelope screen's proof for a fixed problem, or null.
Value ruled_out(const Value& problem) {
    const Value proof = key(condition_envelopes(envelopes(problem), {}, true, nullptr), "proof");
    return py_truthy(key(proof, "ruledOut")) ? proof : kNull;
}

double d(const Value& v) {
    double out = 0.;
    numeric(v, out);
    return out;
}

// Random property checks draw from std::mt19937 with the Python seed: the sequence differs from Python's random.
struct Rng {
    std::mt19937 engine;
    explicit Rng(unsigned seed) : engine(seed) {}
    std::int64_t randint(std::int64_t a, std::int64_t b) { return std::uniform_int_distribution<std::int64_t>(a, b)(engine); }
    double uniform(double a, double b) { return std::uniform_real_distribution<double>(a, b)(engine); }
    double random() { return uniform(0., 1.); }
    Value uniforms(std::int64_t n, double a, double b) {
        Array out;
        for (std::int64_t i = 0; i < n; ++i) out.push_back(real(uniform(a, b)));
        return array(out);
    }
};

Value wall(const char* axis, std::int64_t t, const char* cmp, double rhs) {
    return object({{"mode", text(axis)}, {"t1", integer_value(t)}, {"cmp", text(cmp)}, {"rhs", real(rhs)}});
}

// The witness's positions as exact walls, 1e-5 either side.
Value pinned(const Value& p, const Value& witness) {
    Array walls = items(key(p, "walls"));
    const Array& positions = items(key(witness, "positions"));
    for (std::size_t t = 0; t < positions.size(); ++t)
        for (int a = 0; a < 2; ++a) {
            const char* axis = a == 0 ? "X" : "Z";
            const double coordinate = d(items(positions[t]).at(a));
            walls.push_back(wall(axis, static_cast<std::int64_t>(t), "GE", coordinate - 1e-5));
            walls.push_back(wall(axis, static_cast<std::int64_t>(t), "LE", coordinate + 1e-5));
        }
    return with_field(p, "walls", array(walls));
}

TEST(ScreenTests, UnreachableWallIsRejected) {
    const Value p = json(R"({"ticks": 1, "position": [0, 0], "velocity": [0, 0], "magnitude": [0.1],
                             "friction": [0.91], "walls": [{"mode": "X", "t1": 1, "cmp": "GE", "rhs": 0.2}]})");
    EXPECT_TRUE(py_eq(json("1"), key(ruled_out(p), "state")));
}

TEST(ScreenTests, PerAxisZeroingAndTurnsDoNotRejectAKnownWitness) {
    Rng rng(163);
    for (int sample = 0; sample < 150; ++sample) {
        const std::int64_t n = rng.randint(2, 25);
        Object request{{"version", integer_value(1)}, {"ticks", integer_value(n)}};
        request.emplace_back("position", rng.uniforms(2, -100, 100));
        request.emplace_back("velocity", rng.uniforms(2, -.2, .2));
        request.emplace_back("magnitude", rng.uniforms(n, .001, .33));
        request.emplace_back("friction", rng.uniforms(n, .5, .95));
        request.emplace_back("base", rng.uniforms(n, -3, 3));
        request.emplace_back("yaw", rng.uniforms(n, -180, 180));
        request.emplace_back("threshold", real(.005));
        request.emplace_back("walls", json("[]"));
        request.emplace_back("objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", integer_value(n)}}));
        Value p = prepare_problem(object(request));
        const Value witness = validate(p, key(p, "yaw"));
        p = pinned(p, witness);
        EXPECT_TRUE(is_null(ruled_out(p))) << sample;
    }
}

TEST(ScreenTests, LadderCapCannotClaimReachingAFurtherContact) {
    Value p = json(R"({"ticks": 1, "position": [0, 0], "velocity": [0.8, 0], "magnitude": [0.03],
                       "friction": [0.91], "walls": [], "ladderTicks": [true, true],
                       "contacts": [{"state": 1, "axis": 0, "plane": 0.2, "direction": 1}]})");
    EXPECT_TRUE(py_eq(json(R"("contact_reach_contradiction")"), key(ruled_out(p), "reason")));
    p = with_field(p, "ladderTicks", json("[false, true]"));
    EXPECT_TRUE(is_null(ruled_out(p)));
}

TEST(ScreenTests, ContactCapScreenKeepsRandomValidWitnesses) {
    Rng rng(75124);
    for (int sample = 0; sample < 300; ++sample) {
        const std::int64_t n = rng.randint(2, 20);
        Object request{{"version", integer_value(1)}, {"ticks", integer_value(n)}};
        request.emplace_back("position", rng.uniforms(2, -10, 10));
        request.emplace_back("velocity", rng.uniforms(2, -.3, .3));
        request.emplace_back("threshold", real(.005));
        request.emplace_back("magnitude", rng.uniforms(n, .005, .33));
        request.emplace_back("friction", rng.uniforms(n, .5, .95));
        request.emplace_back("base", array(Array(n, integer_value(0))));
        request.emplace_back("yaw", rng.uniforms(n, -180, 180));
        Array ladder;
        for (std::int64_t t = 0; t <= n; ++t) ladder.push_back(boolean(rng.randint(0, 1) == 1));
        request.emplace_back("ladderTicks", array(ladder));
        request.emplace_back("walls", json("[]"));
        request.emplace_back("objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", integer_value(n)}}));
        Value p = prepare_problem(object(request));
        for (std::int64_t t = 0; t < n; ++t) {
            const Value candidate = validate(p, key(p, "yaw"));
            Array contacts = items(key(p, "contacts"));
            for (int axis = 0; axis < 2; ++axis) {
                const Array& positions = items(key(candidate, "positions"));
                const double here = d(items(positions.at(t)).at(axis));
                const double delta = d(items(positions.at(t + 1)).at(axis)) - here;
                if (std::abs(delta) > 1e-5 && rng.random() < .3)
                    contacts.push_back(object({{"state", integer_value(t + 1)}, {"axis", integer_value(axis)},
                                               {"plane", real(here + delta / 2)},
                                               {"direction", integer_value(delta > 0 ? 1 : -1)}}));
            }
            p = with_field(p, "contacts", array(contacts));
        }
        const Value witness = validate(p, key(p, "yaw"));
        EXPECT_TRUE(py_truthy(key(witness, "feasible"))) << sample;
        p = pinned(p, witness);
        EXPECT_TRUE(is_null(ruled_out(p))) << sample;
    }
}

Value disk_model(double rhs) {
    return object({{"ticks", integer_value(2)},
                   {"position", json("[0.0, 0.0]")},
                   {"velocity", json("[0.0, 0.0]")},
                   {"magnitude", json("[1.0, 0.0]")},
                   {"friction", json("[1.0, 1.0]")},
                   {"threshold", real(0.)},
                   {"walls", array({wall("X", 1, "GE", .9), wall("X", 2, "LE", rhs)})}});
}

TEST(DiskScreenTests, CoupledRowsTheIntervalsMissAreExcludedByTheRelaxation) {
    const Value e = envelopes(disk_model(1.75));
    const Value empty = json("{}");
    EXPECT_FALSE(py_truthy(key(interaction_reachability(e, empty), "ruledOut")));
    const Value proof = interaction_reachability(e, empty, true);
    EXPECT_TRUE(py_eq(json(R"(["disk_control_relaxation_infeasible", "acceleration_disk"])"),
                      array({key(proof, "reason"), key(proof, "relaxation")})));
    EXPECT_TRUE(contains(items(json(R"(["PrimalInfeasible", "AlmostPrimalInfeasible"])")), key(proof, "status")))
        << dumps(key(proof, "status"), false, false);
    EXPECT_FALSE(py_truthy(key(interaction_reachability(envelopes(disk_model(1.85)), empty, true), "ruledOut")));
}

TEST(DiskScreenTests, ScreenObjectiveIsTheModelObjectiveUnlessConstantZeroElseTheSuppliedOne) {
    const Value supplied = json(R"({"axis": "Z", "sense": "MIN"})");
    Value model = with_field(with_field(disk_model(1.6), "objective", json(R"({"tick": 1, "axis": "X", "sense": "MAX"})")),
                             "objectiveMode", text("constant_zero"));
    const Value none = json("[]");
    EXPECT_TRUE(py_eq(json(R"("Z")"), key(key(disk_spec(model, none, &supplied, false), "objective"), "axis")));
    EXPECT_TRUE(py_eq(json("2"), key(key(disk_spec(model, none, &supplied, false), "objective"), "tick")));
    EXPECT_EQ(nullptr, get(fields(disk_spec(model, none, nullptr, false)), "objective"));
    Object popped = fields(model);
    erase(popped, "objectiveMode");
    model = object(popped);
    EXPECT_TRUE(py_eq(json(R"({"tick": 1, "axis": "X", "sense": "MAX", "customYaw": null, "type": null})"),
                      key(disk_spec(model, none, &supplied, false), "objective")));
}

TEST(DiskScreenTests, ScreensDropRowsTheRelaxationCannotExpress) {
    Value model = disk_model(1.75);
    Array walls = items(key(model, "walls"));
    walls.push_back(json(R"({"mode": "F", "t1": 0, "cmp": "EQ", "rhs": 90.0})"));
    model = with_field(model, "walls", array(walls));
    const Value none = json("[]");
    EXPECT_TRUE(is_null(disk_spec(model, none, nullptr, true)));
    EXPECT_TRUE(py_eq(json(R"("infeasible")"), key(disk_screen(model, none, nullptr, DiskLimits{}), "outcome")));
    EXPECT_TRUE(is_null(disk_screen(with_field(with_field(model, "walls", json("[]")), "contacts", json("[]")), none, nullptr,
                                    DiskLimits{})));
    EXPECT_TRUE(is_null(disk_screen(with_field(model, "threshold", real(.005)), none, nullptr, DiskLimits{})));
}

}  // namespace
}  // namespace pkc
