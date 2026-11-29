#include "pkc/reachability/screen.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"
#include "envelopes_internal.hpp"
#include "py_math.hpp"
#include "schema.hpp"
#include "support/py_random.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

using test::with_field;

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

// random.Random(seed) with the uniforms helper the Python tests build their lists with.
struct Rng {
    test::PyRandom engine;
    explicit Rng(unsigned seed) : engine(seed) {}
    std::int64_t randint(std::int64_t a, std::int64_t b) { return engine.randint(a, b); }
    double uniform(double a, double b) { return engine.uniform(a, b); }
    double random() { return engine.random(); }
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

// The first pair (j, i) whose box gap exceeds the travel between them, as the Python tests scan for it: j over
// [j_from, j_to], i over [i_from, j). Null when none does.
Value first_travel_contradiction(const Value& envelope, std::int64_t j_from, std::int64_t j_to, std::int64_t i_from) {
    const Array &states = items(key(envelope, "states")), &radii = items(key(envelope, "radii"));
    for (std::int64_t j = j_from; j <= j_to; ++j)
        for (std::int64_t i = i_from; i < j; ++i) {
            double gaps[2];
            for (int a = 0; a < 2; ++a) {
                const char* axis = a == 0 ? "X" : "Z";
                const Array &sj = items(key(states.at(j), axis)), &si = items(key(states.at(i), axis));
                gaps[a] = std::max({0., d(sj[0]) - d(si[1]), d(si[0]) - d(sj[1])});
            }
            const double gap = python_hypot(gaps[0], gaps[1]);  // math.hypot
            const double travel = d(radii.at(j)) - d(radii.at(i));
            if (gap > travel + 1e-7)
                return object({{"state", integer_value(j)}, {"previousState", integer_value(i)},
                               {"reason", text("norm_reach_contradiction")}, {"gap", real(gap)},
                               {"travelUpperBound", real(travel)}});
        }
    return kNull;
}

// One random travel problem as both Python tests draw it: n, magnitudes, frictions, then `wall_count(rng)` wall
// groups at a fraction of the reach.
Value random_travel_problem(Rng& rng, std::int64_t min_walls, std::int64_t max_walls) {
    const std::int64_t n = rng.randint(2, 40);
    const Value magnitude = rng.uniforms(n, .05, .7), friction = rng.uniforms(n, .5, .95);
    const std::vector<double> reach = travel_radii(0., items(magnitude), items(friction), 0.);
    Array walls;
    const std::int64_t groups = rng.randint(min_walls, max_walls);
    for (std::int64_t g = 0; g < groups; ++g) {
        const std::int64_t t = rng.randint(1, n);
        const double a = rng.uniform(.5, .95) * reach.at(t);
        const std::int64_t keep = rng.randint(1, 2);
        walls.push_back(wall("X", t, "GE", a));
        if (keep == 2) walls.push_back(wall("Z", t, "GE", a));
    }
    return object({{"ticks", integer_value(n)}, {"position", json("[0.0, 0.0]")}, {"velocity", json("[0.0, 0.0]")},
                   {"magnitude", magnitude}, {"friction", friction}, {"walls", array(walls)}, {"threshold", real(0.)}});
}

bool norm_or_none(const Value& contradiction) {
    return is_null(contradiction) || as_text(key(contradiction, "reason")) == "norm_reach_contradiction";
}

TEST(ScreenTests, TravelPairsAfterTheLastConstrainedStateNeverFire) {
    Rng rng(1118);
    int fired = 0;
    for (int sample = 0; sample < 400; ++sample) {
        const Value p = random_travel_problem(rng, 0, 3);
        const Value envelope = envelopes(p);
        if (!norm_or_none(key(envelope, "contradiction"))) continue;
        const std::int64_t count = static_cast<std::int64_t>(items(key(envelope, "states")).size());
        const Value expected = first_travel_contradiction(envelope, 1, count - 1, 0);
        EXPECT_TRUE(py_eq(expected, key(envelope, "contradiction"))) << dumps(p, false, false);
        fired += !is_null(expected);
    }
    EXPECT_GT(fired, 20);
}

Value without_contradiction(const Value& envelope) {
    Object out = fields(envelope);
    erase(out, "contradiction");
    return object(std::move(out));
}

TEST(ScreenTests, AppendedProgramsPairNewStatesWithNewAndRecentParentStates) {
    Rng rng(1121);
    int fired = 0, skipped = 0;
    for (int sample = 0; sample < 400; ++sample) {
        const Value p = random_travel_problem(rng, 1, 4);
        const std::int64_t n = std::get<std::int64_t>(key(p, "ticks").data);
        const std::int64_t parent = rng.randint(0, n - 1);
        const Value full = reachable_envelopes(p, kNull, std::nullopt);
        const Value envelope = reachable_envelopes(p, kNull, parent);
        EXPECT_TRUE(py_eq(without_contradiction(full), without_contradiction(envelope)));
        if (!norm_or_none(key(full, "contradiction"))) {
            EXPECT_TRUE(py_eq(key(full, "contradiction"), key(envelope, "contradiction")));
            continue;
        }
        // A pair after the last constrained state fires only if one at that state does, which is the parent's.
        std::int64_t last_wall = 0;
        for (const Value& r : items(key(p, "walls"))) last_wall = std::max(last_wall, std::get<std::int64_t>(key(r, "t1").data));
        const std::int64_t count = static_cast<std::int64_t>(items(key(envelope, "states")).size());
        const Value expected = first_travel_contradiction(envelope, parent + 1, std::min(last_wall, count - 1),
                                                          std::max<std::int64_t>(0, parent + 1 - kParentWindow));
        EXPECT_TRUE(py_eq(expected, key(envelope, "contradiction"))) << dumps(p, false, false) << " parent " << parent;
        fired += !is_null(expected);
        skipped += is_null(expected) && !is_null(key(full, "contradiction"));
    }
    EXPECT_GT(fired, 20);
    EXPECT_GT(skipped, 5);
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

TEST(TravelTests, TravelRadiiIsTheInlinedRecurrenceBitForBit) {
    Rng rng(4417);
    for (int sample = 0; sample < 200; ++sample) {
        const std::int64_t n = rng.randint(0, 40);
        const double speed = rng.uniform(0., .6);
        const Value magnitudes = rng.uniforms(n, 0., .4), frictions = rng.uniforms(n, .5, .99);
        for (double margin : {0., 1e-8}) {
            std::vector<double> expected{0.};
            double total = 0., carry = speed;
            for (std::int64_t i = 0; i < n; ++i) {
                const double m = d(items(magnitudes)[i]), f = d(items(frictions)[i]);
                const double move = margin != 0. ? carry + m + margin : carry + m;
                total += move;
                expected.push_back(total);
                carry = move * f;
            }
            EXPECT_EQ(expected, travel_radii(speed, items(magnitudes), items(frictions), margin)) << sample;
        }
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

// disk.STATS[kind][counter], zero when not counted yet.
std::int64_t disk_count(const std::string& kind, const std::string& counter) {
    const Value stats = disk_stats();
    const Value* counters = get(fields(stats), kind);
    const Value* n = counters ? get(fields(*counters), counter) : nullptr;
    return n ? as_int(*n) : 0;
}

// The Python stubs disk._attempt with a limit outcome and checks its (cap, max_iter) arguments. The native screen
// takes the limits as a parameter instead: with one iteration each, the first run and its retry both stop at the
// iteration limit (a retried run whose status is MaxIterations), and interaction_reachability then reads that verdict
// from the decided cache, which disk_stats counts.
TEST(DiskScreenTests, ALimitHitTwiceRulesOutAndVerdictsAreCached) {
    const Value empty = json("{}");
    DiskLimits limited;
    limited.max_iter = 1;
    limited.retry_max_iter = 1;
    const std::int64_t solved = disk_count("screen", "solved"), retried = disk_count("screen", "retried"),
                       hits = disk_count("screen", "cacheHits");
    const Value limit = disk_screen(disk_model(1.25), json("[]"), nullptr, limited);
    EXPECT_TRUE(py_eq(json(R"(["infeasible", "MaxIterations", "disk_control_relaxation_infeasible"])"),
                      array({key(limit, "outcome"), key(limit, "status"), key(key(limit, "proof"), "reason")})));
    EXPECT_EQ(solved + 1, disk_count("screen", "solved"));
    EXPECT_EQ(retried + 1, disk_count("screen", "retried"));
    for (int i = 0; i < 2; ++i) {
        const Value checked = interaction_reachability(envelopes(disk_model(1.25)), empty, true);
        EXPECT_TRUE(py_eq(json(R"([true, "disk_control_relaxation_infeasible"])"),
                          array({key(checked, "ruledOut"), key(checked, "reason")})));
    }
    EXPECT_EQ(solved + 1, disk_count("screen", "solved"));
    EXPECT_EQ(hits + 2, disk_count("screen", "cacheHits"));
    EXPECT_TRUE(py_truthy(key(interaction_reachability(envelopes(disk_model(1.7)), empty, true), "ruledOut")));
    const std::int64_t after = disk_count("screen", "solved"), cached = disk_count("screen", "cacheHits");
    EXPECT_TRUE(py_eq(json(R"("infeasible")"), key(disk_screen(disk_model(1.7), json("[]"), nullptr, DiskLimits{}), "outcome")));
    EXPECT_EQ(after, disk_count("screen", "solved"));
    EXPECT_EQ(cached + 1, disk_count("screen", "cacheHits"));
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
