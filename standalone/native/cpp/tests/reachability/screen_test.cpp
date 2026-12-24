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
#include "schema.hpp"
#include "support/random.hpp"
#include "support/values.hpp"
#include "support/variants.hpp"
#include "envelope_records.hpp"
#include "numerics/records.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

using test::envelopes;
using test::model_of;
using test::with_field;

// The envelope screen's proof for a fixed problem, or null.
Value ruled_out(const Value& problem) {
    const ReachVerdict proof = condition_envelopes(envelopes(problem), {}).proof;
    return proof.ruled_out ? codec::encode(proof) : kNull;
}

double d(const Value& v) {
    double out = 0.;
    numeric(v, out);
    return out;
}

// The seeded generator with the draws the random travel problems use.
struct Rng {
    test::Random engine;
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

// The first pair (j, i) whose box gap exceeds the travel between them: j over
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
            const double gap = std::hypot(gaps[0], gaps[1]);
            const double travel = d(radii.at(j)) - d(radii.at(i));
            if (gap > travel + 1e-7)
                return object({{"state", integer_value(j)}, {"previousState", integer_value(i)},
                               {"reason", text("norm_reach_contradiction")}, {"gap", real(gap)},
                               {"travelUpperBound", real(travel)}});
        }
    return kNull;
}

// One random travel problem: n, magnitudes, frictions, then `wall_count(rng)` wall
// groups at a fraction of the reach.
Value random_travel_problem(Rng& rng, std::int64_t min_walls, std::int64_t max_walls) {
    const std::int64_t n = rng.randint(2, 40);
    const Value magnitude = rng.uniforms(n, .05, .7), friction = rng.uniforms(n, .5, .95);
    const std::vector<double> reach = travel_radii(0., nums(magnitude), nums(friction), 0.);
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

bool norm_or_null(const Value& contradiction) {
    return is_null(contradiction) || as_text(key(contradiction, "reason")) == "norm_reach_contradiction";
}

TEST(ScreenTests, TravelPairsAfterTheLastConstrainedStateNeverFire) {
    Rng rng(1118);
    int fired = 0;
    for (int sample = 0; sample < 400; ++sample) {
        const Value p = random_travel_problem(rng, 0, 3);
        const Value envelope = to_value(envelopes(p));
        if (!norm_or_null(key(envelope, "contradiction"))) continue;
        const std::int64_t count = static_cast<std::int64_t>(items(key(envelope, "states")).size());
        const Value expected = first_travel_contradiction(envelope, 1, count - 1, 0);
        EXPECT_TRUE(json_eq(expected, key(envelope, "contradiction"))) << dumps(p, false, false);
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
        const Value full = to_value(reachable_envelopes(model_of(p), std::nullopt, std::nullopt));
        const Value envelope = to_value(reachable_envelopes(model_of(p), std::nullopt, parent));
        EXPECT_TRUE(json_eq(without_contradiction(full), without_contradiction(envelope)));
        if (!norm_or_null(key(full, "contradiction"))) {
            EXPECT_TRUE(json_eq(key(full, "contradiction"), key(envelope, "contradiction")));
            continue;
        }
        // A pair after the last constrained state fires only if one at that state does, which is the parent's.
        std::int64_t last_wall = 0;
        for (const Value& r : items(key(p, "walls"))) last_wall = std::max(last_wall, std::get<std::int64_t>(key(r, "t1").data));
        const std::int64_t count = static_cast<std::int64_t>(items(key(envelope, "states")).size());
        const Value expected = first_travel_contradiction(envelope, parent + 1, std::min(last_wall, count - 1),
                                                          std::max<std::int64_t>(0, parent + 1 - kParentWindow));
        EXPECT_TRUE(json_eq(expected, key(envelope, "contradiction"))) << dumps(p, false, false) << " parent " << parent;
        fired += !is_null(expected);
        skipped += is_null(expected) && !is_null(key(full, "contradiction"));
    }
    EXPECT_GT(fired, 20);
    EXPECT_GT(skipped, 5);
}

// A row conditioning rebuilds as if its rows were a child's: the travel check starts at the earliest state they bind,
// whatever the program's own parent ticks. Exactly the envelopes of the model with the rows added built with that
// window, carrying the model.
TEST(ScreenTests, ConditionedRebuildsStartTheWindowAtTheirEarliestRow) {
    Rng rng(1214);
    int moved = 0;
    for (int sample = 0; sample < 200; ++sample) {
        const Value p = random_travel_problem(rng, 1, 4);
        const std::int64_t n = std::get<std::int64_t>(key(p, "ticks").data);
        const std::optional<std::int64_t> parent =
            sample % 4 == 0 ? std::nullopt : std::optional<std::int64_t>(rng.randint(0, n - 1));
        const Model model = model_of(p);
        Envelopes base = reachable_envelopes(model, std::nullopt, parent);
        base.model = model;
        // One or two rows, each within its state's box.
        std::vector<ConstraintRow> rows;
        std::int64_t earliest = n;
        for (int k = 0; k < 1 + sample % 2; ++k) {
            const std::int64_t tick = rng.randint(1, n);
            const Interval range = base.states[static_cast<std::size_t>(tick)].x;
            rows.push_back(ConstraintRow{Comparison::greater_equal, ConstraintMode::x, std::nullopt,
                                         range[0] + rng.random() * (range[1] - range[0]), tick});
            earliest = std::min(earliest, tick);
        }
        const ConditionedEnvelopes conditioned = condition_envelopes(base, rows);
        const std::int64_t window = std::max<std::int64_t>(0, earliest - 1);
        Model with_rows = model;
        with_rows.walls.insert(with_rows.walls.end(), rows.begin(), rows.end());
        std::optional<std::vector<double>> y;
        if (std::all_of(base.states.begin(), base.states.end(), [](const SpaceBox& s) { return s.y[0] == s.y[1]; })) {
            y.emplace();
            for (const SpaceBox& s : base.states) y->push_back(s.y[0]);
        }
        Envelopes expected = reachable_envelopes(with_rows, y, window);
        expected.model = with_rows;
        EXPECT_TRUE(json_eq(to_value(expected), to_value(conditioned.envelopes))) << dumps(p, false, false);
        moved += parent != window;
    }
    EXPECT_GT(moved, 50);
}

TEST(ScreenTests, UnreachableWallIsRejected) {
    const Value p = json(R"({"ticks": 1, "position": [0, 0], "velocity": [0, 0], "magnitude": [0.1],
                             "friction": [0.91], "walls": [{"mode": "X", "t1": 1, "cmp": "GE", "rhs": 0.2}]})");
    EXPECT_TRUE(json_eq(json("1"), key(ruled_out(p), "state")));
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
        Value p = to_value(prepare_problem(object(request)));
        const Value witness = to_value(validate(prepare_problem(p), nums(key(p, "yaw"))));
        p = pinned(p, witness);
        EXPECT_TRUE(is_null(ruled_out(p))) << sample;
    }
}

TEST(ScreenTests, LadderCapCannotClaimReachingAFurtherContact) {
    Value p = json(R"({"ticks": 1, "position": [0, 0], "velocity": [0.8, 0], "magnitude": [0.03],
                       "friction": [0.91], "walls": [], "ladderTicks": [true, true],
                       "contacts": [{"state": 1, "axis": 0, "plane": 0.2, "direction": 1}]})");
    EXPECT_TRUE(json_eq(json(R"("contact_reach_contradiction")"), key(ruled_out(p), "reason")));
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
        Value p = to_value(prepare_problem(object(request)));
        for (std::int64_t t = 0; t < n; ++t) {
            const Value candidate = to_value(validate(prepare_problem(p), nums(key(p, "yaw"))));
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
        const Value witness = to_value(validate(prepare_problem(p), nums(key(p, "yaw"))));
        EXPECT_TRUE(is_truthy(key(witness, "feasible"))) << sample;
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
            EXPECT_EQ(expected, travel_radii(speed, nums(magnitudes), nums(frictions), margin)) << sample;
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

// disk_model as a problem with a constant-zero objective, so its screen has no objective unless one is supplied.
Problem disk_problem(double rhs) {
    Object request = fields(disk_model(rhs));
    const Value run = json(R"({"version": 1, "base": [0.0, 0.0], "yaw": [0.0, 0.0],
                               "objective": {"tick": 1, "axis": "X", "sense": "MAX"},
                               "objectiveMode": "constant_zero", "stopOnFeasible": true})");
    for (const auto& [name, value] : fields(run)) put(request, name, value);
    return prepare_problem(object(request));
}

// disk_stats' counter of `kind`, zero when not counted yet.
std::int64_t disk_count(const std::string& kind, const std::string& counter) {
    const DiskStats stats = disk_stats();
    const auto counters = stats.find(kind);
    const std::int64_t* n = counters == stats.end() ? nullptr : counters->second.find(counter);
    return n ? *n : 0;
}

// With one iteration in each limit, the first run and its retry both stop at the
// iteration limit (a retried run whose status is MaxIterations), and a repeated screen then reads that verdict from the
// decided cache, which disk_stats counts.
TEST(DiskScreenTests, ALimitHitTwiceRulesOutAndVerdictsAreCached) {
    DiskLimits limited;
    limited.max_iter = 1;
    limited.retry_max_iter = 1;
    const std::int64_t solved = disk_count("screen", "solved"), retried = disk_count("screen", "retried"),
                       hits = disk_count("screen", "cacheHits");
    const std::optional<DiskScreen> limit = disk_screen(disk_problem(1.25), {}, nullptr, limited);
    ASSERT_TRUE(limit && limit->proof);
    const std::vector<std::string> limit_verdict{
        std::string(codec::enum_name(limit->outcome)), limit->status,
        std::string(codec::enum_name(limit->proof->reason))};
    const std::vector<std::string> expected_limit{"infeasible", "MaxIterations", "disk_control_relaxation_infeasible"};
    EXPECT_EQ(expected_limit, limit_verdict);
    EXPECT_EQ(solved + 1, disk_count("screen", "solved"));
    EXPECT_EQ(retried + 1, disk_count("screen", "retried"));
    for (int i = 0; i < 2; ++i) {
        const std::optional<DiskScreen> checked = disk_screen(disk_problem(1.25), {}, nullptr, DiskLimits{});
        ASSERT_TRUE(checked && checked->proof);
        EXPECT_EQ(ProofReason::disk_control_relaxation_infeasible, checked->proof->reason);
    }
    EXPECT_EQ(solved + 1, disk_count("screen", "solved"));
    EXPECT_EQ(hits + 2, disk_count("screen", "cacheHits"));
    EXPECT_EQ(DiskOutcome::infeasible, disk_screen(disk_problem(1.7), {}, nullptr, DiskLimits{}).value().outcome);
    const std::int64_t after = disk_count("screen", "solved"), cached = disk_count("screen", "cacheHits");
    EXPECT_EQ(DiskOutcome::infeasible, disk_screen(disk_problem(1.7), {}, nullptr, DiskLimits{}).value().outcome);
    EXPECT_EQ(after, disk_count("screen", "solved"));
    EXPECT_EQ(cached + 1, disk_count("screen", "cacheHits"));
}

TEST(DiskScreenTests, ScreenObjectiveIsTheProblemObjectiveUnlessConstantZeroElseTheSuppliedOne) {
    const Objective supplied{Axis::z, ObjectiveSense::minimize, std::nullopt};
    Problem problem = disk_problem(1.6);
    const std::vector<ConstraintRow> none;
    const DiskObjective given = disk_spec(problem, none, &supplied, false).value().objective.value();
    EXPECT_EQ(std::optional<Axis>(Axis::z), given.axis);
    EXPECT_EQ(2, given.tick);
    EXPECT_FALSE(disk_spec(problem, none, nullptr, false).value().objective.has_value());
    problem.objective_mode = ObjectiveMode::configured;
    EXPECT_TRUE(json_eq(json(R"({"tick": 1, "axis": "X", "sense": "MAX", "customYaw": null, "type": "POSITION"})"),
                        codec::encode(disk_spec(problem, none, &supplied, false).value().objective.value())));
}

TEST(DiskScreenTests, ScreensDropRowsTheRelaxationCannotExpress) {
    Problem problem = disk_problem(1.75);
    problem.walls.push_back(ConstraintRow{Comparison::equal, ConstraintMode::facing, std::nullopt, 90., 0});
    const std::vector<ConstraintRow> none;
    EXPECT_FALSE(disk_spec(problem, none, nullptr, true).has_value());
    EXPECT_EQ(DiskOutcome::infeasible, disk_screen(problem, none, nullptr, DiskLimits{}).value().outcome);
    Problem open = problem;
    open.walls.clear();
    open.contacts.clear();
    EXPECT_FALSE(disk_screen(open, none, nullptr, DiskLimits{}));
    Problem inertial = problem;
    inertial.threshold = .005;
    EXPECT_FALSE(disk_screen(inertial, none, nullptr, DiskLimits{}));
}

}  // namespace
}  // namespace pkc
