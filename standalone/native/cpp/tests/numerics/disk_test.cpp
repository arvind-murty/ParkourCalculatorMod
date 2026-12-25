#include "pkc/numerics/disk.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/work.hpp"
#include "angles.hpp"
#include "schema.hpp"
#include "support/numerics.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"
#include "validation/numerical_internal.hpp"
#include "numerics/records.hpp"

namespace pkc {
namespace {

using test::alarmed;
using test::json;
using test::key;
using test::problem;
using test::json_eq;
using test::repeated;

const std::set<std::string> kPrimalInfeasible = {"PrimalInfeasible", "AlmostPrimalInfeasible"};
const DiskLimits kDefaults;                                   // CAP, MAX_ITER, RETRY_CAP, RETRY_MAX_ITER
const double kAlarmFraction = RelaxedServices{}.alarm_fraction;  // ALARM_FRACTION
const double kMaterialGap = RelaxedServices{}.material_gap;      // MATERIAL_GAP

using test::read;
using test::number;
bool has(const Value& object_value, std::string_view name) { return get(fields(object_value), name) != nullptr; }
using test::with_field;
double sense(const Problem& p) { return p.objective.sense == ObjectiveSense::maximize ? 1 : -1; }

Value full_controls(const Problem& p, const Value& yaw) {
    Array out;
    for (std::size_t t = 0; t < static_cast<std::size_t>(p.ticks); ++t) {
        const double m = p.magnitude[t], b = p.base[t];
        const double y = number(items(yaw)[t]);
        out.push_back(array({real(m * std::cos(b + radians(y))), real(m * std::sin(b + radians(y)))}));
    }
    return array(out);
}

std::vector<std::array<double, 2>> control_pairs(const Value& controls) {
    return codec::from_value<std::vector<std::array<double, 2>>>(controls, "controls");
}

// The production relaxed solve, and Clarabel's at the given limits.
Value tick_solve(const DiskSpec& content) { return codec::encode(disk_solve(content, "candidate")); }
Value clarabel_solve(const DiskSpec& content, double seconds = kDefaults.cap, const DiskLimits& limits = kDefaults) {
    return codec::encode(disk_decide(content, seconds, limits).first);
}

// The strict spec solved, and its controls' replay (null without controls).
std::pair<Value, Value> relaxed(const Problem& p, bool clarabel = false) {
    const DiskSpec content = disk_spec(p, {}, nullptr, true).value();
    const Value result = clarabel ? clarabel_solve(content) : tick_solve(content);
    const Value& controls = key(result, "controls");
    return {result, is_truthy(controls) ? to_value(validate_controls(p, control_pairs(controls))) : kNull};
}

Problem request(std::int64_t ticks, double magnitude, std::initializer_list<std::pair<const char*, Value>> changes = {}) {
    Object value = problem(ticks);
    put(value, "magnitude", array(repeated(ticks, real(magnitude))));
    for (const auto& [name, v] : changes) put(value, name, v);
    return prepare_problem(object(value));
}

DiskSpec spec(const Problem& p, bool strict = true) { return disk_spec(p, {}, nullptr, strict).value(); }

DiskSpec without_objective(DiskSpec content) {
    content.objective.reset();
    return content;
}

// DiskProblem(...).run() is _attempt's verdict; these inputs never reach its exception branch.
Value attempt(const DiskSpec& content, const std::vector<DiskCut>& cuts = {},
              const std::optional<DiskLevel>& level = std::nullopt) {
    return codec::encode(DiskProblem(content, kDefaults.cap, kDefaults.max_iter, cuts, level).run());
}

using test::worker;
// The IPOPT worker built beside the tests; without it the IPOPT tests skip.
#define REQUIRE_WORKER() \
    if (!std::filesystem::exists(worker())) GTEST_SKIP() << "No pkc_numerics_worker to compare with IPOPT"

NumericalResult ipopt(const Problem& p, double seconds, bool stop_on_feasible,
                      const std::function<void(const Candidate&)>& on_incumbent = {}) {
    return solve_numerical(p, seconds, stop_on_feasible, worker(), {}, on_incumbent);
}

// An IPOPT solve that finished without a feasible point.
NumericalResult unfinished(const char* worker_status) {
    NumericalResult result;
    result.status = NumericalStatus::unknown;
    result.termination = NumericalTermination::worker_finished;
    result.worker_launched = true;
    result.worker_status = worker_status;
    return result;
}

// The relaxed dispatch over a stand-in gate cache, which backs the services.
struct Dispatch {
    std::map<std::pair<std::string, std::string>, NumericalResult> cache;
    RelaxedServices services;

    Dispatch(bool pipeline, decltype(RelaxedServices::full) full) {
        services.full = std::move(full);
        services.answer = [this](const std::string& kind, const std::string& fp) -> const NumericalResult* {
            auto found = cache.find({kind, fp});
            return found == cache.end() ? nullptr : &found->second;
        };
        services.remember = [this](const std::string& kind, const std::string& fp, const NumericalResult& result) {
            cache[{kind, fp}] = result;
        };
        services.pipeline = pipeline;
    }
    Dispatch(const Dispatch&) = delete;

    Value operator()(const Problem& p, DispatchMode mode, double seconds, bool stop_on_feasible,
                     const std::function<void(const Value&)>& on_incumbent = {}) {
        const auto seen = [&](const Candidate& c) {
            if (on_incumbent) on_incumbent(to_value(c));
        };
        return to_value(relaxed_dispatch(p, seconds, stop_on_feasible, mode, seen, services));
    }
};

struct WorkOnly {  // work-only mode for the scope
    WorkOnly() { set_work_only(true); }
    ~WorkOnly() { set_work_only(false); }
};

// ---- ValidatorParityTests

void assert_parity(const Problem& p, const Value& yaw) {
    const Value expected = to_value(validate(p, nums(yaw)));
    const Value actual = to_value(validate_controls(p, control_pairs(full_controls(p, yaw))));
    std::set<std::string> names;
    for (const auto& [name, _] : fields(expected)) names.insert(name);
    for (const auto& [name, _] : fields(actual)) names.insert(name);
    for (const std::string& name : names)
        if (name != "yaw" && name != "controls") EXPECT_TRUE(json_eq(key(expected, name), key(actual, name))) << name;
    double worst = 0.;
    const Array &a = items(key(actual, "yaw")), &b = items(key(expected, "yaw"));
    ASSERT_FALSE(a.empty() || b.empty());
    for (std::size_t i = 0; i < std::min(a.size(), b.size()); ++i)
        worst = std::max(worst, std::fabs(wrap(number(a[i]) - number(b[i]))));
    EXPECT_LE(worst, 1e-9);
}

TEST(ValidatorParityTests, FullMagnitudeControlsReplayExactlyLikeTheirFacings) {
    int checked = 0;
    for (const char* name :
         {"real11-200.json.gz", "real11-400.json.gz", "real11-200-ladders.json.gz", "real11-400-ladders.json.gz"}) {
        SCOPED_TRACE(name);
        const Problem p = prepare_problem(read(name));
        assert_parity(p, numbers(p.yaw));
        checked += 1;
    }
    const Problem p = prepare_problem(read("real11-400.json.gz"));
    const Value warm = read("real11-400-warm-yaws.json.gz");
    for (const auto& [_, yaw] : fields(warm)) {
        assert_parity(p, yaw);
        checked += 1;
    }
    const Value archived = read("disk-real11.json.gz");
    for (const Value& row : items(key(archived, "rows"))) {
        if (!is_null(key(row, "stockYaw"))) {
            const Problem q = prepare_problem(key(row, "request"));
            assert_parity(q, key(row, "stockYaw"));
            EXPECT_TRUE(validate_controls(q, control_pairs(full_controls(q, key(row, "stockYaw")))).feasible);
            checked += 1;
        }
    }
    EXPECT_EQ(20, checked);
}

TEST(ValidatorParityTests, TheSameDirectionWithLessAccelerationIsADifferentTrajectory) {
    const Problem p = request(2, .1);
    const Value full = full_controls(p, json("[10.0, 20.0]"));
    Array half;
    for (const Value& c : items(full)) half.push_back(array({real(.5 * number(items(c)[0])), real(.5 * number(items(c)[1]))}));
    EXPECT_TRUE(json_eq(numbers(validate_controls(p, control_pairs(full)).yaw),
                        numbers(validate_controls(p, control_pairs(array(half))).yaw)));
    EXPECT_FALSE(json_eq(key(to_value(validate_controls(p, control_pairs(full))), "positions"),
                         key(to_value(validate_controls(p, control_pairs(array(half)))), "positions")));
}

TEST(ValidatorParityTests, AccelerationOutsideTheDiskIsInfeasible) {
    const Problem p = request(2, .1);
    const Value controls = array({array({real(.1 + 2 * kReplayTolerance), real(0.)}), json("[0.0, 0.05]")});
    const Value checked = to_value(validate_controls(p, control_pairs(controls)));
    EXPECT_FALSE(is_truthy(key(checked, "feasible")));
    EXPECT_TRUE(json_eq(text("acceleration_disk@0"), key(checked, "worstConstraint")));
    EXPECT_TRUE(validate_controls(p, control_pairs(json("[[0.1, 0.0], [0.0, 0.05]]"))).feasible);
    EXPECT_THROW(to_value(validate_controls(p, control_pairs(json("[[0.1, 0.0]]")))), std::invalid_argument);
}

// ---- ArchivedReal11Tests

TEST(ArchivedReal11Tests, ArchivedRequestsKeepTheirVerdictsAndBoundTheStockOptimum) {
    std::vector<std::string> verdicts;
    const Value archived = read("disk-real11.json.gz");
    for (const Value& row : items(key(archived, "rows"))) {
        const std::string hash = dumps(key(row, "problemHash"), true, true);
        const Problem p = prepare_problem(key(row, "request"));
        const auto [result, candidate] = relaxed(p);
        verdicts.push_back(as_text(key(result, "outcome")));
        if (is_null(key(row, "stockObjective"))) {
            EXPECT_EQ("infeasible", as_text(key(result, "outcome"))) << hash;
            EXPECT_TRUE(kPrimalInfeasible.count(as_text(key(result, "status")))) << hash;
            continue;
        }
        EXPECT_TRUE(is_truthy(key(candidate, "feasible"))) << hash;
        const double s = sense(p);
        EXPECT_GE(s * number(key(candidate, "objective")), s * number(key(row, "stockObjective")) - 1e-6) << hash;
    }
    EXPECT_EQ((std::pair<long, long>{14, 4}), (std::pair<long, long>{std::count(verdicts.begin(), verdicts.end(), "feasible"),
                                                                     std::count(verdicts.begin(), verdicts.end(), "infeasible")}));
}

TEST(ArchivedReal11Tests, RequestsIterativeRefinementLeftUndecidedArePrimalInfeasible) {
    // Captured requests that ended NumericalError under their objective with iterative refinement on.
    const Value undecided = read("disk-undecided.json.gz");
    for (const Value& row : items(key(undecided, "rows"))) {
        const std::string id = dumps(key(row, "capturedId"), true, true);
        const DiskSpec content = spec(prepare_problem(key(row, "request")));
        const DiskSpec stripped = without_objective(content);
        for (const Value& result : {tick_solve(content), tick_solve(stripped), clarabel_solve(content), clarabel_solve(stripped)}) {
            EXPECT_EQ("infeasible", as_text(key(result, "outcome"))) << id;
            EXPECT_TRUE(kPrimalInfeasible.count(as_text(key(result, "status")))) << id;
        }
    }
}

TEST(ArchivedReal11Tests, AStatusNeitherFeasibleNorALimitIsInfeasible) {
    // disk_outcome is run's decode of a Clarabel status. run passes the status name through and gives controls only to 'feasible'.
    EXPECT_EQ(DiskOutcome::infeasible, disk_outcome("NumericalError", true));
}

// ---- IpoptOracleTests

Value compare(const Problem& p, bool clarabel = false) {
    const auto [result, candidate] = relaxed(p, clarabel);
    EXPECT_EQ("feasible", as_text(key(result, "outcome")));
    EXPECT_TRUE(is_truthy(key(candidate, "feasible")));
    // Seeded with the disk directions, as a production confirmation is.
    Problem seeded = p;
    seeded.yaw = nums(key(candidate, "yaw"));
    const Value full = to_value(ipopt(seeded, 5, false));
    EXPECT_EQ("feasible", as_text(key(full, "status")));
    const double s = sense(p);
    EXPECT_GE(s * number(key(candidate, "objective")), s * number(key(key(full, "candidate"), "objective")) - 1e-7);
    // Without iterative refinement Clarabel's own states carry residuals of a few 1e-9 (research/clarabel-refinement).
    EXPECT_NEAR(number(key(result, "objective")), number(key(candidate, "objective")), 1e-8);
    const auto controls = codec::from_value<std::vector<std::array<double, 2>>>(key(result, "controls"), "controls");
    if (disk_deficits(p, controls_of(controls)).peak <= kAlarmFraction)
        EXPECT_NEAR(number(key(candidate, "objective")), number(key(key(full, "candidate"), "objective")), 1e-6);
    return candidate;
}

TEST(IpoptOracleTests, FreeSingleTickOptimumIsFullStrength) {
    REQUIRE_WORKER();
    const Value candidate = compare(request(1, .1));
    EXPECT_NEAR(number(key(candidate, "objective")), .2, 1e-7);
}

TEST(IpoptOracleTests, ZeroAcceleration) {
    REQUIRE_WORKER();
    compare(request(3, 0.));
}

TEST(IpoptOracleTests, ContactResetWithApproachAndReach) {
    REQUIRE_WORKER();
    compare(request(3, .2, {{"contacts", json(R"([{"state": 2, "axis": 0, "plane": 0.35, "direction": 1}])")}}), true);
}

TEST(IpoptOracleTests, EqualityAndRelativeRows) {
    REQUIRE_WORKER();
    compare(request(3, .2, {{"walls", json(R"([{"mode": "Z", "t1": 2, "cmp": "EQ", "rhs": 0.5}])")}}));
    compare(request(3, .2,
                    {{"walls", json(R"([{"mode": "X", "t1": 2, "t2": 1, "op": "MINUS", "cmp": "LE", "rhs": 0.15}])")}}),
            true);
}

TEST(IpoptOracleTests, MinimizedAndCustomYawObjectives) {
    REQUIRE_WORKER();
    compare(request(3, .2, {{"objective", json(R"({"axis": "Z", "sense": "MIN", "tick": 3})")}}));
    compare(request(3, .2,
                    {{"objective", json(R"({"axis": "X", "sense": "MAX", "tick": 3, "customYaw": 30.0,
                                            "type": "POSITION"})")}}));
    compare(request(3, .2,
                    {{"objective", json(R"({"axis": "X", "sense": "MAX", "tick": 2, "customYaw": 30.0,
                                            "type": "MOTION"})")}}),
            true);
    compare(request(3, .2,
                    {{"objective", json(R"({"axis": "X", "sense": "MAX", "tick": 3, "customYaw": 30.0,
                                            "type": "COAST", "coast": 4.5})")}}));
}

TEST(DiskObjectiveTests, ACoastFactorOfOneScoresOneFreeTickPastTheEnd) {
    // The end position is capped, as a landing caps it; the free tick after it adds its full push, 0.2, along +X.
    const Value cap = json(R"([{"mode": "X", "t1": 3, "cmp": "LE", "rhs": 0.3}])");
    const Value coasted = relaxed(request(3, .2, {{"walls", cap},
                                                  {"objective", json(R"({"axis": "X", "sense": "MAX", "tick": 3,
                                                       "customYaw": -90.0, "type": "COAST", "coast": 1.0})")}}))
                              .first;
    const Value extended = relaxed(request(4, .2, {{"walls", cap},
                                                   {"objective", json(R"({"axis": "X", "sense": "MAX", "tick": 4,
                                                        "customYaw": -90.0, "type": "POSITION"})")}}))
                               .first;
    EXPECT_NEAR(number(key(extended, "objective")) - .2, number(key(coasted, "objective")), 1e-6);
}

// ---- StartAndStatusTests

TEST(StartAndStatusTests, TranslatedStartHasTheSameRelativeAnswer) {
    const Value base = relaxed(request(2, .1)).first;
    const Value moved = relaxed(request(2, .1, {{"position", json("[100.0, -50.0]")}})).first;
    EXPECT_NEAR(number(key(moved, "objective")) - 100., number(key(base, "objective")), 1e-9);
}

TEST(StartAndStatusTests, IntervalStartIsFeasibleOnlyThroughItsInterval) {
    Model model = model_from_value(json(R"({"ticks": 1, "position": [0.0, 0.0], "velocity": [0.0, 0.0], "magnitude": [0.1],
                                             "friction": [0.5], "base": [0.0], "threshold": 0.0,
                                             "walls": [{"mode": "X", "t1": 1, "cmp": "GE", "rhs": 1.0}], "contacts": []})"));
    const auto outcome = [&] {
        return as_text(key(clarabel_solve(disk_spec(model, {}, nullptr, true).value()), "outcome"));
    };
    EXPECT_EQ("infeasible", outcome());
    model.initial_intervals = {{{.85, -.1}, {.95, .1}, {0., 0.}, {0., 0.}}};
    EXPECT_EQ("feasible", outcome());
}

TEST(StartAndStatusTests, UnreachableLandingBoxIsPrimalInfeasible) {
    const auto [result, candidate] =
        relaxed(request(2, .1, {{"walls", json(R"([{"mode": "X", "t1": 2, "cmp": "GE", "rhs": 5.0}])")}}));
    EXPECT_TRUE(json_eq(json(R"(["infeasible", null])"), array({key(result, "outcome"), candidate})));
    EXPECT_TRUE(kPrimalInfeasible.count(as_text(key(result, "status"))));
}

TEST(StartAndStatusTests, ALimitIsRetriedOnceWithHigherLimitsAndASecondLimitIsInfeasible) {
    const DiskSpec content =
        spec(request(4, .13, {{"walls", json(R"([{"mode": "Z", "t1": 3, "cmp": "LE", "rhs": 0.3}])")}}));
    DiskLimits one = kDefaults;
    one.max_iter = 1;
    const Value first = clarabel_solve(content, kDefaults.cap, one);
    EXPECT_TRUE(json_eq(json(R"(["feasible", true])"), array({key(first, "outcome"), key(first, "retried")})));
    DiskLimits both = one;
    both.retry_max_iter = 1;
    const Value limited = clarabel_solve(content, kDefaults.cap, both);
    EXPECT_TRUE(json_eq(json(R"(["infeasible", "MaxIterations", true])"),
                      array({key(limited, "outcome"), key(limited, "status"), key(limited, "retried")})));
}

TEST(StartAndStatusTests, AWorkOnlyRunLiftsTheTimeCapsAndKeepsTheIterationCaps) {
    const DiskSpec content =
        spec(request(4, .13, {{"walls", json(R"([{"mode": "Z", "t1": 3, "cmp": "LE", "rhs": 0.31}])")}}));
    DiskLimits tiny = kDefaults;  // cap and retry cap 1e-12
    tiny.cap = tiny.retry_cap = 1e-12;
    const Value limited = clarabel_solve(content, tiny.cap, tiny);
    Value lifted, counted;
    {
        WorkOnly mode;
        lifted = clarabel_solve(content, tiny.cap, tiny);
        DiskLimits counted_limits = tiny;
        counted_limits.max_iter = counted_limits.retry_max_iter = 1;
        counted = clarabel_solve(content, tiny.cap, counted_limits);
    }
    EXPECT_TRUE(json_eq(json(R"(["infeasible", "MaxTime"])"), array({key(limited, "outcome"), key(limited, "status")})));
    EXPECT_TRUE(json_eq(text("feasible"), key(lifted, "outcome")));
    EXPECT_TRUE(json_eq(json(R"(["infeasible", "MaxIterations"])"), array({key(counted, "outcome"), key(counted, "status")})));
}

TEST(StartAndStatusTests, TheRelaxedSolveRejectsTheShapesItDoesNotSupportByName) {
    const auto rejects = [](const DiskSpec& content, const std::string& shape) {
        test::expect_invalid([&] { disk_solve(content, "candidate"); }, shape);
        EXPECT_EQ("feasible", as_text(key(clarabel_solve(content), "outcome"))) << shape;
    };
    rejects(spec(request(3, .2, {{"contacts", json(R"([{"state": 2, "axis": 0, "plane": 0.35, "direction": 1}])")}})),
            "wall contacts");
    rejects(spec(request(3, .2,
                         {{"walls", json(R"([{"mode": "X", "t1": 2, "t2": 1, "op": "MINUS", "cmp": "LE", "rhs": 0.15}])")}})),
            "rows linking two ticks");
    rejects(spec(request(3, .2, {{"objective", json(R"({"axis": "X", "sense": "MAX", "tick": 3, "customYaw": 30.0,
                                                       "type": "MOTION"})")}})),
            "a MOTION objective");
    rejects(spec(request(3, .2, {{"objective", json(R"({"axis": "X", "sense": "MAX", "tick": 2})")}})),
            "an objective before the last tick");
    DiskSpec ranges = spec(request(3, .2));
    ranges.initial_intervals = {{{-.1, -.1}, {.1, .1}, {0., 0.}, {0., 0.}}};
    rejects(ranges, "a start given as ranges");
}

TEST(StartAndStatusTests, CutAndLevelRows) {
    const DiskSpec content = spec(request(1, .1));
    const Value free = attempt(content);
    EXPECT_NEAR(number(items(items(key(free, "controls"))[0])[0]), .1, 1e-7);
    // -a_x >= .05 excludes the free optimum's direction; the tick ends on the cut.
    const Value cut = attempt(content, {DiskCut{0, -1., 0., .05}});
    EXPECT_NEAR(number(items(items(key(cut, "controls"))[0])[0]), -.05, 1e-7);
    const DiskSpec stripped = without_objective(content);
    const double objective = number(key(free, "objective"));
    for (const auto& [s, v, outcome] : {std::tuple{ObjectiveSense::maximize, objective + .01, "infeasible"},
                                        std::tuple{ObjectiveSense::maximize, objective - .01, "feasible"},
                                        std::tuple{ObjectiveSense::minimize, objective - .3, "infeasible"},
                                        std::tuple{ObjectiveSense::minimize, objective - .1, "feasible"}}) {
        DiskObjective objective_row = content.objective.value();
        objective_row.sense = {s};
        const DiskLevel level{objective_row, v};
        const Value result = attempt(stripped, {}, level);
        EXPECT_EQ(outcome, as_text(key(result, "outcome"))) << as_text(codec::encode(s)) << " " << v;
    }
}

TEST(StartAndStatusTests, UnsupportedRequestsHaveNoSpec) {
    EXPECT_FALSE(disk_spec(request(2, .1, {{"threshold", real(.005)}}), {}, nullptr, true).has_value());
    const Value facing = json(R"([{"mode": "F", "t1": 0, "cmp": "EQ", "rhs": 90.0}])");
    EXPECT_FALSE(disk_spec(request(2, .1, {{"walls", facing}}), {}, nullptr, true).has_value());
    EXPECT_TRUE(spec(request(2, .1, {{"walls", facing}}), false).rows.empty());
}

// ---- DispatchTests

struct Dispatched {
    Value result;
    std::vector<bool> calls;
    std::vector<Value> incumbents;
};

Dispatched dispatch(const Problem& p, bool stop_on_feasible = false,
                    decltype(RelaxedServices::candidate_solve) candidate_solve = {}) {
    Dispatched out;
    Dispatch d(true,
               [&](const Problem&, double, bool stop, const std::function<void(const Candidate&)>&) {
                   out.calls.push_back(stop);
                   return unfinished("Solve_Succeeded");
               });
    d.services.candidate_solve = std::move(candidate_solve);
    out.result = d(p, DispatchMode::solve, 1., stop_on_feasible, [&](const Value& c) { out.incumbents.push_back(c); });
    return out;
}

Value seq(std::initializer_list<Value> values) { return array(Array(values)); }

Value calls_value(const std::vector<bool>& calls) {
    Array out;
    for (bool c : calls) out.push_back(boolean(c));
    return array(out);
}

TEST(DispatchTests, ARelaxedCandidateIsPublishedOnceWithoutAWorker) {
    const Problem p = request(3, .2, {{"walls", json(R"([{"mode": "Z", "t1": 2, "cmp": "LE", "rhs": 0.1}])")}});
    const auto [result, calls, incumbents] = dispatch(p);
    EXPECT_TRUE(json_eq(json(R"(["feasible", "tick_solver", "disk_finished", false])"),
                      seq({key(result, "status"), key(result, "backend"), key(result, "termination"),
                             key(result, "workerLaunched")})));
    EXPECT_TRUE(calls.empty());
    const Value& candidate = key(result, "candidate");
    EXPECT_TRUE(json_eq(text("relaxed_disk"), key(candidate, "model")));
    EXPECT_TRUE(json_eq(key(to_value(validate_controls(p, control_pairs(key(candidate, "controls")))), "positions"),
                        key(candidate, "positions")));
    EXPECT_TRUE(json_eq(array({candidate}), array(incumbents)));
    EXPECT_TRUE(json_eq(text(fingerprint(p)), key(result, "problemHash")));
}

Problem analytic(const std::string& name);

TEST(DispatchTests, TheLoopSolveReturnsAnAlarmedOptimumRelaxed) {
    // The repair loop's confirmation walk, not the dispatch, decides whether to confirm it.
    const auto [result, calls, incumbents] = dispatch(analytic("true-gap"));
    EXPECT_TRUE(json_eq(json(R"(["tick_solver", "relaxed_disk", []])"),
                      seq({key(result, "backend"), key(key(result, "candidate"), "model"), calls_value(calls)})));
    EXPECT_TRUE(json_eq(json("[0]"), key(key(result, "disk"), "alarmTicks")));
    EXPECT_FALSE(has(result, "confirmation"));
    EXPECT_TRUE(json_eq(array({key(result, "candidate")}), array(incumbents)));
}

TEST(DispatchTests, RelaxedInfeasibleRequestsAreUnknownWithoutIpopt) {
    const auto [result, calls, incumbents] =
        dispatch(request(2, .1, {{"walls", json(R"([{"mode": "X", "t1": 2, "cmp": "GE", "rhs": 5.0}])")}}));
    EXPECT_TRUE(json_eq(json(R"(["unknown", "disk_finished", null, []])"),
                      seq({key(result, "status"), key(result, "termination"), key(result, "candidate"),
                             calls_value(calls)})));
    EXPECT_TRUE(kPrimalInfeasible.count(as_text(key(result, "workerStatus"))));
}

TEST(DispatchTests, IpoptDecidesOnlyUnsupportedRequests) {
    {
        const auto [result, calls, incumbents] = dispatch(request(2, .1, {{"threshold", real(.005)}}));
        EXPECT_TRUE(json_eq(json(R"(["ipopt", "unsupported", [false]])"),
                          seq({key(result, "backend"), key(result, "fallback"), calls_value(calls)})));
    }
    {
        // The services' candidate_solve answers the candidate solve.
        const Value outside = json(R"({"status": "Solved", "outcome": "feasible", "controls": [[0.2, 0.0], [0.0, 0.0]],
                                       "objective": 0.0, "iterations": 1})");
        const auto [result, calls, incumbents] =
            dispatch(request(2, .1), false,
                     [&](const DiskSpec&) { return codec::from_value<DiskDecision>(outside, "outside"); });
        EXPECT_TRUE(json_eq(json(R"(["unknown", "tick_solver", "disk_rejected", null, []])"),
                          seq({key(result, "status"), key(result, "backend"), key(result, "termination"),
                                 key(result, "candidate"), calls_value(calls)})));
    }
}

// ---- jumping / analytic

Value jumping(Object p) {
    const std::int64_t n = std::get<std::int64_t>(at(p, "ticks").data);
    Array jumps = {real(.42)};
    for (std::int64_t i = 1; i < n; ++i) jumps.push_back(kNull);
    put(p, "vertical",
        object({{"profile", text("minecraft-1.8.9")}, {"position", real(0.)}, {"velocity", real(0.)},
                {"onGround", boolean(true)}, {"previousHorizontalCollision", boolean(false)}, {"threshold", real(0.)},
                {"sneak", array(repeated(n, boolean(false)))}, {"jumpVelocity", array(jumps)}}));
    return object(p);
}

// Detector controls with known answers (acceleration-detector study, c9deef4), jumping on the first input.
Problem analytic(const std::string& name) {
    Object base = fields(json(R"({"version": 1, "position": [0.0, 0.0], "velocity": [0.0, 0.0],
                                  "friction": [0.91, 0.91], "base": [0.0, 0.0], "threshold": 0.0, "contacts": [],
                                  "stopOnFeasible": false, "seconds": 5.0,
                                  "objective": {"axis": "X", "tick": 2, "sense": "MAX"}})"));
    auto update = [&](const char* changes) {
        const Value parsed = json(changes);
        for (const auto& [k, v] : fields(parsed)) put(base, k, v);
    };
    if (name == "true-gap") {
        // Z is pinned and X capped at 0: the disk optimum stands still, full strength must move backwards.
        update(R"({"ticks": 1, "magnitude": [1.0], "friction": [0.91], "base": [0.0], "yaw": [180.0],
                   "walls": [{"mode": "Z", "t1": 1, "cmp": "EQ", "rhs": 0.0}, {"mode": "X", "t1": 1, "cmp": "LE", "rhs": 0.0}],
                   "objective": {"axis": "X", "tick": 1, "sense": "MAX"}})");
    } else if (name == "false-alarm") {
        // The first tick's X is pinned; any Z acceleration scores the same.
        update(R"({"ticks": 2, "magnitude": [1.0, 1.0], "yaw": [90.0, 0.0],
                   "walls": [{"mode": "X", "t1": 1, "cmp": "EQ", "rhs": 0.0}]})");
    } else {
        update(R"({"ticks": 2, "magnitude": [1.0, 1.0], "yaw": [0.0, 0.0], "walls": []})");
    }
    return prepare_problem(jumping(base));
}

// ---- AlarmTickTests

std::vector<std::int64_t> alarm(const Value& jumps, const std::vector<double>& shortfall) {
    Model p;
    p.ticks = 3;
    p.vertical.emplace();
    for (const Value& j : items(jumps))
        p.vertical->jump_velocity.push_back({is_null(j) ? std::nullopt : std::optional(num(j))});
    return alarm_ticks(p, shortfall, kAlarmFraction);
}

TEST(AlarmTickTests, OnlyJumpTicksMoreThanTheFractionShortAlarm) {
    EXPECT_EQ((std::vector<std::int64_t>{0, 2}), alarm(json("[0.42, null, 0.42]"), {.5, .5, .5}));
    EXPECT_EQ((std::vector<std::int64_t>{2}), alarm(json("[0.42, null, 0.42]"), {kAlarmFraction, .5, .11}));
}

TEST(AlarmTickTests, WithoutAVerticalScheduleNothingAlarms) {
    Model p;
    p.ticks = 2;
    EXPECT_TRUE(alarm_ticks(p, {1., 1.}, kAlarmFraction).empty());
}

// ---- confirmations: the dispatch without the post-alarm pipeline, with IPOPT counted

struct Confirming {
    std::vector<bool> calls;
    Dispatch dispatch;
    explicit Confirming(bool pipeline = false)
        : dispatch(pipeline, [this](const Problem& p, double seconds, bool stop,
                                    const std::function<void(const Candidate&)>& on_incumbent) {
              calls.push_back(stop);
              return ipopt(p, seconds, stop, on_incumbent);
          }) {}
    Value confirmed(const Problem& p, bool stop_on_feasible = false, std::vector<Value>* incumbents = nullptr) {
        std::function<void(const Value&)> on_incumbent;
        if (incumbents) on_incumbent = [incumbents](const Value& c) { incumbents->push_back(c); };
        return dispatch(p, DispatchMode::confirmed, 5., stop_on_feasible, on_incumbent);
    }
};

TEST(ConfirmationTests, AGenuineGapIsConfirmedAndLaterRequestsStayRelaxed) {
    REQUIRE_WORKER();
    Confirming c;
    std::vector<Value> incumbents;
    // Z between 0.5 and 0.9 instead of pinned: the relaxed push points along Z, and full strength overshoots 0.9 unless
    // it also moves backwards.
    Problem gapped = analytic("true-gap");
    gapped.walls[0].cmp = Comparison::greater_equal;
    gapped.walls[0].rhs = .5;
    gapped.walls.push_back(gapped.walls[0]);
    gapped.walls.back().cmp = Comparison::less_equal;
    gapped.walls.back().rhs = .9;
    Value result = c.confirmed(gapped, false, &incumbents);
    const Value confirmation = key(result, "confirmation");
    EXPECT_TRUE(json_eq(json(R"(["ipopt", "feasible", [false]])"),
                      seq({key(result, "backend"), key(result, "status"), calls_value(c.calls)})));
    EXPECT_FALSE(has(key(result, "candidate"), "model"));
    EXPECT_TRUE(json_eq(array({key(result, "candidate")}), array(incumbents)));
    EXPECT_TRUE(json_eq(key(key(result, "candidate"), "objective"), key(confirmation, "ipoptObjective")));
    EXPECT_TRUE(json_eq(real(number(key(confirmation, "diskObjective")) - number(key(key(result, "candidate"), "objective"))),
                      key(confirmation, "gap")));
    EXPECT_GT(number(key(confirmation, "gap")), kMaterialGap);
    EXPECT_TRUE(is_truthy(key(confirmation, "material")));
    // A gap only describes its own request: the next one is solved relaxed and alarms on its own.
    result = c.confirmed(analytic("no-alarm"));
    EXPECT_TRUE(json_eq(json(R"(["tick_solver", "relaxed_disk"])"),
                      seq({key(result, "backend"), key(key(result, "candidate"), "model")})));
}

TEST(ConfirmationTests, AFalseAlarmIsConfirmedWithoutAMaterialGap) {
    REQUIRE_WORKER();
    Confirming c;
    const Value result = c.confirmed(analytic("false-alarm"));
    EXPECT_GT(number(key(key(result, "disk"), "peakRelativeDeficit")), kAlarmFraction);
    EXPECT_TRUE(json_eq(json(R"(["ipopt", "feasible", [false]])"),
                      seq({key(result, "backend"), key(result, "status"), calls_value(c.calls)})));
    EXPECT_LE(number(key(key(result, "confirmation"), "gap")), kMaterialGap);
    EXPECT_FALSE(is_truthy(key(key(result, "confirmation"), "material")));
}

TEST(ConfirmationTests, FullStrengthOptimaAndFeasibilityRequestsNeverCallIpopt) {
    REQUIRE_WORKER();
    {
        Confirming c;
        const Value result = c.confirmed(analytic("no-alarm"));
        EXPECT_TRUE(json_eq(json(R"(["tick_solver", []])"), seq({key(result, "backend"), calls_value(c.calls)})));
    }
    {
        // Without a jump the same shortfall is not an alarm.
        Problem walking = analytic("true-gap");
        walking.vertical->jump_velocity = {{}};
        Confirming c;
        const Value result = c.confirmed(walking);
        EXPECT_GT(number(key(key(result, "disk"), "peakRelativeDeficit")), kAlarmFraction);
        EXPECT_TRUE(json_eq(json(R"(["tick_solver", [], []])"),
                          seq({key(result, "backend"), key(key(result, "disk"), "alarmTicks"), calls_value(c.calls)})));
    }
    {
        Confirming c;
        const Value result = c.confirmed(analytic("true-gap"), true);
        EXPECT_TRUE(json_eq(json(R"(["tick_solver", "relaxed_disk", []])"),
                          seq({key(result, "backend"), key(key(result, "candidate"), "model"), calls_value(c.calls)})));
        EXPECT_GT(number(key(key(result, "disk"), "peakRelativeDeficit")), kAlarmFraction);
    }
}

TEST(ConfirmationTests, AMinimizedGapKeepsItsSign) {
    REQUIRE_WORKER();
    Problem p = analytic("true-gap");
    p.walls[1].cmp = Comparison::greater_equal;
    p.objective.sense = ObjectiveSense::minimize;
    p.yaw = {0.};
    Confirming c;
    const Value result = c.confirmed(p);
    const Value confirmation = key(result, "confirmation");
    EXPECT_TRUE(json_eq(real(number(key(key(result, "candidate"), "objective")) - number(key(confirmation, "diskObjective"))),
                      key(confirmation, "gap")));
    EXPECT_TRUE(is_truthy(key(confirmation, "material")));
}

TEST(ConfirmationTests, ARepeatedAlarmIsConfirmedOncePerRun) {
    REQUIRE_WORKER();
    // Two RelaxedDispatch objects over one gate: the gate's cache is what they share.
    Confirming c;
    const Value first = c.confirmed(analytic("false-alarm"));
    const std::vector<bool> calls = c.calls;
    c.calls.clear();
    std::vector<Value> incumbents;
    const Value second = c.confirmed(analytic("false-alarm"), false, &incumbents);
    EXPECT_TRUE(json_eq(json("[[false], []]"), seq({calls_value(calls), calls_value(c.calls)})));
    EXPECT_TRUE(json_eq(json("[false, true]"), seq({key(key(first, "confirmation"), "cached"),
                                                    key(key(second, "confirmation"), "cached")})));
    EXPECT_FALSE(is_truthy(key(second, "workerLaunched")));
    EXPECT_TRUE(json_eq(key(first, "candidate"), key(second, "candidate")));
    EXPECT_TRUE(json_eq(array({key(second, "candidate")}), array(incumbents)));
}

// ---- frame ends: the dispatch's full-strength entry with the post-alarm pipeline, with IPOPT recorded

struct FrameEnd {
    std::vector<Value> requests;
    Dispatch dispatch;
    FrameEnd()
        : dispatch(true, [this](const Problem& p, double seconds, bool stop,
                                const std::function<void(const Candidate&)>& on_incumbent) {
              requests.push_back(to_value(p));
              return ipopt(p, seconds, stop, on_incumbent);
          }) {}
    Value full_strength(const Problem& p) { return dispatch(p, DispatchMode::full_strength, 5., false); }
};

void assert_kept(const Problem& p, const Value& result) {
    // The better of the push answer and IPOPT's, a physical point the validator accepts.
    const Value& record = key(result, "frameEnd");
    const double s = sense(p);
    std::optional<double> kept;
    for (const char* name : {"pushObjective", "ipoptObjective"}) {
        const Value& v = key(record, name);
        if (!is_null(v) && (!kept || s * number(v) > s * *kept)) kept = number(v);
    }
    ASSERT_TRUE(kept.has_value());
    EXPECT_TRUE(json_eq(real(*kept), key(key(result, "candidate"), "objective")));
    EXPECT_FALSE(has(key(result, "candidate"), "model"));
    EXPECT_TRUE(is_truthy(key(to_value(validate(p, nums(key(key(result, "candidate"), "yaw")))), "feasible")));
}

TEST(FrameEndTests, AFullStrengthOptimumAnswersDirectlyAndIsPolishedFromItsExactFacings) {
    REQUIRE_WORKER();
    Problem p = analytic("no-alarm");
    p.fallback_yaw = {0., 0.};
    FrameEnd f;
    const Value result = f.full_strength(p);
    const Value& record = key(result, "frameEnd");
    EXPECT_TRUE(json_eq(json(R"(["feasible", "direct", 0, 1])"),
                      seq({key(result, "status"), key(record, "method"), key(record, "tickSolves"),
                             key(record, "ipoptCalls")})));
    const Value point = relaxed(p).second;
    Array yaw;
    const Array& controls = items(key(point, "controls"));
    for (std::size_t t = 0; t < controls.size(); ++t)
        yaw.push_back(real(degrees(std::atan2(number(items(controls[t])[1]), number(items(controls[t])[0])) -
                                   p.base[t])));
    const Value answer = to_value(validate(p, nums(array(yaw))));
    ASSERT_EQ(1u, f.requests.size());
    const Value& polish = f.requests[0];
    EXPECT_TRUE(json_eq(key(answer, "yaw"), key(polish, "yaw")));
    EXPECT_FALSE(has(polish, "fallbackYaw"));
    EXPECT_TRUE(json_eq(key(answer, "objective"), key(record, "pushObjective")));
    assert_kept(p, result);
}

TEST(FrameEndTests, AShortPointIsPushedToFullStrengthThenPolished) {
    REQUIRE_WORKER();
    const Problem p = analytic("true-gap");
    FrameEnd f;
    const Value result = f.full_strength(p);
    const Value& record = key(result, "frameEnd");
    EXPECT_TRUE(json_eq(json(R"(["feasible", "push", 1])"),
                      seq({key(result, "status"), key(record, "method"), key(record, "ipoptCalls")})));
    EXPECT_GT(number(key(record, "tickSolves")), 0);
    // The polish did not beat the push, which is kept, and it started from the push answer's facings.
    ASSERT_FALSE(f.requests.empty());
    EXPECT_TRUE(json_eq(seq({text("tick_solver"), key(key(result, "candidate"), "yaw")}),
                      seq({key(result, "backend"), key(f.requests[0], "yaw")})));
    assert_kept(p, result);
}

TEST(FrameEndTests, APushThatBalancedLimitsLeaveAtZeroStillReachesFullStrength) {
    REQUIRE_WORKER();
    // Nothing tells +Z from -Z on the first tick, whose X is pinned.
    const Problem p = analytic("false-alarm");
    FrameEnd f;
    const Value result = f.full_strength(p);
    EXPECT_TRUE(json_eq(json(R"(["feasible", "push"])"),
                      seq({key(result, "status"), key(key(result, "frameEnd"), "method")})));
    EXPECT_NEAR(1., number(key(key(result, "candidate"), "objective")), 1e-2);
    assert_kept(p, result);
}

TEST(FrameEndTests, WithoutAFullStrengthAnswerIpoptStartsFromTheTurnedDiskFacings) {
    REQUIRE_WORKER();
    Problem p = analytic("false-alarm");
    p.fallback_yaw = {0., 0.};
    FrameEnd f;
    f.dispatch.services.deadline_at = [](const std::string& step) { return step == "push"; };  // before any answer
    const Value result = f.full_strength(p);
    const DiskDecision solved = disk_solve(spec(p), "candidate");
    const Candidate point = validate_controls(p, solved.controls.value());
    ASSERT_EQ(1u, f.requests.size());
    const Value& start = f.requests[0];
    EXPECT_TRUE(json_eq(seq({numbers(ipopt_seed(point.yaw)), json("[0.0, 0.0]")}),
                      seq({key(start, "yaw"), key(start, "fallbackYaw")})));
    EXPECT_TRUE(json_eq(json(R"(["feasible", "ipopt", "none", null])"),
                      seq({key(result, "status"), key(result, "backend"), key(key(result, "frameEnd"), "method"),
                             key(key(result, "frameEnd"), "pushObjective")})));
    assert_kept(p, result);
}

TEST(FrameEndTests, ASectorCertificateNeedsNoIpopt) {
    REQUIRE_WORKER();
    FrameEnd f;
    const Value result = f.full_strength(alarmed("quadrant"));
    EXPECT_TRUE(json_eq(json(R"(["unknown", "quadrant_infeasible", "quadrant", []])"),
                      seq({key(result, "status"), key(result, "termination"), key(key(result, "frameEnd"), "method"),
                             array(f.requests)})));
    EXPECT_EQ(1u, f.dispatch.cache.size());
}

TEST(FrameEndTests, ADecidedAnswerIsCached) {
    REQUIRE_WORKER();
    FrameEnd f;
    const Value first = f.full_strength(analytic("no-alarm"));
    f.requests.clear();
    const Value again = f.full_strength(analytic("no-alarm"));
    EXPECT_TRUE(json_eq(seq({key(first, "candidate"), json("[]")}), seq({key(again, "candidate"), array(f.requests)})));
    const Value& record = key(again, "frameEnd");
    EXPECT_TRUE(json_eq(json(R"({"cached": true, "ipoptCalls": 0, "tickSolves": 0})"),
                      object({{"cached", key(record, "cached")}, {"ipoptCalls", key(record, "ipoptCalls")},
                              {"tickSolves", key(record, "tickSolves")}})));
}

// ---- RejectedConfirmationTests

TEST(RejectedConfirmationTests, AnIpoptRejectionGovernsTheAlarmedRequest) {
    const NumericalResult rejected = unfinished("Infeasible_Problem_Detected");
    Dispatch d(false, [&](const Problem&, double, bool, const std::function<void(const Candidate&)>&) {
        return rejected;
    });
    const Value result = d(analytic("true-gap"), DispatchMode::confirmed, 1., false);
    EXPECT_TRUE(json_eq(json(R"(["unknown", "worker_finished", "Infeasible_Problem_Detected", null])"),
                      seq({key(result, "status"), key(result, "termination"), key(result, "workerStatus"),
                             key(result, "candidate")})));
    EXPECT_TRUE(json_eq(json("[null, false]"), seq({key(key(result, "confirmation"), "gap"),
                                                     key(key(result, "confirmation"), "material")})));
}

}  // namespace
}  // namespace pkc
