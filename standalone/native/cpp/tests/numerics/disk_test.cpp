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
#include "py_math.hpp"
#include "schema.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const std::set<std::string> kPrimalInfeasible = {"PrimalInfeasible", "AlmostPrimalInfeasible"};
const DiskLimits kDefaults;                                   // CAP, MAX_ITER, RETRY_CAP, RETRY_MAX_ITER
const double kAlarmFraction = RelaxedServices{}.alarm_fraction;  // ALARM_FRACTION
const double kMaterialGap = RelaxedServices{}.material_gap;      // MATERIAL_GAP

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

// tests/support/post_alarm.alarmed: one alarmed fixture request, prepared.
Value alarmed(const std::string& kind) {
    static const Value requests = key(test::fixture("post_alarm/alarmed-requests.json.gz"), "requests");
    return prepare_problem(object(with(fields(key(key(requests, kind), "problem")), "objectiveMode", text("configured"))));
}

// physics/angles.wrap; the native one is private to src/validation/numerical.cpp.
double wrap(double value) {
    value = std::fmod(value, 360);
    if (value > 180) value -= 360;
    if (value <= -180) value += 360;
    return value;
}

double number(const Value& v) { return num(v).value; }
bool flag(const Value& v) { return std::get<bool>(v.data); }
bool has(const Value& object_value, std::string_view name) { return get(fields(object_value), name) != nullptr; }
Value with_field(const Value& row, std::string_view name, Value v) { return object(with(fields(row), name, std::move(v))); }
Value without(const Value& row, std::string_view name) {
    Object out = fields(row);
    erase(out, name);
    return object(out);
}
double sense(const Value& p) { return as_text(key(key(p, "objective"), "sense")) == "MAX" ? 1 : -1; }

Value full_controls(const Value& p, const Value& yaw) {
    Array out;
    for (std::size_t t = 0; t < static_cast<std::size_t>(std::get<std::int64_t>(key(p, "ticks").data)); ++t) {
        const double m = number(items(key(p, "magnitude"))[t]), b = number(items(key(p, "base"))[t]);
        const double y = number(items(yaw)[t]);
        out.push_back(array({real(m * std::cos(b + radians(y))), real(m * std::sin(b + radians(y)))}));
    }
    return array(out);
}

// relaxed(problem): the strict spec solved at CAP, and its controls' replay (None without controls).
std::pair<Value, Value> relaxed(const Value& p) {
    const Value content = disk_spec(p, json("[]"), nullptr, true);
    const Value result = disk_cached_solve(content, kDefaults.cap, "candidate", kDefaults);
    const Value& controls = key(result, "controls");
    return {result, py_truthy(controls) ? validate_controls(p, controls) : kNull};
}

Value request(std::int64_t ticks, double magnitude, std::initializer_list<std::pair<const char*, Value>> changes = {}) {
    Object value = problem(ticks);
    put(value, "magnitude", array(repeated(ticks, real(magnitude))));
    for (const auto& [name, v] : changes) put(value, name, v);
    return prepare_problem(object(value));
}

Value spec(const Value& p, bool strict = true) { return disk_spec(p, json("[]"), nullptr, strict); }

Value cached_solve(const Value& content, double seconds, const DiskLimits& limits = kDefaults) {
    return disk_cached_solve(content, seconds, "candidate", limits);
}

// DiskProblem(...).run() is _attempt's verdict; these inputs never reach its exception branch.
Value attempt(const Value& content, const std::vector<DiskCut>& cuts = {},
              const std::optional<DiskLevel>& level = std::nullopt) {
    return DiskProblem(content, kDefaults.cap, kDefaults.max_iter, cuts, level).run();
}

// The IPOPT worker built beside the tests; without it the IPOPT tests skip, as Python's do without PKC_IPOPT_PYTHON.
std::string worker() {
    return (std::filesystem::path(executable_path("")).parent_path().parent_path() / "pkc_numerics_worker").string();
}
#define REQUIRE_WORKER() \
    if (!std::filesystem::exists(worker())) GTEST_SKIP() << "No pkc_numerics_worker to compare with IPOPT"

Value ipopt(const Value& p, double seconds, bool stop_on_feasible,
            const std::function<void(const Value&)>& on_incumbent = {}) {
    return solve_numerical(p, seconds, stop_on_feasible, worker(), {}, on_incumbent);
}

// RelaxedDispatch(gate=SimpleNamespace(cache={}), post_alarm=...): the gate's cache backs the services.
struct Dispatch {
    std::map<std::pair<std::string, std::string>, Value> cache;
    RelaxedServices services;

    Dispatch(bool pipeline, decltype(RelaxedServices::full) full, const DiskLimits& limits = kDefaults) {
        services.full = std::move(full);
        services.answer = [this](const std::string& kind, const std::string& fp) -> const Value* {
            auto found = cache.find({kind, fp});
            return found == cache.end() ? nullptr : &found->second;
        };
        services.remember = [this](const std::string& kind, const std::string& fp, const Value& result) {
            cache[{kind, fp}] = result;
        };
        services.limits = limits;
        services.pipeline = pipeline;
    }
    Dispatch(const Dispatch&) = delete;

    Value operator()(const Value& p, DispatchMode mode, double seconds, bool stop_on_feasible,
                     const std::function<void(const Value&)>& on_incumbent = {}) {
        return relaxed_dispatch(p, seconds, stop_on_feasible, mode, on_incumbent, services);
    }
};

struct WorkOnly {  // work.work_only(True) for the scope
    WorkOnly() { set_work_only(true); }
    ~WorkOnly() { set_work_only(false); }
};

// ---- ValidatorParityTests

void assert_parity(const Value& p, const Value& yaw) {
    const Value expected = validate(p, yaw);
    const Value actual = validate_controls(p, full_controls(p, yaw));
    std::set<std::string> names;
    for (const auto& [name, _] : fields(expected)) names.insert(name);
    for (const auto& [name, _] : fields(actual)) names.insert(name);
    for (const std::string& name : names)
        if (name != "yaw" && name != "controls") EXPECT_TRUE(py_eq(key(expected, name), key(actual, name))) << name;
    double worst = 0.;
    const Array &a = items(key(actual, "yaw")), &b = items(key(expected, "yaw"));
    ASSERT_FALSE(a.empty() || b.empty());  // Python's max() of no yaws raises
    for (std::size_t i = 0; i < std::min(a.size(), b.size()); ++i)
        worst = std::max(worst, std::fabs(wrap(number(a[i]) - number(b[i]))));
    EXPECT_LE(worst, 1e-9);
}

TEST(ValidatorParityTests, FullMagnitudeControlsReplayExactlyLikeTheirFacings) {
    int checked = 0;
    for (const char* name :
         {"real11-200.json.gz", "real11-400.json.gz", "real11-200-ladders.json.gz", "real11-400-ladders.json.gz"}) {
        SCOPED_TRACE(name);
        const Value p = prepare_problem(read(name));
        assert_parity(p, key(p, "yaw"));
        checked += 1;
    }
    const Value p = prepare_problem(read("real11-400.json.gz"));
    const Value warm = read("real11-400-warm-yaws.json.gz");
    for (const auto& [_, yaw] : fields(warm)) {
        assert_parity(p, yaw);
        checked += 1;
    }
    const Value archived = read("disk-real11.json.gz");
    for (const Value& row : items(key(archived, "rows"))) {
        if (!is_null(key(row, "stockYaw"))) {
            const Value q = prepare_problem(key(row, "request"));
            assert_parity(q, key(row, "stockYaw"));
            EXPECT_TRUE(py_truthy(key(validate_controls(q, full_controls(q, key(row, "stockYaw"))), "feasible")));
            checked += 1;
        }
    }
    EXPECT_EQ(20, checked);
}

TEST(ValidatorParityTests, TheSameDirectionWithLessAccelerationIsADifferentTrajectory) {
    const Value p = request(2, .1);
    const Value full = full_controls(p, json("[10.0, 20.0]"));
    Array half;
    for (const Value& c : items(full)) half.push_back(array({real(.5 * number(items(c)[0])), real(.5 * number(items(c)[1]))}));
    EXPECT_TRUE(py_eq(key(validate_controls(p, full), "yaw"), key(validate_controls(p, array(half)), "yaw")));
    EXPECT_FALSE(py_eq(key(validate_controls(p, full), "positions"), key(validate_controls(p, array(half)), "positions")));
}

TEST(ValidatorParityTests, AccelerationOutsideTheDiskIsInfeasible) {
    const Value p = request(2, .1);
    const Value controls = array({array({real(.1 + 2 * kReplayTolerance), real(0.)}), json("[0.0, 0.05]")});
    const Value checked = validate_controls(p, controls);
    EXPECT_FALSE(py_truthy(key(checked, "feasible")));
    EXPECT_TRUE(py_eq(text("acceleration_disk@0"), key(checked, "worstConstraint")));
    EXPECT_TRUE(py_truthy(key(validate_controls(p, json("[[0.1, 0.0], [0.0, 0.05]]")), "feasible")));
    EXPECT_THROW(validate_controls(p, json("[[0.1, 0.0]]")), std::invalid_argument);
}

// ---- ArchivedReal11Tests

TEST(ArchivedReal11Tests, ArchivedRequestsKeepTheirVerdictsAndBoundTheStockOptimum) {
    std::vector<std::string> verdicts;
    const Value archived = read("disk-real11.json.gz");
    for (const Value& row : items(key(archived, "rows"))) {
        const std::string hash = dumps(key(row, "problemHash"), true, true);
        const Value p = prepare_problem(key(row, "request"));
        const auto [result, candidate] = relaxed(p);
        verdicts.push_back(as_text(key(result, "outcome")));
        if (is_null(key(row, "stockObjective"))) {
            EXPECT_EQ("infeasible", as_text(key(result, "outcome"))) << hash;
            EXPECT_TRUE(kPrimalInfeasible.count(as_text(key(result, "status")))) << hash;
            continue;
        }
        EXPECT_TRUE(py_truthy(key(candidate, "feasible"))) << hash;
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
        const Value content = spec(prepare_problem(key(row, "request")));
        const Value result = cached_solve(content, kDefaults.cap);
        EXPECT_EQ("infeasible", as_text(key(result, "outcome"))) << id;
        EXPECT_TRUE(kPrimalInfeasible.count(as_text(key(result, "status")))) << id;
        const Value stripped = without(content, "objective");
        EXPECT_TRUE(kPrimalInfeasible.count(as_text(key(cached_solve(stripped, kDefaults.cap), "status")))) << id;
    }
}

// Not ported: test_a_status_neither_feasible_nor_a_limit_is_infeasible patches clarabel.DefaultSolver to return a
// NumericalError status; the native DiskProblem calls Clarabel.cpp directly, with no seam to substitute a status.

// ---- IpoptOracleTests

Value compare(const Value& p) {
    const auto [result, candidate] = relaxed(p);
    EXPECT_EQ("feasible", as_text(key(result, "outcome")));
    EXPECT_TRUE(py_truthy(key(candidate, "feasible")));
    // Seeded with the disk directions, as a production confirmation is.
    const Value full = ipopt(with_field(p, "yaw", key(candidate, "yaw")), 5, false);
    EXPECT_EQ("feasible", as_text(key(full, "status")));
    const double s = sense(p);
    EXPECT_GE(s * number(key(candidate, "objective")), s * number(key(key(full, "candidate"), "objective")) - 1e-7);
    // Without iterative refinement Clarabel's own states carry residuals of a few 1e-9 (research/clarabel-refinement).
    EXPECT_NEAR(number(key(result, "objective")), number(key(candidate, "objective")), 1e-8);
    if (number(items(disk_deficits(p, key(result, "controls")))[0]) <= kAlarmFraction)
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
    compare(request(3, .2, {{"contacts", json(R"([{"state": 2, "axis": 0, "plane": 0.35, "direction": 1}])")}}));
}

TEST(IpoptOracleTests, EqualityAndRelativeRows) {
    REQUIRE_WORKER();
    compare(request(3, .2, {{"walls", json(R"([{"mode": "Z", "t1": 2, "cmp": "EQ", "rhs": 0.5}])")}}));
    compare(request(3, .2,
                    {{"walls", json(R"([{"mode": "X", "t1": 2, "t2": 1, "op": "MINUS", "cmp": "LE", "rhs": 0.15}])")}}));
}

TEST(IpoptOracleTests, MinimizedAndCustomYawObjectives) {
    REQUIRE_WORKER();
    compare(request(3, .2, {{"objective", json(R"({"axis": "Z", "sense": "MIN", "tick": 3})")}}));
    compare(request(3, .2,
                    {{"objective", json(R"({"axis": "X", "sense": "MAX", "tick": 3, "customYaw": 30.0,
                                            "type": "POSITION"})")}}));
    compare(request(3, .2,
                    {{"objective", json(R"({"axis": "X", "sense": "MAX", "tick": 2, "customYaw": 30.0,
                                            "type": "MOTION"})")}}));
}

// ---- StartAndStatusTests

TEST(StartAndStatusTests, TranslatedStartHasTheSameRelativeAnswer) {
    const Value base = relaxed(request(2, .1)).first;
    const Value moved = relaxed(request(2, .1, {{"position", json("[100.0, -50.0]")}})).first;
    EXPECT_NEAR(number(key(moved, "objective")) - 100., number(key(base, "objective")), 1e-9);
}

TEST(StartAndStatusTests, IntervalStartIsFeasibleOnlyThroughItsInterval) {
    Object model = fields(json(R"({"ticks": 1, "position": [0.0, 0.0], "velocity": [0.0, 0.0], "magnitude": [0.1],
                                   "friction": [0.5], "threshold": 0.0,
                                   "walls": [{"mode": "X", "t1": 1, "cmp": "GE", "rhs": 1.0}], "contacts": []})"));
    EXPECT_EQ("infeasible", as_text(key(cached_solve(spec(object(model)), kDefaults.cap), "outcome")));
    put(model, "initialIntervals", json("[[0.85, -0.1], [0.95, 0.1], [0.0, 0.0], [0.0, 0.0]]"));
    EXPECT_EQ("feasible", as_text(key(cached_solve(spec(object(model)), kDefaults.cap), "outcome")));
}

TEST(StartAndStatusTests, UnreachableLandingBoxIsPrimalInfeasible) {
    const auto [result, candidate] =
        relaxed(request(2, .1, {{"walls", json(R"([{"mode": "X", "t1": 2, "cmp": "GE", "rhs": 5.0}])")}}));
    EXPECT_TRUE(py_eq(json(R"(["infeasible", null])"), array({key(result, "outcome"), candidate})));
    EXPECT_TRUE(kPrimalInfeasible.count(as_text(key(result, "status"))));
}

TEST(StartAndStatusTests, ALimitIsRetriedOnceWithHigherLimitsAndASecondLimitIsInfeasible) {
    const Value content = spec(request(4, .13, {{"walls", json(R"([{"mode": "Z", "t1": 3, "cmp": "LE", "rhs": 0.3}])")}}));
    DiskLimits one = kDefaults;
    one.max_iter = 1;  // mock.patch.object(disk, 'MAX_ITER', 1)
    const Value first = cached_solve(content, kDefaults.cap, one);
    EXPECT_TRUE(py_eq(json(R"(["feasible", true, false])"),
                      array({key(first, "outcome"), key(first, "retried"), key(first, "cached")})));
    EXPECT_TRUE(py_truthy(key(cached_solve(content, kDefaults.cap), "cached")));
    const Value other =
        spec(request(4, .13, {{"walls", json(R"([{"mode": "Z", "t1": 3, "cmp": "LE", "rhs": 0.29}])")}}));
    DiskLimits both = one;
    both.retry_max_iter = 1;
    const Value limited = cached_solve(other, kDefaults.cap, both);
    EXPECT_TRUE(py_eq(json(R"(["infeasible", "MaxIterations", true])"),
                      array({key(limited, "outcome"), key(limited, "status"), key(limited, "retried")})));
    EXPECT_TRUE(py_truthy(key(cached_solve(other, kDefaults.cap), "cached")));
}

TEST(StartAndStatusTests, AWorkOnlyRunLiftsTheTimeCapsAndKeepsTheIterationCaps) {
    const Value content =
        spec(request(4, .13, {{"walls", json(R"([{"mode": "Z", "t1": 3, "cmp": "LE", "rhs": 0.31}])")}}));
    DiskLimits tiny = kDefaults;  // CAP and RETRY_CAP patched to 1e-12; seconds=disk.CAP reads the patched CAP
    tiny.cap = tiny.retry_cap = 1e-12;
    const Value limited = cached_solve(content, tiny.cap, tiny);
    Value lifted, counted;
    {
        WorkOnly mode;
        lifted = cached_solve(content, tiny.cap, tiny);
        DiskLimits counted_limits = tiny;
        counted_limits.max_iter = counted_limits.retry_max_iter = 1;
        const Value other =
            spec(request(4, .13, {{"walls", json(R"([{"mode": "Z", "t1": 3, "cmp": "LE", "rhs": 0.32}])")}}));
        counted = cached_solve(other, tiny.cap, counted_limits);
    }
    // Leaving the mode empties the decided cache, which held the work-only verdict.
    const Value again = cached_solve(content, tiny.cap, tiny);
    EXPECT_TRUE(py_eq(json(R"(["infeasible", "MaxTime"])"), array({key(limited, "outcome"), key(limited, "status")})));
    EXPECT_TRUE(py_eq(json(R"(["feasible", false])"), array({key(lifted, "outcome"), key(lifted, "cached")})));
    EXPECT_TRUE(py_eq(json(R"(["infeasible", "MaxIterations"])"), array({key(counted, "outcome"), key(counted, "status")})));
    EXPECT_TRUE(py_eq(json(R"(["MaxTime", false])"), array({key(again, "status"), key(again, "cached")})));
}

TEST(StartAndStatusTests, CutAndLevelRows) {
    const Value content = spec(request(1, .1));
    const Value free = attempt(content);
    EXPECT_NEAR(number(items(items(key(free, "controls"))[0])[0]), .1, 1e-7);
    // -a_x >= .05 excludes the free optimum's direction; the tick ends on the cut.
    const Value cut = attempt(content, {DiskCut{0, -1., 0., .05}});
    EXPECT_NEAR(number(items(items(key(cut, "controls"))[0])[0]), -.05, 1e-7);
    const Value stripped = without(content, "objective");
    const double objective = number(key(free, "objective"));
    for (const auto& [s, v, outcome] : {std::tuple{"MAX", objective + .01, "infeasible"},
                                        std::tuple{"MAX", objective - .01, "feasible"},
                                        std::tuple{"MIN", objective - .3, "infeasible"},
                                        std::tuple{"MIN", objective - .1, "feasible"}}) {
        const DiskLevel level{with_field(key(content, "objective"), "sense", text(s)), v};
        const Value result = attempt(stripped, {}, level);
        EXPECT_EQ(outcome, as_text(key(result, "outcome"))) << s << " " << v;
    }
}

TEST(StartAndStatusTests, UnsupportedRequestsHaveNoSpec) {
    EXPECT_TRUE(is_null(spec(request(2, .1, {{"threshold", real(.005)}}))));
    const Value facing = json(R"([{"mode": "F", "t1": 0, "cmp": "EQ", "rhs": 90.0}])");
    EXPECT_TRUE(is_null(spec(request(2, .1, {{"walls", facing}}))));
    const Value screened = spec(request(2, .1, {{"walls", facing}}), false);
    EXPECT_TRUE(py_eq(json("[]"), key(screened, "rows")));
}

// ---- DispatchTests

struct Dispatched {
    Value result;
    std::vector<bool> calls;
    std::vector<Value> incumbents;
};

Dispatched dispatch(const Value& p, bool stop_on_feasible = false, const DiskLimits& limits = kDefaults) {
    Dispatched out;
    Dispatch d(true,
               [&](const Value&, double, bool stop, const std::function<void(const Value&)>&) {
                   out.calls.push_back(stop);
                   return json(R"({"status": "unknown", "feasible": false, "candidate": null,
                                   "termination": "worker_finished", "workerLaunched": true,
                                   "workerStatus": "Solve_Succeeded"})");
               },
               limits);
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
    const Value p = request(3, .2, {{"walls", json(R"([{"mode": "Z", "t1": 2, "cmp": "LE", "rhs": 0.1}])")}});
    const auto [result, calls, incumbents] = dispatch(p);
    EXPECT_TRUE(py_eq(json(R"(["feasible", "clarabel", "disk_finished", false])"),
                      seq({key(result, "status"), key(result, "backend"), key(result, "termination"),
                             key(result, "workerLaunched")})));
    EXPECT_TRUE(calls.empty());
    const Value& candidate = key(result, "candidate");
    EXPECT_TRUE(py_eq(text("relaxed_disk"), key(candidate, "model")));
    EXPECT_TRUE(py_eq(key(validate_controls(p, key(candidate, "controls")), "positions"), key(candidate, "positions")));
    EXPECT_TRUE(py_eq(array({candidate}), array(incumbents)));
    EXPECT_TRUE(py_eq(text(fingerprint(p)), key(result, "problemHash")));
}

Value analytic(const std::string& name);

TEST(DispatchTests, TheLoopSolveReturnsAnAlarmedOptimumRelaxed) {
    // The repair loop's confirmation walk, not the dispatch, decides whether to confirm it.
    const auto [result, calls, incumbents] = dispatch(analytic("true-gap"));
    EXPECT_TRUE(py_eq(json(R"(["clarabel", "relaxed_disk", []])"),
                      seq({key(result, "backend"), key(key(result, "candidate"), "model"), calls_value(calls)})));
    EXPECT_TRUE(py_eq(json("[0]"), key(key(result, "disk"), "alarmTicks")));
    EXPECT_FALSE(has(result, "confirmation"));
    EXPECT_TRUE(py_eq(array({key(result, "candidate")}), array(incumbents)));
}

TEST(DispatchTests, RelaxedInfeasibleRequestsAreUnknownWithoutIpopt) {
    const auto [result, calls, incumbents] =
        dispatch(request(2, .1, {{"walls", json(R"([{"mode": "X", "t1": 2, "cmp": "GE", "rhs": 5.0}])")}}));
    EXPECT_TRUE(py_eq(json(R"(["unknown", "disk_finished", null, []])"),
                      seq({key(result, "status"), key(result, "termination"), key(result, "candidate"),
                             calls_value(calls)})));
    EXPECT_TRUE(kPrimalInfeasible.count(as_text(key(result, "workerStatus"))));
}

TEST(DispatchTests, IpoptDecidesOnlyUnsupportedRequests) {
    {
        const auto [result, calls, incumbents] = dispatch(request(2, .1, {{"threshold", real(.005)}}));
        EXPECT_TRUE(py_eq(json(R"(["ipopt", "unsupported", [false]])"),
                          seq({key(result, "backend"), key(result, "fallback"), calls_value(calls)})));
    }
    {
        DiskLimits one = kDefaults;
        one.max_iter = one.retry_max_iter = 1;
        const auto [result, calls, incumbents] =
            dispatch(request(4, .17, {{"walls", json(R"([{"mode": "X", "t1": 3, "cmp": "LE", "rhs": 0.6}])")}}),
                     true, one);
        EXPECT_TRUE(py_eq(json(R"(["unknown", "clarabel", "MaxIterations", []])"),
                          seq({key(result, "status"), key(result, "backend"), key(result, "workerStatus"),
                                 calls_value(calls)})));
    }
    // Not ported: the third case patches disk.solve to return controls outside the disk ('disk_rejected'); the native
    // dispatch calls disk_cached_solve directly, with no seam to substitute its result.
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
Value analytic(const std::string& name) {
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

Value alarm(const Value& jumps, const Value& shortfall) {
    const Value p = object({{"ticks", integer_value(3)}, {"vertical", object({{"jumpVelocity", jumps}})},
                            {"movement", json(R"({"ground": [true, true, true]})")}});
    return alarm_ticks(p, shortfall, kAlarmFraction);
}

TEST(AlarmTickTests, OnlyJumpTicksMoreThanTheFractionShortAlarm) {
    EXPECT_TRUE(py_eq(json("[0, 2]"), alarm(json("[0.42, null, 0.42]"), json("[0.5, 0.5, 0.5]"))));
    EXPECT_TRUE(py_eq(json("[2]"), alarm(json("[0.42, null, 0.42]"), array({real(kAlarmFraction), real(.5), real(.11)}))));
}

TEST(AlarmTickTests, WithoutAVerticalScheduleNothingAlarms) {
    EXPECT_TRUE(py_eq(json("[]"), alarm_ticks(json(R"({"ticks": 2})"), json("[1.0, 1.0]"), kAlarmFraction)));
}

// ---- ConfirmationTests: RelaxedDispatch(post_alarm='ipopt') with IPOPT counted.

struct Confirming {
    std::vector<bool> calls;
    Dispatch dispatch;
    explicit Confirming(bool pipeline = false)
        : dispatch(pipeline, [this](const Value& p, double seconds, bool stop,
                                    const std::function<void(const Value&)>& on_incumbent) {
              calls.push_back(stop);
              return ipopt(p, seconds, stop, on_incumbent);
          }) {}
    Value confirmed(const Value& p, bool stop_on_feasible = false, std::vector<Value>* incumbents = nullptr) {
        std::function<void(const Value&)> on_incumbent;
        if (incumbents) on_incumbent = [incumbents](const Value& c) { incumbents->push_back(c); };
        return dispatch(p, DispatchMode::confirmed, 5., stop_on_feasible, on_incumbent);
    }
};

TEST(ConfirmationTests, AGenuineGapIsConfirmedAndLaterRequestsStayRelaxed) {
    REQUIRE_WORKER();
    Confirming c;
    std::vector<Value> incumbents;
    Value result = c.confirmed(analytic("true-gap"), false, &incumbents);
    const Value confirmation = key(result, "confirmation");
    EXPECT_TRUE(py_eq(json(R"(["ipopt", "feasible", [false]])"),
                      seq({key(result, "backend"), key(result, "status"), calls_value(c.calls)})));
    EXPECT_FALSE(has(key(result, "candidate"), "model"));
    EXPECT_TRUE(py_eq(array({key(result, "candidate")}), array(incumbents)));
    EXPECT_TRUE(py_eq(key(key(result, "candidate"), "objective"), key(confirmation, "ipoptObjective")));
    EXPECT_TRUE(py_eq(real(number(key(confirmation, "diskObjective")) - number(key(key(result, "candidate"), "objective"))),
                      key(confirmation, "gap")));
    EXPECT_GT(number(key(confirmation, "gap")), kMaterialGap);
    EXPECT_TRUE(py_truthy(key(confirmation, "material")));
    // A gap only describes its own request: the next one is solved relaxed and alarms on its own.
    result = c.confirmed(analytic("no-alarm"));
    EXPECT_TRUE(py_eq(json(R"(["clarabel", "relaxed_disk"])"),
                      seq({key(result, "backend"), key(key(result, "candidate"), "model")})));
}

TEST(ConfirmationTests, AFalseAlarmIsConfirmedWithoutAMaterialGap) {
    REQUIRE_WORKER();
    Confirming c;
    const Value result = c.confirmed(analytic("false-alarm"));
    EXPECT_GT(number(key(key(result, "disk"), "peakRelativeDeficit")), kAlarmFraction);
    EXPECT_TRUE(py_eq(json(R"(["ipopt", "feasible", [false]])"),
                      seq({key(result, "backend"), key(result, "status"), calls_value(c.calls)})));
    EXPECT_LE(number(key(key(result, "confirmation"), "gap")), kMaterialGap);
    EXPECT_FALSE(py_truthy(key(key(result, "confirmation"), "material")));
}

TEST(ConfirmationTests, FullStrengthOptimaAndFeasibilityRequestsNeverCallIpopt) {
    REQUIRE_WORKER();
    {
        Confirming c;
        const Value result = c.confirmed(analytic("no-alarm"));
        EXPECT_TRUE(py_eq(json(R"(["clarabel", []])"), seq({key(result, "backend"), calls_value(c.calls)})));
    }
    {
        // Without a jump the same shortfall is not an alarm.
        Object walking = fields(analytic("true-gap"));
        put(walking, "vertical", with_field(at(walking, "vertical"), "jumpVelocity", json("[null]")));
        Confirming c;
        const Value result = c.confirmed(object(walking));
        EXPECT_GT(number(key(key(result, "disk"), "peakRelativeDeficit")), kAlarmFraction);
        EXPECT_TRUE(py_eq(json(R"(["clarabel", [], []])"),
                          seq({key(result, "backend"), key(key(result, "disk"), "alarmTicks"), calls_value(c.calls)})));
    }
    {
        Confirming c;
        const Value result = c.confirmed(analytic("true-gap"), true);
        EXPECT_TRUE(py_eq(json(R"(["clarabel", "relaxed_disk", []])"),
                          seq({key(result, "backend"), key(key(result, "candidate"), "model"), calls_value(c.calls)})));
        EXPECT_GT(number(key(key(result, "disk"), "peakRelativeDeficit")), kAlarmFraction);
    }
}

TEST(ConfirmationTests, AMinimizedGapKeepsItsSign) {
    REQUIRE_WORKER();
    Object p = fields(analytic("true-gap"));
    Array walls = items(at(p, "walls"));
    walls[1] = with_field(walls[1], "cmp", text("GE"));
    put(p, "walls", array(walls));
    put(p, "objective", with_field(at(p, "objective"), "sense", text("MIN")));
    put(p, "yaw", json("[0.0]"));
    Confirming c;
    const Value result = c.confirmed(object(p));
    const Value confirmation = key(result, "confirmation");
    EXPECT_TRUE(py_eq(real(number(key(key(result, "candidate"), "objective")) - number(key(confirmation, "diskObjective"))),
                      key(confirmation, "gap")));
    EXPECT_TRUE(py_truthy(key(confirmation, "material")));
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
    EXPECT_TRUE(py_eq(json("[[false], []]"), seq({calls_value(calls), calls_value(c.calls)})));
    EXPECT_TRUE(py_eq(json("[false, true]"), seq({key(key(first, "confirmation"), "cached"),
                                                    key(key(second, "confirmation"), "cached")})));
    EXPECT_FALSE(py_truthy(key(second, "workerLaunched")));
    EXPECT_TRUE(py_eq(key(first, "candidate"), key(second, "candidate")));
    EXPECT_TRUE(py_eq(array({key(second, "candidate")}), array(incumbents)));
}

// ---- FrameEndTests: RelaxedDispatch(post_alarm='pipeline').full_strength with IPOPT recorded.

struct FrameEnd {
    std::vector<Value> requests;
    Dispatch dispatch;
    FrameEnd()
        : dispatch(true, [this](const Value& p, double seconds, bool stop,
                                const std::function<void(const Value&)>& on_incumbent) {
              requests.push_back(p);
              return ipopt(p, seconds, stop, on_incumbent);
          }) {}
    Value full_strength(const Value& p) { return dispatch(p, DispatchMode::full_strength, 5., false); }
};

void assert_kept(const Value& p, const Value& result) {
    // The better of the push answer and IPOPT's, a physical point the validator accepts.
    const Value& record = key(result, "frameEnd");
    const double s = sense(p);
    std::optional<double> kept;
    for (const char* name : {"pushObjective", "ipoptObjective"}) {
        const Value& v = key(record, name);
        if (!is_null(v) && (!kept || s * number(v) > s * *kept)) kept = number(v);
    }
    ASSERT_TRUE(kept.has_value());
    EXPECT_TRUE(py_eq(real(*kept), key(key(result, "candidate"), "objective")));
    EXPECT_FALSE(has(key(result, "candidate"), "model"));
    EXPECT_TRUE(py_truthy(key(validate(p, key(key(result, "candidate"), "yaw")), "feasible")));
}

TEST(FrameEndTests, AFullStrengthOptimumAnswersDirectlyAndIsPolishedFromItsExactFacings) {
    REQUIRE_WORKER();
    const Value p = with_field(analytic("no-alarm"), "fallbackYaw", json("[0.0, 0.0]"));
    FrameEnd f;
    const Value result = f.full_strength(p);
    const Value& record = key(result, "frameEnd");
    EXPECT_TRUE(py_eq(json(R"(["feasible", "direct", 0, 1])"),
                      seq({key(result, "status"), key(record, "method"), key(record, "clarabelSolves"),
                             key(record, "ipoptCalls")})));
    const Value point = relaxed(p).second;
    Array yaw;
    const Array &controls = items(key(point, "controls")), &base = items(key(p, "base"));
    for (std::size_t t = 0; t < controls.size(); ++t)
        yaw.push_back(real(degrees(std::atan2(number(items(controls[t])[1]), number(items(controls[t])[0])) -
                                   number(base[t]))));
    const Value answer = validate(p, array(yaw));
    ASSERT_EQ(1u, f.requests.size());
    const Value& polish = f.requests[0];
    EXPECT_TRUE(py_eq(key(answer, "yaw"), key(polish, "yaw")));
    EXPECT_FALSE(has(polish, "fallbackYaw"));
    EXPECT_TRUE(py_eq(key(answer, "objective"), key(record, "pushObjective")));
    assert_kept(p, result);
}

TEST(FrameEndTests, AShortPointIsPushedToFullStrengthThenPolished) {
    REQUIRE_WORKER();
    const Value p = analytic("true-gap");
    FrameEnd f;
    const Value result = f.full_strength(p);
    const Value& record = key(result, "frameEnd");
    EXPECT_TRUE(py_eq(json(R"(["feasible", "push", 1])"),
                      seq({key(result, "status"), key(record, "method"), key(record, "ipoptCalls")})));
    EXPECT_GT(number(key(record, "clarabelSolves")), 0);
    // The polish did not beat the push, which is kept, and it started from the push answer's facings.
    ASSERT_FALSE(f.requests.empty());
    EXPECT_TRUE(py_eq(seq({text("clarabel"), key(key(result, "candidate"), "yaw")}),
                      seq({key(result, "backend"), key(f.requests[0], "yaw")})));
    assert_kept(p, result);
}

TEST(FrameEndTests, WithoutAFullStrengthAnswerIpoptStartsFromTheTurnedDiskFacings) {
    REQUIRE_WORKER();
    const Value p = with_field(analytic("false-alarm"), "fallbackYaw", json("[0.0, 0.0]"));
    FrameEnd f;
    const Value result = f.full_strength(p);
    const Value point = relaxed(p).second;
    ASSERT_EQ(1u, f.requests.size());
    const Value& start = f.requests[0];
    EXPECT_TRUE(py_eq(seq({ipopt_seed(key(point, "yaw")), json("[0.0, 0.0]")}),
                      seq({key(start, "yaw"), key(start, "fallbackYaw")})));
    EXPECT_TRUE(py_eq(json(R"(["feasible", "ipopt", "none", null])"),
                      seq({key(result, "status"), key(result, "backend"), key(key(result, "frameEnd"), "method"),
                             key(key(result, "frameEnd"), "pushObjective")})));
    assert_kept(p, result);
}

TEST(FrameEndTests, ASectorCertificateNeedsNoIpopt) {
    REQUIRE_WORKER();
    FrameEnd f;
    const Value result = f.full_strength(alarmed("quadrant"));
    EXPECT_TRUE(py_eq(json(R"(["unknown", "quadrant_infeasible", "quadrant", []])"),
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
    EXPECT_TRUE(py_eq(seq({key(first, "candidate"), json("[]")}), seq({key(again, "candidate"), array(f.requests)})));
    const Value& record = key(again, "frameEnd");
    EXPECT_TRUE(py_eq(json(R"({"cached": true, "ipoptCalls": 0, "clarabelSolves": 0})"),
                      object({{"cached", key(record, "cached")}, {"ipoptCalls", key(record, "ipoptCalls")},
                              {"clarabelSolves", key(record, "clarabelSolves")}})));
}

// ---- RejectedConfirmationTests

TEST(RejectedConfirmationTests, AnIpoptRejectionGovernsTheAlarmedRequest) {
    const Value rejected = json(R"({"status": "unknown", "feasible": false, "candidate": null,
                                    "termination": "worker_finished", "workerLaunched": true,
                                    "workerStatus": "Infeasible_Problem_Detected"})");
    Dispatch d(false, [&](const Value&, double, bool, const std::function<void(const Value&)>&) { return rejected; });
    const Value result = d(analytic("true-gap"), DispatchMode::confirmed, 1., false);
    EXPECT_TRUE(py_eq(json(R"(["unknown", "worker_finished", "Infeasible_Problem_Detected", null])"),
                      seq({key(result, "status"), key(result, "termination"), key(result, "workerStatus"),
                             key(result, "candidate")})));
    EXPECT_TRUE(py_eq(json("[null, false]"), seq({key(key(result, "confirmation"), "gap"),
                                                     key(key(result, "confirmation"), "material")})));
}

}  // namespace
}  // namespace pkc
