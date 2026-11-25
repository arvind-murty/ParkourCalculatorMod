#include "pkc/numerics/post_alarm.hpp"

#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/numerics/disk.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"
#include "schema.hpp"
#include "support/numerics.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::alarmed;
using test::json;
using test::key;
using test::py_eq;

// The study's answers (research/ipopt-seeds 1a5dcb53, configuration "O2 + no iterative refinement"); this source's
// disk points differ by its contact margin, so answers agree to solver precision.
const std::map<std::string, double> kStudy = {
    {"push", -385.9620712857143}, {"probe", -385.3082456476679}, {"race", 754.6023070789445}};
// IPOPT's answers to the requests the pipeline now answers without it: the study's production-seed and polish calls,
// and on shortTick a start with tick 69 reversed (research/post-alarm/README.md#seed-bench).
const std::map<std::string, double> kIpopt = {
    {"prodSeed", -385.96199530132577}, {"polish", 496.51754119429324}, {"shortTick", 754.6119201657268}};
const double kG = 1e-2;  // post_alarm.G; the native G is private to src/numerics/post_alarm.cpp

double number(const Value& v) { return num(v).value; }
bool has(const Value& object_value, std::string_view name) { return get(fields(object_value), name) != nullptr; }
Value seq(std::initializer_list<Value> values) { return array(Array(values)); }

// RelaxedDispatch(gate=SimpleNamespace(cache={}), post_alarm='pipeline') with numerics.solver.solve patched to fail.
struct Gate {
    std::map<std::pair<std::string, std::string>, Value> cache;
    RelaxedServices services;

    Gate() {
        services.full = [](const Value&, double, bool, const std::function<void(const Value&)>&) -> Value {
            ADD_FAILURE() << "IPOPT was called";
            throw std::logic_error("IPOPT was called");
        };
        services.answer = [this](const std::string& kind, const std::string& fp) -> const Value* {
            auto found = cache.find({kind, fp});
            return found == cache.end() ? nullptr : &found->second;
        };
        services.remember = [this](const std::string& kind, const std::string& fp, const Value& result) {
            cache[{kind, fp}] = result;
        };
        services.pipeline = true;
    }
    Gate(const Gate&) = delete;
};

std::pair<Value, std::vector<Value>> confirm(const Value& p, Gate& gate, double seconds = 20.) {
    std::vector<Value> incumbents;
    const Value result = relaxed_dispatch(p, seconds, false, DispatchMode::confirmed,
                                          [&](const Value& c) { incumbents.push_back(c); }, gate.services);
    return {result, incumbents};
}

std::pair<Value, std::vector<Value>> confirm(const Value& p, double seconds = 20.) {
    Gate gate;
    return confirm(p, gate, seconds);
}

void assert_answer(const Value& p, const Value& result, const std::string& method, const std::string& termination,
                   double reference, double delta) {
    const Value& confirmation = key(result, "confirmation");
    EXPECT_TRUE(py_eq(seq({text("feasible"), text(termination), text(method), text("clarabel")}),
                      seq({key(result, "status"), key(result, "termination"), key(confirmation, "method"),
                           key(result, "backend")})));
    EXPECT_NEAR(number(key(key(result, "candidate"), "objective")), reference, delta);
    EXPECT_TRUE(py_eq(key(key(result, "candidate"), "objective"), key(confirmation, "ipoptObjective")));
    EXPECT_TRUE(py_eq(integer_value(0), key(confirmation, "ipoptCalls")));
    EXPECT_FALSE(has(key(result, "candidate"), "model"));
    EXPECT_TRUE(py_truthy(key(validate(p, key(key(result, "candidate"), "yaw")), "feasible")));
}

TEST(PipelineTests, APushAnswerIsConfirmedOnceAndCached) {
    const Value p = alarmed("push");
    Gate gate;
    const auto [result, incumbents] = confirm(p, gate);
    const Value again = confirm(p, gate).first;
    assert_answer(p, result, "push", "post_alarm_push", kStudy.at("push"), 1e-6);
    EXPECT_GT(number(key(key(result, "confirmation"), "clarabelSolves")), 0);
    EXPECT_TRUE(py_eq(array({key(result, "candidate")}), array(incumbents)));
    EXPECT_TRUE(py_eq(key(result, "candidate"), key(again, "candidate")));
    const Value& c = key(again, "confirmation");
    EXPECT_TRUE(py_eq(json(R"({"cached": true, "ipoptCalls": 0, "clarabelSolves": 0})"),
                      object({{"cached", key(c, "cached")}, {"ipoptCalls", key(c, "ipoptCalls")},
                              {"clarabelSolves", key(c, "clarabelSolves")}})));
}

TEST(PipelineTests, AnAnswerFarBelowTheBoundIsImprovedByObjectiveCutProbes) {
    const Value p = alarmed("probe");
    const Value result = confirm(p).first;
    assert_answer(p, result, "probe", "post_alarm_probe", kStudy.at("probe"), 1e-6);
    EXPECT_GE(number(key(key(result, "confirmation"), "probes")), 1);
}

TEST(PipelineTests, ASectorCertificateRejectsAndIsCached) {
    Gate gate;
    const auto [result, incumbents] = confirm(alarmed("quadrant"), gate);
    EXPECT_TRUE(py_eq(json(R"(["unknown", "quadrant_infeasible", null, []])"),
                      seq({key(result, "status"), key(result, "termination"), key(result, "candidate"),
                           array(incumbents)})));
    EXPECT_TRUE(py_eq(text("infeasible"), key(key(result, "confirmation"), "quadrant")));
    EXPECT_EQ(1u, gate.cache.size());
}

TEST(PipelineTests, AReversalCutReachesTheOtherBasin) {
    const Value p = alarmed("race");
    const Value result = confirm(p).first;
    // The study finished its best 2 candidates; this race stops at the first screened answer, within G of it.
    assert_answer(p, result, "race", "post_alarm_race", kStudy.at("race"), kG);
    EXPECT_TRUE(py_eq(integer_value(81), key(key(result, "confirmation"), "reversalTick")));
}

TEST(PipelineTests, TheRaceReversesTheMostShortTickOfAnyKind) {
    const Value p = alarmed("shortTick");
    EXPECT_TRUE(is_null(items(key(key(p, "vertical"), "jumpVelocity"))[69]));
    const Value result = confirm(p).first;
    assert_answer(p, result, "race", "post_alarm_race", kIpopt.at("shortTick"), kG);
    EXPECT_TRUE(py_eq(integer_value(69), key(key(result, "confirmation"), "reversalTick")));
}

TEST(PipelineTests, ADecayingPushAnswersWhatIpoptAnswered) {
    for (const char* kind : {"prodSeed", "polish"}) {
        SCOPED_TRACE(std::string("kind=") + kind);
        const Value p = alarmed(kind);
        const Value result = confirm(p).first;
        assert_answer(p, result, "decay", "post_alarm_decay", kIpopt.at(kind), kG);
    }
}

TEST(PipelineTests, AMinimizedObjectiveNeverBeatsItsBound) {
    Object p = fields(alarmed("probe"));
    put(p, "objective", object(with(fields(at(p, "objective")), "sense", text("MIN"))));
    const Value result = confirm(object(p)).first;
    EXPECT_TRUE(py_eq(text("feasible"), key(result, "status")));
    const double gap = number(key(key(result, "confirmation"), "gap"));
    EXPECT_TRUE(0 <= gap && gap <= kG) << gap;
    EXPECT_GE(number(key(key(result, "candidate"), "objective")), number(key(key(result, "disk"), "objective")));
}

TEST(PipelineTests, TheDeadlineLeavesTheRequestUndecidedAndUncached) {
    // The Python test passes only after test_a_sector_certificate_rejects_and_is_cached has put this request's relaxed
    // solve in the process-wide decided cache (alone it ends 'disk_finished'); ctest runs each test alone, so prime it.
    disk_cached_solve(disk_spec(alarmed("quadrant"), json("[]"), nullptr, true), 20., "candidate", DiskLimits{});
    Gate gate;
    const Value result = confirm(alarmed("quadrant"), gate, 1e-3).first;
    EXPECT_TRUE(py_eq(json(R"(["unknown", "time_limit"])"), seq({key(result, "status"), key(result, "termination")})));
    EXPECT_TRUE(gate.cache.empty());
}

TEST(PipelineTests, TheDeadlineKeepsTheAnswerFoundBeforeIt) {
    // The Python patched _Pipeline.probes to raise _Stop('time_limit'); natively the deadline passes on entering probes.
    Gate gate;
    gate.services.deadline_at = [](const std::string& step) { return step == "probes"; };
    const Value result = confirm(alarmed("probe"), gate).first;
    EXPECT_TRUE(py_eq(json(R"(["feasible", "post_alarm_push", "push"])"),
                      seq({key(result, "status"), key(result, "termination"), key(key(result, "confirmation"), "method")})));
    EXPECT_LT(number(key(key(result, "candidate"), "objective")), kStudy.at("probe"));
}
// Not ported: test_post_alarm_is_ipopt_or_pipeline checks the Python RelaxedDispatch constructor's string argument;
// natively the choice is the bool RelaxedServices::pipeline, which has no invalid value.

const std::pair<double, double>& sector(const Sectors& sectors, std::int64_t tick) {
    for (const auto& [t, bounds] : sectors)
        if (t == tick) return bounds;
    throw std::out_of_range("KeyError: " + std::to_string(tick));
}

TEST(SectorTests, SectorChildrenSplitIntoQuadrantsThenHalves) {
    const std::vector<Sectors> quadrants = sector_children({}, 3, {1., 0.});
    EXPECT_EQ(4u, quadrants.size());
    EXPECT_EQ((std::pair<double, double>{-M_PI / 4, M_PI / 4}), sector(quadrants[0], 3));
    const std::vector<Sectors> halves = sector_children(quadrants[0], 3, {1., 0.});
    std::vector<std::pair<double, double>> bounds;
    for (const Sectors& h : halves) bounds.push_back(sector(h, 3));
    EXPECT_EQ((std::vector<std::pair<double, double>>{{-M_PI / 4, 0.}, {0., M_PI / 4}}), bounds);
}

}  // namespace
}  // namespace pkc
