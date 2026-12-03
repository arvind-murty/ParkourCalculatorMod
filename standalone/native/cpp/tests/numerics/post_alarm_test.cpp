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
using test::json_eq;

// The study's answers (research/ipopt-seeds 1a5dcb53, configuration "O2 + no iterative refinement"); this source's
// disk points differ by its contact margin, so answers agree to solver precision.
const std::map<std::string, double> kStudy = {
    {"push", -385.9620712857143}, {"probe", -385.3082456476679}, {"race", 754.6023070789445}};
// IPOPT's answers to the requests the pipeline now answers without it: the study's production-seed and polish calls,
// and on shortTick a start with tick 69 reversed (research/post-alarm/README.md#seed-bench).
const std::map<std::string, double> kIpopt = {
    {"prodSeed", -385.96199530132577}, {"polish", 496.51754119429324}, {"shortTick", 754.6119201657268}};
const double kG = 1e-2;  // post_alarm.G; the native G is private to src/numerics/post_alarm.cpp

using test::number;
bool has(const Value& object_value, std::string_view name) { return get(fields(object_value), name) != nullptr; }
Value seq(std::initializer_list<Value> values) { return array(Array(values)); }

// The relaxed dispatch with the post-alarm pipeline, an empty answer cache and a full solve that fails if called.
struct Gate {
    std::map<std::pair<std::string, std::string>, NumericalResult> cache;
    RelaxedServices services;

    Gate() {
        services.full = [](const Problem&, double, bool,
                           const std::function<void(const Candidate&)>&) -> NumericalResult {
            ADD_FAILURE() << "IPOPT was called";
            throw std::logic_error("IPOPT was called");
        };
        services.answer = [this](const std::string& kind, const std::string& fp) -> const NumericalResult* {
            auto found = cache.find({kind, fp});
            return found == cache.end() ? nullptr : &found->second;
        };
        services.remember = [this](const std::string& kind, const std::string& fp, const NumericalResult& result) {
            cache[{kind, fp}] = result;
        };
        services.pipeline = true;
    }
    Gate(const Gate&) = delete;
};

std::pair<Value, std::vector<Value>> confirm(const Problem& p, Gate& gate, double seconds = 20.) {
    std::vector<Value> incumbents;
    const Value result = to_value(relaxed_dispatch(p, seconds, false, DispatchMode::confirmed,
                                                   [&](const Candidate& c) { incumbents.push_back(to_value(c)); },
                                                   gate.services));
    return {result, incumbents};
}

std::pair<Value, std::vector<Value>> confirm(const Problem& p, double seconds = 20.) {
    Gate gate;
    return confirm(p, gate, seconds);
}

void assert_answer(const Problem& p, const Value& result, const std::string& method, const std::string& termination,
                   double reference, double delta) {
    const Value& confirmation = key(result, "confirmation");
    EXPECT_TRUE(json_eq(seq({text("feasible"), text(termination), text(method), text("clarabel")}),
                      seq({key(result, "status"), key(result, "termination"), key(confirmation, "method"),
                           key(result, "backend")})));
    EXPECT_NEAR(number(key(key(result, "candidate"), "objective")), reference, delta);
    EXPECT_TRUE(json_eq(key(key(result, "candidate"), "objective"), key(confirmation, "ipoptObjective")));
    EXPECT_TRUE(json_eq(integer_value(0), key(confirmation, "ipoptCalls")));
    EXPECT_FALSE(has(key(result, "candidate"), "model"));
    EXPECT_TRUE(is_truthy(key(to_value(validate(p, nums(key(key(result, "candidate"), "yaw")))), "feasible")));
}

TEST(PipelineTests, APushAnswerIsConfirmedOnceAndCached) {
    const Problem p = alarmed("push");
    Gate gate;
    const auto [result, incumbents] = confirm(p, gate);
    const Value again = confirm(p, gate).first;
    assert_answer(p, result, "push", "post_alarm_push", kStudy.at("push"), 1e-6);
    EXPECT_GT(number(key(key(result, "confirmation"), "clarabelSolves")), 0);
    EXPECT_TRUE(json_eq(array({key(result, "candidate")}), array(incumbents)));
    EXPECT_TRUE(json_eq(key(result, "candidate"), key(again, "candidate")));
    const Value& c = key(again, "confirmation");
    EXPECT_TRUE(json_eq(json(R"({"cached": true, "ipoptCalls": 0, "clarabelSolves": 0})"),
                      object({{"cached", key(c, "cached")}, {"ipoptCalls", key(c, "ipoptCalls")},
                              {"clarabelSolves", key(c, "clarabelSolves")}})));
}

TEST(PipelineTests, AnAnswerFarBelowTheBoundIsImprovedByObjectiveCutProbes) {
    const Problem p = alarmed("probe");
    const Value result = confirm(p).first;
    assert_answer(p, result, "probe", "post_alarm_probe", kStudy.at("probe"), 1e-6);
    EXPECT_GE(number(key(key(result, "confirmation"), "probes")), 1);
}

TEST(PipelineTests, ASectorCertificateRejectsAndIsCached) {
    Gate gate;
    const auto [result, incumbents] = confirm(alarmed("quadrant"), gate);
    EXPECT_TRUE(json_eq(json(R"(["unknown", "quadrant_infeasible", null, []])"),
                      seq({key(result, "status"), key(result, "termination"), key(result, "candidate"),
                           array(incumbents)})));
    EXPECT_TRUE(json_eq(text("infeasible"), key(key(result, "confirmation"), "quadrant")));
    EXPECT_EQ(1u, gate.cache.size());
}

TEST(PipelineTests, AReversalCutReachesTheOtherBasin) {
    const Problem p = alarmed("race");
    const Value result = confirm(p).first;
    // The study finished its best 2 candidates; this race stops at the first screened answer, within G of it.
    assert_answer(p, result, "race", "post_alarm_race", kStudy.at("race"), kG);
    EXPECT_TRUE(json_eq(integer_value(81), key(key(result, "confirmation"), "reversalTick")));
}

TEST(PipelineTests, TheRaceReversesTheMostShortTickOfAnyKind) {
    const Problem p = alarmed("shortTick");
    EXPECT_FALSE(p.vertical->jump_velocity[69].value.has_value());
    const Value result = confirm(p).first;
    assert_answer(p, result, "race", "post_alarm_race", kIpopt.at("shortTick"), kG);
    EXPECT_TRUE(json_eq(integer_value(69), key(key(result, "confirmation"), "reversalTick")));
}

TEST(PipelineTests, ADecayingPushAnswersWhatIpoptAnswered) {
    for (const char* kind : {"prodSeed", "polish"}) {
        SCOPED_TRACE(std::string("kind=") + kind);
        const Problem p = alarmed(kind);
        const Value result = confirm(p).first;
        assert_answer(p, result, "decay", "post_alarm_decay", kIpopt.at(kind), kG);
    }
}

TEST(PipelineTests, AMinimizedObjectiveNeverBeatsItsBound) {
    Problem p = alarmed("probe");
    p.objective.sense = ObjectiveSense::minimize;
    const Value result = confirm(p).first;
    EXPECT_TRUE(json_eq(text("feasible"), key(result, "status")));
    const double gap = number(key(key(result, "confirmation"), "gap"));
    EXPECT_TRUE(0 <= gap && gap <= kG) << gap;
    EXPECT_GE(number(key(key(result, "candidate"), "objective")), number(key(key(result, "disk"), "objective")));
}

TEST(PipelineTests, TheDeadlineLeavesTheRequestUndecidedAndUncached) {
    // The pipeline needs this request's relaxed solve in the process-wide decided cache (without it it ends
    // 'disk_finished'); ctest runs each test alone, so prime it.
    disk_cached_solve(disk_spec(alarmed("quadrant"), {}, nullptr, true).value(), 20., "candidate", DiskLimits{});
    Gate gate;
    const Value result = confirm(alarmed("quadrant"), gate, 1e-3).first;
    EXPECT_TRUE(json_eq(json(R"(["unknown", "time_limit"])"), seq({key(result, "status"), key(result, "termination")})));
    EXPECT_TRUE(gate.cache.empty());
}

TEST(PipelineTests, TheDeadlineKeepsTheAnswerFoundBeforeIt) {
    // The deadline passes on entering the probes step.
    Gate gate;
    gate.services.deadline_at = [](const std::string& step) { return step == "probes"; };
    const Value result = confirm(alarmed("probe"), gate).first;
    EXPECT_TRUE(json_eq(json(R"(["feasible", "post_alarm_push", "push"])"),
                      seq({key(result, "status"), key(result, "termination"), key(key(result, "confirmation"), "method")})));
    EXPECT_LT(number(key(key(result, "candidate"), "objective")), kStudy.at("probe"));
}

const std::pair<double, double>& sector(const Sectors& sectors, std::int64_t tick) {
    for (const auto& [t, bounds] : sectors)
        if (t == tick) return bounds;
    throw std::out_of_range("" + std::to_string(tick));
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
