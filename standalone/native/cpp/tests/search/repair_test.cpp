// The repair loop (search/repair.hpp): resume, climbing and walks on a real ConstraintVariants source, the incumbent
// fixes and the anchor search's repair cases. RepairOptions::route_search and vertical_check stand in for the route
// search and the vertical schedule check; the work hooks run over a SearchWork, as solve_case wires them.
#include "pkc/search/repair.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/feasibility.hpp"
#include "pkc/work.hpp"
#include "constraints/variant_state.hpp"
#include "schema.hpp"
#include "search/result_records.hpp"
#include "support/repair.hpp"
#include "support/values.hpp"
#include "support/variants.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

using test::repair_resume::route;
using test::repair_resume::best;
using test::repair_resume::outcome;
using test::repair_resume::vertical;

const char* const kUnknown =
    R"({"status": "unknown", "termination": "search_exhausted", "best": null, "attempts": []})";

Value round_trip(const Value& v) { return json(dumps(v, false, false)); }

using test::repair_resume::Find;
using test::repair_resume::Filter;

// A route search that fails the test with `message`, leaving the loop.
Find fail(const std::string& message) {
    return [message](const Value&, const RouteSearch&) -> Value {
        ADD_FAILURE() << message;
        throw std::logic_error(message);
    };
}

Find returns(const Value& result) {
    return [result](const Value&, const RouteSearch&) { return result; };
}

using test::repair_resume::accepts;

using test::repair_resume::Extra;

Extra resuming(const Value& resume_state, std::shared_ptr<SearchWork> work = nullptr, const Value& repair_scope = kNull) {
    Extra extra;
    extra.work = std::move(work);
    extra.resume_state = resume_state;
    extra.repair_scope = repair_scope;
    return extra;
}

using test::repair_resume::invoke;

Value rows_x_ge(std::initializer_list<int> values) {
    Array rows;
    for (int v : values)
        rows.push_back(object({{"leg", integer_value(0)}, {"offset", integer_value(1)}, {"mode", text("X")},
                               {"cmp", text("GE")}, {"rhs", integer_value(v)}}));
    return array(rows);
}

// A candidate check that rejects with one alternative per row.
Filter alternatives(const Value& rows) {
    return [rows](const Plan&, const Candidate&, const VerticalCheck&) {
        FilterVerdict verdict;
        verdict.accepted = false;
        verdict.alternatives.emplace();
        for (const Value& r : items(rows)) verdict.alternatives->push_back(constraint_rows_from_value(array({r})));
        return verdict;
    };
}

std::size_t length(const Value& list) { return items(list).size(); }

const Value& first_of(const Value& list) {  // the first item, failing on an empty list
    if (items(list).empty()) throw std::out_of_range("empty list");
    return items(list)[0];
}

// ---- repair on a real ConstraintVariants (tests/support/variants.hpp's option_source). A twin source drained to the end names each request:
// effective rows are distinct per variant, so a request's constraints identify the variant it solves.

struct Twin {
    std::vector<Value> variants;
    std::vector<std::string> keys;

    explicit Twin(std::unique_ptr<ConstraintVariants> source) {
        while (auto v = source->next()) {
            keys.push_back(dumps(codec::encode(v->rows), true, true));
            variants.push_back(codec::encode(*v));
        }
    }
    std::size_t of(const Value& request) const {  // the variant a request solves, failing on none
        const std::string k = dumps(key(request, "constraints"), true, true);
        const auto found = std::find(keys.begin(), keys.end(), k);
        if (found == keys.end()) throw std::out_of_range("no twin variant has the request's rows " + k);
        return static_cast<std::size_t>(found - keys.begin());
    }
    const Value& rows(std::size_t i) const { return key(variants.at(i), "rows"); }
    std::string family(std::size_t i) const { return as_text(key(variants.at(i), "family")); }
    std::vector<std::string> families() const {  // in emission order of their first points
        std::vector<std::string> out;
        for (std::size_t i = 0; i < variants.size(); ++i)
            if (std::find(out.begin(), out.end(), family(i)) == out.end()) out.push_back(family(i));
        return out;
    }
    std::vector<std::size_t> points(const std::string& name) const {  // a family's variants in emission order
        std::vector<std::size_t> out;
        for (std::size_t i = 0; i < variants.size(); ++i)
            if (family(i) == name) out.push_back(i);
        return out;
    }
    std::vector<std::size_t> first_points(std::size_t k) const {
        std::vector<std::size_t> out;
        for (const std::string& name : families())
            if (out.size() < k) out.push_back(points(name).front());
        if (out.size() < k) throw std::out_of_range("the source has fewer than k families");
        return out;
    }
};

// The first family whose every point has one switch tick: the switch-tick family the climb rows climb.
std::string single_switch_family(const Twin& twin) {
    for (const std::string& name : twin.families()) {
        const std::vector<std::size_t> points = twin.points(name);
        if (std::all_of(points.begin(), points.end(),
                        [&](std::size_t i) { return items(key(twin.variants[i], "switches")).size() == 1; }))
            return name;
    }
    throw std::out_of_range("no single-switch family");
}

std::int64_t switch_tick(const Twin& twin, std::size_t i) { return as_int(items(key(twin.variants.at(i), "switches")).at(0)); }

// A collision scene of `solids` alone.
CollisionScene solids_scene(const char* solids) {
    CollisionScene scene;
    scene.solids = codec::from_value<std::vector<Box>>(json(solids), "solids");
    return scene;
}

// RepairHarness.invoke with a variant source: its keyword arguments.
struct Sourced {
    std::shared_ptr<SearchWork> work = std::make_shared<SearchWork>(1);
    std::function<void()> work_check;  // in place of work->check()
    double seconds = 1;
    bool climb_families = false, confirm = false;
    std::optional<CollisionScene> geometry;
    Value resume_state;
    VerticalCheck vertical = pkc::vertical();  // the patched validate_vertical_schedule's answer
    std::function<SceneCheck(const CollisionScene& geometry, const SceneCheckRequest& request, double seconds)>
        check_scene;  // the patched check_geometry's answer
    std::function<Coefficients(const CoefficientRequest& request, double seconds)> compile;
};

// A scene check's answer naming the solid hit at tick 0, as a failed check reports it.
SceneCheck scene_hit(bool feasible, std::int64_t solid, const char* reason) {
    SceneCheck check;
    check.feasible = feasible;
    check.solid_index = solid;
    check.tick = 0;
    check.reason = reason;
    return check;
}

// find(request, confirmation): the patched find_route, told whether it is the confirmation walk's call.
using Answer = std::function<Value(const Value& request, bool confirmation)>;

Value invoke_source(const Sourced& o, ConstraintVariants* variants, const Answer& find) {
    const std::shared_ptr<SearchWork> work = o.work;
    SolveHooks hooks;
    hooks.work_check = o.work_check ? o.work_check : std::function<void()>([work] { work->check(); });
    hooks.work_accepted = [work] { work->accepted(); };
    hooks.check_scene = o.check_scene;
    hooks.compile = o.compile;
    RepairOptions r;
    r.seconds = o.seconds;
    r.candidate_seconds = .1;
    r.retries = 0;
    r.rank_equal_cost = true;
    r.optimize_goal = true;
    r.candidate_filter = accepts(true);
    r.resume_state = test::repair_state(o.resume_state);
    r.climb_families = o.climb_families;
    r.geometry = o.geometry;
    if (o.confirm)  // a set confirmation solve enables the walk; route_search answers its calls
        r.confirm = [](const Problem&, double, bool, const std::function<void(const Candidate&)>&) -> NumericalResult {
            throw std::logic_error("the confirmation solve runs through route_search");
        };
    r.route_search = [&](const Route& request_route, const SolveHooks&, const RouteSearch&, bool confirmation) {
        const Value request = to_value(request_route);
        work->before_solve();
        return test::solve_result(find(request, confirmation));
    };
    r.vertical_check = [vertical = o.vertical](const Route&, const std::vector<LegProfile>&, const Plan&) {
        return vertical;
    };
    return to_value(solve_contact_branches(test::repair_route(route()), {}, {}, hooks, r, variants));
}

// A climbing repair on option_source(n): value(i) answers twin variant i
// (nullopt: an unknown point); the requests are twin indices.
struct Climb {
    Value result;
    std::vector<std::size_t> requests;
};

Climb climb(const Twin& twin, ConstraintVariants* source, const std::function<std::optional<double>(std::size_t)>& value,
            std::int64_t solves, bool climb_families = true, const Value& resume_state = kNull) {
    Climb out;
    Sourced o;
    o.work = std::make_shared<SearchWork>(solves);
    o.seconds = 30;  // bounds generation of the larger sources, not the contract
    o.climb_families = climb_families;
    o.resume_state = resume_state;
    out.result = invoke_source(o, source, [&](const Value& request, bool) {
        const std::size_t i = twin.of(request);
        out.requests.push_back(i);
        const std::optional<double> v = value(i);
        return v ? outcome(real(*v)) : json(kUnknown);
    });
    return out;
}

std::vector<std::size_t> only(const std::vector<std::size_t>& requests, const std::vector<std::size_t>& points) {
    std::vector<std::size_t> out;
    for (std::size_t i : requests)
        if (std::find(points.begin(), points.end(), i) != points.end()) out.push_back(i);
    return out;
}

double objective_of(const Value& result) { return num(key(key(key(result, "best"), "candidate"), "objective")).value; }

// RepairResumeTests.walk(relaxed, confirmed, ...): role i is twin variant roles[i]; its loop solve answers relaxed[i] as
// a relaxed best that alarms when `confirmed` has an entry, whose value (nullopt: no point) the confirmation walk's solve
// returns. Other variants are unknown and never alarm. `loop` and `walks` log role indices; `solved` counts every loop
// request.
struct Walk {
    Value result;
    std::vector<int> loop, walks;
    std::int64_t solved = 0;
};

Walk walk(const Twin& twin, ConstraintVariants* source, const std::vector<std::size_t>& roles,
          const std::vector<double>& relaxed, const std::map<int, std::optional<double>>& confirmed,
          std::int64_t solves = 100, const Value& resume_state = kNull, bool climb_families = true) {
    Walk out;
    Sourced o;
    o.work = std::make_shared<SearchWork>(solves);
    o.climb_families = climb_families;
    o.confirm = true;
    o.resume_state = resume_state;
    out.result = invoke_source(o, source, [&](const Value& request, bool confirmation) -> Value {
        const std::size_t v = twin.of(request);
        const auto found = std::find(roles.begin(), roles.end(), v);
        const int i = found == roles.end() ? -1 : static_cast<int>(found - roles.begin());
        if (confirmation) {
            out.walks.push_back(i);
            const std::optional<double>& value = confirmed.at(i);
            return value ? outcome(real(*value))
                         : json(R"({"status": "unknown", "termination": "search_exhausted", "attempts": [], "best": null})");
        }
        ++out.solved;
        if (i < 0) return json(kUnknown);
        out.loop.push_back(i);
        Object found_best = fields(best(real(relaxed.at(static_cast<std::size_t>(i)))));
        put(found_best, "problemHash", text(std::to_string(i)));
        put(found_best, "candidate", object(with(fields(at(found_best, "candidate")), "model", text("relaxed_disk"))));
        // A solved disk record, alarmed at tick 0 for a point the walk must confirm.
        const Value disk = object({{"status", text("Solved")},
                                   {"outcome", text("feasible")},
                                   {"iterations", integer_value(1)},
                                   {"cached", boolean(false)},
                                   {"alarmTicks", confirmed.count(i) ? json("[0]") : json("[]")}});
        return object({{"status", text("feasible")},
                       {"termination", text("search_exhausted")},
                       {"best", object(std::move(found_best))},
                       {"attempts", array({object({{"diagnostics", array({object({{"problemHash", text(std::to_string(i))},
                                                                                  {"status", text("feasible")},
                                                                                  {"disk", disk}})})}})})}});
    });
    return out;
}

Value objectives(const Value& variants) {  // each variant's best candidate objective
    Array out;
    for (const Value& v : items(variants)) out.push_back(key(key(key(v, "best"), "candidate"), "objective"));
    return array(std::move(out));
}

// option_source's single wall plus a second one 2 blocks on, both in scope: the conflict-driven generator's scene.
std::unique_ptr<ConstraintVariants> two_walls(int n, std::optional<Obstacles> obstacles) {
    const std::unique_ptr<ConstraintVariants> base = test::option_source(n);
    VariantInputs inputs = base->inputs();
    inputs.solids = solids_scene("[[0.0, 0.0, -0.2, 1.0, 3.0, 0.2], [2.0, 0.0, -0.2, 3.0, 3.0, 0.2]]").solids;
    inputs.through = n;
    inputs.solid_indices = {0, 1};
    return std::make_unique<ConstraintVariants>(std::move(inputs), std::move(obstacles), nullptr);
}

// ---- RepairResumeTests

TEST(RepairResumeTests, ExhaustedCallBudgetKeepsUnstartedBranchPendingWithoutUnknownRetry) {
    const Value rows = rows_x_ge({1, 2});
    const Filter filter_candidate = alternatives(rows);
    const Value seeded = invoke(route(), returns(outcome()), filter_candidate);
    auto work = std::make_shared<SearchWork>(1);
    work->before_solve();
    const Value first = invoke(route(), fail("Dispatched beyond the run budget"), filter_candidate,
                               resuming(round_trip(key(seeded, "repairState")), work));
    EXPECT_TRUE(json_eq(text("numerical_call_limit"), key(first, "termination")));
    EXPECT_EQ(2u, length(key(key(first, "repairState"), "pending")));
    EXPECT_TRUE(json_eq(json("[]"), key(key(first, "repairState"), "unresolved")));
    EXPECT_TRUE(json_eq(key(key(seeded, "repairState"), "completed"), key(key(first, "repairState"), "completed")));
    Array requests;
    const Find solve = [&](const Value& request, const RouteSearch&) {
        requests.push_back(key(request, "constraints"));
        return outcome();
    };
    const Value resumed = invoke(route(), solve, accepts(true), resuming(round_trip(key(first, "repairState"))));
    EXPECT_TRUE(json_eq(array({array({items(rows)[0]})}), array(requests)));
    EXPECT_TRUE(json_eq(text("feasible"), key(resumed, "status")));
}

// option_source(4)'s own check() is the generator advancing the clock; SolveHooks::work_check raises the deadline once
// it has run. The new branch is the source's first variant V0 instead of a hand-written row.
TEST(RepairResumeTests, GenerationExpiryPreservesNewBranchBeforeDispatch) {
    const Twin twin(test::option_source(4));
    auto expired = std::make_shared<bool>(false);
    const std::unique_ptr<ConstraintVariants> variants = test::option_source(4, kNull, [expired] { *expired = true; });
    Sourced o;
    o.work = std::make_shared<SearchWork>(2);
    o.work_check = [expired, work = o.work] {
        if (*expired) throw Timeout(Termination::deadline);
        work->check();
    };
    const Value first = invoke_source(o, variants.get(), [](const Value&, bool) -> Value {
        ADD_FAILURE() << "Dispatched after generation expired";
        throw std::logic_error("Dispatched after generation expired");
    });
    EXPECT_TRUE(json_eq(text("deadline"), key(first, "termination")));
    const Value& pending = key(key(first, "repairState"), "pending");
    EXPECT_TRUE(std::any_of(items(pending).begin(), items(pending).end(),
                            [&](const Value& b) { return json_equal(key(b, "rows"), twin.rows(0)); }));
    EXPECT_TRUE(json_eq(json("[]"), key(key(first, "repairState"), "unresolved")));
    Array requests;
    const Find solve = [&](const Value& request, const RouteSearch&) {
        requests.push_back(key(request, "constraints"));
        return outcome();
    };
    const Value resumed = invoke(route(), solve, accepts(true), resuming(round_trip(key(first, "repairState"))));
    EXPECT_TRUE(json_eq(array({twin.rows(0)}), array(requests)));
    EXPECT_TRUE(json_eq(text("feasible"), key(resumed, "status")));
}

TEST(RepairResumeTests, ValidSavedIncumbentDoesNotNeedAnotherNumericalRequest) {
    const Value first = invoke(route(), returns(outcome()), accepts(true));
    const Value second = invoke(route(), fail("Completed request restarted"), accepts(true),
                                resuming(round_trip(key(first, "repairState"))));
    EXPECT_TRUE(json_eq(text("feasible"), key(second, "status")));
    EXPECT_TRUE(json_eq(json("[]"), key(second, "attempts")));
}

TEST(RepairResumeTests, ChangedExternalProvenanceReusesCompletedWork) {
    Object request = fields(json(R"({"version": 1,
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0, 0, 0]},
        "blocks": [{"bounds": [0, 1, 0, 1], "top": 1}, {"bounds": [1, 2, 0, 1], "top": 1}],
        "airtimes": [2], "runBounds": [[0, 0]]})"));
    put(request, "source", json(R"({"description": "original capture"})"));
    const Value first = invoke(to_value(prepare_route(object(request))), returns(outcome()), accepts(true));
    put(request, "source", json(R"({"description": "renamed capture"})"));
    const Value resumed = invoke(to_value(prepare_route(object(request))),
                                 fail("Completed request restarted after provenance changed"), accepts(true),
                                 resuming(round_trip(key(first, "repairState"))));
    EXPECT_TRUE(is_truthy(key(key(resumed, "repairResume"), "compatible")));
    EXPECT_TRUE(json_eq(text("feasible"), key(resumed, "status")));
    EXPECT_TRUE(json_eq(json("[]"), key(resumed, "attempts")));
}

// vertical() with the vertical-schedule config check_geometry reads to rebuild the movement: threshold, no jumps, no
// sneak over the plan's two ticks.
VerticalCheck checked_vertical() {
    VerticalCheck check = vertical();
    VerticalSetup& setup = check.vertical;
    setup.profile = "minecraft-1.8.9";
    setup.position = flt(0.);
    setup.velocity = flt(0.);
    setup.threshold = flt(.005);
    setup.jump_velocity = {{}, {}};
    setup.sneak = {false, false};
    return check;
}

// Magnitude 1, friction 0.9 and base 0 over `ticks` ticks.
Coefficients walking(std::size_t ticks) {
    return {std::vector<Num>(ticks, flt(1.)), std::vector<Num>(ticks, flt(.9)), std::vector<Num>(ticks, flt(0.)),
            std::nullopt, "walking"};
}

// RepairLoop::for_plan builds the collision source (a ConstraintVariants over the clipped wall [1.5,0,0,2.5,3,1], clear
// of the route's start, where the source would yield no variant); SolveHooks::check_scene answers the geometry check
// and SolveHooks::compile gives the coefficients for_plan reads. A third resume's one request is a new variant.
TEST(RepairResumeTests, CollisionRepairSourceSurvivesGlobalStopWithoutRepeatingCompletedRoot) {
    Object response = fields(outcome());
    Object response_best = fields(at(response, "best"));
    put(response_best, "plan", json(R"({"ticks": 2, "events": [{"jump": 0, "landed": 0, "landing": 2, "runTicks": 0}],
                                        "walls": [], "contacts": []})"));
    put(response, "best", object(std::move(response_best)));
    const Value answer = object(std::move(response));
    std::vector<Value> requests;
    const Answer solve = [&](const Value& request, bool) {
        requests.push_back(key(request, "constraints"));
        return answer;
    };
    Sourced o;
    o.geometry = solids_scene("[[1.5, 0.0, 0.0, 2.5, 3.0, 1.0]]");
    o.vertical = checked_vertical();
    o.check_scene = [&](const CollisionScene&, const SceneCheckRequest&, double) {
        return scene_hit(!items(requests.back()).empty(), 0, "unselected_collision");
    };
    o.compile = [](const CoefficientRequest&, double) { return walking(2); };
    const Value first = invoke_source(o, nullptr, solve);

    const Value saved = round_trip(key(first, "repairState"));
    EXPECT_EQ(1u, length(key(saved, "repairSources")));
    EXPECT_EQ(1u, length(key(saved, "completed")));
    const SolvePolicy oracle = policy_spec(json(R"({"oracleRejection": true})"), false);
    EXPECT_EQ(NodeStatus::suspended, outcome(test::solve_result(first), "model", oracle).status);
    Sourced resumed = o;
    resumed.work = std::make_shared<SearchWork>(1);
    resumed.resume_state = saved;
    const Value second = invoke_source(resumed, nullptr, solve);
    ASSERT_EQ(2u, requests.size());
    EXPECT_TRUE(json_eq(json("[]"), requests[0]));
    EXPECT_FALSE(items(requests[1]).empty());
    EXPECT_TRUE(json_eq(text("feasible"), key(second, "status")));
    EXPECT_TRUE(is_truthy(key(key(second, "repairResume"), "exact")));
    Sourced again = o;
    again.work = std::make_shared<SearchWork>(1);
    again.resume_state = round_trip(key(second, "repairState"));
    invoke_source(again, nullptr, solve);
    ASSERT_EQ(3u, requests.size());
    EXPECT_FALSE(items(requests[2]).empty());
    EXPECT_FALSE(json_equal(requests[1], requests[2]));
}

TEST(RepairResumeTests, RepairSourcePlacesItsPassageSwitchesOnThePlanLegs) {
    // The hit plan's second leg jumps at tick 2; every later answer re-times it to tick 3.
    const auto answer_on = [](std::int64_t second_jump) {
        Object response = fields(outcome());
        Object response_best = fields(at(response, "best"));
        put(response_best, "plan", json(R"({"ticks": 4, "events": [{"jump": 0, "landed": 0, "landing": 2,
            "runTicks": 0}, {"jump": )" + std::to_string(second_jump) + R"(, "landed": 2, "landing": 4,
            "runTicks": 0}], "walls": [], "contacts": []})"));
        put(response_best, "candidate", json(R"({"yaw": [0, 0, 0, 0], "objective": 1,
            "positions": [[0.5, 0.5], [1.5, 0.5], [2.5, 0.5], [3.5, 0.5], [4.5, 0.5]],
            "velocity": [[0, 0], [1, 0], [1, 0], [1, 0], [1, 0]], "friction": [0.9, 0.9, 0.9, 0.9]})"));
        put(response, "best", object(std::move(response_best)));
        return object(std::move(response));
    };
    const Value hit = answer_on(2), retimed = answer_on(3);
    std::vector<Value> requests;
    Sourced o;
    o.geometry = solids_scene("[[1.5, 0.0, 0.3, 2.5, 3.0, 0.7]]");
    o.vertical = checked_vertical();
    VerticalSetup& setup = o.vertical.vertical;
    setup.jump_velocity = {{}, {}, {}, {}};
    setup.sneak = {false, false, false, false};
    o.vertical.y = std::vector<Num>(5, whole(1));
    o.vertical.vy = std::vector<Num>(5, whole(0));
    o.vertical.on_ground = std::vector<bool>(5, true);
    o.check_scene = [&](const CollisionScene&, const SceneCheckRequest&, double) {
        bool around = false;
        for (const Value& row : items(requests.back())) around = around || test::is(key(row, "mode"), "Z");
        return scene_hit(around, 0, "unselected_collision");
    };
    o.compile = [](const CoefficientRequest&, double) { return walking(4); };
    o.seconds = 30;
    o.work = std::make_shared<SearchWork>(50);
    const Value result = invoke_source(o, nullptr, [&](const Value& request, bool) {
        requests.push_back(key(request, "constraints"));
        return requests.size() == 1 ? hit : retimed;
    });
    // The retired Python repair placed this switch (tick 3, phase X) on leg 1 at offset 1, so the re-timed plan's
    // gate falls at tick 4.
    const Value& best = key(result, "best");
    const Array& selected = items(key(best, "selectedInteractions"));
    ASSERT_EQ(1u, selected.size());
    EXPECT_TRUE(json_eq(json("[10]"), key(selected[0], "switchPhases")));
    EXPECT_TRUE(json_eq(json(R"([{"leg": 1, "offset": 1, "phase": 1}])"), key(selected[0], "phaseReferences")));
    EXPECT_TRUE(json_eq(json(R"([{"blockId": "solid:0", "leg": 0, "firstState": 4, "secondState": 4, "phase": 13,
        "type": "X->Z", "kind": "horizontal"}])"),
                        key(best, "blockageTimeline")));
}

// RepairResumeTests.conflict_driven(repeat_hit) on two real thin walls: the first generator is conflict-driven on wall 0
// (obstacle_key(0, 0)); a hit on wall 1 restarts it with both walls. Requests are named by twins of the two generators.
struct Conflict {
    Value result;
    std::vector<Value> requests;
    std::unique_ptr<ConstraintVariants> owner;  // the generator the loop starts from
};

Conflict conflict_driven(bool repeat_hit, std::int64_t solves) {
    Conflict out;
    const std::array<std::int64_t, 2> wall0 = two_walls(4, std::nullopt)->obstacle_key(0, 0);
    out.owner = two_walls(4, Obstacles{wall0});
    Sourced o;
    o.work = std::make_shared<SearchWork>(solves);
    o.seconds = 30;
    o.geometry = solids_scene("[[0.0, 0.0, -0.2, 1.0, 3.0, 0.2], [2.0, 0.0, -0.2, 3.0, 3.0, 0.2]]");
    o.vertical = checked_vertical();
    std::vector<Value>& requests = out.requests;
    o.check_scene = [&requests, repeat_hit](const CollisionScene&, const SceneCheckRequest&, double) {
        return scene_hit(requests.size() > 1 && !repeat_hit, 1, "scene_collision");
    };
    out.result = invoke_source(o, out.owner.get(), [&requests](const Value& request, bool) {
        requests.push_back(key(request, "constraints"));
        return outcome(real(10. - static_cast<double>(items(key(request, "constraints")).size())));
    });
    return out;
}

// The first branch of the generator over both walls that the loop has not solved yet: it re-emits the bare branch
// first (one row set clears both walls), which the loop skips as seen.
std::size_t first_new(const Twin& restarted, const Value& solved) {
    for (std::size_t i = 0; i < restarted.variants.size(); ++i)
        if (!json_equal(restarted.rows(i), solved)) return i;
    throw std::out_of_range("the restarted generator emits nothing new");
}

// The whole request list once the restarted generator runs out (budget 1000, seconds 30; the restarted generator emits
// 164 variants): [old V0] then the restarted generator's variants, its re-emitted bare branch skipped as seen. The best
// is the best over the solves after the restart (fewest rows).
std::vector<Value> after_restart(const Twin& restarted, const Value& solved) {
    std::vector<Value> out{solved};
    for (std::size_t i = first_new(restarted, solved); i < restarted.variants.size(); ++i)
        if (!json_equal(restarted.rows(i), solved)) out.push_back(restarted.rows(i));
    return out;
}

TEST(RepairResumeTests, AHitObstacleRestartsGenerationWithItAndTheOldBranchesAreNotSolved) {
    const std::array<std::int64_t, 2> wall0 = two_walls(4, std::nullopt)->obstacle_key(0, 0),
                                      wall1 = two_walls(4, std::nullopt)->obstacle_key(1, 0);
    const Twin old_twin(two_walls(4, Obstacles{wall0})), new_twin(two_walls(4, Obstacles{wall0, wall1}));
    ASSERT_GE(old_twin.variants.size(), 2u);
    const std::vector<Value> expected = after_restart(new_twin, old_twin.rows(0));
    ASSERT_FALSE(std::any_of(expected.begin(), expected.end(), [&](const Value& r) { return json_equal(r, old_twin.rows(1)); }));
    const Conflict c = conflict_driven(false, 1000);
    EXPECT_TRUE(json_eq(text("contact_search_exhausted"), key(c.result, "termination")));
    EXPECT_TRUE(json_eq(array(Array(expected.begin(), expected.end())), array(Array(c.requests.begin(), c.requests.end()))));
    ASSERT_GE(c.requests.size(), 2u);
    std::size_t fewest = items(c.requests[1]).size();
    for (std::size_t i = 1; i < c.requests.size(); ++i) fewest = std::min(fewest, items(c.requests[i]).size());
    EXPECT_EQ(10. - static_cast<double>(fewest), objective_of(c.result));
    EXPECT_TRUE(json_eq(array({array({integer_value(wall0[0]), integer_value(wall0[1])}),
                             array({integer_value(wall1[0]), integer_value(wall1[1])})}),
                      key(key(key(c.result, "repairState"), "constraintGeneration"), "obstacles")));
    EXPECT_EQ("obstacle_added", as_text(key(first_of(key(c.result, "contactAttempts")), "reason")));
}

// As above with every request hitting wall 1: after the restart every hit is on an enumerated obstacle, so no further
// repair ever happens.
TEST(RepairResumeTests, AHitOnAnEnumeratedObstacleHasNoRepair) {
    const std::array<std::int64_t, 2> wall0 = two_walls(4, std::nullopt)->obstacle_key(0, 0),
                                      wall1 = two_walls(4, std::nullopt)->obstacle_key(1, 0);
    const Twin old_twin(two_walls(4, Obstacles{wall0})), new_twin(two_walls(4, Obstacles{wall0, wall1}));
    const std::vector<Value> expected = after_restart(new_twin, old_twin.rows(0));
    const Conflict c = conflict_driven(true, 1000);
    EXPECT_TRUE(json_eq(text("contact_search_exhausted"), key(c.result, "termination")));
    EXPECT_TRUE(json_eq(array(Array(expected.begin(), expected.end())), array(Array(c.requests.begin(), c.requests.end()))));
    EXPECT_TRUE(is_null(key(c.result, "best")));
    Array reasons, enumerated{text("obstacle_added")};
    for (const Value& a : items(key(c.result, "contactAttempts"))) reasons.push_back(key(a, "reason"));
    for (std::size_t i = 1; i < expected.size(); ++i) enumerated.push_back(text("enumerated_obstacle_hit"));
    EXPECT_TRUE(json_eq(array(enumerated), array(reasons)));
}

TEST(RepairResumeTests, WorkerInterruptionRestoresTheInflightBranch) {
    std::vector<Value> checkpoints;
    const Find interrupted = [](const Value&, const RouteSearch&) -> Value {
        throw std::runtime_error("synthetic interruption");
    };
    Extra extra;
    extra.on_progress = [&](const Value& state) { checkpoints.push_back(round_trip(state)); };
    EXPECT_THROW(invoke(route(), interrupted, accepts(true), extra), std::runtime_error);
    ASSERT_FALSE(checkpoints.empty());
    EXPECT_FALSE(is_null(key(checkpoints.back(), "inFlight")));
    std::vector<bool> called;
    const Find resumed = [&](const Value&, const RouteSearch&) {
        called.push_back(true);
        return outcome();
    };
    const Value second = invoke(route(), resumed, accepts(true), resuming(checkpoints.back()));
    EXPECT_EQ(std::vector<bool>{true}, called);
    EXPECT_TRUE(json_eq(text("feasible"), key(second, "status")));
    EXPECT_TRUE(is_null(key(key(second, "repairState"), "inFlight")));
}

TEST(RepairResumeTests, PendingGuardsAndFacingGuessesResumeWithoutRepeatingRoot) {
    const Value rows = rows_x_ge({1, 2});
    const Filter filter_candidate = alternatives(rows);
    const Value first = invoke(route(), returns(outcome(integer_value(7))), filter_candidate);
    const Value state = round_trip(key(first, "repairState"));
    EXPECT_EQ(2u, length(key(state, "pending")));
    EXPECT_TRUE(json_eq(json("[7, 7]"), key(first_of(key(state, "pending")), "warmYaw")));
    std::vector<Value> requests;
    const Find resumed = [&](const Value& request, const RouteSearch&) {
        requests.push_back(request);
        return json(kUnknown);
    };
    const Value second = invoke(route(), resumed, filter_candidate, resuming(state));
    EXPECT_TRUE(is_truthy(key(key(second, "repairResume"), "exact")));
    ASSERT_FALSE(requests.empty());
    EXPECT_TRUE(json_eq(array({items(rows)[0]}), key(requests[0], "constraints")));
    EXPECT_TRUE(json_eq(json("[7, 7]"), key(requests[0], "warmYaw")));
    const Value& repair = key(second, "repairState");
    EXPECT_TRUE(json_eq(array({items(rows)[1]}), key(first_of(key(repair, "pending")), "rows")));
    EXPECT_TRUE(json_eq(array({items(rows)[0]}), key(first_of(key(repair, "unresolved")), "rows")));
    EXPECT_TRUE(json_eq(key(route(), "initial"), key(requests[0], "initial")));
}

TEST(RepairResumeTests, AnUnknownBranchIsLoggedWithItsCauseAndNeverRetried) {
    const Value request = object(with(fields(route()), "warmYaw", json("[8, 8]")));
    const Value first = invoke(request, returns(json(kUnknown)), accepts(true));
    const Value& unresolved_list = key(key(first, "repairState"), "unresolved");
    ASSERT_EQ(1u, length(unresolved_list));  // (unresolved,) = ...
    const Value& unresolved = items(unresolved_list)[0];
    EXPECT_TRUE(json_eq(json(R"([[8, 8], "search_exhausted"])"),
                        array({key(unresolved, "warmYaw"), key(unresolved, "cause")})));
    const Value second =
        invoke(request, fail("Unknown branch retried"), accepts(true), resuming(key(first, "repairState")));
    EXPECT_TRUE(json_eq(array({unresolved_list, kNull}), array({key(key(second, "repairState"), "unresolved"), key(second, "best")})));
}

TEST(RepairResumeTests, ACancelledSolveStaysInFlightAndAResumeRepeatsIt) {
    const Value first = invoke(
        route(), returns(json(R"({"status": "cancelled", "termination": "cancelled", "best": null, "attempts": []})")),
        accepts(true));
    const Value& state = key(first, "repairState");
    EXPECT_TRUE(json_eq(json(R"(["cancelled", [], []])"),
                      array({key(first, "status"), key(state, "unresolved"), key(state, "completed")})));
    EXPECT_FALSE(is_null(key(state, "inFlight")));
    std::vector<bool> called;
    const Find resumed = [&](const Value&, const RouteSearch&) {
        called.push_back(true);
        return outcome();
    };
    const Value second = invoke(route(), resumed, accepts(true), resuming(round_trip(state)));
    EXPECT_TRUE(json_eq(json(R"([[true], "feasible"])"),
                      array({array(Array(called.size(), boolean(true))), key(second, "status")})));
}

TEST(RepairResumeTests, ChangedStartOrCorridorDiscardsIncompatibleState) {
    const Value first =
        invoke(route(), returns(json(kUnknown)), accepts(true),
               resuming(kNull, nullptr, json(R"({"solveIdentity": "corridor1"})")));
    for (const std::string change : {"start", "scope"}) {
        SCOPED_TRACE(change);
        Value request = route();
        if (change == "start") {  // the initial velocity's x becomes .1
            const Object initial = with(fields(key(request, "initial")), "velocity", json("[0.1, 0, 0]"));
            request = object(with(fields(request), "initial", object(initial)));
        }
        const Value scope = object({{"solveIdentity", text(change == "scope" ? "corridor2" : "corridor1")}});
        std::vector<Value> seen;
        const Find find = [&](const Value& r, const RouteSearch&) {
            seen.push_back(r);
            return outcome();
        };
        const Value result = invoke(request, find, accepts(true), resuming(key(first, "repairState"), nullptr, scope));
        EXPECT_FALSE(is_truthy(key(key(result, "repairResume"), "compatible")));
        ASSERT_FALSE(seen.empty());
        EXPECT_TRUE(json_eq(json("[]"), key(seen[0], "constraints")));
    }
}

TEST(RepairResumeTests, ChangedConstraintsCannotReusePriorAcceptance) {
    const Value first = invoke(route(), returns(outcome()), accepts(true));
    EXPECT_TRUE(json_eq(text("feasible"), key(first, "status")));
    const Value second = invoke(route(), returns(outcome()), accepts(false), resuming(key(first, "repairState")));
    EXPECT_TRUE(is_null(key(second, "best")));
    EXPECT_TRUE(json_eq(text("unknown"), key(second, "status")));
}

TEST(RepairResumeTests, CancellationKeepsQueueSerializableForResume) {
    Extra extra;
    extra.cancelled = [] { return true; };
    const Value result = invoke(route(), fail("Cancelled search solved a branch"), accepts(true), extra);
    const Value state = round_trip(key(result, "repairState"));
    EXPECT_EQ(1u, length(key(state, "pending")));
}

// Step 0 (option_source(n) for n = 4..8): every family's points come in descending switch order, so a family's first
// point is its top tick. n = 6 gives two single-switch families of five points ([5] .. [1]) and two-switch families whose
// first point [5, 5] has its only neighbour [4, 5] emitted after a non-neighbour [4, 4].
constexpr int kClimbTicks = 6;
constexpr std::int64_t kClimbSolves = 1000;  // every other family is answered unknown and climbed point by point

std::vector<std::string> single_switch_families(const Twin& twin) {
    std::vector<std::string> out;
    for (const std::string& name : twin.families()) {
        const std::vector<std::size_t> points = twin.points(name);
        if (std::all_of(points.begin(), points.end(),
                        [&](std::size_t i) { return items(key(twin.variants[i], "switches")).size() == 1; }))
            out.push_back(name);
    }
    return out;
}

std::size_t point_at(const Twin& twin, const std::vector<std::size_t>& family, std::int64_t tick) {
    for (std::size_t i : family)
        if (switch_tick(twin, i) == tick) return i;
    throw std::out_of_range("no point at switch tick " + std::to_string(tick));
}

bool has_point(const Twin& twin, const std::vector<std::size_t>& family, std::int64_t tick) {
    return std::any_of(family.begin(), family.end(), [&](std::size_t i) { return switch_tick(twin, i) == tick; });
}

// RepairResumeTests.test_switch_tick_family_climbs_from_its_first_point_to_the_peak's values on the first single-switch
// family F of option_source(6): -(t - t0)^2 at F's first point t0, every other variant unknown.
std::function<std::optional<double>(std::size_t)> peak_at_first(const Twin& twin, const std::vector<std::size_t>& family) {
    const std::int64_t t0 = switch_tick(twin, family.front());
    return [&twin, family, t0](std::size_t i) -> std::optional<double> {
        if (std::find(family.begin(), family.end(), i) == family.end()) return std::nullopt;
        const double d = static_cast<double>(switch_tick(twin, i) - t0);
        return -d * d;
    };
}

// The first point t0 is its family's top tick, so only t0 - 1 is solved and heldUnsolved is |F| - 2; requests are
// restricted to F.
TEST(RepairResumeTests, SwitchTickFamilyClimbsFromItsFirstPointToThePeak) {
    const Twin twin(test::option_source(kClimbTicks));
    const std::vector<std::size_t> family = twin.points(single_switch_family(twin));
    ASSERT_GE(family.size(), 5u);
    const std::int64_t t0 = switch_tick(twin, family.front());
    ASSERT_FALSE(has_point(twin, family, t0 + 1));
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kClimbTicks);
    const Climb c = climb(twin, source.get(), peak_at_first(twin, family), kClimbSolves);
    EXPECT_EQ((std::vector<std::size_t>{family.front(), point_at(twin, family, t0 - 1)}), only(c.requests, family));
    EXPECT_EQ(0., objective_of(c.result));
    EXPECT_TRUE(json_eq(integer_value(static_cast<std::int64_t>(family.size()) - 2),
                      key(key(c.result, "avoidanceMetrics"), "heldUnsolved")));
}

// F's first point is unknown and the others peak at its second point t1; requests are restricted to F and so are the
// unresolved branches checked (every other family is unknown too).
TEST(RepairResumeTests, UnknownPointCountsAsInfeasibleAndTheClimbMovesOn) {
    const Twin twin(test::option_source(kClimbTicks));
    const std::vector<std::size_t> family = twin.points(single_switch_family(twin));
    ASSERT_GE(family.size(), 3u);
    const std::int64_t t1 = switch_tick(twin, family[1]);
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kClimbTicks);
    const Climb c = climb(twin, source.get(), [&](std::size_t i) -> std::optional<double> {
        if (i == family.front() || std::find(family.begin(), family.end(), i) == family.end()) return std::nullopt;
        const double d = static_cast<double>(switch_tick(twin, i) - t1);
        return -d * d;
    }, kClimbSolves);
    EXPECT_EQ((std::vector<std::size_t>{family[0], family[1], point_at(twin, family, t1 - 1)}), only(c.requests, family));
    Array unresolved;
    for (const Value& b : items(key(key(c.result, "repairState"), "unresolved")))
        for (std::size_t i : family)
            if (json_equal(key(b, "rows"), twin.rows(i))) unresolved.push_back(key(b, "rows"));
    EXPECT_TRUE(json_eq(array({twin.rows(family.front())}), array(unresolved)));
}

// A two-switch family: its first point p = [5, 5], then a non-neighbour [4, 4], then p's only neighbour q = [4, 5]. Values
// peak at q. q's held neighbours follow in emission order ([4, 4], then [3, 5]); requests are restricted to the family.
TEST(RepairResumeTests, ClimbWaitsForANeighbourTheGeneratorEmitsLater) {
    const Twin twin(test::option_source(kClimbTicks));
    std::vector<std::size_t> family;
    for (const std::string& name : twin.families())
        if (family.empty() && items(key(twin.variants[twin.points(name).front()], "switches")).size() == 2)
            family = twin.points(name);
    ASSERT_FALSE(family.empty());
    const auto switches = [&](std::size_t i) {
        std::vector<std::int64_t> out;
        for (const Value& s : items(key(twin.variants[i], "switches"))) out.push_back(as_int(s));
        return out;
    };
    const auto neighbours = [&](std::size_t a, std::size_t b) {
        const std::vector<std::int64_t> x = switches(a), y = switches(b);
        std::int64_t moved = 0;
        for (std::size_t k = 0; k < x.size(); ++k) moved += std::abs(x[k] - y[k]);
        return moved == 1;
    };
    const std::size_t p = family.front();
    std::size_t q_at = 1;
    while (q_at < family.size() && !neighbours(p, family[q_at])) ++q_at;
    ASSERT_LT(q_at, family.size());
    ASSERT_GE(q_at, 2u);  // a non-neighbour of p comes between p and q
    const std::size_t q = family[q_at];
    std::vector<std::size_t> expected{p, q};
    for (std::size_t i : family)
        if (i != p && i != q && neighbours(q, i)) expected.push_back(i);
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kClimbTicks);
    const Climb c = climb(twin, source.get(), [&](std::size_t i) -> std::optional<double> {
        if (std::find(family.begin(), family.end(), i) == family.end()) return std::nullopt;
        const std::vector<std::int64_t> x = switches(i), y = switches(q);
        double d = 0;
        for (std::size_t k = 0; k < x.size(); ++k) d += static_cast<double>((x[k] - y[k]) * (x[k] - y[k]));
        return -d;
    }, kClimbSolves);
    EXPECT_EQ(expected, only(c.requests, family));
    EXPECT_EQ(0., objective_of(c.result));
}

// The two single-switch families of option_source(6); each first point is its family's top tick, so each family climbs
// to t0 - 1 only; requests are restricted to the two families.
TEST(RepairResumeTests, EveryFamilyIsClimbedAndTheBestAcrossFamiliesWins) {
    const Twin twin(test::option_source(kClimbTicks));
    const std::vector<std::string> names = single_switch_families(twin);
    ASSERT_GE(names.size(), 2u);
    const std::vector<std::size_t> a = twin.points(names[0]), b = twin.points(names[1]);
    ASSERT_GE(a.size(), 4u);
    ASSERT_GE(b.size(), 4u);
    const std::int64_t ta = switch_tick(twin, a.front()), tb = switch_tick(twin, b.front());
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kClimbTicks);
    const Climb c = climb(twin, source.get(), [&](std::size_t i) -> std::optional<double> {
        const auto in = [i](const std::vector<std::size_t>& f) { return std::find(f.begin(), f.end(), i) != f.end(); };
        if (in(a)) return -std::pow(static_cast<double>(switch_tick(twin, i) - ta), 2);
        if (in(b)) return 5 - std::pow(static_cast<double>(switch_tick(twin, i) - tb), 2);
        return std::nullopt;
    }, kClimbSolves);
    std::vector<std::size_t> both = a;
    both.insert(both.end(), b.begin(), b.end());
    std::vector<std::size_t> solved = only(c.requests, both);
    std::vector<std::size_t> expected{a.front(), point_at(twin, a, ta - 1), b.front(), point_at(twin, b, tb - 1)};
    std::sort(solved.begin(), solved.end());
    std::sort(expected.begin(), expected.end());
    EXPECT_EQ(expected, solved);
    EXPECT_EQ(5., objective_of(c.result));
}

// The six one-point families become the first points of the first six families of option_source(4); their other
// points are unknown, so "every family requested" is checked on the six roles.
TEST(RepairResumeTests, FallbacksKeepAtMostTwoCloseLosersWithTheSameTicks) {
    const Twin twin(test::option_source(4));
    const std::vector<std::size_t> roles = twin.first_points(6);
    const std::vector<double> values{10, 9.9, 9.8, 9.75, 9.5};
    std::vector<int> requests;
    Sourced o;
    o.work = std::make_shared<SearchWork>(100);
    o.climb_families = true;
    const std::unique_ptr<ConstraintVariants> source = test::option_source(4);
    const Value result = invoke_source(o, source.get(), [&](const Value& request, bool) -> Value {
        const std::size_t v = twin.of(request);
        const auto found = std::find(roles.begin(), roles.end(), v);
        if (found == roles.end()) return json(kUnknown);
        const int family = static_cast<int>(found - roles.begin());
        requests.push_back(family);
        if (family == 5)
            return object({{"status", text("feasible")},
                           {"termination", text("search_exhausted")},
                           {"attempts", json("[]")},
                           {"best", object(with(fields(best(real(10.1))), "plan", json(R"({"ticks": 3, "events": []})")))}});
        return outcome(real(values.at(static_cast<std::size_t>(family))));
    });
    std::sort(requests.begin(), requests.end());
    EXPECT_EQ((std::vector<int>{0, 1, 2, 3, 4, 5}), requests);
    EXPECT_EQ(10., objective_of(result));
    EXPECT_TRUE(json_eq(json("[9.9, 9.8]"), objectives(key(key(result, "repairState"), "fallbackVariants"))));
}

TEST(RepairResumeTests, NodeAlternativesKeepEachBranchChoiceAndItsCloseTimings) {
    const auto variant = [](const std::string& name, const char* choice, const Value& value) {
        AcceptedVariant v;
        v.branch = name;
        v.best = test::route_best(object(with(fields(best(value)), "alternativeBranchKey", text(choice))));
        return v;
    };
    const std::vector<AcceptedVariant> accepted = {
        variant(branch_key({}), "a", integer_value(10)), variant("a1", "a", real(9.9)),
        variant("a2", "a", real(9.8)),                         variant("a3", "a", real(9.75)),
        variant("b0", "b", real(9.95)),                        variant("b1", "b", real(9.0)),
        variant("b2", "b", real(9.9)),                         variant("c0", "c", real(5.))};
    const ObjectiveSense sense = route_from_value(route()).objective.sense;
    const std::vector<AcceptedVariant> held = node_alternatives(accepted, RepairBranch{}, sense);
    // Choice a: the incumbent's two close timings; b: its best plus its one timing within 0.3; c: its best.
    Array branches;
    for (const AcceptedVariant& v : held) branches.push_back(text(v.branch));
    EXPECT_TRUE(json_eq(json(R"(["b0", "a1", "b2", "a2", "c0"])"), array(branches)));
}

// The SwitchTickFamilyClimbs... scenario on option_source(6) cut at two solves; the resume takes
// option_source(6, saved constraintGeneration) as GlobalBudgetTests does, and the uninterrupted run's whole request list
// is the oracle.
TEST(RepairResumeTests, ResumedClimbSolvesNothingTwice) {
    const Twin twin(test::option_source(kClimbTicks));
    const std::vector<std::size_t> family = twin.points(single_switch_family(twin));
    const auto value = peak_at_first(twin, family);
    const std::unique_ptr<ConstraintVariants> whole = test::option_source(kClimbTicks);
    const Climb reference = climb(twin, whole.get(), value, kClimbSolves);
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kClimbTicks);
    const Climb first = climb(twin, source.get(), value, 2);
    EXPECT_TRUE(json_eq(text("numerical_call_limit"), key(first.result, "termination")));
    const Value saved = round_trip(key(first.result, "repairState"));
    const std::unique_ptr<ConstraintVariants> resumed = test::option_source(kClimbTicks, key(saved, "constraintGeneration"));
    const Climb second = climb(twin, resumed.get(), value, kClimbSolves, true, saved);
    std::vector<std::size_t> both = first.requests;
    both.insert(both.end(), second.requests.begin(), second.requests.end());
    EXPECT_EQ(reference.requests, both);
    EXPECT_EQ(0., objective_of(second.result));
}

// Walk rows: roles are the first points of distinct families of option_source(4) (three points of one family for the
// close-second row), every other variant unknown; the confirmation walk's calls are route_search's `confirmation`.
constexpr int kWalkTicks = 4;

// One to one on roles.
TEST(RepairResumeTests, WalkAcceptsAnUnalarmedBestWithoutIpopt) {
    const Twin twin(test::option_source(kWalkTicks));
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kWalkTicks);
    const Walk w = walk(twin, source.get(), twin.first_points(2), {10, 9}, {});
    EXPECT_EQ((std::vector<int>{0, 1}), w.loop);
    EXPECT_EQ(std::vector<int>{}, w.walks);
    EXPECT_EQ(10., objective_of(w.result));
}

// The incumbent's rows are role 0's rows.
TEST(RepairResumeTests, WalkStopsWhenTheConfirmedPointBeatsTheNextRelaxedOne) {
    const Twin twin(test::option_source(kWalkTicks));
    const std::vector<std::size_t> roles = twin.first_points(3);
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kWalkTicks);
    const Walk w = walk(twin, source.get(), roles, {10, 9, 8}, {{0, 9.5}, {1, 9.4}});
    EXPECT_EQ(std::vector<int>{0}, w.walks);
    EXPECT_EQ(9.5, objective_of(w.result));
    EXPECT_TRUE(json_eq(twin.rows(roles[0]), key(key(key(w.result, "repairState"), "incumbent"), "rows")));
}

// One to one on roles.
TEST(RepairResumeTests, WalkMovesPastAnIpoptRejectionAndNeverHoldsIt) {
    const Twin twin(test::option_source(kWalkTicks));
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kWalkTicks);
    const Walk w = walk(twin, source.get(), twin.first_points(3), {10, 9.9, 9.8}, {{0, std::nullopt}});
    EXPECT_EQ(std::vector<int>{0}, w.walks);
    EXPECT_EQ(9.9, objective_of(w.result));
    EXPECT_TRUE(json_eq(json("[9.8]"), objectives(key(key(w.result, "repairState"), "fallbackVariants"))));
}

// One to one on roles.
TEST(RepairResumeTests, WalkStopsAfterThreeExaminedOnceOneIsConfirmed) {
    const Twin twin(test::option_source(kWalkTicks));
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kWalkTicks);
    const Walk w = walk(twin, source.get(), twin.first_points(5), {10, 9.9, 9.8, 9.7, 9.6},
                        {{0, 5.}, {1, 5.1}, {2, 5.2}, {3, 5.3}});
    EXPECT_EQ((std::vector<int>{0, 1, 2}), w.walks);
    EXPECT_EQ(5.2, objective_of(w.result));
}

// One to one on roles.
TEST(RepairResumeTests, WalkContinuesPastThreeUntilOneConfirms) {
    const Twin twin(test::option_source(kWalkTicks));
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kWalkTicks);
    const Walk w = walk(twin, source.get(), twin.first_points(5), {10, 9.9, 9.8, 9.7, 9.6},
                        {{0, std::nullopt}, {1, std::nullopt}, {2, std::nullopt}, {3, std::nullopt}});
    EXPECT_EQ((std::vector<int>{0, 1, 2, 3}), w.walks);
    EXPECT_EQ(9.6, objective_of(w.result));
}

// The roles are the first three points of the first family with at least three.
TEST(RepairResumeTests, WalkKeepsACloseSecondOfAFamilyAndDropsItsThird) {
    const Twin twin(test::option_source(kWalkTicks));
    std::vector<std::size_t> roles;
    for (const std::string& name : twin.families())
        if (const std::vector<std::size_t> points = twin.points(name); roles.empty() && points.size() >= 3)
            roles.assign(points.begin(), points.begin() + 3);
    ASSERT_EQ(3u, roles.size());
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kWalkTicks);
    const Walk w = walk(twin, source.get(), roles, {10, 9.9, 9.8}, {{0, std::nullopt}, {1, std::nullopt}, {2, 9.}}, 100,
                        kNull, false);
    EXPECT_EQ((std::vector<int>{0, 1}), w.walks);
    EXPECT_TRUE(is_null(key(w.result, "best")));
}

// One to one on roles.
TEST(RepairResumeTests, WalkWithoutAConfirmedCandidateRejectsTheNode) {
    const Twin twin(test::option_source(kWalkTicks));
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kWalkTicks);
    const Walk w = walk(twin, source.get(), twin.first_points(2), {10, 9}, {{0, std::nullopt}, {1, std::nullopt}});
    EXPECT_EQ((std::vector<int>{0, 1}), w.walks);
    EXPECT_TRUE(is_null(key(w.result, "best")));
    const SolvePolicy policy = policy_spec(json(R"({"purpose": "node", "stopOnFeasible": false, "rankEqualCost": true,
                                             "oracleRejection": true, "numerical": "relaxed"})"),
                                     false);
    EXPECT_TRUE(json_eq(text("oracle_rejected"),
                        codec::encode(outcome(test::solve_result(w.result), "node", policy).status)));
}

// The budget is the loop request count L of the uninterrupted run (roles and unknown variants), so the walk's first
// confirmation is the solve cut; the resume source is option_source(4, saved
// constraintGeneration), and "no loop request" covers every variant.
TEST(RepairResumeTests, InterruptedWalkResumesWithoutRepeatingASolve) {
    const Twin twin(test::option_source(kWalkTicks));
    const std::vector<std::size_t> roles = twin.first_points(2);
    const std::unique_ptr<ConstraintVariants> whole = test::option_source(kWalkTicks);
    const Walk reference = walk(twin, whole.get(), roles, {10, 9}, {{0, 9.5}});
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kWalkTicks);
    const Walk first = walk(twin, source.get(), roles, {10, 9}, {{0, 9.5}}, reference.solved);
    EXPECT_TRUE(is_null(key(first.result, "best")));
    EXPECT_EQ((std::vector<int>{0, 1}), first.loop);
    EXPECT_EQ(std::vector<int>{}, first.walks);
    EXPECT_TRUE(json_eq(twin.rows(roles[0]), key(key(key(first.result, "repairState"), "inFlight"), "rows")));
    const Value saved = round_trip(key(first.result, "repairState"));
    const std::unique_ptr<ConstraintVariants> resumed = test::option_source(kWalkTicks, key(saved, "constraintGeneration"));
    const Walk second = walk(twin, resumed.get(), roles, {10, 9}, {{0, 9.5}}, 100, saved);
    EXPECT_EQ(0, second.solved);
    EXPECT_EQ(std::vector<int>{0}, second.walks);
    EXPECT_EQ(9.5, objective_of(second.result));
}

// Every twin variant is solved, in emission order.
TEST(RepairResumeTests, WithoutClimbingEveryAlternativeIsSolved) {
    const Twin twin(test::option_source(kClimbTicks));
    const std::vector<std::size_t> family = twin.points(single_switch_family(twin));
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kClimbTicks);
    const Climb c = climb(twin, source.get(), peak_at_first(twin, family), kClimbSolves, false);
    std::vector<std::size_t> expected(twin.variants.size());
    for (std::size_t i = 0; i < expected.size(); ++i) expected[i] = i;
    EXPECT_EQ(expected, c.requests);
}

// ---- incumbent fixes

// One repair with an incumbent seed, without work hooks.
Value exercise_incumbent(bool valid_seed = true, bool repair = false, bool error = false, bool cancel = false) {
    const Value request = json(R"({"constraints": [], "maxTotalRunTicks": 0,
                                   "objective": {"axis": "X", "sense": "MAX"}})");
    std::vector<Value> calls;
    RepairOptions o;
    o.seconds = 1;
    o.candidate_seconds = .1;
    o.retries = 0;
    o.rank_equal_cost = true;
    o.optimize_goal = true;
    o.route_search = [&](const Route& branch_route, const SolveHooks&, const RouteSearch& search, bool) {
        const Value branch = to_value(branch_route);
        calls.push_back(branch);
        if (calls.size() == 1) {
            search.on_candidate(test::route_best(best(integer_value(valid_seed ? 1 : 2))));
            const char* status = error ? "error" : cancel ? "cancelled" : "feasible";
            const char* termination = error ? "error" : cancel ? "cancelled" : "search_exhausted";
            return test::solve_result(object({{"status", text(status)}, {"termination", text(termination)},
                                              {"attempts", json("[]")},
                                              {"best", error || cancel ? kNull : best(integer_value(2))}}));
        }
        return test::solve_result(object({{"status", text("feasible")}, {"termination", text("search_exhausted")},
                                          {"attempts", json("[]")}, {"best", best(integer_value(3))}}));
    };
    o.vertical_check = [](const Route&, const std::vector<LegProfile>&, const Plan&) { return vertical(); };
    o.candidate_filter = [repair](const Plan&, const Candidate& candidate, const VerticalCheck&) {
        FilterVerdict verdict;
        verdict.accepted = !json_equal(value(candidate.objective), integer_value(2));
        verdict.alternatives.emplace();
        if (repair)
            verdict.alternatives->push_back(
                constraint_rows_from_value(json(R"([{"leg": 0, "offset": 0, "mode": "X", "cmp": "GE", "rhs": 0}])")));
        return verdict;
    };
    const Value result =
        to_value(solve_contact_branches(test::repair_route(request), {}, {}, SolveHooks{}, o, nullptr));
    if (valid_seed) {
        EXPECT_TRUE(json_eq(integer_value(repair ? 3 : 1), key(key(key(result, "best"), "candidate"), "objective")));
        EXPECT_TRUE(json_eq(text("feasible"), key(result, "status")));
    }
    EXPECT_EQ(repair ? 2u : 1u, calls.size());
    return result;
}

TEST(IncumbentFixTests, OuterIncumbentSurvivesInvalidPolishAndRepairContinues) { exercise_incumbent(true, true); }

TEST(IncumbentFixTests, InvalidSeedIsNeverRetained) {
    const Value result = exercise_incumbent(false);
    EXPECT_TRUE(is_null(key(result, "best")));
}

TEST(IncumbentFixTests, OuterIncumbentSurvivesLaterSolverError) { exercise_incumbent(true, false, true); }

TEST(IncumbentFixTests, OuterIncumbentSurvivesLaterCancellation) { exercise_incumbent(true, false, false, true); }

// ---- the anchor search's repair cases

// The repair of route() (seconds 1, candidate seconds .1, no retries) with `find` as its route search; vertical_check
// is set only when `patch_vertical`.
RepairOptions anchor_options(const Find& find, bool patch_vertical) {
    RepairOptions o;
    o.seconds = 1;
    o.candidate_seconds = .1;
    o.retries = 0;
    o.route_search = [find](const Route& r_route, const SolveHooks&, const RouteSearch& search, bool) {
        const Value r = to_value(r_route);
        return test::solve_result(find(r, search));
    };
    if (patch_vertical)
        o.vertical_check = [](const Route&, const std::vector<LegProfile>&, const Plan&) { return vertical(); };
    return o;
}

TEST(AnchorRepairTests, StopPolicyKeepsValidationAndCannotReusePolishedContext) {
    Array requested;
    const Find solve = [&](const Value&, const RouteSearch& search) {
        requested.push_back(search.stop_on_feasible ? boolean(*search.stop_on_feasible) : kNull);
        return outcome();
    };
    const auto invoke_with = [&](bool stop_on_feasible, const Value& resume_state) {
        RepairOptions o = anchor_options(solve, true);
        o.optimize_goal = true;
        o.rank_equal_cost = false;
        o.candidate_filter = accepts(true);
        o.stop_on_feasible = stop_on_feasible;
        o.resume_state = test::repair_state(resume_state);
        return to_value(solve_contact_branches(test::repair_route(route()), {}, {}, SolveHooks{}, o, nullptr));
    };
    const Value first = invoke_with(true, kNull);
    const Value second = invoke_with(false, key(first, "repairState"));
    EXPECT_TRUE(json_eq(json("[true, false]"), array(requested)));
    EXPECT_FALSE(is_truthy(key(key(second, "repairResume"), "compatible")));
}

TEST(AnchorRepairTests, ARelaxedRepairStateNeverResumesUnderIpopt) {
    const auto invoke_with = [](const char* backend, const Value& resume_state = kNull) {
        RepairOptions o = anchor_options(returns(outcome()), true);
        o.repair_scope.emplace();
        o.repair_scope->solve_policy = policy_spec(object({{"numerical", text(backend)}}), false);
        o.candidate_filter = accepts(true);
        o.resume_state = test::repair_state(resume_state);
        return to_value(solve_contact_branches(test::repair_route(route()), {}, {}, SolveHooks{}, o, nullptr));
    };
    const Value relaxed = invoke_with("relaxed");
    EXPECT_TRUE(is_truthy(key(key(invoke_with("relaxed", key(relaxed, "repairState")), "repairResume"), "compatible")));
    EXPECT_FALSE(is_truthy(key(key(invoke_with("ipopt", key(relaxed, "repairState")), "repairResume"), "compatible")));
    EXPECT_FALSE(
        is_truthy(key(key(invoke_with("relaxed_pipeline", key(relaxed, "repairState")), "repairResume"), "compatible")));
    EXPECT_THROW(policy_spec(object({{"numerical", text("gurobi")}}), false), std::invalid_argument);
}

TEST(AnchorRepairTests, CompletedOracleRejectsOnlySelectedModelAndLimitsStayPending) {
    const auto invoke_with = [](const char* worker_status, const char* termination = "worker_finished") {
        const Value diagnostic = object({{"status", text("unknown")}, {"termination", text(termination)},
                                         {"workerStatus", text(worker_status)}});
        const Value response = object({{"status", text("unknown")}, {"best", kNull}, {"termination", text("search_exhausted")},
                                       {"attempts", array({object({{"diagnostics", array({diagnostic})}})})}});
        RepairOptions o = anchor_options(returns(response), false);
        o.oracle_rejection = true;
        return to_value(solve_contact_branches(test::repair_route(route()), {}, {}, SolveHooks{}, o, nullptr));
    };
    const Value rejected = key(invoke_with("Infeasible_Problem_Detected"), "repairState");
    const Value limited = key(invoke_with("Maximum_CpuTime_Exceeded"), "repairState");
    EXPECT_TRUE(is_truthy(key(first_of(key(rejected, "completed")), "oracleRejected")));
    EXPECT_TRUE(json_eq(json("[]"), key(rejected, "unresolved")));
    EXPECT_FALSE(is_truthy(key(first_of(key(limited, "completed")), "oracleRejected")));
    EXPECT_EQ(1u, length(key(limited, "unresolved")));
    // Every unsolved relaxed request is an infeasible verdict, a primal-infeasible one or not.
    for (const char* status : {"PrimalInfeasible", "NumericalError", "MaxIterations"}) {
        const Value completed = key(key(invoke_with(status, "disk_finished"), "repairState"), "completed");
        EXPECT_TRUE(is_truthy(key(first_of(completed), "oracleRejected"))) << status;
    }
    // So is a relaxed point the scalar validator rejects.
    const Value completed = key(key(invoke_with("Solved", "disk_rejected"), "repairState"), "completed");
    EXPECT_TRUE(is_truthy(key(first_of(completed), "oracleRejected")));
}

TEST(AnchorRepairTests, PreSolveProofsCompleteAnAlternativeWithoutIpopt) {
    const Value certificate = json(R"({"reason": "disk_control_relaxation_infeasible"})");
    const auto invoke_with = [&](const char* termination) {
        const Value response = object({{"status", text("unknown")}, {"best", kNull}, {"termination", text(termination)},
                                       {"attempts", array({object({{"status", text("blocked")}, {"certificate", certificate}})})}});
        RepairOptions o = anchor_options(returns(response), false);
        o.oracle_rejection = true;
        return to_value(solve_contact_branches(test::repair_route(route()), {}, {}, SolveHooks{}, o, nullptr));
    };
    const Value proven = invoke_with("search_exhausted");
    const Value& completed_list = key(key(proven, "repairState"), "completed");
    ASSERT_EQ(1u, length(completed_list));  // completed, = ...
    const Value& completed = items(completed_list)[0];
    EXPECT_TRUE(json_eq(array({boolean(true), boolean(false), array({certificate})}),
                      array({key(completed, "proven"), key(completed, "oracleRejected"), key(completed, "certificates")})));
    EXPECT_TRUE(json_eq(json("[]"), key(key(proven, "repairState"), "unresolved")));
    const SolvePolicy policy = policy_spec(json(R"({"purpose": "node", "oracleRejection": true})"), true);
    EXPECT_TRUE(json_eq(text("oracle_rejected"),
                        codec::encode(pkc::outcome(test::solve_result(proven), "model", policy).status)));
    const Value interrupted = key(invoke_with("deadline"), "repairState");
    EXPECT_FALSE(is_truthy(key(first_of(key(interrupted, "completed")), "proven")));
    EXPECT_EQ(1u, length(key(interrupted, "unresolved")));
}

}  // namespace
}  // namespace pkc
