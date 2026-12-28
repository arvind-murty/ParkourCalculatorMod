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
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/feasibility.hpp"
#include "pkc/work.hpp"
#include "constraints/variant_state.hpp"
#include "schema.hpp"
#include "search/result_records.hpp"
#include "support/repair.hpp"
#include "support/search.hpp"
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
        rows.push_back(object({{"t1", integer_value(1)}, {"mode", text("X")},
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
    bool stays_back(std::size_t i) const { return items(key(variants.at(i), "switches")).empty(); }
    // The first points of the first k corner families (staying back has no switch tick; behind wall 0 its node offers
    // nothing new).
    std::vector<std::size_t> first_points(std::size_t k) const {
        std::vector<std::size_t> out;
        for (const std::string& name : families())
            if (out.size() < k && !stays_back(points(name).front())) out.push_back(points(name).front());
        if (out.size() < k) throw std::out_of_range("the source has fewer than k corner families");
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
    std::shared_ptr<const SceneGeometry> faces;  // unset: geometry's solid i is block "w<i>"
    Value resume_state;
    VerticalCheck vertical = pkc::vertical();  // the patched validate_vertical_schedule's answer
    std::function<SceneCheck(const SceneGeometry& faces, const CollisionScene& geometry, const SceneCheckRequest& request,
                             double seconds)>
        check_scene;  // the patched check_geometry's answer
    Value request_route = route();
    std::optional<Profile> profile;  // replaces the route's
    bool defer_last_movement = false, fixed_branch = false;
    DebugSink debug;
};

// The patched find_route, told whether it is the confirmation walk's call.
using Answer = std::function<Value(const Value& request, bool confirmation)>;

Value invoke_source(const Sourced& o, ConstraintVariants* variants, const Answer& find) {
    const std::shared_ptr<SearchWork> work = o.work;
    SolveHooks hooks;
    hooks.work_check = o.work_check ? o.work_check : std::function<void()>([work] { work->check(); });
    hooks.work_accepted = [work] { work->accepted(); };
    hooks.check_scene = o.check_scene;
    RepairOptions r;
    r.seconds = o.seconds;
    r.candidate_seconds = .1;
    r.retries = 0;
    r.rank_equal_cost = true;
    r.optimize_goal = true;
    r.candidate_filter = accepts(true);
    r.resume_state = test::repair_state(o.resume_state);
    r.climb_families = o.climb_families;
    r.defer_last_movement = o.defer_last_movement;
    r.fixed_branch = o.fixed_branch;
    r.debug = o.debug;
    r.geometry = o.geometry;
    r.faces = o.faces;
    if (o.geometry && !o.faces) {
        std::vector<std::string> blocks;
        for (std::size_t i = 0; i < o.geometry->solids.size(); ++i) blocks.push_back("w" + std::to_string(i));
        r.faces = std::make_shared<const SceneGeometry>(o.geometry->solids, std::move(blocks));
    }
    if (o.confirm)  // a set confirmation solve enables the walk; route_search answers its calls
        r.confirm = [](const Problem&, double, bool, const std::function<void(const Candidate&)>&) -> NumericalResult {
            throw std::logic_error("the confirmation solve runs through route_search");
        };
    r.route_search = [&](const Route& request_route, const SolveHooks&, const RouteSearch&, bool confirmation) {
        const Value request = to_value(request_route);
        work->before_solve();
        return test::solve_result(find(request, confirmation));
    };
    r.vertical_check = [vertical = o.vertical](const Route&, const Profile&, const Plan&) { return vertical; };
    Route typed_route = test::repair_route(o.request_route);
    if (o.profile) typed_route.profile.profile = *o.profile;
    return to_value(solve_contact_branches(typed_route, hooks, r, variants));
}

// A climbing repair on option_source(n): value(i) answers twin variant i
// (nullopt: an unknown point); the requests are twin indices.
struct Climb {
    Value result;
    std::vector<std::size_t> requests;
};

Climb climb(const Twin& twin, ConstraintVariants* source, const std::function<std::optional<double>(std::size_t)>& value,
            std::int64_t solves, bool climb_families = true, const Value& resume_state = kNull,
            const Value& request_route = route()) {
    Climb out;
    Sourced o;
    o.request_route = request_route;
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

double objective_of(const Value& result) { return num(key(key(key(result, "best"), "candidate"), "objective")); }

// RepairResumeTests.walk(relaxed, confirmed, ...): role i is twin variant roles[i]; its loop solve answers relaxed[i] as
// a relaxed best that alarms when `confirmed` has an entry, whose value (nullopt: no point) the confirmation walk's solve
// returns. Other variants are unknown and never alarm. `loop` and `walks` log role indices; `solved` counts every loop
// request.
struct Walk {
    Value result;
    std::vector<int> loop, walks;
    std::int64_t solved = 0;
};

// A loop solve's relaxed best of `value` (problem hash `hash`), its solved disk record alarmed at tick 0 when `alarmed`:
// a point the walk must confirm.
Value relaxed_answer(double value, const std::string& hash, bool alarmed) {
    Object found_best = fields(best(real(value)));
    put(found_best, "problemHash", text(hash));
    put(found_best, "candidate", object(with(fields(at(found_best, "candidate")), "model", text("relaxed_disk"))));
    const Value disk = object({{"status", text("Solved")},
                               {"outcome", text("feasible")},
                               {"iterations", integer_value(1)},
                               {"alarmTicks", alarmed ? json("[0]") : json("[]")}});
    return object({{"status", text("feasible")},
                   {"termination", text("search_exhausted")},
                   {"best", object(std::move(found_best))},
                   {"attempts", array({object({{"diagnostics", array({object({{"problemHash", text(hash)},
                                                                              {"status", text("feasible")},
                                                                              {"disk", disk}})})}})})}});
}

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
        return relaxed_answer(relaxed.at(static_cast<std::size_t>(i)), std::to_string(i), confirmed.count(i) != 0);
    });
    return out;
}

Value objectives(const Value& variants) {  // each variant's best candidate objective
    Array out;
    for (const Value& v : items(variants)) out.push_back(key(key(key(v, "best"), "candidate"), "objective"));
    return array(std::move(out));
}

// The objectives of what a decision node or leg queues beside a solve's best (node_alternatives of its repair state).
Value queued_objectives(const Value& result) {
    const std::shared_ptr<const RepairState> state = test::repair_state(key(result, "repairState"));
    Array queued;
    for (const AcceptedVariant& v : node_alternatives(*state, route_from_value(route()).objective.sense))
        queued.push_back(to_value(v));
    return objectives(array(std::move(queued)));
}

using test::front_faces;
using test::walls;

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
    Object request = fields(test::route());  // a version 2 program route request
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
    setup.position = 0.;
    setup.velocity = 0.;
    setup.threshold = .005;
    setup.jump_velocity = {{}, {}};
    setup.sneak = {false, false};
    return check;
}

// Without a generator the loop solves the route alone; a scene hit then has nothing to repair it with.
TEST(RepairTreeTests, ASceneHitWithoutAGeneratorEndsItsBranch) {
    Sourced o;
    o.geometry = solids_scene("[[1.5, 0.0, 0.0, 2.5, 3.0, 1.0]]");
    o.vertical = checked_vertical();
    o.check_scene = [](const SceneGeometry&, const CollisionScene&, const SceneCheckRequest&, double) {
        // The clipped move stops on the wall's X- face (x = 1.2 in player space).
        SceneCheck check;
        check.feasible = false;
        check.face = "w0 X-";
        check.rectangle = 0;
        check.tick = 0;
        check.reason = SceneCheckReason::scene_collision;
        check.axis = 0;
        check.direction = 1;
        check.position = std::array<double, 3>{1.2, 1.0, 0.5};
        return check;
    };
    std::int64_t solves = 0;
    const Value result = invoke_source(o, nullptr, [&](const Value&, bool) {
        ++solves;
        return outcome();
    });
    EXPECT_EQ(1, solves);
    EXPECT_TRUE(is_null(key(result, "best")));
    EXPECT_EQ(0, as_int(key(key(result, "avoidanceMetrics"), "hitPoints")));
}

// ---- the repair tree on walls(): by default a request clips the X- face of the first wall none of its rows hold the
// player off (a row's name lists the faces it holds the player beyond); `value` answers a request's objective (MAX;
// nullopt: an unknown point). Requests are named by twins of the generators.
struct Tree {
    Value result;
    std::vector<Value> requests;
    std::vector<Value> debug;  // with debug on: each event's fields and its "kind"
};

bool avoids(const Value& constraints, int wall) {
    const std::string block = "w" + std::to_string(wall) + " ";
    for (const Value& r : items(constraints))
        if (const Value* name = get(fields(r), "name"); name && as_text(*name).find(block) != std::string::npos) return true;
    return false;
}

// A scene clip: the wall, the clipped move's axis and direction, and where the player's centre stopped.
struct Clip {
    int wall, axis, direction;
    std::array<double, 3> at;
    std::int64_t tick = 0;  // the clipped move's tick
};

Clip near_side(int wall) { return {wall, 0, 1, {2. * wall - .3, 1., 0.}}; }  // moving +X into its X- face

SceneCheck clip_check(const SceneGeometry& faces, const std::optional<Clip>& hit) {
    SceneCheck check;
    check.feasible = !hit;
    if (!hit) return check;
    // The wall's face toward the move (walls are apart: each side is its own face) and the rectangle holding the stop.
    const Face& face = faces.face("w" + std::to_string(hit->wall) + " " + std::string(1, "XYZ"[hit->axis]) +
                                  (hit->direction > 0 ? "-" : "+"));
    const int u = hit->axis == 0 ? 1 : 0, v = hit->axis == 2 ? 1 : 2;
    check.clips = std::vector<SceneClip>{{face.name,
                                          static_cast<std::int64_t>(cover_rectangle(face, hit->at[u], hit->at[v])),
                                          hit->axis, hit->direction, hit->at}};
    check.tick = hit->tick;
    check.reason = SceneCheckReason::scene_collision;
    return check;
}

std::optional<Clip> first_unavoided(const Value& constraints) {  // of the first two walls
    for (int wall : {0, 1})
        if (!avoids(constraints, wall)) return near_side(wall);
    return std::nullopt;
}

Tree tree(ConstraintVariants* root, const std::function<std::optional<double>(const Value& constraints)>& value,
          const std::function<std::optional<Clip>(const Value& constraints)>& clipped = first_unavoided,
          std::int64_t solves = 1000, const Value& resume_state = kNull, const std::vector<Value>& before = {},
          bool debug = false) {
    Tree out;
    Sourced o;
    if (debug)
        o.debug = [&out](const char* kind, Object fields) {
            fields.emplace_back("kind", text(kind));
            out.debug.push_back(object(std::move(fields)));
        };
    o.work = std::make_shared<SearchWork>(solves);
    o.seconds = 30;
    o.climb_families = true;
    o.resume_state = resume_state;
    o.geometry.emplace();
    o.faces = root->inputs().geometry;
    o.vertical = checked_vertical();
    std::vector<Value>& requests = out.requests;
    o.check_scene = [&requests, &clipped, &before](const SceneGeometry& faces, const CollisionScene&,
                                                   const SceneCheckRequest&, double) {
        // A resumed tree first re-checks the result its saved state holds, solved by the earlier run's last request.
        return clip_check(faces, clipped(requests.empty() ? before.back() : requests.back()));
    };
    out.result = invoke_source(o, root, [&](const Value& request, bool) {
        requests.push_back(key(request, "constraints"));
        const std::optional<double> v = value(requests.back());
        return v ? outcome(real(*v)) : json(kUnknown);
    });
    return out;
}

std::int64_t metric(const Value& result, const char* name) { return as_int(key(key(result, "avoidanceMetrics"), name)); }

Obstacle wall_face(int wall) { return walls(1, {})->obstacle_key("w" + std::to_string(wall) + " X-", 0, {}); }

// The root of the tree rows: two walls, avoiding wall 0, so each of its points hits wall 1.
std::unique_ptr<ConstraintVariants> wall0_root(const Value& state = kNull, int count = 2, int ticks = 4) {
    return walls(count, Obstacles{wall_face(0)}, state, ticks);
}

// The path every `best` answer solves to, which a node its point opens measures against.
std::vector<std::array<double, 2>> answered_path() {
    return codec::from_value<std::vector<std::array<double, 2>>>(key(key(best(integer_value(1)), "candidate"), "positions"),
                                                                 "positions");
}

// The twin of the node a point with `rows` opens on the scene of `count` walls: `wall` avoided on top of those rows.
Twin node_twin(const Value& rows, int wall = 1, int count = 2) {
    return Twin(wall0_root(kNull, count)
                    ->child(wall_face(wall), constraint_rows_from_value(rows), {}, answered_path(), nullptr));
}

Twin children_of(const Twin& root, std::size_t i) { return node_twin(root.rows(i)); }

std::optional<std::size_t> index_of(const Twin& twin, const Value& constraints) {
    const auto found = std::find(twin.keys.begin(), twin.keys.end(), dumps(constraints, true, true));
    if (found == twin.keys.end()) return std::nullopt;
    return static_cast<std::size_t>(found - twin.keys.begin());
}

TEST(RepairTreeTests, AHitPointOpensOneChildAndItsSiblingsBelowTheTopPointsAreDropped) {
    // Every root point hits wall 1. Only the best, A (10), is expanded: its node's variants avoid wall 1 on top of A's
    // rows. Every other point ranks more than 0.3 below its clean children (9) and is dropped; nothing is solved twice.
    const Twin root(wall0_root());
    const std::size_t a = root.first_points(1)[0];
    const Twin children = children_of(root, a);
    const std::unique_ptr<ConstraintVariants> source = wall0_root();
    const Tree t = tree(source.get(), [&](const Value& c) -> std::optional<double> {
        if (const auto i = index_of(root, c)) return *i == a ? 10. : 5.;
        return 9.;
    });
    std::set<std::string> seen;
    std::int64_t at_root = 0, below = 0;
    for (const Value& c : t.requests) {
        EXPECT_TRUE(seen.insert(dumps(c, true, true)).second);
        if (index_of(root, c)) {
            ++at_root;
        } else {
            ++below;
            EXPECT_TRUE(index_of(children, c));
        }
    }
    EXPECT_GT(below, 0);
    EXPECT_EQ(9., objective_of(t.result));
    EXPECT_EQ(1, metric(t.result, "repairNodes"));
    EXPECT_EQ(at_root, metric(t.result, "hitPoints"));
    EXPECT_EQ(at_root - 1, metric(t.result, "droppedHits"));
    EXPECT_EQ("repair_hit", as_text(key(first_of(key(t.result, "contactAttempts")), "reason")));
    EXPECT_TRUE(json_eq(text("contact_search_exhausted"), key(t.result, "termination")));
}

TEST(RepairTreeTests, DebugEventsDescribeTheTreeAndChangeNothing) {
    // The tree above with the debug events on: the same requests and result. Every request is a solve event; each
    // root point's is a hit on w1 X- with its trajectory, and the decisions expand A and drop the others.
    const Twin root(wall0_root());
    const std::size_t a = root.first_points(1)[0];
    const auto value = [&](const Value& c) -> std::optional<double> {
        if (const auto i = index_of(root, c)) return *i == a ? 10. : 5.;
        return 9.;
    };
    const std::unique_ptr<ConstraintVariants> off_source = wall0_root(), on_source = wall0_root();
    const Tree off = tree(off_source.get(), value);
    const Tree on = tree(on_source.get(), value, first_unavoided, 1000, kNull, {}, true);
    ASSERT_EQ(off.requests.size(), on.requests.size());
    for (std::size_t i = 0; i < off.requests.size(); ++i) EXPECT_TRUE(json_eq(off.requests[i], on.requests[i]));
    EXPECT_TRUE(json_eq(key(off.result, "avoidanceMetrics"), key(on.result, "avoidanceMetrics")));
    EXPECT_EQ(objective_of(off.result), objective_of(on.result));
    EXPECT_TRUE(off.debug.empty());
    std::int64_t solves = 0, hits = 0, climbs = 0, dropped = 0;
    std::string a_branch;
    std::vector<std::string> expanded;
    for (const Value& e : on.debug) {
        const std::string kind = as_text(key(e, "kind"));
        if (kind == "solve") {
            ++solves;
            if (as_text(key(e, "outcome")) != "hit") continue;
            EXPECT_TRUE(json_eq(boolean(false), key(e, "repeat")));
            EXPECT_EQ("w1 X-", as_text(key(key(e, "hit"), "face")));
            EXPECT_EQ("w1 X-", as_text(key(key(e, "sceneCheck"), "face")));
            EXPECT_FALSE(items(key(e, "positions")).empty());
            EXPECT_FALSE(items(key(e, "y")).empty());
            ++hits;
            if (num(key(e, "objective")) == 10.) a_branch = as_text(key(e, "branch"));
        } else if (kind == "climb") {
            ++climbs;
        } else if (kind == "decision") {
            dropped += static_cast<std::int64_t>(items(key(e, "dropped")).size());
            if (!is_null(key(e, "next"))) expanded.push_back(as_text(key(e, "next")));
        }
    }
    EXPECT_EQ(static_cast<std::int64_t>(on.requests.size()), solves);
    EXPECT_EQ(metric(on.result, "hitPoints"), hits);
    EXPECT_LT(0, climbs);
    EXPECT_EQ(std::vector<std::string>{a_branch}, expanded);
    EXPECT_EQ(metric(on.result, "droppedHits"), dropped);
}

TEST(RepairTreeTests, AConfirmationThatClipsAFaceOpensItsNode) {
    // Every root point passes its relaxed scene check but alarms; its confirmation clips wall 1. The walk records the
    // best, A (10), as a hit point and the repair goes on: A's node avoids wall 1, its unalarmed point (9) is kept.
    const Twin root(wall0_root());
    const std::size_t a = root.first_points(1)[0];
    const Twin children = children_of(root, a);
    const std::unique_ptr<ConstraintVariants> source = wall0_root();
    Sourced o;
    o.work = std::make_shared<SearchWork>(1000);
    o.seconds = 30;
    o.climb_families = true;
    o.confirm = true;
    o.geometry.emplace();
    o.faces = source->inputs().geometry;
    o.vertical = checked_vertical();
    std::vector<Value> requests;
    bool confirming = false;
    o.check_scene = [&](const SceneGeometry& faces, const CollisionScene&, const SceneCheckRequest&, double) {
        SceneCheck check;
        check.feasible = !confirming || avoids(requests.back(), 1);
        if (check.feasible) return check;
        const Clip hit = near_side(1);
        const Face& face = faces.face("w1 X-");
        check.clips = std::vector<SceneClip>{
            {face.name, static_cast<std::int64_t>(cover_rectangle(face, hit.at[1], hit.at[2])), 0, 1, hit.at}};
        check.tick = hit.tick;
        check.reason = SceneCheckReason::scene_collision;
        return check;
    };
    std::vector<Value> events;
    o.debug = [&events](const char* kind, Object fields) {
        fields.emplace_back("kind", text(kind));
        events.push_back(object(std::move(fields)));
    };
    std::set<std::string> confirmed;  // each confirmation runs once: the second walk reads the first one's
    bool a_confirmed = false;
    const Value result = invoke_source(o, source.get(), [&](const Value& request, bool confirmation) {
        requests.push_back(key(request, "constraints"));
        confirming = confirmation;
        if (confirmation) EXPECT_TRUE(confirmed.insert(dumps(requests.back(), true, true)).second);
        const std::optional<std::size_t> i = index_of(root, requests.back());
        if (confirmation) {
            a_confirmed = a_confirmed || *i == a;
            return outcome(real(*i == a ? 10. : 5.));
        }
        if (i) return relaxed_answer(*i == a ? 10. : 5., std::to_string(*i), true);
        EXPECT_TRUE(index_of(children, requests.back()));
        return relaxed_answer(9., "child", false);
    });
    EXPECT_TRUE(a_confirmed);
    ASSERT_FALSE(is_null(key(result, "best")));
    EXPECT_EQ(9., objective_of(result));
    EXPECT_EQ(1, metric(result, "repairNodes"));
    EXPECT_TRUE(index_of(children, key(key(key(result, "repairState"), "incumbent"), "rows")));
    // The debug events: A's confirmation clipped w1 X- with its trajectory, and the first walk lists A first with no
    // confirmed point; a later walk follows the repair of that hit.
    bool a_hit = false;
    std::vector<Value> walks;
    for (const Value& e : events) {
        const std::string kind = as_text(key(e, "kind"));
        if (kind == "confirmation" && num(key(e, "relaxedObjective")) == 10.) {
            EXPECT_EQ("hit", as_text(key(e, "outcome")));
            EXPECT_EQ("w1 X-", as_text(key(key(e, "hit"), "face")));
            EXPECT_FALSE(items(key(e, "positions")).empty());
            a_hit = true;
        } else if (kind == "walk") {
            walks.push_back(e);
        }
    }
    EXPECT_TRUE(a_hit);
    ASSERT_LE(2u, walks.size());
    const Value& first = first_of(key(walks[0], "order"));
    EXPECT_EQ(10., num(key(first, "objective")));
    EXPECT_TRUE(is_null(key(first, "confirmed")));
}

TEST(RepairTreeTests, AHitPointSavesThePathItsNodeMeasuresAgainst) {
    // Every answer's path is its own (x = the request's index in the uninterrupted run). A cut inside the node saves the
    // hit point with the path of the request that hit, the node's generator measures against that path, and the
    // resume is exact.
    const Twin root(wall0_root());
    const std::size_t a = root.first_points(1)[0];
    std::vector<std::string> order;  // the uninterrupted run's requests, in canonical text
    const auto run = [&](std::int64_t solves, const Value& resume_state, std::vector<Value>& requests,
                         const std::vector<Value>& before) {
        const std::unique_ptr<ConstraintVariants> source =
            wall0_root(is_null(resume_state) ? kNull : key(resume_state, "constraintGeneration"));
        Sourced o;
        o.work = std::make_shared<SearchWork>(solves);
        o.seconds = 30;
        o.climb_families = true;
        o.resume_state = resume_state;
        o.geometry.emplace();
        o.faces = source->inputs().geometry;
        o.vertical = checked_vertical();
        o.check_scene = [&](const SceneGeometry& faces, const CollisionScene&, const SceneCheckRequest&, double) {
            // A resumed tree first re-checks the result its saved state holds, solved by the earlier run's last request.
            const std::optional<Clip> hit = first_unavoided(requests.empty() ? before.back() : requests.back());
            SceneCheck check;
            check.feasible = !hit;
            if (!hit) return check;
            const Face& face = faces.face("w" + std::to_string(hit->wall) + " X-");
            check.clips = std::vector<SceneClip>{
                {face.name, static_cast<std::int64_t>(cover_rectangle(face, hit->at[1], hit->at[2])), 0, 1, hit->at}};
            check.tick = hit->tick;
            check.reason = SceneCheckReason::scene_collision;
            return check;
        };
        return invoke_source(o, source.get(), [&](const Value& request, bool) {
            requests.push_back(key(request, "constraints"));
            const std::string text = dumps(requests.back(), true, true);
            auto k = static_cast<std::size_t>(std::find(order.begin(), order.end(), text) - order.begin());
            if (k == order.size()) order.push_back(text);
            const auto i = index_of(root, requests.back());
            Object answer = fields(outcome(real(i ? (*i == a ? 10. : 5.) : 9.)));
            Object answered = fields(at(answer, "best"));
            Object candidate = fields(at(answered, "candidate"));
            Array path;
            for (int t = 0; t < 7; ++t) path.push_back(array({real(static_cast<double>(k)), real(t)}));
            put(candidate, "positions", array(std::move(path)));
            put(answered, "candidate", object(std::move(candidate)));
            put(answer, "best", object(std::move(answered)));
            return object(std::move(answer));
        });
    };
    std::vector<Value> whole;
    run(1000, kNull, whole, {});
    const auto in_node = std::find_if(whole.begin(), whole.end(), [&](const Value& r) { return !index_of(root, r); });
    ASSERT_NE(whole.end(), in_node);
    std::vector<Value> first;
    const Value cut = run(static_cast<std::int64_t>(in_node - whole.begin()) + 1, kNull, first, {});
    const Value saved = round_trip(key(cut, "repairState"));
    const Value& node = key(saved, "node");
    ASSERT_FALSE(is_null(node));
    const Value& point = items(key(saved, "hitPoints")).at(static_cast<std::size_t>(as_int(key(node, "point"))));
    const Value& positions = key(point, "positions");
    const auto k = static_cast<std::size_t>(num(items(items(positions).at(0)).at(0)));
    ASSERT_LT(k, whole.size());
    EXPECT_TRUE(index_of(root, whole[k]));
    EXPECT_FALSE(avoids(whole[k], 1));
    EXPECT_TRUE(json_eq(positions, key(key(node, "state"), "reference")));
    std::vector<Value> second;
    const Value resumed = run(1000, saved, second, first);
    EXPECT_TRUE(is_truthy(key(key(resumed, "repairResume"), "exact")));
    std::vector<Value> both = first;
    both.insert(both.end(), second.begin(), second.end());
    EXPECT_TRUE(json_eq(array(Array(whole.begin(), whole.end())), array(Array(both.begin(), both.end()))));
}

TEST(RepairTreeTests, AFixedBranchRepairsItsHitsWithChildrenAndNeverDrawsTheRootVariants) {
    // A frame-end re-solve: the route (no rows of its own here) is solved first; it clips wall 1, whose node is the root
    // generator's child, as any hit's. The root's own variants (avoiding wall 0) are never solved.
    const Twin node = node_twin(json("[]"));
    const std::unique_ptr<ConstraintVariants> source = wall0_root();
    Sourced o;
    o.work = std::make_shared<SearchWork>(1000);
    o.seconds = 30;
    o.climb_families = true;
    o.fixed_branch = true;
    o.geometry.emplace();
    o.faces = source->inputs().geometry;
    o.vertical = checked_vertical();
    std::vector<Value> requests;
    o.check_scene = [&](const SceneGeometry& faces, const CollisionScene&, const SceneCheckRequest&, double) {
        SceneCheck check;
        check.feasible = avoids(requests.back(), 1);
        if (check.feasible) return check;
        const Clip hit = near_side(1);
        const Face& face = faces.face("w1 X-");
        check.clips = std::vector<SceneClip>{
            {face.name, static_cast<std::int64_t>(cover_rectangle(face, hit.at[1], hit.at[2])), 0, 1, hit.at}};
        check.tick = hit.tick;
        check.reason = SceneCheckReason::scene_collision;
        return check;
    };
    const Value result = invoke_source(o, source.get(), [&](const Value& request, bool) {
        requests.push_back(key(request, "constraints"));
        return outcome(real(requests.size() == 1 ? 10. : 9.));
    });
    ASSERT_LE(2u, requests.size());
    EXPECT_TRUE(json_eq(json("[]"), requests[0]));
    for (std::size_t i = 1; i < requests.size(); ++i) EXPECT_TRUE(index_of(node, requests[i]));
    for (const Value& c : requests) EXPECT_FALSE(avoids(c, 0));
    EXPECT_EQ(9., objective_of(result));
    EXPECT_EQ(1, metric(result, "repairNodes"));
    const Value* generation = get(fields(key(result, "repairState")), "constraintGeneration");
    EXPECT_TRUE(!generation || is_null(*generation));
}

// Every root point (2 ticks, every position at the origin, landing at input 1 on a floor region X, Z -1..1) clips
// wall 1's face `face` at input 1, in the program's last movement; every repaired point passes.
Value clipped_last_movement(const std::string& face, bool defer) {
    const std::unique_ptr<ConstraintVariants> source = wall0_root();
    Sourced o;
    o.work = std::make_shared<SearchWork>(100);
    o.seconds = 30;
    o.geometry.emplace();
    o.faces = source->inputs().geometry;
    o.vertical = checked_vertical();
    o.defer_last_movement = defer;
    Profile& profile = o.profile.emplace();
    profile.contact_events = codec::from_value<std::vector<ContactEvent>>(
        json(R"([{"axis": "Y", "direction": -1, "offset": 1, "role": "landing", "plane": 1, "face": "floor"}])"),
        "contactEvents");
    // The landing's rectangle, as generation writes it.
    profile.position_constraints =
        finite_rows(1, {-1., -1., 1., 1.}, contact_region_offset(profile.contact_events[0]));
    const Twin root(wall0_root());
    std::vector<Value> requests;
    o.check_scene = [&](const SceneGeometry& faces, const CollisionScene&, const SceneCheckRequest&, double) {
        SceneCheck check;
        check.feasible = !index_of(root, requests.back());
        if (check.feasible) return check;
        const Face& hit = faces.face(face);
        const std::array<double, 3> at{hit.plane, 1., 0.};
        check.clips = std::vector<SceneClip>{
            {hit.name, static_cast<std::int64_t>(cover_rectangle(hit, at[1], at[2])), 0, -hit.sign, at}};
        check.tick = 1;
        check.reason = SceneCheckReason::scene_collision;
        return check;
    };
    return invoke_source(o, source.get(), [&](const Value& request, bool) {
        requests.push_back(key(request, "constraints"));
        return outcome(real(1.));
    });
}

TEST(RepairTreeTests, AClipWhoseWindowNeedsTheNextJumpWaitsForTheNextMovement) {
    // w1 X- (X 1.7) lies past the floor region, so its window wants the jump after, past the program's end: the root
    // point is kept with the clip deferred after the floor, nothing repaired.
    const Value deferred = clipped_last_movement("w1 X-", true);
    EXPECT_EQ(0, metric(deferred, "hitPoints"));
    EXPECT_TRUE(json_eq(text("floor"), key(key(key(deferred, "best"), "geometryCheck"), "deferred")));
    EXPECT_TRUE(json_eq(text("w1 X-"), key(key(key(deferred, "best"), "geometryCheck"), "face")));
    // w1 X+ (X 3.3) has the region wholly behind it, and the final arrival never defers: both are repaired.
    for (const auto& [face, defer] : {std::pair<std::string, bool>{"w1 X+", true}, {"w1 X-", false}}) {
        SCOPED_TRACE(face);
        const Value repaired = clipped_last_movement(face, defer);
        EXPECT_LE(1, metric(repaired, "hitPoints"));
        EXPECT_EQ("repair_hit", as_text(key(first_of(key(repaired, "contactAttempts")), "reason")));
    }
}

TEST(RepairTreeTests, AnExpandedPointsCleanChildCompetesWithTheCleanRoot) {
    // A hits (10) and C is clean (9.8, within 0.3): A is expanded. Children at 9.9 beat C, which stays an accepted
    // variant; children at 9.7 leave C the choice.
    const Twin root(wall0_root());
    const std::vector<std::size_t> firsts = root.first_points(2);
    const std::size_t a = firsts[0], c = firsts[1];
    for (const double child : {9.9, 9.7}) {
        const std::unique_ptr<ConstraintVariants> source = wall0_root();
        const Tree t = tree(
            source.get(),
            [&](const Value& r) -> std::optional<double> {
                if (const auto i = index_of(root, r)) return *i == a ? 10. : *i == c ? 9.8 : 5.;
                return child;
            },
            [&](const Value& r) -> std::optional<Clip> {
                if (index_of(root, r) == c) return std::nullopt;
                return first_unavoided(r);
            });
        EXPECT_EQ(std::max(child, 9.8), objective_of(t.result));
        EXPECT_EQ(1, metric(t.result, "repairNodes"));
        bool kept = false;
        for (const Value& v : items(key(key(t.result, "repairState"), "acceptedVariants")))
            kept = kept || num(key(key(key(v, "best"), "candidate"), "objective")) == 9.8;
        EXPECT_TRUE(kept);
    }
}

TEST(RepairTreeTests, WithoutACleanPointTheNextHitPointIsExpandedInTheSameSolve) {
    // A (10) is expanded first; its children are all unknown, so its subtree is dead and B (9, another family, more
    // than 0.3 below A) is expanded next: its children (8.5) are the answer. The points at 5 are then dropped.
    const Twin root(wall0_root());
    const std::vector<std::size_t> firsts = root.first_points(2);
    const std::size_t a = firsts[0], b = firsts[1];
    const Twin under_a = children_of(root, a), under_b = children_of(root, b);
    const std::unique_ptr<ConstraintVariants> source = wall0_root();
    const Tree t = tree(source.get(), [&](const Value& r) -> std::optional<double> {
        if (const auto i = index_of(root, r)) return *i == a ? 10. : *i == b ? 9. : 5.;
        if (index_of(under_a, r)) return std::nullopt;
        return 8.5;
    });
    std::optional<std::size_t> last_a, first_b;
    for (std::size_t k = 0; k < t.requests.size(); ++k) {
        if (index_of(root, t.requests[k])) continue;
        if (index_of(under_a, t.requests[k])) last_a = k;
        else if (!first_b) first_b = k;
        if (!index_of(under_a, t.requests[k])) EXPECT_TRUE(index_of(under_b, t.requests[k]));
    }
    ASSERT_TRUE(last_a && first_b);
    EXPECT_LT(*last_a, *first_b);
    EXPECT_EQ(8.5, objective_of(t.result));
    EXPECT_EQ(2, metric(t.result, "repairNodes"));
}

// A point of `family` one switch tick from point `of`, which the climb visits from it.
std::size_t neighbour(const Twin& twin, std::size_t of) {
    const Array& from = items(key(twin.variants[of], "switches"));
    for (std::size_t i : twin.points(twin.family(of))) {
        const Array& to = items(key(twin.variants[i], "switches"));
        if (to.size() != from.size()) continue;
        std::int64_t distance = 0;
        for (std::size_t k = 0; k < to.size(); ++k) distance += std::llabs(as_int(to[k]) - as_int(from[k]));
        if (distance == 1) return i;
    }
    throw std::out_of_range("no neighbouring timing");
}

TEST(RepairTreeTests, AFamilysCloseTimingIsExpandedWhileItsBestsSubtreeLives) {
    // A family's first timing A (10) and its neighbour A' (9.9) both hit. A's children are clean at 9.7: A' ranks above
    // them, so it is expanded too, its children (9) staying below. With A's children at 9.95, three of them or more
    // are the top points and A' ranks below the third: it is dropped unexpanded.
    const Twin root(wall0_root());
    const std::size_t a = root.first_points(1)[0], close = neighbour(root, a);
    const Twin under_a = children_of(root, a), under_close = children_of(root, close);
    for (const double child : {9.7, 9.95}) {
        const std::unique_ptr<ConstraintVariants> source = wall0_root();
        const Tree t = tree(source.get(), [&](const Value& r) -> std::optional<double> {
            if (const auto i = index_of(root, r)) return *i == a ? 10. : *i == close ? 9.9 : 5.;
            if (index_of(under_a, r)) return child;
            return 9.;
        });
        const bool lower = child < 9.9;
        // A child whose corner A' already sits past has A''s own rows: that request is A' itself, not its expansion.
        const bool expanded = std::any_of(t.requests.begin(), t.requests.end(), [&](const Value& r) {
            return index_of(under_close, r).has_value() && !index_of(root, r).has_value();
        });
        EXPECT_EQ(lower, expanded);
        EXPECT_EQ(child, objective_of(t.result));
        EXPECT_EQ(lower ? 2 : 1, metric(t.result, "repairNodes"));
    }
}

TEST(RepairTreeTests, AHitPointCarriesTheSidesItsPathsCornersTurnedOnto) {
    // Three walls. Every root point hits wall 1, A (10) the best; A's children hit wall 2. A root hit point carries its
    // variant's corner sides, a child's hit point A's and then its own variant's.
    const Twin root(wall0_root(kNull, 3));
    const std::size_t a = root.first_points(1)[0];
    const Twin under_a = node_twin(root.rows(a), 1, 3);
    const std::unique_ptr<ConstraintVariants> source = wall0_root(kNull, 3);
    const Tree t = tree(
        source.get(),
        [&](const Value& r) -> std::optional<double> {
            if (const auto i = index_of(root, r)) return *i == a ? 10. : 5.;
            if (index_of(under_a, r)) return 9.;
            return std::nullopt;
        },
        [](const Value& r) -> std::optional<Clip> {
            for (int wall : {1, 2})
                if (!avoids(r, wall)) return near_side(wall);
            return std::nullopt;
        });
    auto joined = [](const Value& x, const Value& y) {
        Array out = items(x);
        for (const Value& v : items(y)) out.push_back(v);
        return array(std::move(out));
    };
    bool root_turned = false, child_turned = false;
    std::size_t children = 0;
    for (const Value& p : items(key(key(t.result, "repairState"), "hitPoints"))) {
        const Value& turned = key(key(p, "meta"), "turned");
        if (const auto i = index_of(root, key(p, "rows"))) {
            EXPECT_TRUE(json_eq(key(root.variants[*i], "turned"), turned));
            root_turned = root_turned || !items(turned).empty();
        } else if (const auto j = index_of(under_a, key(p, "rows"))) {
            ++children;
            EXPECT_TRUE(json_eq(joined(key(root.variants[a], "turned"), key(under_a.variants[*j], "turned")), turned));
            child_turned = child_turned || !items(key(under_a.variants[*j], "turned")).empty();
        }
    }
    EXPECT_LT(0u, children);
    EXPECT_TRUE(root_turned && child_turned);  // the walls' corners turn onto their ends
}

TEST(RepairTreeTests, ExpansionIsDepthFirst) {
    // Three walls. A (10) and B (9.95) hit wall 1, and A's children hit wall 2 (9.9). After A's node B ranks above A's
    // children, but the search goes deeper first: A's children are expanded before B (expansion serials).
    const Twin root(wall0_root(kNull, 3));
    const std::vector<std::size_t> firsts = root.first_points(2);
    const std::size_t a = firsts[0], b = firsts[1];
    const Twin under_a = node_twin(root.rows(a), 1, 3);
    const std::unique_ptr<ConstraintVariants> source = wall0_root(kNull, 3);
    const Tree t = tree(
        source.get(),
        [&](const Value& r) -> std::optional<double> {
            if (const auto i = index_of(root, r)) return *i == a ? 10. : *i == b ? 9.95 : 5.;
            if (index_of(under_a, r)) return 9.9;
            return std::nullopt;
        },
        [](const Value& r) -> std::optional<Clip> {
            for (int wall : {1, 2})
                if (!avoids(r, wall)) return near_side(wall);
            return std::nullopt;
        });
    std::optional<std::int64_t> a_serial, b_serial, child_serial;
    std::string a_key;
    for (const Value& p : items(key(key(t.result, "repairState"), "hitPoints")))
        if (json_equal(key(p, "rank"), json("[2, -10.0]"))) {
            a_serial = as_int(key(p, "serial"));
            a_key = as_text(key(p, "key"));
        } else if (json_equal(key(p, "rank"), json("[2, -9.95]"))) {
            b_serial = as_int(key(p, "serial"));
        }
    for (const Value& p : items(key(key(t.result, "repairState"), "hitPoints")))
        if (as_text(key(p, "origin")) == a_key && !is_null(key(p, "serial")))
            child_serial = std::min(child_serial.value_or(as_int(key(p, "serial"))), as_int(key(p, "serial")));
    ASSERT_TRUE(a_serial && b_serial && child_serial);
    EXPECT_EQ(1, *a_serial);
    EXPECT_LT(*child_serial, *b_serial);
}

TEST(RepairTreeTests, ASiblingPushedOutOfTopOverallIsNeverExpanded) {
    // A (10) and B (9.9, the stay back) hit wall 1 and C (9.8) is clean: the three best are A, B and C, and A is
    // expanded first. A's children are clean at 9.95: after A's node the three best are three of them, and B, pushed
    // out, is dropped.
    const Twin root(wall0_root());
    const std::vector<std::size_t> firsts = root.first_points(2);
    const std::size_t a = firsts[0], c = firsts[1];
    std::size_t b = 0;  // the stay back
    while (!root.stays_back(b)) ++b;
    const Twin under_a = children_of(root, a);
    const std::unique_ptr<ConstraintVariants> source = wall0_root();
    const Tree t = tree(
        source.get(),
        [&](const Value& r) -> std::optional<double> {
            if (const auto i = index_of(root, r)) return *i == a ? 10. : *i == b ? 9.9 : *i == c ? 9.8 : 5.;
            if (index_of(under_a, r)) return 9.95;
            return 9.;
        },
        [&](const Value& r) -> std::optional<Clip> {
            if (index_of(root, r) == c) return std::nullopt;
            return first_unavoided(r);
        });
    std::int64_t children = 0;
    for (const Value& r : t.requests)
        if (index_of(under_a, r)) ++children;
    ASSERT_GE(children, 3);
    for (const Value& p : items(key(key(t.result, "repairState"), "hitPoints")))
        if (json_equal(key(p, "rank"), json("[2, -9.9]"))) {
            EXPECT_TRUE(is_null(key(p, "serial")));
            EXPECT_TRUE(is_truthy(key(p, "dropped")));
        }
    EXPECT_EQ(9.95, objective_of(t.result));
    EXPECT_EQ(1, metric(t.result, "repairNodes"));
}

TEST(RepairTreeTests, AFamilyWhoseTimingsHitStillClimbs) {
    // Every root point hits. The family's timings rank by their objective, peaking one switch tick from its first
    // point: the climb solves the path to the peak and its neighbours, never every timing. Six ticks give a corner
    // family five timings.
    const Twin root(wall0_root(kNull, 2, 6));
    const std::size_t a = root.first_points(1)[0], peak = neighbour(root, a);
    const std::vector<std::size_t> family = root.points(root.family(a));
    ASSERT_GE(family.size(), 4u);
    const Array& top = items(key(root.variants[peak], "switches"));
    const std::unique_ptr<ConstraintVariants> source = wall0_root(kNull, 2, 6);
    const Tree t = tree(source.get(), [&](const Value& r) -> std::optional<double> {
        const auto i = index_of(root, r);
        if (!i) return std::nullopt;
        if (root.family(*i) != root.family(a)) return 0.;
        const Array& at = items(key(root.variants[*i], "switches"));
        double distance = 0;
        for (std::size_t k = 0; k < at.size(); ++k) distance += std::fabs(static_cast<double>(as_int(at[k]) - as_int(top[k])));
        return 10. - distance;
    });
    std::set<std::size_t> solved;
    for (const Value& r : t.requests)
        if (const auto i = index_of(root, r); i && root.family(*i) == root.family(a)) solved.insert(*i);
    EXPECT_TRUE(solved.count(a) && solved.count(peak));
    EXPECT_LT(solved.size(), family.size());
}

TEST(RepairTreeTests, TheSameHitAgainInOnePathIsPrunedAndLogged) {
    // Every request clips wall 1's X- face at the same tick and place: the root's points are hit points; their children
    // repeat the hit their path repairs (same face, tick and cover rectangle), which prunes them and logs each in
    // repeatedHits. With no clean point every hit point is expanded in the end.
    const Twin root(wall0_root());
    const std::unique_ptr<ConstraintVariants> source = wall0_root();
    const Tree t = tree(
        source.get(),
        [&](const Value& r) -> std::optional<double> {
            const auto i = index_of(root, r);
            return i ? 10. - .01 * static_cast<double>(*i) : 9.;
        },
        [](const Value&) -> std::optional<Clip> { return near_side(1); });
    EXPECT_TRUE(is_null(key(t.result, "best")));
    EXPECT_EQ(metric(t.result, "hitPoints"), metric(t.result, "repairNodes"));
    const Array& attempts = items(key(t.result, "contactAttempts"));
    ASSERT_EQ(t.requests.size(), attempts.size());
    std::int64_t dead = 0;
    for (std::size_t k = 0; k < attempts.size(); ++k) {
        const std::string reason = as_text(key(attempts[k], "reason"));
        EXPECT_EQ(index_of(root, t.requests[k]) ? "repair_hit" : "enumerated_obstacle_hit", reason);
        dead += reason == "enumerated_obstacle_hit";
    }
    EXPECT_GT(dead, 0);
    EXPECT_EQ(dead, metric(t.result, "repeatedHits"));
    const Array& logged = items(key(key(t.result, "repairState"), "repeatedHits"));
    ASSERT_EQ(static_cast<std::size_t>(dead), logged.size());
    EXPECT_TRUE(json_eq(json(R"({"begin": 0, "face": "w1 X-", "tick": 0, "rectangle": 0})"), key(logged.front(), "hit")));
}

TEST(RepairTreeTests, TheSameFaceHitAtAnotherTickIsRepairedAgain) {
    // The root's points clip wall 1's X- face at tick 0; their children clip it again at tick 1, a new hit point that
    // is repaired in turn. Only the same face at the same tick again in one path is pruned.
    auto repairs_wall1 = [](const Value& constraints) {
        for (const Value& r : items(constraints))
            if (const Value* name = get(fields(r), "name"); name && as_text(*name) == "avoidance:w1 X-") return true;
        return false;
    };
    const Twin root(wall0_root());
    const std::unique_ptr<ConstraintVariants> source = wall0_root();
    const Tree t = tree(
        source.get(),
        [&](const Value& r) -> std::optional<double> {
            const auto i = index_of(root, r);
            return i ? 10. - .01 * static_cast<double>(*i) : 9.;
        },
        [&](const Value& c) -> std::optional<Clip> {
            Clip clip = near_side(1);
            clip.tick = repairs_wall1(c) ? 1 : 0;
            return clip;
        });
    const Array& attempts = items(key(t.result, "contactAttempts"));
    ASSERT_EQ(t.requests.size(), attempts.size());
    std::int64_t again = 0;
    for (std::size_t k = 0; k < attempts.size(); ++k)
        again += !index_of(root, t.requests[k]) && as_text(key(attempts[k], "reason")) == "repair_hit";
    EXPECT_GT(again, 0);
    for (const Value& logged : items(key(key(t.result, "repairState"), "repeatedHits")))
        EXPECT_EQ(1, as_int(key(key(logged, "hit"), "tick")));
}

TEST(RepairTreeTests, ASecondCornerIsANewHitPoint) {
    // The root's points clip wall 1's X- face. Their children, which avoid that face, clip wall 1's Z- face going round
    // its corner: another face of the same wall, so a new hit point. Only a request whose path already repairs that
    // Z- face hit and repeats it (same tick and place) is pruned.
    auto avoids_face = [](const Value& constraints, const std::string& face) {
        for (const Value& r : items(constraints))
            if (const Value* name = get(fields(r), "name"); name && as_text(*name) == "avoidance:" + face) return true;
        return false;
    };
    const Twin root(wall0_root());
    const std::unique_ptr<ConstraintVariants> source = wall0_root();
    const Tree t = tree(
        source.get(),
        [&](const Value& r) -> std::optional<double> {
            const auto i = index_of(root, r);
            return i ? 10. - .01 * static_cast<double>(*i) : 9.;
        },
        [&](const Value& c) -> std::optional<Clip> {
            if (!avoids_face(c, "w1 X-")) return near_side(1);
            return Clip{1, 2, 1, {2.5, 1., -.5}};  // moving +Z into its Z- face
        });
    const Array& attempts = items(key(t.result, "contactAttempts"));
    ASSERT_EQ(t.requests.size(), attempts.size());
    std::int64_t second = 0;
    for (std::size_t k = 0; k < attempts.size(); ++k) {
        const std::string reason = as_text(key(attempts[k], "reason"));
        EXPECT_EQ(avoids_face(t.requests[k], "w1 Z-") ? "enumerated_obstacle_hit" : "repair_hit", reason);
        second += !index_of(root, t.requests[k]) && reason == "repair_hit";
    }
    EXPECT_GT(second, 0);
}

TEST(RepairTreeTests, AResumedTreeSolvesNothingTwice) {
    // A budget cut after each request count resumes exactly (repair state version 6): the requests of both runs are
    // the uninterrupted run's, and so is the answer.
    const Twin root(wall0_root());
    const std::vector<std::size_t> firsts = root.first_points(2);
    const auto value = [&](const Value& r) -> std::optional<double> {
        if (const auto i = index_of(root, r)) return *i == firsts[0] ? 10. : *i == firsts[1] ? 9.9 : 5.;
        return 9.5 - .001 * static_cast<double>(items(r).size());
    };
    const std::unique_ptr<ConstraintVariants> whole = wall0_root();
    const Tree reference = tree(whole.get(), value);
    ASSERT_GE(metric(reference.result, "repairNodes"), 2);
    for (const std::int64_t cut : {1, 5, 12, 20, 30}) {
        if (cut >= static_cast<std::int64_t>(reference.requests.size())) continue;
        const std::unique_ptr<ConstraintVariants> source = wall0_root();
        const Tree first = tree(source.get(), value, first_unavoided, cut);
        EXPECT_TRUE(json_eq(text("numerical_call_limit"), key(first.result, "termination")));
        const Value saved = round_trip(key(first.result, "repairState"));
        EXPECT_EQ(9, as_int(key(saved, "version")));
        const std::unique_ptr<ConstraintVariants> resumed = wall0_root(key(saved, "constraintGeneration"));
        const Tree second = tree(resumed.get(), value, first_unavoided, 1000, saved, first.requests);
        EXPECT_TRUE(is_truthy(key(key(second.result, "repairResume"), "exact")));
        std::vector<Value> both = first.requests;
        both.insert(both.end(), second.requests.begin(), second.requests.end());
        EXPECT_TRUE(json_eq(array(Array(reference.requests.begin(), reference.requests.end())),
                            array(Array(both.begin(), both.end()))))
            << "cut " << cut;
        EXPECT_EQ(objective_of(reference.result), objective_of(second.result));
    }
}

// ---- re-opening a corner the climb took a shortcut at. Walls 2 blocks apart along x, `half` wide each way along z: past
// a wider one's Z+ end the player is further than past the one before. The first is hit at tick 3, the others later. A
// request is named by the ticks it rounds the walls' Z+ ends at, in order; around a wall any other way has no path.
struct Rounded {
    double value;
    bool tight = false;  // at the first wall's corner: its path runs along the X- face, else far in front
};

struct Corners {
    using Ticks = std::vector<std::int64_t>;
    std::vector<double> half{.2, .6};
    std::function<std::optional<Rounded>(const Ticks&)> path;
    std::optional<double> low_end;  // the way past the first wall's Z- end instead, which meets no other wall
    std::int64_t later = 5;  // the tick the walls after the first are hit at
    double push = 1.;        // the model's acceleration, which bounds the reach
    std::int64_t solves = 1000;
    bool confirm = false;  // every relaxed point alarms and none is confirmed

    Value result;
    std::int64_t requests = 0;
    Value last;                // the last request's rows, which the scene check reads
    std::vector<Ticks> asked;  // the requests that round every wall they avoid at its Z+ end
    std::vector<Value> reopenings;

    std::unique_ptr<ConstraintVariants> source(const Value& state = kNull) const {
        const std::unique_ptr<ConstraintVariants> base = walls(1, {}, kNull, 6);
        VariantInputs inputs = base->inputs();
        std::vector<Box> solids;
        std::vector<std::string> ids;
        for (std::size_t k = 0; k < half.size(); ++k) {
            solids.push_back({2. * k, 0., -half[k], 2. * k + 1, 3., half[k]});
            ids.push_back("w" + std::to_string(k));
        }
        inputs.geometry = std::make_shared<const SceneGeometry>(solids, ids);
        Model model = inputs.envelopes.model.value();
        model.magnitude.assign(model.magnitude.size(), push);
        inputs.envelopes = reachable_envelopes(model, std::vector<double>(7, 1.), std::nullopt);
        inputs.envelopes.model = std::move(model);
        return std::make_unique<ConstraintVariants>(std::move(inputs), Obstacles{{0, "w0 X-", 3, {-.3, 1., 0.}}},
                                                    variant_state_from_value(state));
    }
    std::optional<Ticks> rounds(const Value& constraints) const {
        const std::vector<ConstraintRow> rows = constraint_rows_from_value(constraints);
        Ticks out;
        for (std::size_t k = 0; k < half.size() && avoids(constraints, static_cast<int>(k)); ++k) {
            // A corner is in front of the X- face and past the end on one tick. A wall's looser row on a tick goes where
            // another wall has a tighter one: in front of a later wall, past the end of an earlier one.
            std::vector<std::int64_t> front, past;
            for (const ConstraintRow& r : rows) {
                if (r.mode == ConstraintMode::x && std::abs(r.rhs - (2. * k - .3)) < .01) front.push_back(*r.t1);
                if (r.mode == ConstraintMode::z && r.cmp == Comparison::greater_equal && r.rhs > half[k] + .29)
                    past.push_back(*r.t1);
            }
            if (front.size() > 1 || past.empty()) return std::nullopt;
            out.push_back(front.empty() ? *std::min_element(past.begin(), past.end()) : front[0]);
        }
        return out;
    }
    bool past_low_end(const Value& constraints) const {
        const std::vector<ConstraintRow> rows = constraint_rows_from_value(constraints);
        return low_end && std::any_of(rows.begin(), rows.end(), [&](const ConstraintRow& r) {
                   return r.mode == ConstraintMode::z && std::abs(r.rhs + half[0] + .3) < .01;
               });
    }
    void run(const Value& resume_state = kNull) {
        const std::unique_ptr<ConstraintVariants> root =
            source(is_null(resume_state) ? kNull : key(resume_state, "constraintGeneration"));
        Sourced o;
        o.work = std::make_shared<SearchWork>(solves);
        o.seconds = 30;
        o.climb_families = true;
        o.confirm = confirm;
        o.resume_state = resume_state;
        o.geometry.emplace();
        o.faces = root->inputs().geometry;
        o.vertical = checked_vertical();
        o.debug = [&](const char* kind, Object fields) {
            if (std::string(kind) == "reopen") reopenings.push_back(object(std::move(fields)));
        };
        o.check_scene = [&](const SceneGeometry& faces, const CollisionScene&, const SceneCheckRequest&, double) {
            for (std::size_t k = 0; k < half.size() && !past_low_end(last); ++k)
                if (!avoids(last, static_cast<int>(k))) {
                    Clip hit = near_side(static_cast<int>(k));
                    hit.tick = k ? later : 3;
                    return clip_check(faces, hit);
                }
            return clip_check(faces, std::nullopt);
        };
        result = invoke_source(o, root.get(), [&](const Value& request, bool confirmation) {
            ++requests;
            last = key(request, "constraints");
            const std::optional<Ticks> ticks = rounds(last);
            const std::optional<Rounded> found = confirmation         ? std::nullopt
                                                 : ticks              ? path(*ticks)
                                                 : past_low_end(last) ? std::optional<Rounded>(Rounded{*low_end})
                                                                      : std::nullopt;
            if (ticks && !confirmation) asked.push_back(*ticks);
            if (!found) return json(kUnknown);
            Object answer = fields(confirm ? relaxed_answer(found->value, std::to_string(requests), true)
                                           : outcome(real(found->value)));
            Object point = fields(at(answer, "best"));
            const Value state = array({real(found->tight ? -.3001 : -5.), real(0.)});
            put(point, "candidate", object(with(fields(at(point, "candidate")), "positions", array(Array(7, state)))));
            put(answer, "best", object(std::move(point)));
            return object(std::move(answer));
        });
    }
    std::int64_t times(const Ticks& ticks) const { return std::count(asked.begin(), asked.end(), ticks); }
    // Whether a repair below `ticks` was asked for: a request that rounds the same corners and one more wall.
    bool repaired(const Ticks& ticks) const {
        return std::any_of(asked.begin(), asked.end(), [&](const Ticks& a) {
            return a.size() == ticks.size() + 1 && std::equal(ticks.begin(), ticks.end(), a.begin());
        });
    }
    std::vector<std::int64_t> opened() const {  // the ticks each re-opening opened, in order, of single corners
        std::vector<std::int64_t> out;
        for (const Value& e : reopenings)
            for (const Value& switches : items(key(e, "opened"))) out.push_back(as_int(items(switches).at(0)));
        return out;
    }
    bool clean() const { return !is_null(key(result, "best")); }
};

TEST(ReopenTests, AnAddedRowOpposesACornerBeyondItsHitFaceOrFurtherPastItsEnd) {
    // Two corners measured on Linkcraft II (2026-12-27). Past a post: in front of it at z >= -1132.07, past its end at
    // x >= 701.93; past a wall: in front at x <= 732.07, past its end at z >= -1105.07.
    const auto row = [](ConstraintMode mode, Comparison cmp, double rhs) {
        ConstraintRow r;
        r.mode = mode, r.cmp = cmp, r.rhs = rhs, r.t1 = 0;
        return std::vector<ConstraintRow>{r};
    };
    const auto x_low = [&](double v) { return row(ConstraintMode::x, Comparison::greater_equal, v); };
    const auto x_high = [&](double v) { return row(ConstraintMode::x, Comparison::less_equal, v); };
    const auto z_low = [&](double v) { return row(ConstraintMode::z, Comparison::greater_equal, v); };
    const auto z_high = [&](double v) { return row(ConstraintMode::z, Comparison::less_equal, v); };
    EXPECT_TRUE(opposes_corner(x_low(702.30), z_low(-1132.07), x_low(701.93)));    // further past the end
    EXPECT_FALSE(opposes_corner(z_low(-1132.70), z_low(-1132.07), x_low(701.93)));
    EXPECT_TRUE(opposes_corner(z_high(-1132.70), z_low(-1132.07), x_low(701.93)));  // beyond the hit face
    EXPECT_FALSE(opposes_corner(x_low(701.50), z_low(-1132.07), x_low(701.93)));   // no further than the corner is
    EXPECT_TRUE(opposes_corner(x_low(733.30), x_high(732.07), z_low(-1105.07)));
    EXPECT_FALSE(opposes_corner(z_high(-1105.30), x_high(732.07), z_low(-1105.07)));  // back from the end
    EXPECT_TRUE(opposes_corner(z_low(-1103.70), x_high(732.07), z_low(-1105.07)));
    EXPECT_FALSE(opposes_corner({}, x_high(732.07), z_low(-1105.07)));
}

TEST(ReopenTests, ACornerWhoseNextHitHasNoWayPastIsRoundedEarlier) {
    // Rounding wall 0 at tick 3 (10) leaves its front loose, so tick 2 is skipped; 4 is worse. Every way past wall 1
    // then has no path, but does with tick 2 (9.9): 2 is solved, hits wall 1 and is repaired like any timing.
    Corners c;
    c.path = [](const Corners::Ticks& t) -> std::optional<Rounded> {
        if (t.size() == 1) return Rounded{t[0] == 3 ? 10. : t[0] == 2 ? 9.9 : 5.};
        if (t[0] == 2) return Rounded{9.8};
        return std::nullopt;
    };
    c.run();
    ASSERT_TRUE(c.clean());
    EXPECT_EQ(9.8, objective_of(c.result));
    EXPECT_EQ(std::vector<std::int64_t>{2}, c.opened());
    EXPECT_TRUE(c.repaired({3}));
    EXPECT_EQ(2, c.times({2})) << "once to see whether it competes, once as a timing";
    EXPECT_EQ(0, c.times({1})) << "2 isn't tight: the climb back stops";
    // Its hit point has its own corner's rows only, none of wall 1's.
    bool found = false;
    for (const Value& p : items(key(key(c.result, "repairState"), "hitPoints")))
        if (json_equal(key(p, "rank"), json("[2, -9.9]"))) {
            found = true;
            EXPECT_FALSE(avoids(key(p, "rows"), 1));
        }
    EXPECT_TRUE(found);
}

TEST(ReopenTests, ATickTheClimbStoppedBeforeIsOpenedToo) {
    // Tight at tick 3 (10), the climb tries 2 (9.9) and stops, as it's worse. Wall 1 is passed from neither, but from 1
    // (9.8): the climb goes on from 2.
    Corners c;
    c.path = [](const Corners::Ticks& t) -> std::optional<Rounded> {
        if (t.size() == 1) return t[0] == 3 ? Rounded{10., true} : Rounded{t[0] == 2 ? 9.9 : t[0] == 1 ? 9.8 : 5.};
        if (t[0] == 1) return Rounded{9.7};
        return std::nullopt;
    };
    c.run();
    ASSERT_TRUE(c.clean());
    EXPECT_EQ(9.7, objective_of(c.result));
    EXPECT_EQ(std::vector<std::int64_t>{1}, c.opened());
    ASSERT_EQ(1u, c.reopenings.size());
    EXPECT_EQ(2, as_int(items(key(c.reopenings[0], "switches")).at(0)));
}

TEST(ReopenTests, ACornerWithACleanTimingIsNotAskedForByAnotherOne) {
    // As above, but wall 1 is passed from tick 3, a clean loose route: that 2 has no way past it opens nothing.
    Corners c;
    c.path = [](const Corners::Ticks& t) -> std::optional<Rounded> {
        if (t.size() == 1) return t[0] == 3 ? Rounded{10., true} : Rounded{t[0] == 2 ? 9.9 : t[0] == 1 ? 9.8 : 5.};
        if (t[0] == 3) return Rounded{9.7};
        return std::nullopt;
    };
    c.run();
    EXPECT_EQ(9.7, objective_of(c.result));
    EXPECT_TRUE(c.repaired({2}));
    EXPECT_TRUE(c.reopenings.empty());
}

TEST(ReopenTests, OnlyAWayThatAsksForMoreThanTheCornerReopensIt) {
    // Wall 1 is no wider than wall 0: past its end is no further than past wall 0's, and staying in front of it is
    // still in front of wall 0's face. An earlier corner can't be what its ways need.
    Corners c;
    c.half = {.2, .2};
    c.path = [](const Corners::Ticks& t) -> std::optional<Rounded> {
        if (t.size() == 1) return Rounded{t[0] == 3 ? 10. : t[0] == 2 ? 9.9 : 5.};
        if (t[0] == 2) return Rounded{9.8};
        return std::nullopt;
    };
    c.run();
    EXPECT_FALSE(c.clean());
    EXPECT_TRUE(c.reopenings.empty());
    EXPECT_EQ(0, c.times({2}));
}

TEST(ReopenTests, ACleanRouteThatIsntTightAtTheCornerLeavesItAlone) {
    // Wall 1's node is clean below tick 3 (9), a loose corner. Tick 2 would tie with 3 but for rounding (10 + 1e-9)
    // and do better below: it's never solved, so it can't take 3's place.
    Corners c;
    c.path = [](const Corners::Ticks& t) -> std::optional<Rounded> {
        if (t.size() == 1) return Rounded{t[0] == 3 ? 10. : t[0] == 2 ? 10. + 1e-9 : 5.};
        return Rounded{t[0] == 2 ? 9.9 : 9.};
    };
    c.run();
    EXPECT_EQ(9., objective_of(c.result));
    EXPECT_TRUE(c.reopenings.empty());
    EXPECT_EQ(0, c.times({2}));
}

TEST(ReopenTests, ACleanRouteTightAtTheCornerCompetesWithTheEarlierTick) {
    // As above, but the clean route below tick 3 runs along wall 0's face: the corner binds now.
    Corners c;
    c.path = [](const Corners::Ticks& t) -> std::optional<Rounded> {
        if (t.size() == 1) return Rounded{t[0] == 3 ? 10. : t[0] == 2 ? 9.95 : 5.};
        return t[0] == 2 ? Rounded{9.9} : Rounded{9., true};
    };
    c.run();
    EXPECT_EQ(std::vector<std::int64_t>{2}, c.opened());
    EXPECT_EQ(9.9, objective_of(c.result));
}

TEST(ReopenTests, TheClimbBackSkipsATickWithoutAPathAndGoesOnWhileTight) {
    // With wall 1's rows on, tick 2 has no path or a tight one, and tick 1 a loose one. Without a path 2 is skipped;
    // tight, it's opened too.
    for (const bool tight : {false, true}) {
        SCOPED_TRACE(tight);
        Corners c;
        c.path = [&](const Corners::Ticks& t) -> std::optional<Rounded> {
            if (t.size() == 1) return Rounded{t[0] == 3 ? 10. : t[0] == 2 ? 9.95 : t[0] == 1 ? 9.9 : 5.};
            if (t[0] == 1) return Rounded{9.8};
            if (t[0] == 2 && tight) return Rounded{9.7, true};
            return std::nullopt;
        };
        c.run();
        EXPECT_EQ(tight ? (std::vector<std::int64_t>{2, 1}) : std::vector<std::int64_t>{1}, c.opened());
        EXPECT_EQ(9.8, objective_of(c.result));
        EXPECT_EQ(0, c.times({0}));
    }
}

TEST(ReopenTests, TheNextHitMayComeSoonerByAsManyTicksAsTheCorner) {
    // The generator rounds wall 1 at tick 1 at the earliest, and nothing gets past it. Asking for tick 2, a tick
    // sooner, tries wall 1 a tick sooner too, at 0; no tick below 3 asks for that. Tick 1 has no path by itself.
    Corners c;
    c.path = [&](const Corners::Ticks& t) -> std::optional<Rounded> {
        if (t.size() > 1 || t[0] == 1) return std::nullopt;
        return Rounded{t[0] == 3 ? 10. : t[0] == 2 ? 9.9 : 5.};
    };
    c.run();
    EXPECT_EQ(0, c.times({3, 0}));
    EXPECT_LT(0, c.times({2, 0}));
    EXPECT_LT(0, c.times({2, 1}));
    EXPECT_FALSE(c.repaired({1}));
}

TEST(ReopenTests, ATickThatFailedRulesNoOtherOneOut) {
    // Tick 2 has the only path past wall 1 and is 0.4 behind 3 by itself. 3 has failed, so 2 is opened all the same.
    Corners c;
    c.path = [](const Corners::Ticks& t) -> std::optional<Rounded> {
        if (t.size() == 1) return Rounded{t[0] == 3 ? 10. : t[0] == 2 ? 9.6 : 5.};
        if (t[0] == 2) return Rounded{9.5};
        return std::nullopt;
    };
    c.run();
    ASSERT_TRUE(c.clean());
    EXPECT_EQ(9.5, objective_of(c.result));
    EXPECT_EQ(std::vector<std::int64_t>{2}, c.opened());
}

TEST(ReopenTests, ACleanRouteRulesOutATickMoreThanTheGapBehindIt) {
    // As above, with a clean route past wall 0's other end. 0.35 ahead of tick 2, 2 isn't solved with wall 1's rows, nor
    // opened; 0.2 behind it, 2 is opened, though it's still 0.4 behind 3.
    for (const double other : {9.95, 9.4}) {
        SCOPED_TRACE(other);
        const bool out = other > 9.6;
        Corners c;
        c.low_end = other;
        c.path = [](const Corners::Ticks& t) -> std::optional<Rounded> {
            if (t.size() == 1) return Rounded{t[0] == 3 ? 10. : t[0] == 2 ? 9.6 : 5.};
            if (t[0] == 2) return Rounded{9.5};
            return std::nullopt;
        };
        c.run();
        EXPECT_EQ(out ? 9.95 : 9.5, objective_of(c.result));
        EXPECT_EQ(out ? std::vector<std::int64_t>{} : std::vector<std::int64_t>{2}, c.opened());
        EXPECT_EQ(out ? 1 : 2, c.times({2}));
        EXPECT_EQ(!out, c.repaired({2}));
        EXPECT_EQ(1u, c.reopenings.size()) << "asked once";
    }
}

TEST(ReopenTests, ACleanTightRouteRulesOutAnEarlierTickMoreThanTheGapBehindIt) {
    // The clean route below tick 3 (9.9) is tight at the corner, but tick 2 (9.5) can't catch up with it.
    Corners c;
    c.path = [](const Corners::Ticks& t) -> std::optional<Rounded> {
        if (t.size() == 1) return Rounded{t[0] == 3 ? 10. : t[0] == 2 ? 9.5 : 5.};
        return t[0] == 2 ? Rounded{9.4} : Rounded{9.9, true};
    };
    c.run();
    EXPECT_EQ(9.9, objective_of(c.result));
    EXPECT_TRUE(c.opened().empty());
    EXPECT_EQ(1u, c.reopenings.size());
}

TEST(ReopenTests, WithNothingCleanTheClimbBackEndsAtATickWithoutAPath) {
    // Ticks 2 and 1 fall further and further behind 3, which failed, and stay tight: both are opened. Unless 1 has no
    // path by itself: then it isn't tried with wall 1's rows either.
    for (const bool path : {true, false}) {
        SCOPED_TRACE(path);
        Corners c;
        c.path = [&](const Corners::Ticks& t) -> std::optional<Rounded> {
            if (t[0] == 1 && !path) return std::nullopt;
            if (t.size() == 1) return Rounded{t[0] == 3 ? 10. : t[0] == 2 ? 9.5 : t[0] == 1 ? 9. : 5.};
            if (t[0] == 2) return Rounded{9.4, true};
            if (t[0] == 1) return Rounded{8.9, true};
            return std::nullopt;
        };
        c.run();
        EXPECT_EQ(9.4, objective_of(c.result));
        EXPECT_EQ(path ? (std::vector<std::int64_t>{2, 1}) : std::vector<std::int64_t>{2}, c.opened());
        EXPECT_EQ(path, c.repaired({1}));
    }
}

TEST(ReopenTests, TheOpenedTickTakesOverTheShortcut) {
    // Three walls. Past wall 1 tick 2 has a loose path, but nothing gets past wall 2 from there; from tick 1 it does.
    // So 2 is opened, then, asked for by wall 2's ways, 1.
    Corners c;
    c.half = {.2, .6, 1.};
    c.path = [](const Corners::Ticks& t) -> std::optional<Rounded> {
        if (t.size() == 1) return Rounded{t[0] == 3 ? 10. : t[0] == 2 ? 9.95 : t[0] == 1 ? 9.9 : 5.};
        if (t[0] == 2 && t.size() == 2) return Rounded{t[1] == 5 ? 9.8 : 5.};
        if (t[0] == 1) return Rounded{t.size() == 2 ? (t[1] == 5 ? 9.7 : 5.) : 9.6};
        return std::nullopt;
    };
    c.run();
    ASSERT_TRUE(c.clean());
    EXPECT_EQ(9.6, objective_of(c.result));
    EXPECT_EQ((std::vector<std::int64_t>{2, 1}), c.opened());
}

TEST(ReopenTests, TheMostRecentCornerIsAskedFirst) {
    // Three walls: nothing gets past wall 2 from wall 0 at 3 and wall 1 at 5. Rounding wall 1 at 4 is enough: wall 0's
    // corner stays. When it isn't, wall 0's is asked next.
    for (const bool inner : {true, false}) {
        SCOPED_TRACE(inner);
        Corners c;
        c.half = {.2, .6, 1.};
        c.path = [&](const Corners::Ticks& t) -> std::optional<Rounded> {
            if (t[0] == 4) return std::nullopt;  // 3's other neighbour: only 3 and 2 matter here
            if (t.size() == 1) return Rounded{t[0] == 3 ? 10. : t[0] == 2 ? 9.95 : 5.};
            if (t.size() == 2) return Rounded{t[1] == 5 ? 9.8 : t[1] == 4 ? 9.75 : 5.};
            if (inner ? t[1] == 4 : t[0] == 2) return Rounded{9.7};
            return std::nullopt;
        };
        c.run();
        ASSERT_TRUE(c.clean());
        EXPECT_EQ(9.7, objective_of(c.result));
        ASSERT_FALSE(c.reopenings.empty());
        EXPECT_EQ(5, as_int(items(key(c.reopenings[0], "switches")).at(0)));
        EXPECT_EQ(inner ? std::vector<std::int64_t>{4} : std::vector<std::int64_t>{2}, c.opened());
    }
}

TEST(ReopenTests, AFailedTimingLeavesItsPlaceAmongTheBestThree) {
    // The climb goes 3, 4, 5 (9.9, 9.95, 10), the family's best three, and nothing gets past wall 1 from any. Tick 2
    // (9.85) ranks fourth, yet it's repaired: the three have failed.
    Corners c;
    c.path = [](const Corners::Ticks& t) -> std::optional<Rounded> {
        if (t.size() == 1) return Rounded{t[0] == 5 ? 10. : t[0] == 4 ? 9.95 : t[0] == 3 ? 9.9 : t[0] == 2 ? 9.85 : 5.};
        if (t[0] == 2) return Rounded{9.8};
        return std::nullopt;
    };
    c.run();
    ASSERT_TRUE(c.clean());
    EXPECT_EQ(9.8, objective_of(c.result));
    EXPECT_TRUE(c.repaired({2}));
}

TEST(ReopenTests, AWayRuledOutBeforeASolveAsksForTheCornerToo) {
    // Wall 1 reaches further than the player gets, so no corner of it is ever solved: the generator's own reach rules
    // them out. They still count as ways past it without a path.
    Corners c;
    c.half = {.2, 8.};
    c.push = .3;
    c.path = [](const Corners::Ticks& t) -> std::optional<Rounded> {
        if (t.size() == 1) return Rounded{t[0] == 3 ? 10. : t[0] == 2 ? 9.9 : 5.};
        return std::nullopt;
    };
    c.run();
    EXPECT_FALSE(c.clean());
    ASSERT_EQ(1u, c.reopenings.size());
    EXPECT_LT(0u, items(key(c.reopenings[0], "added")).size());
    for (const Corners::Ticks& t : c.asked)
        if (t.size() == 2) EXPECT_EQ(2, t[0]) << "only the re-opening asks for a way past wall 1";
}

TEST(ReopenTests, ACutReopeningIsStillDueAndAResumeFinishesIt) {
    const auto corners = [] {
        Corners c;
        c.path = [](const Corners::Ticks& t) -> std::optional<Rounded> {
            if (t.size() == 1) return Rounded{t[0] == 3 ? 10. : t[0] == 2 ? 9.9 : 5.};
            if (t[0] == 2) return Rounded{9.8};
            return std::nullopt;
        };
        return c;
    };
    Corners whole = corners();
    whole.run();
    ASSERT_EQ(9.8, objective_of(whole.result));
    for (std::int64_t cut = 1; cut < whole.requests; ++cut) {
        SCOPED_TRACE(cut);
        Corners first = corners();
        first.solves = cut;
        first.run();
        EXPECT_TRUE(json_eq(text("numerical_call_limit"), key(first.result, "termination")));
        const Value saved = round_trip(key(first.result, "repairState"));
        // Cut in the re-opening's own solves: nothing is queued, and the state says there's work left.
        if (first.times({2}) == 0 && items(key(saved, "pending")).empty() && is_null(key(saved, "node")) &&
            is_null(key(saved, "inFlight")) && first.repaired({3}))
            EXPECT_TRUE(is_truthy(key(saved, "expansionDue")));
        Corners second = corners();
        second.last = first.last;
        second.run(saved);
        EXPECT_TRUE(is_truthy(key(key(second.result, "repairResume"), "exact")));
        EXPECT_EQ(9.8, objective_of(second.result));
    }
}

TEST(ReopenTests, ARouteItsConfirmationRejectsNoLongerKeepsTheCorner) {
    // Below tick 3 wall 1 is passed at 4, its hit's tick, but the full-strength solve finds no point there: no route
    // through 3 is left. Past it at 5 there's no path at all, which now asks for tick 2.
    Corners c;
    c.confirm = true;
    c.later = 4;
    c.path = [](const Corners::Ticks& t) -> std::optional<Rounded> {
        if (t.size() == 1) return Rounded{t[0] == 3 ? 10. : t[0] == 2 ? 9.9 : 5.};
        if (t[0] == 2) return Rounded{9.8};
        return t[1] == 4 ? std::optional(Rounded{9.7}) : std::nullopt;
    };
    c.run();
    EXPECT_EQ(std::vector<std::int64_t>{2}, c.opened());
    EXPECT_TRUE(c.repaired({2}));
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

// Step 0 (option_source(n) for n = 4..8): every family's first point is its start, the hit tick, and its other points
// follow cheapest first.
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

// The family's points at tick - 1 (unless the family climbs forward only) and tick + 1 that exist and are not
// `except`, in the order the climb visits them.
std::vector<std::size_t> around(const Twin& twin, const std::vector<std::size_t>& family, std::int64_t tick,
                                std::optional<std::size_t> except = std::nullopt) {
    const bool forward = is_truthy(key(twin.variants.at(family.front()), "forward"));
    std::vector<std::size_t> out;
    for (std::int64_t step : {-1, 1})
        if (!(forward && step < 0) && has_point(twin, family, tick + step) && point_at(twin, family, tick + step) != except)
            out.push_back(point_at(twin, family, tick + step));
    return out;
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

// The first point t0 is its family's start (the hit tick), so only its neighbours are solved and heldUnsolved is the
// rest of F; requests are restricted to F.
TEST(RepairResumeTests, SwitchTickFamilyClimbsFromItsFirstPointToThePeak) {
    const Twin twin(test::option_source(kClimbTicks));
    const std::vector<std::size_t> family = twin.points(single_switch_family(twin));
    ASSERT_GE(family.size(), 5u);
    const std::int64_t t0 = switch_tick(twin, family.front());
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kClimbTicks);
    const Climb c = climb(twin, source.get(), peak_at_first(twin, family), kClimbSolves);
    std::vector<std::size_t> expected{family.front()};
    for (std::size_t i : around(twin, family, t0)) expected.push_back(i);
    EXPECT_EQ(expected, only(c.requests, family));
    EXPECT_EQ(0., objective_of(c.result));
    EXPECT_TRUE(json_eq(integer_value(static_cast<std::int64_t>(family.size() - expected.size())),
                      key(key(c.result, "avoidanceMetrics"), "heldUnsolved")));
}

// The wall's X- face hit at tick 3: its corner families start there and climb both ways. F's first point t0 peaks. When
// its solve keeps the player 1 inside its hit face's row at t0, that switch does not bind and the climb solves only
// t0 + 1; when the row binds (the stub's positions), it also steps back to t0 - 1. Requests are restricted to F.
TEST(RepairResumeTests, AClimbNeverStepsBackFromAPointWhoseHitFaceRowIsSlack) {
    const auto source = [] { return walls(1, Obstacles{{0, "w0 X-", 3, {-.3, 1., 0.}}}, kNull, kClimbTicks); };
    const Twin twin(source());
    const std::vector<std::size_t> family = twin.points(single_switch_family(twin));
    const std::size_t first = family.front();
    const std::int64_t t0 = switch_tick(twin, first);
    ASSERT_FALSE(is_truthy(key(twin.variants.at(first), "forward")));
    const ConstraintRow row =
        codec::from_value<ConstraintRow>(items(items(key(twin.variants.at(first), "hitRows")).at(0)).at(0), "row");
    const double inside = row.rhs + (row.cmp == Comparison::less_equal ? -1. : 1.);
    Array positions;
    for (int t = 0; t <= kClimbTicks; ++t)
        positions.push_back(row.mode == ConstraintMode::x ? array({real(inside), real(0.)}) : array({real(0.), real(inside)}));
    const auto peak = peak_at_first(twin, family);
    for (const bool slack : {true, false}) {
        SCOPED_TRACE(slack);
        std::vector<std::size_t> requests;
        Sourced o;
        o.work = std::make_shared<SearchWork>(kClimbSolves);
        o.seconds = 30;
        o.climb_families = true;
        const std::unique_ptr<ConstraintVariants> variants = source();
        const Value result = invoke_source(o, variants.get(), [&](const Value& request, bool) {
            const std::size_t i = twin.of(request);
            requests.push_back(i);
            const std::optional<double> v = peak(i);
            if (!v) return json(kUnknown);
            if (!slack || i != first) return outcome(real(*v));
            Object answer = fields(outcome(real(*v)));
            Object found = fields(at(answer, "best"));
            put(found, "candidate", object(with(fields(at(found, "candidate")), "positions", array(Array(positions)))));
            put(answer, "best", object(std::move(found)));
            return object(std::move(answer));
        });
        std::vector<std::size_t> expected{point_at(twin, family, t0 + 1)}, solved = only(requests, family);
        if (!slack) expected.push_back(point_at(twin, family, t0 - 1));
        ASSERT_FALSE(solved.empty());
        EXPECT_EQ(first, solved.front());
        solved.erase(solved.begin());  // the neighbours, in the queue's order
        std::sort(expected.begin(), expected.end());
        std::sort(solved.begin(), solved.end());
        EXPECT_EQ(expected, solved);
        EXPECT_EQ(0., objective_of(result));
    }
}

// A node or arrival solve's route keeps a maximizing placeholder in `objective` and optimizes `guideObjective`
// (search/dfs.cpp evaluate_node, search/dfs_search.cpp): a minimized guide objective climbs to the valley.
TEST(RepairResumeTests, AMinimizedGuideObjectiveClimbsToTheValleyDespiteAMaximizingPlaceholder) {
    const Twin twin(test::option_source(kClimbTicks));
    const std::vector<std::size_t> family = twin.points(single_switch_family(twin));
    ASSERT_GE(family.size(), 5u);
    const std::int64_t t0 = switch_tick(twin, family.front());
    const auto peak = peak_at_first(twin, family);
    Route guided = test::repair_route(route());
    guided.guide_objective = Objective{Axis::z, ObjectiveSense::minimize, std::nullopt, std::nullopt};
    const std::unique_ptr<ConstraintVariants> source = test::option_source(kClimbTicks);
    const Climb c = climb(
        twin, source.get(),
        [&peak](std::size_t i) -> std::optional<double> {
            const std::optional<double> v = peak(i);
            return v ? std::optional<double>{-*v} : std::nullopt;
        },
        kClimbSolves, true, kNull, to_value(guided));
    std::vector<std::size_t> expected{family.front()};
    for (std::size_t i : around(twin, family, t0)) expected.push_back(i);
    EXPECT_EQ(expected, only(c.requests, family));
    EXPECT_EQ(0., objective_of(c.result));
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
    std::vector<std::size_t> expected{family[0], family[1]};
    for (std::size_t i : around(twin, family, t1, family[0])) expected.push_back(i);
    EXPECT_EQ(expected, only(c.requests, family));
    Array unresolved;
    for (const Value& b : items(key(key(c.result, "repairState"), "unresolved")))
        for (std::size_t i : family)
            if (json_equal(key(b, "rows"), twin.rows(i))) unresolved.push_back(key(b, "rows"));
    EXPECT_TRUE(json_eq(array({twin.rows(family.front())}), array(unresolved)));
}

// Two walls' X- faces hit by a solve whose z comes unevenly close to their ends over the ticks: each face's corners
// are emitted cheapest first, out of tick order, so a two-switch family's first point p is followed by a non-neighbour
// before p's first neighbour q. Values peak at q; q's held neighbours follow in emission order; requests are
// restricted to the family.
std::unique_ptr<ConstraintVariants> uneven_corners() {
    const std::unique_ptr<ConstraintVariants> base = front_faces(2, kClimbTicks);
    VariantInputs inputs = base->inputs();
    inputs.reference = std::vector<std::array<double, 2>>{{-1, 0}, {-1, .35}, {-1, 0}, {-1, .45}, {-1, .25}, {-1, .49}, {-1, 0}};
    return std::make_unique<ConstraintVariants>(std::move(inputs), base->obstacles(), nullptr);
}

TEST(RepairResumeTests, ClimbWaitsForANeighbourTheGeneratorEmitsLater) {
    const Twin twin(uneven_corners());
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
    const std::unique_ptr<ConstraintVariants> source = uneven_corners();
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
    std::vector<std::size_t> expected{a.front(), b.front()};
    for (std::size_t i : around(twin, a, ta)) expected.push_back(i);
    for (std::size_t i : around(twin, b, tb)) expected.push_back(i);
    std::sort(solved.begin(), solved.end());
    std::sort(expected.begin(), expected.end());
    EXPECT_EQ(expected, solved);
    EXPECT_EQ(5., objective_of(c.result));
}

// The six one-point families become the first points of the first six families of front_faces(3); their other
// points are unknown, so "every family requested" is checked on the six roles.
TEST(RepairResumeTests, AtMostTwoCloseLosersWithTheSameTicksAreQueued) {
    const Twin twin(front_faces(3));
    const std::vector<std::size_t> roles = twin.first_points(6);
    const std::vector<double> values{10, 9.9, 9.8, 9.75, 9.5};
    std::vector<int> requests;
    Sourced o;
    o.work = std::make_shared<SearchWork>(100);
    o.climb_families = true;
    const std::unique_ptr<ConstraintVariants> source = front_faces(3);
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
                           {"best", object(with(fields(best(real(10.1))), "plan", json(R"({"ticks": 3})")))}});
        return outcome(real(values.at(static_cast<std::size_t>(family))));
    });
    std::sort(requests.begin(), requests.end());
    EXPECT_EQ((std::vector<int>{0, 1, 2, 3, 4, 5}), requests);
    EXPECT_EQ(10., objective_of(result));
    EXPECT_TRUE(json_eq(json("[9.9, 9.8]"), queued_objectives(result)));
}

TEST(RepairResumeTests, NodeAlternativesAreTheTopPoints) {
    const auto variant = [](const std::string& name, const char* choice, double value) {
        AcceptedVariant v;
        v.branch = name;
        v.best = test::route_best(object(with(fields(best(real(value))), "alternativeBranchKey", text(choice))));
        return v;
    };
    const auto branches = [](const std::vector<AcceptedVariant>& variants) {
        Array out;
        for (const AcceptedVariant& v : variants) out.push_back(text(v.branch));
        return array(std::move(out));
    };
    RepairState repair;
    repair.incumbent = RepairBranch{};  // the winner's rows are the first variant's
    repair.accepted_variants = {variant(branch_key({}), "a", 10.), variant("a1", "a", 9.9), variant("a2", "a", 9.8),
                                variant("a3", "a", 9.75),          variant("b0", "b", 9.95), variant("b1", "b", 9.0),
                                variant("b2", "b", 9.9),           variant("c0", "c", 5.)};
    const ObjectiveSense sense = route_from_value(route()).objective.sense;
    // The top three over every branch choice: the winner, then b0 and a1 are queued beside it; the rest are dropped.
    EXPECT_TRUE(json_eq(json(R"(["b0", "a1"])"), branches(node_alternatives(repair, sense))));
    // A family keeps its three best solved timings, hit or clean: the clean point of its fourth is dropped.
    RepairState climbed;
    climbed.incumbent = RepairBranch{};
    climbed.accepted_variants = {variant(branch_key({}), "a", 10.), variant("f3", "f", 9.85)};
    BranchMeta meta;
    meta.family = "F";
    meta.switches = {3};
    climbed.accepted_variants[1].state.meta = meta;
    RepairFamily& family = climbed.families["F"];
    for (const double value : {10., 9.95, 9.9, 9.85}) {
        auto member = std::make_shared<RepairMember>();
        member->switches = {static_cast<std::int64_t>(family.points.size())};
        member->rank = candidate_rank(variant("", "f", value).best, sense);
        family.points.push_back(std::move(member));
    }
    EXPECT_TRUE(node_alternatives(climbed, sense).empty());
    family.points[0]->rank.reset();  // unsolved: f3 is the family's third best timing
    EXPECT_TRUE(json_eq(json(R"(["f3"])"), branches(node_alternatives(climbed, sense))));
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

// Walk rows: roles are the first points of distinct families of walk_source() (three points of one family for the
// close-second row), every other variant unknown; the confirmation walk's calls are route_search's `confirmation`.
std::unique_ptr<ConstraintVariants> walk_source(const Value& state = kNull) { return front_faces(3, 4, state); }

// One to one on roles.
TEST(RepairResumeTests, WalkAcceptsAnUnalarmedBestWithoutIpopt) {
    const Twin twin(walk_source());
    const std::unique_ptr<ConstraintVariants> source = walk_source();
    const Walk w = walk(twin, source.get(), twin.first_points(2), {10, 9}, {});
    EXPECT_EQ((std::vector<int>{0, 1}), w.loop);
    EXPECT_EQ(std::vector<int>{}, w.walks);
    EXPECT_EQ(10., objective_of(w.result));
}

// Role 1 (9.6) competes with role 0's confirmation (9.8), so it is confirmed too; role 2 (9) does not and is never
// walked. The incumbent's rows are role 0's rows.
TEST(RepairResumeTests, WalkConfirmsTheRelaxedPointsCompetingWithTheBestConfirmedOne) {
    const Twin twin(walk_source());
    const std::vector<std::size_t> roles = twin.first_points(3);
    const std::unique_ptr<ConstraintVariants> source = walk_source();
    const Walk w = walk(twin, source.get(), roles, {10, 9.6, 9}, {{0, 9.8}, {1, 9.5}, {2, 8.9}});
    EXPECT_EQ((std::vector<int>{0, 1}), w.walks);
    EXPECT_EQ(9.8, objective_of(w.result));
    EXPECT_TRUE(json_eq(twin.rows(roles[0]), key(key(key(w.result, "repairState"), "incumbent"), "rows")));
}

// One to one on roles.
TEST(RepairResumeTests, WalkMovesPastAnIpoptRejectionAndNeverHoldsIt) {
    const Twin twin(walk_source());
    const std::unique_ptr<ConstraintVariants> source = walk_source();
    const Walk w = walk(twin, source.get(), twin.first_points(3), {10, 9.9, 9.8}, {{0, std::nullopt}});
    EXPECT_EQ(std::vector<int>{0}, w.walks);
    EXPECT_EQ(9.9, objective_of(w.result));
    EXPECT_TRUE(json_eq(json("[9.8]"), queued_objectives(w.result)));
}

// One to one on roles.
TEST(RepairResumeTests, WalkStopsAfterThreeExaminedOnceOneIsConfirmed) {
    const Twin twin(walk_source());
    const std::unique_ptr<ConstraintVariants> source = walk_source();
    const Walk w = walk(twin, source.get(), twin.first_points(5), {10, 9.9, 9.8, 9.7, 9.6},
                        {{0, 5.}, {1, 5.1}, {2, 5.2}, {3, 5.3}});
    EXPECT_EQ((std::vector<int>{0, 1, 2}), w.walks);
    EXPECT_EQ(5.2, objective_of(w.result));
}

// One to one on roles.
TEST(RepairResumeTests, WalkContinuesPastThreeUntilOneConfirms) {
    const Twin twin(walk_source());
    const std::unique_ptr<ConstraintVariants> source = walk_source();
    const Walk w = walk(twin, source.get(), twin.first_points(5), {10, 9.9, 9.8, 9.7, 9.6},
                        {{0, std::nullopt}, {1, std::nullopt}, {2, std::nullopt}, {3, std::nullopt}});
    EXPECT_EQ((std::vector<int>{0, 1, 2, 3}), w.walks);
    EXPECT_EQ(9.6, objective_of(w.result));
}

// The roles are the first three points of the first family with at least three, solved without a climb: the walk
// confirms a family's third timing as any other point.
TEST(RepairResumeTests, WalkConfirmsAFamilysThirdTiming) {
    const Twin twin(walk_source());
    std::vector<std::size_t> roles;
    for (const std::string& name : twin.families())
        if (const std::vector<std::size_t> points = twin.points(name); roles.empty() && points.size() >= 3)
            roles.assign(points.begin(), points.begin() + 3);
    ASSERT_EQ(3u, roles.size());
    const std::unique_ptr<ConstraintVariants> source = walk_source();
    const Walk w = walk(twin, source.get(), roles, {10, 9.9, 9.8}, {{0, std::nullopt}, {1, std::nullopt}, {2, 9.}}, 100,
                        kNull, false);
    EXPECT_EQ((std::vector<int>{0, 1, 2}), w.walks);
    EXPECT_EQ(9., objective_of(w.result));
}

// One to one on roles.
TEST(RepairResumeTests, WalkWithoutAConfirmedCandidateRejectsTheNode) {
    const Twin twin(walk_source());
    const std::unique_ptr<ConstraintVariants> source = walk_source();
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
    const Twin twin(walk_source());
    const std::vector<std::size_t> roles = twin.first_points(2);
    const std::unique_ptr<ConstraintVariants> whole = walk_source();
    const Walk reference = walk(twin, whole.get(), roles, {10, 9}, {{0, 9.5}});
    const std::unique_ptr<ConstraintVariants> source = walk_source();
    const Walk first = walk(twin, source.get(), roles, {10, 9}, {{0, 9.5}}, reference.solved);
    EXPECT_TRUE(is_null(key(first.result, "best")));
    EXPECT_EQ((std::vector<int>{0, 1}), first.loop);
    EXPECT_EQ(std::vector<int>{}, first.walks);
    EXPECT_TRUE(json_eq(twin.rows(roles[0]), key(key(key(first.result, "repairState"), "inFlight"), "rows")));
    const Value saved = round_trip(key(first.result, "repairState"));
    const std::unique_ptr<ConstraintVariants> resumed = walk_source(key(saved, "constraintGeneration"));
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
    const Value request = json(R"({"constraints": [],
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
    o.vertical_check = [](const Route&, const Profile&, const Plan&) { return vertical(); };
    o.candidate_filter = [repair](const Plan&, const Candidate& candidate, const VerticalCheck&) {
        FilterVerdict verdict;
        verdict.accepted = !json_equal(value(candidate.objective), integer_value(2));
        verdict.alternatives.emplace();
        if (repair)
            verdict.alternatives->push_back(
                constraint_rows_from_value(json(R"([{"t1": 0, "mode": "X", "cmp": "GE", "rhs": 0}])")));
        return verdict;
    };
    const Value result =
        to_value(solve_contact_branches(test::repair_route(request), SolveHooks{}, o, nullptr));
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
        o.vertical_check = [](const Route&, const Profile&, const Plan&) { return vertical(); };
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
        return to_value(solve_contact_branches(test::repair_route(route()), SolveHooks{}, o, nullptr));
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
        return to_value(solve_contact_branches(test::repair_route(route()), SolveHooks{}, o, nullptr));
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
        return to_value(solve_contact_branches(test::repair_route(route()), SolveHooks{}, o, nullptr));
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
    const Value certificate = json(R"({"reason": "vertical_schedule"})");
    const auto invoke_with = [&](const char* termination) {
        const Value response = object({{"status", text("unknown")}, {"best", kNull}, {"termination", text(termination)},
                                       {"attempts", array({object({{"status", text("blocked")}, {"certificate", certificate}})})}});
        RepairOptions o = anchor_options(returns(response), false);
        o.oracle_rejection = true;
        return to_value(solve_contact_branches(test::repair_route(route()), SolveHooks{}, o, nullptr));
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

// The start top b0 (plane 1), a step face b1 up +x (plane 1.5, x 1.7..3.3 by z -.3..2.3) and a low ceiling b2 over
// the take-off (underside plane 1.2, cover x .7..1.7 by z -.3..1.3: the step clips it at x 1.7, a closed edge),
// ExposureTests.AStepRisesFromItsTakeoffBox's scene in player space.
SceneGeometry takeoff_scene() {
    return SceneGeometry({{-2., 0., -2., 2., 1., 4.}, {2., 0., 0., 3., 1.5, 2.}, {1., 3., 0., 2., 4., 1.}},
                         {"b0", "b1", "b2"});
}

// One `kind` case onto b1 at input 2 (plane: a corner jump cancel's is its take-off height), its take-off at state 2
// at `at` with feet `feet`.
std::optional<SceneCheck> takeoff_at(const SceneGeometry& faces, MovementCase kind, std::array<double, 2> at,
                                     double feet = 1.) {
    CaseEvent event;
    event.type = MovementType::stepping;
    event.movement_case = kind;
    event.input = 2;
    event.plane = kind == MovementCase::corner_jump_cancel ? 1. : 1.5;
    event.face = "b1";
    Profile profile;
    profile.case_events = {event};
    Candidate candidate;
    candidate.positions = {{-1., .5}, {0., .5}, at, {2., .5}};
    VerticalCheck vertical;
    vertical.y = {1., 1., feet, 1.5};
    return takeoff_ceiling(faces, profile, candidate, vertical);
}

TEST(TakeoffCeilingTests, ALowCeilingOverAStepsTakeoffIsTheHit) {
    const SceneGeometry faces = takeoff_scene();
    const Face& ceiling = faces.face("b2 under");
    ASSERT_EQ(1.2, round(ceiling.plane * 1e6) / 1e6);
    for (const MovementCase kind :
         {MovementCase::normal_step, MovementCase::slab_boost, MovementCase::corner_jump_cancel}) {
        SCOPED_TRACE(std::string(codec::enum_name(kind)));
        // Under the ceiling: the ceiling at the case's input, its rectangle, the take-off point.
        const std::optional<SceneCheck> hit = takeoff_at(faces, kind, {1.2, .5});
        ASSERT_TRUE(hit);
        EXPECT_FALSE(hit->feasible);
        EXPECT_EQ(std::optional<SceneCheckReason>(SceneCheckReason::takeoff_ceiling), hit->reason);
        EXPECT_EQ(std::optional<std::int64_t>(2), hit->tick);
        EXPECT_EQ(std::optional<std::string>(ceiling.name), hit->face);
        EXPECT_EQ(std::optional<std::int64_t>(static_cast<std::int64_t>(cover_rectangle(ceiling, 1.2, .5))),
                  hit->rectangle);
        EXPECT_EQ(std::optional<std::int64_t>(1), hit->axis);
        EXPECT_EQ(std::optional<std::int64_t>(1), hit->direction);
        EXPECT_EQ((std::optional<std::array<double, 3>>(std::array<double, 3>{1.2, 1., .5})), hit->position);
        ASSERT_TRUE(hit->clips && hit->clips->size() == 1u);
        EXPECT_EQ(ceiling.name, hit->clips->front().face);
        // Beside it, or on its open +z edge (the replay's strict overlap, `overlaps`): none; on its closed +x edge (the
        // step's side): the ceiling.
        EXPECT_FALSE(takeoff_at(faces, kind, {1.2, 1.5}));
        const Rect& cover = ceiling.cover.front();  // [x0, z0, x1, z1], the half-width's f32 rounding included
        EXPECT_FALSE(takeoff_at(faces, kind, {1.2, cover[3]}));
        EXPECT_TRUE(takeoff_at(faces, kind, {cover[2], .5}));
        // Feet above its plane: the ceiling is below them, none.
        EXPECT_FALSE(takeoff_at(faces, kind, {1.2, .5}, 1.25));
    }
    // An underside at the step's top or above it (plane 1.5) leaves the room the step needs: none.
    const SceneGeometry high({{-2., 0., -2., 2., 1., 4.}, {2., 0., 0., 3., 1.5, 2.}, {1., 3.3, 0., 2., 4., 1.}},
                             {"b0", "b1", "b2"});
    EXPECT_FALSE(takeoff_at(high, MovementCase::normal_step, {1.2, .5}));
    // Only the three cases that rise from the take-off box.
    EXPECT_FALSE(takeoff_at(faces, MovementCase::blip, {1.2, .5}));
}

// The repair loop's scene check (RepairLoop::scene_check) on the plan's one point, with no generator: every position
// at the origin, feet 1, under w2's underside (plane 1.2, cover x -.8...8 by z -.8...8); with `step`, a normal step at
// input 1 onto w1 (plane 1.5) takes off there. The stubbed replay fails at `replay_tick` on w1's X- side (none:
// passes). The check the attempt logged.
Value logged_check(std::optional<std::int64_t> replay_tick, bool step = true) {
    Sourced o;
    o.geometry = solids_scene("[[-2, 0, -2, 2, 1, 2], [2, 0, -2, 3, 1.5, 2], [-0.5, 3, -0.5, 0.5, 4, 0.5]]");
    o.vertical = checked_vertical();
    if (step) {
        CaseEvent event;
        event.type = MovementType::stepping;
        event.input = 1;
        event.plane = 1.5;
        event.face = "w1";
        o.profile.emplace().case_events = {event};
    }
    o.check_scene = [replay_tick](const SceneGeometry&, const CollisionScene&, const SceneCheckRequest&, double) {
        SceneCheck check;
        check.feasible = !replay_tick;
        if (check.feasible) return check;
        check.face = "w1 X-";
        check.rectangle = 0;
        check.tick = *replay_tick;
        check.reason = SceneCheckReason::scene_collision;
        check.axis = 0;
        check.direction = 1;
        check.position = std::array<double, 3>{1.7, 1., 0.};
        return check;
    };
    const Value result = invoke_source(o, nullptr, [](const Value&, bool) { return outcome(); });
    return key(first_of(key(result, "contactAttempts")), "geometryCheck");
}

TEST(TakeoffCeilingTests, TheTakeoffCheckReplacesTheReplayUnlessItFailedEarlier) {
    // The replay passes, or fails at the step's input on another face (the step stopped, blamed elsewhere): the
    // take-off check's ceiling at that input.
    for (const std::optional<std::int64_t> replay : {std::optional<std::int64_t>{}, std::optional<std::int64_t>{1}}) {
        const Value check = logged_check(replay);
        EXPECT_FALSE(is_truthy(key(check, "feasible")));
        EXPECT_EQ("takeoff_ceiling", as_text(key(check, "reason")));
        EXPECT_EQ("w2 under", as_text(key(check, "face")));
        EXPECT_EQ(1, as_int(key(check, "tick")));
    }
    // A replay failure before the take-off: the replay's.
    const Value earlier = logged_check(0);
    EXPECT_EQ("scene_collision", as_text(key(earlier, "reason")));
    EXPECT_EQ("w1 X-", as_text(key(earlier, "face")));
    EXPECT_EQ(0, as_int(key(earlier, "tick")));
    // No step: the replay's pass stands.
    EXPECT_TRUE(is_truthy(key(logged_check(std::nullopt, false), "feasible")));
}

TEST(TakeoffCeilingTests, TheFirstCaseTakingOffUnderACeilingIsTheHit) {
    // A normal step at input 0 beside the ceiling, then one at input 2 under it: the hit is the second's.
    const SceneGeometry faces = takeoff_scene();
    CaseEvent beside;
    beside.type = MovementType::stepping;
    beside.input = 0;
    beside.plane = 1.5;
    beside.face = "b1";
    CaseEvent under = beside;
    under.input = 2;
    Profile profile;
    profile.case_events = {beside, under};
    Candidate candidate;
    candidate.positions = {{1.2, 1.5}, {1.2, 1.}, {1.2, .5}, {2., .5}};
    VerticalCheck vertical;
    vertical.y = {1., 1., 1., 1.5};
    const std::optional<SceneCheck> hit = takeoff_ceiling(faces, profile, candidate, vertical);
    ASSERT_TRUE(hit);
    EXPECT_EQ(std::optional<std::int64_t>(2), hit->tick);
}

}  // namespace
}  // namespace pkc
