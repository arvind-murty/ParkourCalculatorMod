#include "pkc/search/anchors/policy.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <regex>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "pkc/movement/airtimes.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/search/goals.hpp"
#include "pkc/search/anchors/adapter.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/feasibility.hpp"
#include "pkc/search/node.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/observability/turns.hpp"
#include "pkc/search/dfs_state.hpp"
#include "support/movement.hpp"
#include "search/anchors/policy_internal.hpp"
#include "search/comparison_records.hpp"
#include "search/application_internal.hpp"
#include "search/node_internal.hpp"
#include "schema.hpp"
#include "search/anchors/guide_records.hpp"
#include "search/dfs_state_records.hpp"
#include "search/exclusion_records.hpp"
#include "support/repair.hpp"
#include "support/spatial.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::faces_of;
using test::json;
using test::key;
using test::json_eq;

const std::string kStandalone = std::string(PKC_TEST_FIXTURES) + "/../..";

using test::with_field;

Scene scene(const std::string& goal = "[0, 0, 2, 1, 3, 3]", const std::string& extra = "") {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "maxWallHits": 0,
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": 0},
        "geometryBounds": [-5, -5, -5, 12, 10, 10], "startBlock": "start", "goalBlock": "goal", "blocks": [
            {"id": "start", "boxes": [[0, 0, 0, 1, 1, 1]]}, {"id": "mid", "boxes": [[4, 0, 0, 5, 2, 1]]},
            {"id": "optional", "boxes": [[6, 0, 0, 7, 2, 1]]}, {"id": "goal", "boxes": [)" + goal + "]}" + extra + R"(],
        "objective": {"axis": "Z", "sense": "MAX"}, "movementSearch": {"types": ["normal"], "maxInputs": 60}})"));
}

// `extra` is the JSON of further blocks, each with a leading comma.
Scene flush_scene(const std::string& extra = "") {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "maxWallHits": 0,
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": 0},
        "geometryBounds": [-5, -5, -5, 20, 10, 10], "startBlock": "start", "goalBlock": "goal",
        "blocks": [{"id": "start", "boxes": [[0, 0, 0, 1, 1, 1]]}, {"id": "A", "boxes": [[2, 0, 0, 3, 1, 1]]},
                   {"id": "B", "boxes": [[3, 0, 0, 4, 1, 1]]}, {"id": "goal", "boxes": [[6, 0, 0, 7, 1, 1]]})" +
                              extra + R"(],
        "objective": {"axis": "X", "sense": "MAX"}, "movementSearch": {"types": ["normal", "stepping"], "maxInputs": 60}})"));
}

std::string block_json(const std::string& id, const std::string& box) {
    return R"(, {"id": ")" + id + R"(", "boxes": [)" + box + "]}";
}

// The name of the top face holding block `name` in scene `s`.
std::string top_face(const Scene& s, const std::string& name) {
    return faces_of(scene_geometry(s), support_named(s, name).solid_index.value(), 1, 1).at(0)->name;
}

// A program from the scene's initial state (threshold 0) with one grounded jump tick per named block, each with a
// landing contact on that block.
Program history(const Scene& s, const std::vector<std::string>& names) {
    const Object initial = fields(to_value(s.initial));
    Program p;
    p.initial.position = num(items(at(initial, "position")).at(1));
    p.initial.velocity = num(items(at(initial, "velocity")).at(1));
    const Value* ground = get(initial, "onGround");
    p.initial.on_ground = ground ? std::get<bool>(ground->data) : true;
    const Value* hit = get(initial, "previousHorizontalCollision");
    p.initial.previous_horizontal_collision = hit ? std::get<bool>(hit->data) : false;
    p.terminal = ProgramTerminal::open;
    const std::size_t n = names.size();
    Profile& f = p.profile;
    f.duration = static_cast<std::int64_t>(n);
    f.position.assign(n + 1, 1.);
    f.velocity.assign(n + 1, 0.);
    f.grounded.assign(n + 1, true);
    f.jump.assign(n, true);
    f.sneak.assign(n, false);
    f.ladder_ticks.assign(n + 1, false);
    f.landing_phase = LandingPhase::post;
    for (std::size_t i = 0; i < n; ++i) {
        ContactEvent e;
        e.offset = static_cast<std::int64_t>(i);
        e.axis = Axis::y;
        e.direction = -1;
        e.face = top_face(s, names[i]);
        f.contact_events.push_back(e);
    }
    p.terminal_support = top_face(s, n ? names.back() : s.start_block);
    return p;
}

CaseEvent case_event(std::int64_t input, MovementType type, MovementCase movement_case,
                     std::optional<std::string> face = std::nullopt) {
    CaseEvent e;
    e.input = input;
    e.type = type;
    e.movement_case = movement_case;
    e.face = std::move(face);
    return e;
}

// comparison_label's T, J, R, A and start.
Value local_counts(const Program& p, std::int64_t start = 0) {
    const ComparisonLabel c = comparison_label(p, start, std::nullopt, "", ComparisonMode::ordinary);
    return codec::encode(ComparisonCounts{c.T, c.J, c.R, c.A, c.start});
}

// priority_key of comparison_label.
Value priority(const Program& p, std::int64_t start, bool turnaround, const std::string& identity = "") {
    return codec::encode(priority_key(
        comparison_label(p, start, std::nullopt, identity,
                         turnaround ? ComparisonMode::turnaround : ComparisonMode::ordinary)));
}

Value head(const Value& list, std::size_t n) {
    const Array& all = items(list);
    return array(Array(all.begin(), all.begin() + static_cast<std::ptrdiff_t>(n)));
}

Value transfer(const Scene& s, const Program& p, std::int64_t start, const std::string& source, const std::string& target,
               bool complete = false, bool until_arrival = false) {
    return codec::encode(AnchorScene(s).transfer_structure(p, start, source, target, complete, until_arrival));
}

bool valid(const Value& structure) { return is_truthy(key(structure, "valid")); }

Value settings(const Value& value, const Scene& s) { return codec::encode(anchor_settings(value, s)); }

using test::expect_invalid;

std::vector<std::string> strings(const Value& list) {
    std::vector<std::string> out;
    for (const Value& v : items(list)) out.push_back(as_text(v));
    return out;
}

using test::current_events;
using test::with_event_faces;

// ---- EncounterGroupTests

std::map<std::pair<std::int64_t, std::int64_t>, Value> groups(const Value& request, const std::vector<std::string>& anchors) {
    const Scene s = prepare_scene(request);
    const SceneGeometry& geometry = scene_geometry(s);
    std::vector<std::string> names{geometry.start_face(s).name};
    for (const auto& a : anchors) names.push_back(geometry.block_top(a).name);
    names.push_back(geometry.goal_face(s).name);
    std::map<std::pair<std::int64_t, std::int64_t>, Value> out;
    for (const EncounterGroup& g : encounter_groups(names, geometry))
        out.emplace(std::make_pair(g.first, g.last), codec::encode(g));
    return out;
}

// The blocks of a group's member faces, sorted.
Value member_blocks(const Value& request, const Value& group) {
    const Scene s = prepare_scene(request);
    const SceneGeometry& geometry = scene_geometry(s);
    std::vector<std::string> ids(s.blocks.size());
    for (const Support& b : s.blocks) ids.at(static_cast<std::size_t>(b.solid_index.value())) = b.id;
    std::set<std::string> blocks;
    for (const Value& name : items(key(group, "members")))
        for (const std::int64_t m : geometry.face(as_text(name)).members) blocks.insert(ids.at(static_cast<std::size_t>(m)));
    Array out;
    for (const auto& b : blocks) out.push_back(text(b));
    return array(std::move(out));
}

Value case_request(const std::string& name) { return key(read_json(kStandalone + "/cases/real11/" + name), "request"); }

std::map<std::pair<std::int64_t, std::int64_t>, Value> case_groups(const std::string& name) {
    const Value c = read_json(kStandalone + "/cases/real11/" + name);
    return groups(key(c, "request"), strings(key(key(c, "anchorSearch"), "anchors")));
}

std::vector<std::pair<std::int64_t, std::int64_t>> sorted_keys(const std::map<std::pair<std::int64_t, std::int64_t>, Value>& g) {
    std::vector<std::pair<std::int64_t, std::int64_t>> out;
    for (const auto& [k, v] : g) out.push_back(k);
    return out;
}

using Pairs = std::vector<std::pair<std::int64_t, std::int64_t>>;

TEST(EncounterGroupTests, Real11FourAnchorGroupsB4ThroughTheGoal) {
    auto g = case_groups("physical-anchors.json");
    EXPECT_EQ((Pairs{{0, 0}, {1, 1}, {2, 2}, {3, 4}}), sorted_keys(g));
    EXPECT_TRUE(json_eq(json(R"(["b5", "b7"])"), key(g[{3, 4}], "anchors")));
    EXPECT_TRUE(json_eq(json(R"(["b5", "b6", "b7"])"), member_blocks(case_request("physical-anchors.json"), g[{3, 4}])));
    EXPECT_TRUE(json_eq(json(R"(["b5", "b7"])"), key(g[{3, 4}], "landings")));
}

TEST(EncounterGroupTests, Real11ExtendedGroupRunsB4ToB22) {
    auto g = case_groups("extended-anchors.json");
    EXPECT_EQ((Pairs{{0, 0}, {1, 1}, {2, 2}, {3, 6}}), sorted_keys(g));
    EXPECT_TRUE(json_eq(json(R"(["b5", "b7", "b20", "b22"])"), key(g[{3, 6}], "anchors")));
    EXPECT_TRUE(json_eq(json(R"(["b10", "b11", "b12", "b13a", "b13b", "b14", "b15", "b16", "b17", "b18", "b19",
                               "b20", "b22", "b5", "b6", "b7", "b8", "b9a", "b9b"])"),
                      member_blocks(case_request("extended-anchors.json"), g[{3, 6}])));
    EXPECT_TRUE(json_eq(json(R"(["b10", "b11", "b12", "b13a", "b13b", "b15", "b16", "b18", "b19", "b20", "b22",
                               "b5", "b7", "b8", "b9a", "b9b"])"),
                      key(g[{3, 6}], "landings")));
}

TEST(EncounterGroupTests, HitOnlyBlockExtendsTheChain) {
    const Value request = json(R"({"version": 1, "sceneModel": "collision_boxes", "maxWallHits": 0,
        "geometryBounds": [-5, -5, -5, 12, 12, 10],
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": 0},
        "startBlock": "start", "goalBlock": "goal",
        "blocks": [{"id": "start", "boxes": [[0, 0, 0, 1, 1, 1]]}, {"id": "a", "boxes": [[3, 0, 0, 4, 1, 1]]},
                   {"id": "w", "boxes": [[4, 0, 0, 5, 10, 1]]}, {"id": "f", "boxes": [[5, 0, 0, 6, 1.5, 1]]},
                   {"id": "goal", "boxes": [[0, 0, 3, 1, 1, 4]]}],
        "objective": {"axis": "Z", "sense": "MAX"}, "movementSearch": {"types": ["normal"], "maxInputs": 60}})");
    auto g = groups(request, {"a"});
    EXPECT_TRUE(json_eq(json(R"(["a", "f", "w"])"), member_blocks(request, g[{0, 0}])));
    EXPECT_TRUE(json_eq(json(R"(["a", "f"])"), key(g[{0, 0}], "landings")));
}

// ---- AnchorPolicyTests

TEST(AnchorPolicyTests, HardTransferExcludesSteppingButPreservesClosedAndPendingPreparations) {
    const Scene s = scene();
    Program p = history(s, {"mid"});
    p.profile.case_events = {case_event(0, MovementType::stepping, MovementCase::slab_boost)};
    EXPECT_TRUE(json_eq(json(R"("stepping_during_hard_transfer")"), key(transfer(s, p, 0, "start", "mid", true), "reason")));
    p.profile.case_events[0].type = MovementType::ceiling;
    p.profile.case_events[0].movement_case = MovementCase::grind;
    EXPECT_TRUE(valid(transfer(s, p, 0, "start", "mid", true)));
    p = history(s, {"start", "mid"});
    p.profile.case_events = {case_event(0, MovementType::stepping, MovementCase::corner_jump_cancel)};
    EXPECT_TRUE(valid(transfer(s, p, 0, "start", "mid", true)));
    // Until a pending cancelled flight lands, it may still close on S as
    // preparation. Do not prohibit that setup by guessing its destination.
    p = history(s, {"mid"});
    p.profile.contact_events.clear();
    p.terminal_support.reset();
    p.profile.grounded.back() = false;
    p.profile.case_events = {case_event(0, MovementType::stepping, MovementCase::corner_jump_cancel)};
    EXPECT_TRUE(valid(transfer(s, p, 0, "start", "mid")));
}

TEST(AnchorPolicyTests, GroupPairTransferIgnoresHistoryAfterItsArrival) {
    const Scene s = scene();
    const Program p = history(s, {"mid", "optional"});
    EXPECT_TRUE(json_eq(json(R"("intermediate_support_between_anchors")"),
                      key(transfer(s, p, 0, "start", "mid", true), "reason")));
    EXPECT_TRUE(valid(transfer(s, p, 0, "start", "mid", true, true)));
}

// The landing task on block goal's face.
FaceGoal landing_task(const Scene& s) { return goal_spec(s, json(R"({"kind": "landing", "block": "goal"})")); }

// The anchor adapter's guide plan for `anchors` (with its encounter groups, as the session builds it) and the program
// objective over it.
// The gate's preparation of a history program's contact events, as program_objective reads them: each event with its
// face's plane and its face's cover as its regions.
Route contact_route(const Scene& s, const Program& p) {
    Route route;
    route.contact_events = p.profile.contact_events;
    for (ContactEvent& e : route.contact_events) {
        const Face& face = scene_geometry(s).face(*e.face);
        e.plane = face.plane;
        std::vector<Region> regions;
        for (const Rect& c : face.cover) regions.push_back({c[0], c[1], c[2], c[3]});
        e.regions = std::move(regions);
    }
    return route;
}

struct GuideView {
    GuidePlan guide_plan;
    std::vector<std::string> anchors;
    std::shared_ptr<AnchorScene> scene;
    Scene source;
    Value program_objective(const Program& p) const { return program_objective(p, contact_route(source, p)); }
    // A program without a decision point takes the initial position's, as every frame root does.
    Value program_objective(const Program& p, const Route& route) const {
        Program decided = p;
        if (!decided.notes.decision_point)
            decided.notes.decision_point = std::vector<double>{source.initial.position[0], source.initial.position[2]};
        return to_value(std::get<Objective>(scene->program_objective(decided, guide_plan, anchors, route, nullptr)));
    }
};

GuideView guide_view(const FaceGoal& task, const Scene& s, const std::vector<std::string>& anchors) {
    Array names;
    for (const auto& a : anchors) names.push_back(text(a));
    const AnchorPolicy policy = anchor_settings(object({{"anchors", array(names)}}), s);
    GuidePlan plan = build_guides(s, task, policy);
    plan.groups = encounter_groups(plan.anchors, scene_geometry(s));
    return {std::move(plan), policy.anchors, std::make_shared<AnchorScene>(s), s};
}

// The anchor adapter over the landing task, and its stage view for a goal request and cursor (a copy of the cursor):
// program_allowed, candidate and feet_allowed_fn over the view's scene, anchors, group end and task face.
struct AdapterView {
    FaceGoal task;
    GuideView guide;
    std::unique_ptr<AnchorAdapter> adapter;
    AdapterView(const Scene& s, const std::vector<std::string>& anchors)
        : task(landing_task(s)), guide(guide_view(task, s, anchors)) {
        Array names;
        for (const auto& a : anchors) names.push_back(text(a));
        const AnchorPolicy policy = anchor_settings(object({{"anchors", array(names)}}), s);
        adapter = std::make_unique<AnchorAdapter>(s, task, policy, guide.guide_plan, guide.scene);
    }
    std::string task_face() const { return task.face; }
    bool program_allowed(const AnchorCursor& cursor, const Program& program) const {
        return pkc::program_allowed(*guide.scene, guide.anchors, cursor.group_end, cursor.anchor_index, task_face(),
                                    program);
    }
    std::function<bool(const std::string&)> feet_allowed(const AnchorCursor& cursor, const Program& program) const {
        return feet_allowed_fn(*guide.scene, guide.anchors, cursor.group_end, task_face(), program);
    }
};

const Value kPositions = json(R"({"positions": [[0.5, 0.5], [0.5, 0.5]]})");

std::set<std::string> goal_faces(const std::vector<GoalRequest>& requests) {
    std::set<std::string> out;
    for (const GoalRequest& r : requests) out.insert(r.goal.face);
    return out;
}

TEST(AnchorPolicyTests, GroupEndArrivalRequiresEveryAnchorInsideTheGroup) {
    const Scene s = scene("[5, 0, 0, 6, 2.5, 1]");
    AdapterView view(s, {"mid"});
    const Program root = history(s, {});
    const AnchorCursor cursor = view.adapter->initial_cursor({root});
    EXPECT_EQ(0, cursor.anchor_index);
    EXPECT_EQ(1, cursor.group_end);
    const GoalBatch goals = view.adapter->next_goals(cursor, {root}, false, [] {});
    const std::vector<GoalRequest>& requests = goals.requests;
    EXPECT_EQ((std::set<std::string>{"goal"}), goal_faces(requests));
    ASSERT_FALSE(requests.empty());  // requests[0]
    const GoalRequest request = requests.at(0);
    const Program skipped = history(s, {"goal"}), visited = history(s, {"mid", "goal"});
    EXPECT_FALSE(view.program_allowed(cursor, skipped));
    EXPECT_TRUE(view.program_allowed(cursor, visited));
    const auto candidate = view.adapter->candidate(skipped, request, cursor, false);
    const FilterVerdict verdict = candidate(Plan{}, test::candidate(kPositions), VerticalCheck{});
    EXPECT_EQ(std::optional<AnchorFilterReason>(AnchorFilterReason::missing_prior_anchor),
              verdict.reason.value());
    EXPECT_TRUE(view.feet_allowed(cursor, history(s, {"mid"}))("goal"));
}

TEST(AnchorPolicyTests, OwnerReturnsExcludedButAllSameOwnerJumpsPreserved) {
    const Scene s = scene();
    const AnchorScene a(s);
    for (const std::vector<std::string>& names : std::vector<std::vector<std::string>>{
             {"start", "start", "mid"}, {"start", "optional", "mid"}, {"mid", "mid", "goal"}}) {
        const Program p = history(s, names);
        EXPECT_TRUE(a.visit_state(p).valid);
        EXPECT_TRUE(json_eq(integer_value(static_cast<std::int64_t>(names.size())), key(local_counts(p), "J")));
    }
    EXPECT_FALSE(a.visit_state(history(s, {"optional", "start"})).valid);
    EXPECT_EQ(std::optional<AnchorFilterReason>(AnchorFilterReason::departed_owner_return),
              a.audit(history(s, {"optional", "start"}), {"mid"}).reason);
}

TEST(AnchorPolicyTests, AnchorOrderOptionalContactsAndSpanCounts) {
    const Scene s = scene();
    const AnchorScene a(s);
    Program p = history(s, {"start", "optional", "mid", "mid"});
    EXPECT_FALSE(a.audit(p, {"mid"}, 1).reason.has_value());  // accepted
    EXPECT_EQ((std::vector<std::int64_t>{3}), a.audit(p, {"mid"}).ticks);
    EXPECT_TRUE(a.audit(history(s, {"optional"}), {"mid", "optional"}).reason.has_value());  // not accepted
    p.profile.grounded = {true, true, false, true, true};
    p.profile.jump = {true, false, false, true};
    EXPECT_TRUE(json_eq(json(R"({"T": 4, "J": 1, "R": 1, "A": 1, "start": 1})"), local_counts(p, 1)));
    EXPECT_TRUE(json_eq(json(R"([4, -1, 1, "id"])"), priority(p, 1, false, "id")));
    // A requested grounded impulse counts even when vertical is canceled.
    p.profile.jump[1] = true;
    EXPECT_TRUE(json_eq(json("2"), key(local_counts(p, 1), "J")));
    EXPECT_TRUE(json_eq(json("[4, -2, 0]"), head(priority(p, 1, false), 3)));
    EXPECT_TRUE(json_eq(json("[4, -2, 1]"), head(priority(p, 1, true), 3)));
}

TEST(AnchorPolicyTests, UniqueAnchorsAndExplicitPolicyValidation) {
    const Scene s = scene();
    const Value nan_margin = object({{"turnaround", object({{"spatialMargin", real(NAN)}})}});
    for (const Value& value : {json(R"({"anchors": ["mid", "mid"]})"), json(R"({"anchors": ["start"]})"),
                               json(R"({"solveEveryDecisionLevels": 0})"), nan_margin,
                               json(R"({"turnaround": {"degrees": 180}})")})
        EXPECT_THROW(settings(value, s), std::invalid_argument);
}

TEST(AnchorPolicyTests, BackwardRulesDefaultToCloserOnAndNeedAMarginWhenNotOff) {
    const Scene s = scene();
    EXPECT_TRUE(json_eq(json(R"({"closer": "on", "closerMargin": 0.01, "arrivesAway": "off"})"),
                        key(settings(json("{}"), s), "backwardRules")));
    EXPECT_TRUE(json_eq(json(R"({"closer": "on", "closerMargin": 0.05, "arrivesAway": "off"})"),
                        key(settings(json(R"({"backwardRules": {"closerMargin": 0.05}})"), s), "backwardRules")));
    EXPECT_TRUE(json_eq(json(R"({"closer": "off", "closerMargin": 0.01, "arrivesAway": "count", "awayMargin": 0})"),
                        key(settings(json(R"({"backwardRules": {"closer": "off", "arrivesAway": "count", "awayMargin": 0}})"), s),
                            "backwardRules")));
    for (const char* bad : {R"({"backwardRules": []})", R"({"backwardRules": {"behind": "on"}})",
                            R"({"backwardRules": {"closer": "maybe"}})",
                            R"({"backwardRules": {"arrivesAway": "on"}})",
                            R"({"backwardRules": {"arrivesAway": "count", "awayMargin": -0.1}})"})
        EXPECT_THROW(settings(json(bad), s), std::invalid_argument) << bad;
}

// `objective` scoring one free tick past the end, as a decision's objective does away from the goal.
Value coasting(Objective objective) {
    objective.coast = 1.;
    return to_value(objective);
}

// A decision's objective of moving from `point` toward `target` in the XZ plane.
Value aim(const Value& point, const Value& target) {
    const Array &p = items(point), &t = items(target);
    return coasting(direction_objective(num(t[0]) - num(p[0]), num(t[2]) - num(p[2])));
}

TEST(AnchorPolicyTests, BackwardGuidesFiniteTerminalAndOnwardObjective) {
    const Scene s = scene();
    const AnchorPolicy policy = anchor_settings(json(R"({"anchors": ["mid"]})"), s);
    const GuidePlan plan = build_guides(s, landing_task(s), policy);
    const Value guides = codec::encode(plan);
    const Array& points = items(key(guides, "points"));
    // The goal face's far edge, in player space: the block edge 3 plus the half-width.
    EXPECT_TRUE(json_eq(json("[0.5, 3, 3.300000011920929]"), points.back()));
    EXPECT_TRUE(json_eq(key(to_value(s.initial), "position"), points.front()));
    EXPECT_TRUE(json_eq(codec::encode(nearest(*plan.covers.find("mid"), plan.points.back())), points.at(1)));
    EXPECT_FALSE(plan.turns.empty());
    // The goal's guide set is its whole far edge; mid's, the point of its cover nearest that edge, is mid's point.
    const Face& goal = scene_geometry(s).face(top_face(s, "goal"));
    const GuidePoint far = plan.points.back();
    EXPECT_EQ((std::vector<NumBox>{{goal.cover.at(0)[0], far[1], far[2], goal.cover.at(0)[2], far[1], far[2]}}),
              plan.sets.back());
    EXPECT_EQ((std::vector<NumBox>{{plan.points[1][0], plan.points[1][1], plan.points[1][2], plan.points[1][0],
                                    plan.points[1][1], plan.points[1][2]}}),
              plan.sets.at(1));
    // Onward from mid aims at the goal edge's point nearest mid.
    const Value objective = to_value(onward_objective(plan, 0, s.objective));
    ASSERT_EQ(3u, points.size());
    const GuidePoint end = nearest(plan.sets.back(), plan.points[1]);
    EXPECT_NE(far, end);
    const GuidePoint& e = plan.points[1];
    const double expected = std::atan2(-(end[0] - e[0]), end[2] - e[2]) * (180.0 / M_PI);
    EXPECT_NEAR(expected, num(key(objective, "customYaw")), 5e-8);  // equal to 7 decimal places
    EXPECT_NO_THROW(dumps(guides, false, false));  // no NaN or infinity
}

// The point of block `name`'s top-face cover nearest `target`.
Value cover_point(const Scene& s, const std::string& name, const Value& target) {
    const Face& face = scene_geometry(s).face(top_face(s, name));
    std::vector<NumBox> boxes;
    for (const Rect& c : face.cover) boxes.push_back({c[0], face.plane, c[1], c[2], face.plane, c[3]});
    const Array& t = items(target);
    return codec::encode(nearest(boxes, GuidePoint{num(t[0]), num(t[1]), num(t[2])}));
}

TEST(AnchorPolicyTests, DecisionObjectiveAimsFromTheEndContactTowardTheNextRequiredAnchor) {
    const Scene s = scene();
    const FaceGoal task = landing_task(s);
    GuideView adapter = guide_view(task, s, {"mid"});
    Array points = items(codec::encode(adapter.guide_plan.points));
    // Before any landing the end point is the start's guide point, the initial position; a landing back on the start
    // aims from that landing's point.
    EXPECT_TRUE(json_eq(aim(points[0], points[1]), adapter.program_objective(history(s, {}))));
    EXPECT_TRUE(json_eq(aim(cover_point(s, "start", points[1]), points[1]),
                        adapter.program_objective(history(s, {"start"}))));
    // Landing on the group's last anchor aims as the group end does: its landing's point toward the next point is the
    // anchor's own point when the landing region is the anchor's whole cover.
    const Program landed = history(s, {"start", "mid"});
    EXPECT_TRUE(
        json_eq(coasting(onward_objective(adapter.guide_plan, 0, s.objective)), adapter.program_objective(landed)));
    // Ending airborne with no ceiling contact aims from the block it took off from.
    Program airborne = history(s, {"start", "mid"});
    airborne.terminal_support.reset();
    airborne.profile.grounded.back() = false;
    EXPECT_TRUE(json_eq(adapter.program_objective(landed), adapter.program_objective(airborne)));
    // The end point is placed toward the next anchor; inside that anchor's turnaround it is placed again toward the
    // goal's edge, and aims at that edge's point nearest it.
    const Array toward_mid = items(cover_point(s, "optional", points[1]));
    EXPECT_TRUE(classify(adapter.guide_plan, 0, num(toward_mid[0]), num(toward_mid[2])).is_turnaround);
    const Value toward_goal = cover_point(s, "optional", points[2]);
    const Value goal_end = codec::encode(
        nearest(adapter.guide_plan.sets.back(), codec::from_value<GuidePoint>(toward_goal, "point")));
    EXPECT_FALSE(json_eq(points[2], goal_end));  // the edge's end, not its midpoint
    EXPECT_TRUE(json_eq(aim(toward_goal, goal_end), adapter.program_objective(history(s, {"start", "optional"}))));
    // The finish keeps the scene objective.
    EXPECT_TRUE(json_eq(to_value(s.objective), adapter.program_objective(history(s, {"start", "mid", "goal"}))));
    // Short of the goal's far edge it aims at the edge, still without the free tick past the end.
    const Program finish = history(s, {"start", "mid", "goal"});
    Route short_of_edge = contact_route(s, finish);
    short_of_edge.contact_events[2].regions = std::vector<Region>{{.2, 2., .8, 2.5}};
    EXPECT_TRUE(json_eq(to_value(direction_objective(0., 1.)), adapter.program_objective(finish, short_of_edge)));
    // A face that is not an anchor aims from its landing region's point nearest the target.
    adapter = guide_view(task, s, {"optional"});
    points = items(codec::encode(adapter.guide_plan.points));
    const Value on_mid = cover_point(s, "mid", points[1]);
    EXPECT_FALSE(classify(adapter.guide_plan, 0, num(items(on_mid)[0]), num(items(on_mid)[2])).is_turnaround);
    EXPECT_TRUE(json_eq(aim(on_mid, points[1]), adapter.program_objective(history(s, {"start", "mid"}))));
    // Turnaround membership reads the end point's X and Z, never its height.
    GuidePlan g;
    g.id = "g";
    g.points = {{0., 0., 0.}, {5., 0., 0.}, {10., 0., 0.},
                {0., 0., 10.}};
    for (const GuidePoint& p : g.points) g.sets.push_back({{p[0], p[1], p[2], p[0], p[1], p[2]}});
    GuideTurn t;
    t.id = "t";
    t.index = 2;
    t.spans = {1, 2};
    t.normal = {0., 1.};
    t.offset = 0.;
    t.margin = .3;
    g.turns = {t};
    // The target is the point the objective aims at; past the last point there is none.
    EXPECT_EQ(std::optional<GuidePoint>(GuidePoint{10., 0., 0.}), decision_target(g, 1, GuidePoint{3., 5., -1.}));
    EXPECT_EQ(std::optional<GuidePoint>(GuidePoint{0., 0., 10.}), decision_target(g, 1, GuidePoint{3., -5., 1.}));
    EXPECT_FALSE(decision_target(g, 3, GuidePoint{3., 5., -1.}).has_value());
}

TEST(AnchorPolicyTests, ContactPointIsTheNearestPointOfItsRectanglesWithinReach) {
    ContactEvent landing;
    landing.axis = Axis::y;
    landing.direction = -1;
    landing.offset = 2;
    landing.regions = std::vector<Region>{{0., 0., 1., 3.}, {0., 0., 3., 1.}};  // an L, each [x0, z0, x1, z1]
    const GuidePoint next{2.5, 7., 2.2};
    // The nearest point over the rectangles, on the face (their bounding box holds next itself, off the face); the
    // height keeps next's.
    EXPECT_EQ((GuidePoint{2.5, 7., 1.}), contact_point(landing, next));
    // A program's contact set: each rectangle first clipped to its reach at the contact's region state.
    const std::vector<NumBox> toward{point_box(next)};
    Envelopes reach;
    reach.states.assign(4, SpaceBox{{-10., 10.}, {-10., 10.}, {-10., 10.}});
    reach.states[2] = SpaceBox{{0., 2.}, {-10., 10.}, {0., .5}};
    EXPECT_EQ((GuidePoint{2., 7., .5}), nearest(contact_set(landing, toward, &reach), next));
    // A reach that misses every rectangle leaves nothing: the program can't land there.
    reach.states[2] = SpaceBox{{10., 11.}, {-10., 10.}, {10., 11.}};
    EXPECT_TRUE(contact_set(landing, toward, &reach).empty());
    // A reach that stops before the contact's state is a bug, not a miss.
    reach.states.resize(2);
    EXPECT_THROW(contact_set(landing, toward, &reach), std::exception);
    // A wall's region bounds only its tangent horizontal axis; its normal axis keeps next's.
    ContactEvent wall;
    wall.axis = Axis::x;
    wall.direction = 1;
    wall.regions = std::vector<Region>{{0., 0., 2., 1.}};  // [y0, z0, y1, z1]
    EXPECT_EQ((GuidePoint{5., 7., 1.}), contact_point(wall, GuidePoint{5., 7., 2.2}));
}

TEST(AnchorPolicyTests, EndSetReadsTheContactTheProgramEndsOn) {
    const Scene s = scene();
    const GuideView view = guide_view(landing_task(s), s, {"mid"});
    const GuidePoint target{0.5, 3., 3.3};
    const auto end_of = [&](const Program& p, const Route& route, const Envelopes* reach = nullptr) {
        return view.scene->end_set(p, view.guide_plan, route, reach,
                                   {{target[0], target[1], target[2], target[0], target[1], target[2]}});
    };
    // Toward a point the end set is one point.
    const auto end = [&](const Program& p, const Route& route, const Envelopes* reach = nullptr) {
        const EndSet set = end_of(p, route, reach);
        EXPECT_EQ(1u, set.boxes.size());
        return nearest(set.boxes, target);
    };
    // A hop back onto one face: the later landing decides.
    const Program hop = history(s, {"start", "mid", "mid"});
    Route route = contact_route(s, hop);
    route.contact_events[1].regions = std::vector<Region>{{3.7, -.3, 4., 0.}};
    route.contact_events[2].regions = std::vector<Region>{{5., 1., 5.3, 1.3}};
    EXPECT_EQ((GuidePoint{5., 3., 1.3}), end(hop, route));
    // A final landing that is a case, with no landing contact: its own rows on the end face at its state, by a
    // landing's rule. Each rectangle of a region choice there is a piece; a committed rectangle's kept rows narrow them.
    const auto rect = [](const char* name, std::int64_t state, double x0, double z0, double x1, double z1) {
        std::vector<ConstraintRow> rows = finite_rows(1, Region{x0, z0, x1, z1}, state);
        for (ConstraintRow& r : rows) r.name = name;
        return rows;
    };
    const std::vector<ConstraintRow> near = rect("case:region", 1, 4., 0., 4.5, .4),
                                     far = rect("case:region", 1, 4.6, .6, 5., 1.);
    Program stepped = history(s, {"start"});
    stepped.profile.case_events.push_back(
        case_event(0, MovementType::stepping, MovementCase::normal_step, top_face(s, "mid")));
    stepped.profile.position.back() = scene_geometry(s).face(top_face(s, "mid")).plane;
    stepped.terminal_support = top_face(s, "mid");
    stepped.profile.position_constraints = rect("case:region", 1, 4., 0., 5., 1.);
    route = contact_route(s, stepped);
    EXPECT_EQ((GuidePoint{4., 3., 1.}), end(stepped, route));
    stepped.profile.region_choices = std::vector<RegionChoice>{{1, top_face(s, "mid"), {near, far}}};
    EXPECT_EQ((GuidePoint{4., 3., .4}), end(stepped, route));  // the nearer rectangle
    Envelopes reach;
    reach.states.assign(2, SpaceBox{{-10., 10.}, {-10., 10.}, {-10., 10.}});
    reach.states[1].x = {4.55, 10.};  // misses the nearer rectangle
    EXPECT_EQ((GuidePoint{4.6, 3., 1.}), end(stepped, route, &reach));
    reach.states[1].x = {10., 11.};  // misses both: the program can't end there
    const EndSet missed = end_of(stepped, route, &reach);
    EXPECT_TRUE(missed.boxes.empty());
    EXPECT_EQ(1, missed.state);
    EXPECT_EQ(top_face(s, "mid"), missed.face);
    {  // rows that hold the player off every rectangle of the region choice leave none, with or without a reach
        Program off = stepped;
        off.profile.position_constraints = rect("case:region", 1, 20., 20., 21., 21.);
        EXPECT_TRUE(end_of(off, route).boxes.empty());
    }
    stepped.profile.region_choices.reset();  // the far rectangle committed
    stepped.profile.position_constraints.insert(stepped.profile.position_constraints.end(), far.begin(), far.end());
    EXPECT_EQ((GuidePoint{4.6, 3., 1.}), end(stepped, route));
    // Ending airborne after a grind: the underside's rows at its state.
    Program grind = history(s, {"start"});
    grind.profile.grounded.back() = false;
    grind.profile.case_events.push_back(case_event(0, MovementType::ceiling, MovementCase::grind, top_face(s, "mid")));
    grind.profile.position_constraints = rect("case:finite", 1, 4., .2, 4.5, .4);
    EXPECT_EQ((GuidePoint{4., 3., .4}), end(grind, contact_route(s, grind)));
    // Ending airborne after a ceiling contact: the ceiling's point.
    Program bonk = history(s, {"start"});
    bonk.terminal_support.reset();
    bonk.profile.grounded.back() = false;
    ContactEvent ceiling;
    ceiling.axis = Axis::y;
    ceiling.direction = 1;
    ceiling.face = top_face(s, "mid");  // contact_route reads a face; the region below is the ceiling's
    bonk.profile.contact_events.push_back(ceiling);
    route = contact_route(s, bonk);
    route.contact_events[1].regions = std::vector<Region>{{4., .2, 4.5, .4}};
    EXPECT_EQ((GuidePoint{4., 3., .4}), end(bonk, route));
    // Standing on another face than the last visit's: that face's cover at the program's end, within its reach there.
    Program across = history(s, {"start", "mid"});
    across.terminal_support = top_face(s, "goal");
    route = contact_route(s, across);
    const Face& goal = scene_geometry(s).face(top_face(s, "goal"));
    const EndSet whole = end_of(across, route);
    EXPECT_EQ(2, whole.state);
    EXPECT_EQ(top_face(s, "goal"), whole.face);
    reach.states.assign(3, SpaceBox{{-100., 100.}, {-100., 100.}, {-100., 100.}});
    EXPECT_EQ(whole.boxes, end_of(across, route, &reach).boxes);
    reach.states[2].x = {goal.cover.front()[0], goal.cover.front()[0]};  // only the cover's low x edge
    for (const NumBox& b : end_of(across, route, &reach).boxes) EXPECT_EQ(goal.cover.front()[0], b[3]);
    reach.states[2].x = {100., 101.};
    EXPECT_TRUE(end_of(across, route, &reach).boxes.empty());
    reach.states.resize(2);  // a reach that stops before the program's end is a bug
    EXPECT_THROW(end_of(across, route, &reach), std::exception);
}

TEST(AnchorPolicyTests, AnEndPointOnItsTargetAimsOnwardFromIt) {
    const Scene s = scene();
    const GuideView view = guide_view(landing_task(s), s, {"mid", "optional"});
    const GuidePoint& mid = view.guide_plan.points.at(1);
    ASSERT_TRUE(view.guide_plan.turns.empty() || view.guide_plan.turns.front().index != 1);  // no turn at mid
    const Program p = history(s, {"start"});
    Route route = contact_route(s, p);
    route.contact_events[0].regions = std::vector<Region>{{mid[0] - .1, mid[2] - .1, mid[0] + .1, mid[2] + .1}};
    EXPECT_TRUE(json_eq(coasting(onward_objective(view.guide_plan, 0, s.objective)), view.program_objective(p, route)));
}

TEST(AnchorPolicyTests, AnEndPointOnTheGoalsEdgeOffTheGoalKeepsTheSceneDirectionAndCoasts) {
    const Scene s = scene();
    const GuideView view = guide_view(landing_task(s), s, {"mid"});
    const GuidePoint& far = view.guide_plan.points.back();
    // Landed on mid, whose region (moved for the test) reaches the goal's far edge: nothing is left to aim at.
    const Program p = history(s, {"start", "mid"});
    Route route = contact_route(s, p);
    route.contact_events[1].regions = std::vector<Region>{{far[0] - .1, far[2] - .1, far[0] + .1, far[2]}};
    EXPECT_TRUE(json_eq(coasting(direction_objective(0., 1.)), view.program_objective(p, route)));  // MAX Z
}

// Faces lined up along +Z: every guide is an edge, the heading and the objective go straight.
Scene lined_up_scene() {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "maxWallHits": 0,
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": 0},
        "geometryBounds": [-5, -5, -5, 10, 10, 12], "startBlock": "start", "goalBlock": "goal", "blocks": [
            {"id": "start", "boxes": [[0, 0, 0, 1, 1, 1]]}, {"id": "a", "boxes": [[0, 0, 3, 1, 1, 4]]},
            {"id": "b", "boxes": [[3, 0, 6, 4, 1, 7]]}, {"id": "goal", "boxes": [[0, 0, 9, 1, 1, 10]]}],
        "objective": {"axis": "Z", "sense": "MAX"}, "movementSearch": {"types": ["normal"], "maxInputs": 60}})"));
}

TEST(AnchorPolicyTests, LinedUpFacesKeepEdgeGuidesUntilOneCollapses) {
    const Scene s = lined_up_scene();
    const GuidePlan straight = guide_view(landing_task(s), s, {"a"}).guide_plan;
    const double near = straight.covers.find(top_face(s, "a"))->at(0)[0], far = straight.covers.find(top_face(s, "a"))->at(0)[3];
    // a's guide is its whole far edge, lined up with the goal's; the points are unchanged.
    ASSERT_EQ(3u, straight.sets.size());
    EXPECT_EQ(1u, straight.sets[1].size());
    EXPECT_EQ(near, straight.sets[1][0][0]);
    EXPECT_EQ(far, straight.sets[1][0][3]);
    EXPECT_EQ(nearest(*straight.covers.find(top_face(s, "a")), straight.points[2]), straight.points[1]);
    // b sits to the side: its guide collapses to a point, and so does every guide before it.
    const GuidePlan side = guide_view(landing_task(s), s, {"a", "b"}).guide_plan;
    const auto is_point = [](const std::vector<NumBox>& set) {
        return set.size() == 1 && set[0][0] == set[0][3] && set[0][2] == set[0][5];
    };
    EXPECT_FALSE(is_point(side.sets[3]));
    EXPECT_TRUE(is_point(side.sets[2]));
    EXPECT_TRUE(is_point(side.sets[1]));
    // The heading's target is the edge's point nearest the decision point.
    EXPECT_EQ((GuidePoint{1.2, straight.points[1][1], straight.points[1][2]}),
              decision_target(straight, 0, GuidePoint{1.2, 0., .5}));
}

TEST(AnchorPolicyTests, AcrossLinedUpEdgesTheObjectiveAimsAlongTheirNormal) {
    const Scene s = lined_up_scene();
    GuideView view = guide_view(landing_task(s), s, {"a"});
    const Objective ahead = direction_objective(0., 1.);
    const Value straight = coasting(ahead);
    // Back on the start face, wherever the decision point is along the edge.
    for (const double x : {-.2, .5, 1.2}) {
        Program p = history(s, {"start"});
        p.notes.decision_point = std::vector<double>{x, .5};
        EXPECT_TRUE(json_eq(straight, view.program_objective(p))) << x;
    }
    // Onward from a's edge to the goal's.
    EXPECT_TRUE(json_eq(to_value(ahead), to_value(onward_objective(view.guide_plan, 0, s.objective))));
    // A turn at a whose boundary (x >= 0.5) crosses the start face's end edge: the edge's point nearest the decision
    // point decides, and past the turn the aim goes to the next guide.
    GuideTurn turn;
    turn.id = "t";
    turn.index = 1;
    turn.spans = {0, 1};
    turn.normal = {1., 0.};
    turn.offset = .5;
    view.guide_plan.turns = {turn};
    const GuidePoint aside{5., view.guide_plan.points[2][1], view.guide_plan.points[2][2]};
    view.guide_plan.sets[2] = {{aside[0], aside[1], aside[2], aside[0], aside[1], aside[2]}};
    Program outside = history(s, {"start"}), inside = outside;
    outside.notes.decision_point = std::vector<double>{0., .5};
    inside.notes.decision_point = std::vector<double>{1.2, .5};
    EXPECT_TRUE(json_eq(straight, view.program_objective(outside)));
    const Value corner = cover_point(s, "start", codec::encode(aside));
    EXPECT_TRUE(json_eq(aim(corner, codec::encode(aside)), view.program_objective(inside)));
}

TEST(AnchorPolicyTests, AxisAndDiagonalBinaryEdgeEqualityScopeAndReflection) {
    for (const std::array<double, 2>& normal :
         {std::array<double, 2>{1., 0.}, std::array<double, 2>{std::pow(2., -.5), std::pow(2., -.5)},
          std::array<double, 2>{-1., 0.}}) {
        GuidePlan g;
        g.id = "g";
        GuideTurn t;
        t.id = "t";
        t.spans = {0, 1};
        t.normal = {normal[0], normal[1]};
        t.offset = 0.;
        t.margin = .3;
        g.turns = {t};
        for (const auto& [distance, expected] :
             std::vector<std::pair<double, bool>>{{-.31, false}, {-.3, true}, {-.29, true}, {1., true}}) {
            std::array<double, 2> point{distance * normal[0], distance * normal[1]};
            // Diagonal roundoff should not obscure exact axis equality.
            if (distance == -.3 && normal[1] != 0.) point[0] += 1e-15;
            EXPECT_EQ(expected, classify(g, 0, point[0], point[1]).is_turnaround);
        }
        EXPECT_FALSE(classify(g, 2, 100., 100.).is_turnaround);
        EXPECT_TRUE(classify(g, 2, 0., 0.).distances.empty());
    }
}

// The observations a DFS state saves, as turns_summary reads them.
Value observations_value(const Observations& o) {
    DfsState state;
    state.observations = o;
    return key(to_value(state), "observations");
}

TEST(AnchorPolicyTests, ObservabilityIsBinaryIdempotentAndLogsReplayFlip) {
    GuidePlan g;
    g.id = "g";
    GuideTurn t;
    t.id = "t";
    t.spans = {0, 1};
    t.normal = {1., 0.};
    t.offset = 0.;
    t.margin = .3;
    g.turns = {t};
    const Scene s = scene();
    Program p = history(s, {"mid"});
    p.notes.decision_node = std::optional<std::string>{"n"};
    p.notes.decision_point = {-.4, 0.};
    Observations observations;  // enabled by default
    observations.enabled = true;
    for (int i = 0; i < 2; ++i)
        observe(observations, g, p, 0, 0, "m", NodeStatus::feasible, 0., ObservationKind::node, std::nullopt,
                QueryService{});
    EXPECT_EQ(1u, observations.decisions.items.size());
    EXPECT_EQ(1u, observations.decisions.find("n")->queries.size());
    const Value before = to_value(p);
    replay(observations, g, "n", 0, {1., 0.}, "later");
    const TurnsSummary turns = turns_summary(observations);
    ASSERT_NE(nullptr, turns.find("0"));
    EXPECT_EQ(1, turns.find("0")->replay_flips);
    EXPECT_TRUE(json_eq(before, to_value(p)));
    EXPECT_EQ(ComparisonMode::ordinary, observations.decisions.find("n")->mode);
    Observations disabled;
    observe(disabled, g, p, 0, 0, "m", NodeStatus::feasible, 0., ObservationKind::node, std::nullopt,
            QueryService{});
    EXPECT_TRUE(disabled.decisions.items.empty());
    EXPECT_NO_THROW(dumps(observations_value(observations), false, false));
}

TEST(AnchorPolicyTests, InternalNodeDoesNotRequireFutureLandingOrRegion) {
    const Scene s = scene();
    AdapterView view(s, {"mid"});
    const Program root = history(s, {});
    const AnchorCursor cursor = view.adapter->initial_cursor({root});
    const GoalBatch goals = view.adapter->next_goals(cursor, {root}, false, [] {});
    const std::vector<GoalRequest>& requests = goals.requests;
    EXPECT_EQ((std::set<std::string>{"mid"}), goal_faces(requests));
    ASSERT_FALSE(requests.empty());  // requests[0]
    const GoalRequest request = requests.at(0);
    const Program p = history(s, {"start"});
    const auto node = view.adapter->candidate(p, request, cursor, true);
    EXPECT_TRUE(node(Plan{}, test::candidate(kPositions), VerticalCheck{}).accepted);
    const auto bound = view.adapter->candidate(p, request, cursor, false);
    EXPECT_FALSE(bound(Plan{}, test::candidate(kPositions), VerticalCheck{}).accepted);
    const auto feet_allowed = view.feet_allowed(cursor, p);
    EXPECT_TRUE(feet_allowed("optional"));
    EXPECT_TRUE(feet_allowed("start"));
    EXPECT_FALSE(feet_allowed("goal"));
}

TEST(AnchorPolicyTests, ExactFailureHasNoAncestorSideEffectOrOrParentShortcut) {
    const SolvePolicy policy = policy_spec(json(R"({"purpose": "node", "oracleRejection": true})"), true);
    Value result = json(R"({"best": null, "status": "unknown",
                            "repairState": {"completed": [{"branch": "b", "oracleRejected": true}]}})");
    Object state{{"parent", json(R"({"status": "untested"})")}};
    put(state, "child", codec::encode(outcome(test::solve_result(result), "child-model", policy).status));
    EXPECT_TRUE(json_eq(json(R"("oracle_rejected")"), at(state, "child")));
    EXPECT_TRUE(json_eq(json(R"("untested")"), key(at(state, "parent"), "status")));
    for (const auto& [field, given] : std::vector<std::pair<std::string, Value>>{
             {"pending", json("[{}]")}, {"inFlight", json("{}")}, {"constraintGeneration", json(R"({"exhausted": false})")}}) {
        Value v = given;
        if (field == "inFlight") v = json(R"({"score": 1})");
        const Value other = with_field(result, "repairState", with_field(key(result, "repairState"), field, v));
        EXPECT_TRUE(json_eq(json(R"("suspended")"),
                            codec::encode(outcome(test::solve_result(other), "m", policy).status)));
    }
    // An unresolved branch is infeasible, not unfinished work.
    const Value done = to_value(RepairBranch{{}, {}, {}, {}, Termination::search_exhausted, {}});
    const Value other =
        with_field(result, "repairState", with_field(key(result, "repairState"), "unresolved", array({done})));
    EXPECT_TRUE(json_eq(json(R"("oracle_rejected")"),
                        codec::encode(outcome(test::solve_result(other), "m", policy).status)));
    result = with_field(result, "status", text("error"));
    EXPECT_TRUE(json_eq(json(R"("error")"), codec::encode(outcome(test::solve_result(result), "m", policy).status)));
}

TEST(AnchorPolicyTests, DynamicRepairProgressDoesNotChangeNodeIdentity) {
    const Program p = history(scene(), {"mid"});
    Program q = p;
    q.repair_state = test::repair_state(json(R"({"seen": ["cursor"]})"));
    EXPECT_EQ(node_identity(p, DecisionPolicy{}), node_identity(q, DecisionPolicy{}));
}

TEST(AnchorPolicyTests, EmptyExhaustedConstraintDomainBacktracksWithoutSolverRejection) {
    const SolvePolicy policy = policy_spec(json(R"({"purpose": "node", "oracleRejection": true})"), true);
    const Value result = json(R"({"status": "unknown", "best": null, "termination": "contact_search_exhausted",
        "repairState": {"completed": [], "pending": [], "unresolved": [], "inFlight": null,
                        "constraintGeneration": {"exhausted": true, "emitted": 0, "pending": []}}})");
    const Value original = json(dumps(result, false, false));
    const NodeFeasibility verdict = outcome(test::solve_result(result), "empty-node", policy);
    EXPECT_EQ(NodeStatus::exhausted, verdict.status);
    EXPECT_EQ(std::vector<std::string>{}, verdict.rejected_alternatives.value());
    EXPECT_EQ("empty-node", verdict.model);
    EXPECT_TRUE(json_eq(original, result));
    const Value restored = json(dumps(result, false, false));
    EXPECT_EQ(verdict.status, outcome(test::solve_result(restored), "empty-node", policy).status);
    for (const auto& [field, v] : std::vector<std::pair<std::string, Value>>{
             {"pending", json("[{}]")}, {"inFlight", json("{}")},
             {"constraintGeneration", json(R"({"exhausted": false})")}}) {
        const Value unfinished = with_field(result, "repairState", with_field(key(result, "repairState"), field, v));
        EXPECT_TRUE(json_eq(json(R"("suspended")"),
                            codec::encode(outcome(test::solve_result(unfinished), "empty-node", policy).status)));
    }
    const Value unresolved = with_field(result, "repairState", with_field(key(result, "repairState"), "unresolved",
        array({to_value(RepairBranch{{}, {}, {}, {}, BranchCause::uncertain_interactions, {}})})));
    EXPECT_TRUE(json_eq(json(R"("oracle_rejected")"),
                        codec::encode(outcome(test::solve_result(unresolved), "empty-node", policy).status)));
    const Value no_evidence = json(R"({"status": "unknown", "best": null, "repairState": {"completed": []}})");
    EXPECT_TRUE(json_eq(json(R"("suspended")"),
                        codec::encode(outcome(test::solve_result(no_evidence), "unqueried", policy).status)));
}

TEST(AnchorPolicyTests, CeilingAndCornerCancelAreImpulsesWithoutInventedSupportVisits) {
    const Scene s = scene();
    Program p = history(s, {"start"});
    p.terminal_support.reset();
    p.profile.contact_events.clear();
    p.profile.case_events = {
        case_event(0, MovementType::stepping, MovementCase::corner_jump_cancel, top_face(s, "mid"))};
    p.profile.grounded.back() = false;
    const VisitState state = AnchorScene(s).visit_state(p);
    EXPECT_EQ(std::optional<std::string>("start"), state.current);
    EXPECT_EQ(std::vector<std::string>{}, state.departed);
    EXPECT_TRUE(json_eq(json("1"), key(local_counts(p), "J")));
}

TEST(AnchorPolicyTests, FeetCasesCannotTouchADepartedOwnerButCeilingsCan) {
    const Scene s = scene();
    const AnchorScene a(s);
    Program p = history(s, {"start", "mid"});
    p.profile.position[2] = 2.;
    p.profile.case_events = {case_event(1, MovementType::stepping, MovementCase::blip_up, top_face(s, "start"))};
    EXPECT_EQ(std::optional<AnchorFilterReason>(AnchorFilterReason::departed_owner_return), a.audit(p, {"mid"}).reason);
    p.profile.case_events = {case_event(0, MovementType::stepping, MovementCase::blip_up, top_face(s, "start"))};
    EXPECT_FALSE(a.audit(p, {"mid"}).reason.has_value());
    p.profile.case_events = {case_event(1, MovementType::ceiling, MovementCase::ceiling_hit, top_face(s, "start"))};
    const VisitState state = a.visit_state(p);
    EXPECT_TRUE(state.valid);
    EXPECT_EQ(std::optional<std::string>("mid"), state.current);
    EXPECT_EQ(std::vector<std::string>{"start"}, state.departed);
    EXPECT_FALSE(a.audit(p, {"mid"}).reason.has_value());
}

TEST(AnchorPolicyTests, ABlipLandingOnOneOwnerAndSteppingOntoAnotherIsNotAReturn) {
    const Scene s = scene();
    const AnchorScene a(s);
    Program p = history(s, {"start", "start"});
    p.profile.contact_events.resize(1);
    p.profile.position[2] = 2.;
    CaseEvent e = case_event(1, MovementType::stepping, MovementCase::blip, top_face(s, "mid"));
    e.lower_face = top_face(s, "optional");
    p.profile.case_events = {e};
    p.terminal_support = "mid";
    std::vector<Visit> at_two;
    for (const Visit& v : a.visits(p))
        if (v.first == 2) at_two.push_back(v);
    EXPECT_EQ((std::vector<Visit>{{2, "optional"}, {2, "mid"}, {2, "mid"}}), at_two);
    EXPECT_FALSE(a.audit(p, {"mid"}).reason.has_value());
}

TEST(AnchorPolicyTests, EachSteppingCaseTouchesItsFacesAfterItsInput) {
    // The feet touch the case's face after its input (a grind's underside only meets the head), and a flight case's
    // lower face too.
    const std::map<std::string, std::pair<bool, bool>> touches{  // its face, its lower face
        {"normal_step", {true, false}},       {"slab_boost", {true, false}},  {"blip", {true, true}},
        {"blip_up", {true, true}},            {"corner_blip", {true, true}},  {"corner_blip_up", {true, true}},
        {"corner_jump_cancel", {true, false}}, {"grind", {false, false}}};
    for (const auto& [name, faces] : touches) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const CaseEvent& event = program.profile.case_events.back();
        std::vector<Visit> expected;
        if (faces.first) expected.emplace_back(event.input + 1, event.face.value());
        if (faces.second) expected.emplace_back(event.input + 1, event.lower_face.value());
        std::sort(expected.begin(), expected.end());
        EXPECT_EQ(expected, AnchorScene(scene).feet_touches(program));
    }
}

TEST(AnchorPolicyTests, EachSteppingCaseButAGrindIsSteppingDuringATransfer) {
    // A hard transfer from the start onto the case's face counts every case whose feet meet a face as stepping; a
    // grind only meets an underside with the head. The transfer arrives when the case visits its face.
    const std::map<std::string, bool> arrives{
        {"normal_step", true},     {"slab_boost", true},      {"blip", true},
        {"blip_up", true},         {"corner_blip", false},    {"corner_blip_up", false},
        {"corner_jump_cancel", false}, {"grind", false}};
    for (const auto& [name, arrival] : arrives) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const CaseEvent& event = program.profile.case_events.back();
        const AnchorScene a(scene);
        const std::string start = a.visits(program).front().second;
        const TransferStructure t = a.transfer_structure(program, 0, start, event.face.value(), false, false);
        const std::vector<std::int64_t> expected =
            name == "grind" ? std::vector<std::int64_t>{} : std::vector<std::int64_t>(1, event.input);
        EXPECT_EQ(expected, t.transfer_stepping_inputs);
        EXPECT_EQ(arrival ? std::optional<std::int64_t>(event.input + 1) : std::nullopt, t.arrival);
    }
}

TEST(AnchorPolicyTests, EachSteppingCaseVisitsItsLowerFaceAndTheTopItEndsOver) {
    // After the start: a flight case's lower face after its landing input, then the case's top after its input when
    // it ends on or over it, once as the case and, when the program ends grounded on it, once as the terminal support
    // (a blip-up keeps its landing height over the top). A slab boost visits its top as the case, then a tick later as
    // its landing and its terminal support. A corner case ends past the corner and a grind under a ceiling, so neither
    // visits its face.
    const std::map<std::string, std::pair<bool, std::size_t>> visited{  // its lower face, its top's visits
        {"normal_step", {false, 2}},         {"slab_boost", {false, 1}},  {"blip", {true, 2}},
        {"blip_up", {true, 1}},              {"corner_blip", {true, 0}},  {"corner_blip_up", {true, 0}},
        {"corner_jump_cancel", {false, 0}}, {"grind", {false, 0}}};
    for (const auto& [name, faces] : visited) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const CaseEvent& event = program.profile.case_events.back();
        std::vector<Visit> expected;
        if (faces.first) expected.emplace_back(event.input + 1, event.lower_face.value());
        expected.insert(expected.end(), faces.second, Visit{event.input + 1, event.face.value()});
        if (name == "slab_boost") expected.insert(expected.end(), 2, Visit{event.input + 2, event.face.value()});
        const std::vector<Visit> visits = AnchorScene(scene).visits(program);
        ASSERT_FALSE(visits.empty());
        EXPECT_EQ(0, visits.front().first);  // the start
        EXPECT_EQ(expected, std::vector<Visit>(visits.begin() + 1, visits.end()));
    }
}

// The face a stepping program last visited after its case: its top, its lower face, or still the start.
enum class LastVisit { top, lower, start };
const std::map<std::string, LastVisit> kLastVisit{
    {"normal_step", LastVisit::top},         {"slab_boost", LastVisit::top},    {"blip", LastVisit::top},
    {"blip_up", LastVisit::top},             {"corner_blip", LastVisit::lower}, {"corner_blip_up", LastVisit::lower},
    {"corner_jump_cancel", LastVisit::start}, {"grind", LastVisit::start}};

TEST(AnchorPolicyTests, EachSteppingCaseLaunchesFromAndReachesItsLastVisit) {
    // The next move launches from the last face visited, and the case's face is a reached anchor only once visited.
    for (const auto& [name, last] : kLastVisit) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const CaseEvent& event = program.profile.case_events.back();
        const AnchorScene a(scene);
        const std::string start = a.visits(program).front().second;
        const std::string expected = last == LastVisit::top     ? event.face.value()
                                     : last == LastVisit::lower ? event.lower_face.value()
                                                                : start;
        const std::optional<Visit> launch = a.launch(program);
        ASSERT_TRUE(launch);
        EXPECT_EQ(expected, launch->second);
        EXPECT_EQ(last == LastVisit::top ? 1 : 0, a.audit(program, {event.face.value()}).reached);
    }
}

TEST(AnchorPolicyTests, ARetainedHeightStepLaunchesFromAPretendFaceAndEveryOtherCaseFromItsTop) {
    // A blip-up, corner blip and corner blip-up end grounded at the height their landing tick started from, above the
    // face they last visited: a pretend face there, which the next input leaves. Every other case launches standing on
    // its last visit at its plane, and takes off from its terminal support at its last height (none when airborne).
    const std::set<std::string> retained{"blip_up", "corner_blip", "corner_blip_up"};
    for (const auto& [name, _] : kLastVisit) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const AnchorScene a(scene);
        const SceneGeometry& geometry = scene_geometry(scene);
        const std::optional<Launch> launch = a.launch_of(program);
        ASSERT_TRUE(launch);
        EXPECT_EQ(a.launch(program)->second, launch->face);
        const double y = program.profile.position.back();
        if (retained.count(name)) {
            EXPECT_EQ(a.launch(program)->first, program.profile.duration);  // it ends on that grounded state
            EXPECT_FALSE(launch->supported);
            EXPECT_EQ(y, launch->feet);
            EXPECT_GT(launch->feet, geometry.face(launch->face).plane);
            EXPECT_EQ(launch, a.takeoff_launch(program));
            continue;
        }
        EXPECT_EQ(geometry.launch_on(launch->face), *launch);
        const std::optional<Launch> takeoff = a.takeoff_launch(program);
        if (program.terminal_support) EXPECT_EQ((Launch{*program.terminal_support, y, true}), takeoff);
        else EXPECT_FALSE(takeoff);
    }
}

TEST(AnchorPolicyTests, AnArrivalByABlipUpStartsTheNextLegFromItsPretendFace) {
    // A frame's goal projection names the goal as a blip-up's support, for its completion. The next leg's root drops it,
    // so the next flight launches from the pretend face, as from the unprojected arrival. A real landing keeps it.
    bool blip_up = false;
    for (const auto& [name, _] : kLastVisit) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const AnchorScene a(scene);
        const std::string face = a.launch(program)->second;
        for (const LandingPrefix& prefix : landing_prefixes(program, scene_geometry(scene).face(face), true)) {
            ASSERT_EQ(face, prefix.program.terminal_support);
            const Program next = leg_start(prefix.program);
            if (name != "blip_up") {
                EXPECT_EQ(face, next.terminal_support);
                continue;
            }
            ASSERT_EQ(program.profile.duration, prefix.program.profile.duration);
            blip_up = true;
            ASSERT_TRUE(a.takeoff_launch(prefix.program)->supported);  // the bug: the goal's plane table
            EXPECT_FALSE(next.terminal_support);
            const std::optional<Launch> pretend = a.takeoff_launch(next);
            ASSERT_TRUE(pretend);
            EXPECT_FALSE(pretend->supported);
            EXPECT_EQ(a.takeoff_launch(program), pretend);
            EXPECT_EQ(a.launch_of(program), a.launch_of(next));
        }
    }
    EXPECT_TRUE(blip_up);
}

TEST(AnchorPolicyTests, EachSteppingCaseEndsOnItsFacesReachableRegion) {
    // The objective's end set is on the face the program's rows hold it over, by a landing's rule: the box every
    // horizontal row of that state bounds (the face's rows and, at a corner blip's landing, its own outside and tangent
    // rows) clipped to the reach there, then its part nearest the target. The higher top at input + 1, a corner blip's
    // lower face at its landing input, a grind's underside at input + 1; a corner jump cancel stands on no face, so the
    // start's guide set stays. The route and reach are the gate's, as the node objective reads them. This helper
    // generates without a gate, so some programs contradict their own reach; those build no objective (the screen
    // proves them first), and their face set is read without one.
    struct EndRows {
        std::int64_t after;  // the rows' state past the case's input
        bool lower;          // on the lower face
    };
    const EndRows top{1, false}, lower{0, true};
    const std::map<std::string, std::optional<EndRows>> ends{
        {"normal_step", top},          {"slab_boost", top},       {"blip", top},
        {"blip_up", top},              {"corner_blip", lower},    {"corner_blip_up", lower},
        {"corner_jump_cancel", std::nullopt}, {"grind", EndRows{1, false}}};
    for (const auto& [name, rows] : ends) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const CaseEvent& event = program.profile.case_events.back();
        const GuideView view = guide_view(goal_spec(scene, kNull), scene, {});
        const std::vector<NumBox>& target = view.guide_plan.sets.back();
        InteractionGate gate(scene);
        const auto [prepared, analysis] = gate.analyzed(std::make_shared<const Program>(program));
        ASSERT_TRUE(prepared && analysis);
        const Envelopes* reach = analysis->envelopes.contradiction ? nullptr : &analysis->envelopes;
        const EndSet set = view.scene->end_set(program, view.guide_plan, prepared->result.route, reach, target);
        if (!rows) {
            EXPECT_EQ(view.guide_plan.sets.at(0), set.boxes);
            continue;
        }
        const std::int64_t state = event.input + rows->after;
        NumBox box{-INFINITY, -INFINITY, -INFINITY, INFINITY, INFINITY, INFINITY};
        for (const ConstraintRow& r : program.profile.position_constraints) {
            if (r.t1 != state || (r.t2 && r.t2 != r.t1) ||
                (r.mode != ConstraintMode::x && r.mode != ConstraintMode::z))
                continue;
            const std::size_t a = r.mode == ConstraintMode::x ? 0 : 2;
            if (r.cmp == Comparison::greater_equal) box[a] = std::max(box[a], r.rhs);
            else box[a + 3] = std::min(box[a + 3], r.rhs);
        }
        const Region bounds =
            bounding_region(scene_geometry(scene).face(rows->lower ? *event.lower_face : *event.face).regions);
        EXPECT_TRUE(bounds[0] <= box[0] && box[3] <= bounds[2] && bounds[1] <= box[2] && box[5] <= bounds[3]);
        EXPECT_EQ(state, set.state);
        EXPECT_EQ(rows->lower ? *event.lower_face : *event.face, set.face);
        if (reach) {
            const SpaceBox& at = reach->states.at(static_cast<std::size_t>(state));
            box[0] = std::max(box[0], at.x[0]);
            box[3] = std::min(box[3], at.x[1]);
            box[2] = std::max(box[2], at.z[0]);
            box[5] = std::min(box[5], at.z[1]);
            ASSERT_TRUE(box[0] <= box[3] && box[2] <= box[5]);  // a program the reach allows ends where its rows say
        }
        EXPECT_EQ(nearest_set({box}, target), set.boxes);
    }
}

TEST(AnchorPolicyTests, EachSteppingCaseReachesAGoalOnItsFaceWhenItEndsGroundedOnIt) {
    // A program reaches a goal on the case's face (a landing prefix, and the frame solve's final check) when the case
    // ends grounded on that top: a normal step or a blip at its height, a blip-up above it, a slab boost at its landing
    // a tick after the case.
    const std::map<std::string, bool> reaches{
        {"normal_step", true},     {"slab_boost", true},      {"blip", true},
        {"blip_up", true},         {"corner_blip", false},    {"corner_blip_up", false},
        {"corner_jump_cancel", false}, {"grind", false}};
    for (const auto& [name, reached] : reaches) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const CaseEvent& event = program.profile.case_events.back();
        const Face& goal = scene_geometry(scene).face(event.face.value());
        VerticalCheck replay;  // the program's own vertical replay
        replay.on_ground = program.profile.grounded;
        replay.y = program.profile.position;
        EXPECT_EQ(reached, landing_satisfied(goal, program, replay));
        const std::vector<LandingPrefix> prefixes = landing_prefixes(program, goal, false);
        if (!reached) {
            EXPECT_TRUE(prefixes.empty());
            continue;
        }
        ASSERT_EQ(1u, prefixes.size());
        // A slab boost's is its landing on the top, an ordinary landing's phase.
        const bool boost = name == "slab_boost";
        EXPECT_EQ(event.input + (boost ? 2 : 1), prefixes[0].program.profile.duration);
        EXPECT_EQ(boost ? LandingPhase::pre : LandingPhase::post, prefixes[0].program.profile.landing_phase);
        EXPECT_EQ(std::optional<std::string>(goal.name), prefixes[0].program.terminal_support);
    }
}

TEST(AnchorPolicyTests, RunTicksAcrossAFlushSeamStayOnOneFace) {
    const Scene s = flush_scene();
    const AnchorScene a(s);
    const Program p = history(s, {"start", "A", "B", "A"});
    EXPECT_EQ((std::vector<Visit>{{0, "start"}, {1, "start"}, {2, "A+B"}, {3, "A+B"}, {4, "A+B"}, {4, "A+B"}}),
              a.visits(p));
    const VisitState state = a.visit_state(p);
    EXPECT_TRUE(state.valid);
    EXPECT_EQ(std::optional<std::string>("A+B"), state.current);
    EXPECT_EQ(std::vector<std::string>{"start"}, state.departed);
    EXPECT_EQ(std::optional<AnchorFilterReason>(AnchorFilterReason::departed_owner_return),
              a.audit(history(s, {"start", "A", "B", "start"}), {}).reason);
}

// An anchor, the start or the goal on a merged top is that merged face.
TEST(AnchorPolicyTests, AnchorsStartAndGoalOnMergedTopsAreTheirFaces) {
    const Scene s = flush_scene();
    EXPECT_TRUE(json_eq(json(R"(["A+B"])"), key(settings(json(R"({"anchors": ["A"]})"), s), "anchors")));
    const Scene padded_start = flush_scene(block_json("pad", "[1, 0, 0, 1.5, 1, 1]"));
    EXPECT_EQ("A+B+pad+start", scene_geometry(padded_start).start_face(padded_start).name);  // pad bridges both gaps
    const Scene padded_goal = flush_scene(block_json("pad", "[7, 0, 0, 8, 1, 1]"));
    EXPECT_TRUE(json_eq(json(R"({"kind": "landing", "face": "goal+pad"})"), codec::encode(goal_spec(padded_goal, kNull))));
}

// A merged anchor face is reached by landing on either member, and its encounter group ends on it.
TEST(AnchorPolicyTests, AMergedAnchorFaceIsReachedThroughEitherMember) {
    const Scene s = flush_scene();
    const AnchorScene a(s);
    for (const char* member : {"A", "B"}) {
        SCOPED_TRACE(member);
        const Audit audit = a.audit(history(s, {"start", member}), {"A+B"});
        EXPECT_EQ(1, audit.reached);
        EXPECT_FALSE(audit.reason.has_value());
    }
    const std::vector<EncounterGroup> groups = encounter_groups({"start", "A+B", "goal"}, scene_geometry(s));
    ASSERT_FALSE(groups.empty());
    EXPECT_EQ(std::vector<std::string>{"A+B"}, groups.at(0).anchors);
}

// Landing on any member of a merged goal face is a landing prefix on that face.
TEST(AnchorPolicyTests, ALandingOnAMergedGoalMemberEndsOnTheGoalFace) {
    const Scene s = flush_scene(block_json("pad", "[7, 0, 0, 8, 1, 1]"));
    const SceneGeometry& geometry = scene_geometry(s);
    const Face& goal = geometry.goal_face(s);
    ASSERT_EQ("goal+pad", goal.name);
    const std::vector<LandingPrefix> prefixes = landing_prefixes(history(s, {"start", "pad"}), goal, false);
    ASSERT_EQ(1u, prefixes.size());
    EXPECT_EQ(2, prefixes[0].program.profile.duration);
    EXPECT_EQ(std::optional<std::string>("goal+pad"), prefixes[0].program.terminal_support);
}

// A notch cut into the goal's far edge leaves the terminal anchor guide point on the face, at its far edge.
TEST(AnchorPolicyTests, ANotchedGoalKeepsItsTerminalPointOnTheFace) {
    const Scene s = prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "maxWallHits": 0,
        "initial": {"position": [0.5, 1, -2.5], "velocity": [0, -0.0784000015258789, 0], "yaw": 0},
        "geometryBounds": [-5, -5, -5, 10, 10, 10], "startBlock": "start", "goalBlock": "goal",
        "blocks": [{"id": "start", "boxes": [[0, 0, -3, 1, 1, -2]]}, {"id": "goal", "boxes": [[0, 0, 0, 4, 1, 4]]},
                   {"id": "notch", "boxes": [[1, 1, 2, 3, 4, 5]]}],
        "objective": {"axis": "Z", "sense": "MAX"}, "movementSearch": {"types": ["normal"], "maxInputs": 60}})"));
    const GuidePlan guides = build_guides(s, goal_spec(s, kNull), anchor_settings(json("{}"), s));
    const GuidePoint& point = guides.points.back();
    const SceneGeometry& geometry = scene_geometry(s);
    const Face& goal = geometry.goal_face(s);
    double far = -INFINITY;
    bool on = false;
    for (const Rect& c : goal.cover) {
        far = std::max(far, c[3]);
        on = on || (c[0] <= point[0] && point[0] <= c[2] && c[1] <= point[2] && point[2] <= c[3]);
    }
    EXPECT_TRUE(on) << canonical_json(codec::encode(point));
    EXPECT_EQ(far, point[2]);
    EXPECT_NE(2., point[0]);  // the far edge's midpoint (x 2) is in the notch
}

TEST(AnchorPolicyTests, TopsLessThanTheFreeWidthApartAreOneFace) {
    // Gaps are 0.6 or 0.625 in practice; 0.612 absorbs rounding between them (user, 2026-11-23).
    for (const auto& [gap, shared] : std::vector<std::pair<double, bool>>{{.6, true}, {.605, true}, {.625, false}}) {
        const Value pad = object({{"id", text("pad")},
                                  {"boxes", array({array({real(7 + gap), integer_value(0), integer_value(0),
                                                          real(8 + gap), integer_value(1), integer_value(1)})})}});
        const Scene s = flush_scene(", " + dumps(pad, false, false));
        SCOPED_TRACE(gap);
        EXPECT_EQ(shared ? "goal+pad" : "goal", scene_geometry(s).goal_face(s).name);
    }
}

TEST(AnchorPolicyTests, TheFaceTableNamesMergedTopsAndCutPieces) {
    // wall stands through C's top and cuts it in two; E is flush with C's right piece only.
    const Scene s = flush_scene(block_json("C", "[10, 0, 0, 13, 1, 1]") + block_json("W", "[11, 0, 0, 12, 3, 1]") +
                                block_json("E", "[13, 0, 0, 14, 1, 1]"));
    const SceneGeometry& geometry = scene_geometry(s);
    auto tops = [&](const std::string& block) {
        std::vector<std::string> out;
        for (const Face* f : faces_of(geometry, support_named(s, block).solid_index.value(), 1, 1)) out.push_back(f->name);
        return out;
    };
    EXPECT_EQ((std::vector<std::string>{"A+B"}), tops("A"));
    EXPECT_EQ((std::vector<std::string>{"A+B"}), tops("B"));
    EXPECT_EQ((std::vector<std::string>{"C", "C+E"}), tops("C"));
    EXPECT_EQ((std::vector<std::string>{"C+E"}), tops("E"));
    EXPECT_EQ("start", geometry.block_top("start").name);
}

TEST(AnchorPolicyTests, AMergedPairGivesOneTakeoffEntryAndOneTargetKey) {
    // P+Q is a raised merged pair beside start (a step-up or slab boost), C+D a lower one (a run-off).
    const Scene s = flush_scene(block_json("P", "[0, 0, 1, 1, 1.5, 2]") + block_json("Q", "[0, 0, 2, 1, 1.5, 3]") +
                                block_json("C", "[0, 0, -2, 1, 0.5, -1]") + block_json("D", "[0, 0, -3, 1, 0.5, -2]"));
    InteractionGate gate(s);
    const AnchorScene a(s);
    Array keys;
    for (const TakeoffEntry& e :
         faster_takeoff_entries(gate, Launch{"start", 1., true}, "goal",
                                  {MovementType::normal, MovementType::stepping})) {
        if (e.key.name != "A+B" && e.key.name != "goal") keys.push_back(json(as_text(codec::encode(e.key))));
    }
    EXPECT_TRUE(json_eq(json(R"([["corner_jump_cancel", "P+Q"], ["landing", "C+D"], ["slab_boost", "P+Q"], ["step", "P+Q"]])"),
                      array(keys)));
    const Program base = history(s, {"start"});
    Program child = history(s, {"start", "start"});
    child.profile.contact_events.pop_back();
    child.profile.grounded.back() = false;
    child.terminal_support.reset();
    child.profile.case_events = {case_event(1, MovementType::stepping, MovementCase::slab_boost, top_face(s, "Q"))};
    EXPECT_EQ((std::set<EntryKey>{{EntryKind::slab_boost, "P+Q"}}), a.advantageous_targets(base, child, "goal"));
}

TEST(AnchorPolicyTests, NextAnchorFollowsTheRequiredOrderThenTheTaskBlock) {
    const Scene s = scene();
    const AnchorScene a(s);
    const std::vector<std::string> anchors{"mid", "optional"};
    EXPECT_EQ("mid", a.next_anchor(history(s, {"start"}), anchors, "goal"));
    EXPECT_EQ("mid", a.next_anchor(history(s, {"start", "optional"}), anchors, "goal"));
    EXPECT_EQ("optional", a.next_anchor(history(s, {"start", "mid"}), anchors, "goal"));
    EXPECT_EQ("goal", a.next_anchor(history(s, {"start", "mid", "optional"}), anchors, "goal"));
}

TEST(AnchorPolicyTests, AdvantageousTargetsAreTheNextAnchorCeilingsAndNamedJumpCases) {
    const Scene s = scene();
    const AnchorScene a(s);
    const Program base = history(s, {"start"});
    auto child = [&](std::optional<std::string> landing = std::nullopt, bool jump = true,
                     std::vector<ContactEvent> contacts = {}, std::vector<CaseEvent> cases = {}) {
        Program c = history(s, {"start", landing.value_or("start")});
        c.profile.jump[1] = jump;
        if (!landing) {
            c.profile.contact_events.pop_back();
            c.profile.grounded.back() = false;
            c.terminal_support.reset();
        }
        c.profile.contact_events.insert(c.profile.contact_events.end(), contacts.begin(), contacts.end());
        c.profile.case_events.insert(c.profile.case_events.end(), cases.begin(), cases.end());
        return c;
    };
    using Targets = std::set<EntryKey>;
    auto targets = [&](const Program& c) { return a.advantageous_targets(base, c, "mid"); };
    EXPECT_EQ((Targets{{EntryKind::anchor, "mid"}}), targets(child("mid")));
    EXPECT_EQ((Targets{{EntryKind::anchor, "mid"}}), targets(child("mid", false)));
    EXPECT_EQ(Targets{}, targets(child("optional")));
    EXPECT_EQ(Targets{}, targets(child("start")));
    auto ceiling = [&](const std::string& face, std::int64_t offset = 1) {  // a ceiling hit on an underside face
        ContactEvent e;
        e.offset = offset;
        e.axis = Axis::y;
        e.direction = 1;
        e.role = ContactRole::ceiling;
        e.face = face;
        return std::vector<ContactEvent>{e};
    };
    EXPECT_EQ((Targets{{EntryKind::ceiling, "optional under"}}),
              targets(child(std::nullopt, true, ceiling("optional under"))));
    EXPECT_EQ((Targets{{EntryKind::ceiling, "goal+optional under"}}),
              targets(child(std::nullopt, true, ceiling("goal+optional under"))));
    EXPECT_EQ(Targets{}, targets(child(std::nullopt, false, ceiling("optional under"))));
    EXPECT_EQ(Targets{}, targets(child(std::nullopt, true, ceiling("optional under", 0))));
    for (const auto& [c, kind] : {std::pair{MovementCase::grind, EntryKind::grind},
                                  std::pair{MovementCase::slab_boost, EntryKind::slab_boost},
                                  std::pair{MovementCase::corner_jump_cancel, EntryKind::corner_jump_cancel}})
        EXPECT_EQ((Targets{{kind, "optional"}}),
                  targets(child(std::nullopt, true, {},
                                {case_event(1, c == MovementCase::grind ? MovementType::ceiling
                                                                        : MovementType::stepping,
                                            c, top_face(s, "optional"))})));
    for (const MovementCase c : {MovementCase::normal_step, MovementCase::blip, MovementCase::blip_up,
                                 MovementCase::corner_blip, MovementCase::corner_blip_up})
        EXPECT_EQ(Targets{}, targets(child(std::nullopt, true, {},
                                           {case_event(1, MovementType::stepping, c, top_face(s, "optional"))})));
}

TEST(AnchorPolicyTests, FasterTakeoffEntriesMatchTheGeneratorsAirtimes) {
    // From start (top 2): low is a run-off with roof over it, slab a step-up, lid a low ceiling, goal a jump;
    // ledge, flush with start past slab's Z- edge, lets a corner jump cancel land.
    auto course = [](const Value& ledge_top) {  // null, integer 2 or real 1.5
        std::string ledge;
        if (is_truthy(ledge_top))
            ledge = R"(, {"id": "ledge", "boxes": [[-2, 1, -2, 0, )" + dumps(ledge_top, false, false) + ", 0]]}";
        return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-10, -8, -10, 20, 12, 10],
            "initial": {"position": [1, 2, 1], "velocity": [0, -0.0784000015258789, 0], "yaw": -90},
            "startBlock": "start", "goalBlock": "goal", "maxWallHits": 0, "maxContactCombinations": 0,
            "blocks": [{"id": "start", "boxes": [[0, 1, 0, 2, 2, 2]]}, {"id": "low", "boxes": [[2, 0, 0, 3, 1.5, 4]]},
                       {"id": "roof", "boxes": [[2, 3.5, 2, 3, 4.5, 4]]}, {"id": "slab", "boxes": [[-1, 1, 0, 0, 2.5, 2]]},
                       {"id": "lid", "boxes": [[0, 3.9, 0, 1, 4.9, 1]]}, {"id": "goal", "boxes": [[6, 2, 0, 7, 3, 2]]})" +
                                  ledge + "]}"));
    };
    Scene s = course(integer_value(2));
    const std::vector<MovementType> types{MovementType::normal, MovementType::ceiling, MovementType::stepping};
    const Program root = program_from_value(
        object(with(fields(to_value(empty_program(s.initial, kVerticalThreshold))), "terminalSupport", text("start"))));
    using Child = std::pair<MovementChoice, Program>;
    // The open generators' choices of `kinds` from `p` over the current scene `s` (no gate).
    auto generated = [&](const Program& p, const std::vector<MovementType>& kinds) {
        GenerationContext c;
        c.program = std::make_shared<const Program>(p);
        c.state = boundary_state(p);
        c.max_inputs = 40;
        c.scene = std::make_shared<const GenerationScene>(s);  // no gate
        std::vector<MovementChoice> out;
        for (const auto& kind : kinds)
            for (MovementChoice& choice : generate_choices(kind, c)) out.push_back(std::move(choice));
        return out;
    };
    auto children = [&](const Program& p, const std::vector<MovementType>& kinds) {
        std::vector<Child> out;
        for (const MovementChoice& choice : generated(p, kinds))
            if (std::optional<Program> child = append_choice(p, choice)) out.emplace_back(choice, *child);
        return out;
    };
    auto landed = [](const Program& child) { return child.profile.grounded.back() && child.terminal_support; };
    // Airtime from base of the generators' fastest jump with this key (ceilings/grinds through their landing).
    auto built = [&](const Program& base, const EntryKey& target) {
        const AnchorScene a(s);
        std::optional<std::int64_t> best;
        for (const auto& [c, m] : children(base, types)) {
            if (!(c.profile.jump.at(0) && a.advantageous_targets(base, m, "goal").count(target))) continue;
            std::vector<Program> ends;
            if (landed(m)) ends.push_back(m);
            else
                for (const auto& [c2, e] : children(m, types))
                    if (landed(e)) ends.push_back(e);
            for (const Program& e : ends) best = best ? std::min(*best, e.profile.duration) : e.profile.duration;
        }
        if (!best) throw std::invalid_argument("no values");
        return *best - base.profile.duration;
    };
    auto fastest = [&](const std::string& owner, bool jump) {
        std::optional<std::int64_t> best;
        for (const auto& [c, child] : children(root, types))
            if (c.profile.jump.at(0) == jump && landed(child) && child.terminal_support == owner)
                best = best ? std::min(*best, child.profile.duration) : child.profile.duration;
        if (!best) throw std::invalid_argument("no values");
        return *best;
    };
    auto entries_of = [&](const std::vector<MovementType>& kinds) {
        InteractionGate gate(s);
        std::map<EntryKey, Value> out;
        for (const TakeoffEntry& e :
             faster_takeoff_entries(gate, Launch{"start", 2., true}, "goal", kinds))
            out[e.key] = codec::encode(e);  // the last entry of a key wins
        return out;
    };
    std::map<EntryKey, Value> entries = entries_of(types);
    for (const auto& [k, e] : entries) {
        SCOPED_TRACE(as_text(codec::encode(k)));
        const std::string target = k.name.value();
        // A run-off's walk-off input is the first input of its airtime; a step-up's step input is a run tick.
        if (k.kind == EntryKind::landing) {
            // A run-off competes with the jump-now landing on the same block, whatever follows either.
            EXPECT_TRUE(json_eq(array({integer_value(fastest(target, false)), integer_value(fastest(target, true)), text(target)}),
                              array({key(e, "A"), key(e, "limit"), key(e, "via")})));
        } else if (k.kind == EntryKind::step) {
            EXPECT_TRUE(json_eq(array({integer_value(fastest(target, false) - 1), boolean(false), text(target)}),
                              array({key(e, "A"), boolean(get(fields(e), "limit") != nullptr), key(e, "via")})));
        } else {
            EXPECT_TRUE(is_null(key(e, "via")));
            EXPECT_TRUE(json_eq(integer_value(k.kind == EntryKind::slab_boost ? 2 : built(root, k)), key(e, "A")));
        }
    }
    std::set<EntryKey> keys;
    for (const auto& [k, e] : entries) keys.insert(k);
    EXPECT_EQ((std::set<EntryKey>{{EntryKind::anchor, "goal"}, {EntryKind::ceiling, "lid under"}, {EntryKind::grind, "lid under"},
                                  {EntryKind::slab_boost, "slab"}, {EntryKind::corner_jump_cancel, "slab"},
                                  {EntryKind::landing, "low"}, {EntryKind::step, "slab"}}),
              keys);
    const EntryKey cancel{EntryKind::corner_jump_cancel, "slab"};
    EXPECT_TRUE(json_eq(json("2"), key(entries.at(cancel), "A")));
    // Start, at the take-off height, does not continue past slab's corners, yet the table's formula lists a two-input
    // cancel onto it: generation rules that landing out (GenerationReachTests).
    auto table_onto = [&](const std::string& face) {
        InteractionGate gate(s);
        std::optional<std::int64_t> out;
        for (const LaunchJump& jump : gate.airtimes(Launch{"start", 2., true}))
            if (jump.kind == JumpKind::corner_jump_cancel && jump.face == face) out = jump.airtime;
        return out;
    };
    EXPECT_EQ(std::optional<std::int64_t>(2), table_onto("start"));
    // A ledge below the take-off adds its fall to the airtime: the generators' fastest cancel landing on it.
    s = course(real(1.5));
    entries = entries_of(types);
    std::optional<std::int64_t> on_ledge;
    {
        const AnchorScene a(s);
        for (const auto& [c, m] : children(root, types)) {
            if (!(c.profile.jump.at(0) && a.advantageous_targets(root, m, "goal").count(cancel)))
                continue;
            for (const auto& [c2, e] : children(m, types))
                if (landed(e) && e.terminal_support == std::string("ledge"))
                    on_ledge = on_ledge ? std::min(*on_ledge, e.profile.duration) : e.profile.duration;
        }
    }
    ASSERT_TRUE(on_ledge.has_value());
    EXPECT_TRUE(json_eq(json("2"), key(entries.at(cancel), "A")));  // the formula's two-input entry onto start
    EXPECT_EQ(on_ledge, table_onto("ledge"));
    EXPECT_GT(*on_ledge, 2);
    // With no ledge the cancel still ends in the air past the corner, and the table lists its fall onto low, as it
    // lists a grind's. Generation builds it too, ending in the air after its jump tick.
    s = course(kNull);
    ASSERT_EQ(1u, entries_of(types).count(cancel));
    EXPECT_TRUE(table_onto("low").has_value());
    std::vector<MovementChoice> cancels;
    for (const MovementChoice& c : generated(root, types))
        for (const CaseEvent& event : c.profile.case_events)
            if (event.movement_case == MovementCase::corner_jump_cancel) {
                cancels.push_back(c);
                break;
            }
    ASSERT_FALSE(cancels.empty());
    for (const MovementChoice& c : cancels) EXPECT_FALSE(c.profile.grounded.back());
    std::set<EntryKind> kinds;
    for (const auto& [k, e] : entries_of({MovementType::normal})) kinds.insert(k.kind);
    EXPECT_EQ((std::set<EntryKind>{EntryKind::anchor, EntryKind::landing}), kinds);
}

TEST(AnchorPolicyTests, EachSteppingFixturesTakeoffEntriesAreKept) {
    // Each stepping fixture's faster take-off entries from its start face toward its goal, as the entries are today.
    const std::vector<MovementType> types{MovementType::normal, MovementType::ceiling, MovementType::stepping};
    const std::map<std::string, std::string> expected{
        {"blip", R"([{"key": "[\"anchor\", \"goal\"]", "A": 10, "via": null},
                     {"key": "[\"corner_jump_cancel\", \"goal\"]", "A": 2, "via": null},
                     {"key": "[\"slab_boost\", \"goal\"]", "A": 2, "via": null},
                     {"key": "[\"step\", \"goal\"]", "A": 0, "via": "goal"}])"},
        {"blip_up", R"([{"key": "[\"anchor\", \"goal\"]", "A": 15, "via": null},
                        {"key": "[\"landing\", \"goal\"]", "A": 7, "via": "goal", "limit": 15},
                        {"key": "[\"landing\", \"higher\"]", "A": 7, "via": "higher", "limit": 15}])"},
        {"corner_blip", R"([{"key": "[\"anchor\", \"goal\"]", "A": 14, "via": null},
                            {"key": "[\"landing\", \"goal\"]", "A": 5, "via": "goal", "limit": 14},
                            {"key": "[\"landing\", \"higher\"]", "A": 4, "via": "higher", "limit": 13}])"},
        {"corner_blip_up", R"([{"key": "[\"anchor\", \"goal\"]", "A": 14, "via": null},
                               {"key": "[\"landing\", \"goal\"]", "A": 5, "via": "goal", "limit": 14},
                               {"key": "[\"landing\", \"higher\"]", "A": 5, "via": "higher", "limit": 14}])"},
        {"corner_jump_cancel", R"([{"key": "[\"anchor\", \"goal\"]", "A": 12, "via": null},
                                   {"key": "[\"corner_jump_cancel\", \"obstacle\"]", "A": 2, "via": null},
                                   {"key": "[\"landing\", \"goal\"]", "A": 1, "via": "goal", "limit": 12},
                                   {"key": "[\"slab_boost\", \"obstacle\"]", "A": 2, "via": null},
                                   {"key": "[\"step\", \"obstacle\"]", "A": 0, "via": "obstacle"}])"},
        {"grind", R"([{"key": "[\"anchor\", \"goal\"]", "A": 12, "via": null},
                      {"key": "[\"ceiling\", \"ceiling under\"]", "A": 3, "via": null},
                      {"key": "[\"grind\", \"ceiling under\"]", "A": 2, "via": null},
                      {"key": "[\"landing\", \"goal\"]", "A": 1, "via": "goal", "limit": 12}])"},
        {"normal_step", R"([{"key": "[\"anchor\", \"goal\"]", "A": 10, "via": null},
                            {"key": "[\"corner_jump_cancel\", \"goal\"]", "A": 2, "via": null},
                            {"key": "[\"slab_boost\", \"goal\"]", "A": 2, "via": null},
                            {"key": "[\"step\", \"goal\"]", "A": 0, "via": "goal"}])"},
        {"slab_boost", R"([{"key": "[\"anchor\", \"goal\"]", "A": 10, "via": null},
                           {"key": "[\"corner_jump_cancel\", \"goal\"]", "A": 2, "via": null},
                           {"key": "[\"slab_boost\", \"goal\"]", "A": 2, "via": null},
                           {"key": "[\"step\", \"goal\"]", "A": 0, "via": "goal"}])"}};
    for (const auto& [name, entries] : expected) {
        SCOPED_TRACE(name);
        const Scene scene = prepare_scene(key(test::stepping_fixture(name), "request"));
        InteractionGate gate(scene);
        const std::string start = gate.geometry().block_top(scene.start_block).name;
        const std::string goal = gate.geometry().block_top(scene.goal_block).name;
        const double top = empty_program(scene.initial, kVerticalThreshold).profile.position.back();
        Array found;
        for (const TakeoffEntry& e : faster_takeoff_entries(gate, Launch{start, top, true}, goal, types))
            found.push_back(codec::encode(e));
        EXPECT_TRUE(json_eq(json(entries), array(found))) << dumps(array(found), false, true);
    }
}

TEST(AnchorPolicyTests, HardStructureExcludesSetupHopRunoffAndZeroJumpFinish) {
    const Scene s = scene();
    Program p = history(s, {"mid"});
    EXPECT_TRUE(valid(transfer(s, p, 0, "start", "mid", true)));
    p.profile.jump = {false};
    EXPECT_TRUE(valid(transfer(s, p, 0, "start", "mid")));
    EXPECT_FALSE(valid(transfer(s, p, 0, "start", "mid", true)));
    p = history(s, {"start", "mid"});
    p.profile.jump = {true, false};
    EXPECT_FALSE(valid(transfer(s, p, 0, "start", "mid", true)));
}

TEST(AnchorPolicyTests, HardTransferKeepsArbitrarySourceSetupJumpsAndCountsThem) {
    const Scene s = scene();
    const AnchorScene a(s);
    for (int hops : {1, 2, 4}) {
        std::vector<std::string> names(hops, "start");
        names.push_back("mid");
        const Program p = history(s, names);
        const Value result = transfer(s, p, 0, "start", "mid", true);
        EXPECT_TRUE(valid(result)) << dumps(result, true, false);
        Array prep;
        for (int i = 0; i < hops; ++i) prep.push_back(integer_value(i));
        EXPECT_TRUE(json_eq(array(prep), key(result, "preparationJumps")));
        EXPECT_TRUE(json_eq(array({integer_value(hops)}), key(result, "transferJumps")));
        EXPECT_TRUE(json_eq(integer_value(hops + 1), key(local_counts(p), "J")));
        EXPECT_TRUE(valid(transfer(s, history(s, std::vector<std::string>(hops, "start")), 0, "start", "mid")));
        EXPECT_FALSE(within_caps(search_caps(fields(object({{"maxJumps", integer_value(hops)}}))), p));
    }
}

TEST(AnchorPolicyTests, SetupDoesNotAdmitAnIntermediateBlockOrTwoTransferImpulses) {
    const Scene s = scene();
    EXPECT_FALSE(valid(transfer(s, history(s, {"start", "optional", "mid"}), 0, "start", "mid", true)));
    Program p = history(s, {"start", "start", "mid"});
    p.profile.contact_events.erase(p.profile.contact_events.begin() + 1);
    const Value result = transfer(s, p, 0, "start", "mid", true);
    EXPECT_FALSE(valid(result));
    EXPECT_TRUE(json_eq(json(R"("multiple_transfer_impulses")"), key(result, "reason")));
    EXPECT_FALSE(valid(transfer(s, history(s, {"mid", "start"}), 0, "start", "mid")));
    EXPECT_FALSE(valid(transfer(s, history(s, {"mid", "mid"}), 0, "start", "mid", true)));
}

TEST(AnchorPolicyTests, TransferUsesCurrentAnchorBoundary) {
    const Scene s = scene();
    const Program p = history(s, {"mid", "mid", "goal"});
    const Value result = transfer(s, p, 1, "mid", "goal", true);
    EXPECT_TRUE(valid(result));
    EXPECT_TRUE(json_eq(json("[1]"), key(result, "preparationJumps")));
    EXPECT_TRUE(json_eq(json("[2]"), key(result, "transferJumps")));
}

TEST(AnchorPolicyTests, SourceContactAtTargetArrivalIsPartOfTheSameTransfer) {
    const Scene s = scene();
    Program p = history(s, {"start", "mid"});
    // A named landing case can report its lower source and higher target
    // in one input; that is not a completed setup hop before this flight.
    p.profile.contact_events[0].offset = 1;
    p.profile.jump = {true, false};
    const Value result = transfer(s, p, 0, "start", "mid", true);
    EXPECT_TRUE(valid(result)) << dumps(result, true, false);
    EXPECT_TRUE(json_eq(json("[0]"), key(result, "transferJumps")));
}

TEST(AnchorPolicyTests, Real11Initial0SetupAndTransferAreDistinct) {
    const Value fixture = read_json(std::string(PKC_TEST_FIXTURES) + "/anchor-feasibility/real11-anchors.json");
    const Scene s = prepare_scene(key(fixture, "request"));
    const Value saved = current_events(read_json(std::string(PKC_TEST_FIXTURES) + "/virtual-finish/initial0-cold.json.gz"));
    const Program program =
        program_from_value(with_event_faces(key(key(key(saved, "result"), "best"), "movementProgram"), to_value(s)));
    const Program setup = truncate_program(program, 12);
    EXPECT_TRUE(valid(transfer(s, setup, 0, "b1", "b2")));
    const Program landing = truncate_program(program, 21);
    const Value result = transfer(s, landing, 0, "b1", "b2", true);
    EXPECT_TRUE(valid(result));
    EXPECT_TRUE(json_eq(json("[0]"), key(result, "preparationJumps")));
    EXPECT_TRUE(json_eq(json("[12]"), key(result, "transferJumps")));
    EXPECT_TRUE(json_eq(json("2"), key(local_counts(landing), "J")));
}

TEST(AnchorPolicyTests, DeclaredCapsAreNotWidenedDuringRecovery) {
    const Scene s = scene();
    Program p = history(s, std::vector<std::string>(11, "start"));
    p.profile.jump.assign(11, false);
    EXPECT_TRUE(within_caps({}, p));
    EXPECT_TRUE(within_caps(search_caps(fields(json(R"({"maxRunTicksPerJump": 11, "maxTotalRunTicks": 11})"))), p));
    EXPECT_FALSE(within_caps(search_caps(fields(json(R"({"maxRunTicksPerJump": 10})"))), p));
    p.notes.restored_run = RestoredRun{0, "r"};
    EXPECT_FALSE(within_caps(search_caps(fields(json(R"({"maxTotalRunTicks": 10})"))), p));
}

TEST(AnchorPolicyTests, ALegWithin225DegreesOfAnAxisIsThatAxisAndOtherwiseItsDiagonal) {
    auto at = [](double degrees) {
        const double r = degrees * (M_PI / 180.0);
        return leg_class(std::cos(r), std::sin(r));
    };
    using Moves = std::set<Move>;
    using Heading = std::array<double, 2>;
    LegClass c = at(0);
    EXPECT_EQ((Heading{1., 0.}), c.heading);
    EXPECT_EQ((Moves{{Axis::x, 1}, {Axis::z, 1}, {Axis::z, -1}}), c.allowed);
    c = at(22);
    EXPECT_EQ((Heading{1., 0.}), c.heading);
    EXPECT_EQ((Moves{{Axis::x, 1}, {Axis::z, 1}, {Axis::z, -1}}), c.allowed);
    c = at(23);
    EXPECT_EQ((Heading{std::sqrt(.5), std::sqrt(.5)}), c.heading);
    EXPECT_EQ((Moves{{Axis::x, 1}, {Axis::z, 1}}), c.allowed);
    c = at(100);
    EXPECT_EQ((Heading{0., 1.}), c.heading);
    EXPECT_EQ((Moves{{Axis::z, 1}, {Axis::x, 1}, {Axis::x, -1}}), c.allowed);
    c = at(-135);
    EXPECT_EQ((Heading{-std::sqrt(.5), -std::sqrt(.5)}), c.heading);
    EXPECT_EQ((Moves{{Axis::x, -1}, {Axis::z, -1}}), c.allowed);
}

TEST(AnchorPolicyTests, RepairExhaustionBacktracksWithoutOracleOrAncestorRejection) {
    const Value result = json(R"({"status": "unknown", "best": null, "repairState": {"completed": [
        {"branch": "native-invalid", "status": "feasible", "validationStatus": "rejected"}]}})");
    EXPECT_TRUE(json_eq(json(R"("exhausted")"),
                        codec::encode(outcome(test::solve_result(result), "model", policy_spec(kNull, false)).status)));
}

}  // namespace
}  // namespace pkc
