#include "pkc/search/anchors/policy.hpp"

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
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/search/anchors/adapter.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/feasibility.hpp"
#include "pkc/search/node.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/observability/turns.hpp"
#include "pkc/search/dfs_state.hpp"
#include "pkc/spatial/event_routes.hpp"
#include "envelopes_internal.hpp"
#include "search/anchors/policy_internal.hpp"
#include "search/comparison_records.hpp"
#include "search/application_internal.hpp"
#include "search/node_internal.hpp"
#include "schema.hpp"
#include "search/anchors/guide_records.hpp"
#include "search/dfs_state_records.hpp"
#include "search/exclusion_records.hpp"
#include "support/repair.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

const std::string kStandalone = std::string(PKC_TEST_FIXTURES) + "/../..";

using test::with_field;

Box box_of(const Value& row) {
    Box out;
    for (std::size_t a = 0; a < 6; ++a) out[a] = num(items(row).at(a));
    return out;
}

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

// The collision solid of the scene's block `name`.
Box solid(const Scene& s, const std::string& name) {
    return s.collision_scene.value().solids.at(support_named(s, name).solid_index.value());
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
    p.threshold = flt(0.);
    p.terminal = ProgramTerminal::open;
    const std::size_t n = names.size();
    Profile& f = p.profile;
    f.duration = static_cast<std::int64_t>(n);
    f.position.assign(n + 1, flt(1.));
    f.velocity.assign(n + 1, flt(0.));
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
        e.boxes = std::vector<Box>{solid(s, names[i])};
        f.contact_events.push_back(e);
    }
    p.terminal_support.value = n ? names.back() : s.start_block;
    return p;
}

CaseEvent case_event(std::int64_t input, MovementType type, MovementCase movement_case, std::vector<Box> boxes = {}) {
    CaseEvent e;
    e.input = input;
    e.type = type;
    e.movement_case = movement_case;
    e.boxes = std::move(boxes);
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

// ---- EncounterGroupTests

std::map<std::pair<std::int64_t, std::int64_t>, Value> groups(const Value& request, const std::vector<std::string>& anchors) {
    const Scene s = prepare_scene(request);
    std::vector<std::string> names{s.start_block};
    names.insert(names.end(), anchors.begin(), anchors.end());
    names.push_back(s.goal_block);
    InteractionGate gate(s);
    std::map<std::pair<std::int64_t, std::int64_t>, Value> out;
    for (const EncounterGroup& g : encounter_groups(s, names, gate, AnchorScene(s)))
        out.emplace(std::make_pair(g.first, g.last), codec::encode(g));
    return out;
}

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
    EXPECT_TRUE(json_eq(json(R"(["b5", "b6", "b7"])"), key(g[{3, 4}], "members")));
    EXPECT_TRUE(json_eq(json(R"(["b5", "b7"])"), key(g[{3, 4}], "landings")));
}

TEST(EncounterGroupTests, Real11ExtendedGroupRunsB4ToB22) {
    auto g = case_groups("extended-anchors.json");
    EXPECT_EQ((Pairs{{0, 0}, {1, 1}, {2, 2}, {3, 6}}), sorted_keys(g));
    EXPECT_TRUE(json_eq(json(R"(["b5", "b7", "b20", "b22"])"), key(g[{3, 6}], "anchors")));
    EXPECT_TRUE(json_eq(json(R"(["b10", "b11", "b12", "b13a", "b13b", "b14", "b15", "b16", "b17", "b18", "b19",
                               "b20", "b22", "b5", "b6", "b7", "b8", "b9a", "b9b"])"),
                      key(g[{3, 6}], "members")));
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
    EXPECT_TRUE(json_eq(json(R"(["a", "f", "w"])"), key(g[{0, 0}], "members")));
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
    p.terminal_support.value.reset();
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

// The landing route domain of block goal, with every movement type.
RouteDomain landing_domain(const Scene& s) {
    return build_route_domain(s, Nullable<GoalSpec>{GoalSpec{GoalKind::landing, "goal", {}, {}}}, std::nullopt, 20000,
                              kMovementTypes);
}

// The anchor adapter's guide plan for `anchors` (with its encounter groups over the domain's scene, as the session
// builds it) and the program objective over it.
struct GuideView {
    GuidePlan guide_plan;
    std::vector<std::string> anchors;
    std::shared_ptr<AnchorScene> scene;
    Value program_objective(const Program& p) const {
        return to_value(scene->program_objective(p, guide_plan, anchors));
    }
};

GuideView guide_view(const RouteDomain& data, const Scene& s, const std::vector<std::string>& anchors) {
    Array names;
    for (const auto& a : anchors) names.push_back(text(a));
    const AnchorPolicy policy = anchor_settings(object({{"anchors", array(names)}}), s);
    GuidePlan plan = build_guides(data, policy);
    const Scene& domain_scene = data.scene;
    InteractionGate tables(domain_scene);
    plan.groups = encounter_groups(domain_scene, plan.anchors, tables, AnchorScene(domain_scene));
    return {std::move(plan), anchors, std::make_shared<AnchorScene>(domain_scene)};
}

// The anchor adapter over the landing domain, and its stage view for a goal request and cursor (a copy of the cursor):
// program_allowed, candidate and feet_allowed_fn over the view's scene, anchors, group end and task block.
struct AdapterView {
    RouteDomain data;
    GuideView guide;
    std::unique_ptr<AnchorAdapter> adapter;
    AdapterView(const Scene& s, const std::vector<std::string>& anchors)
        : data(landing_domain(s)), guide(guide_view(data, s, anchors)) {
        Array names;
        for (const auto& a : anchors) names.push_back(text(a));
        const AnchorPolicy policy = anchor_settings(object({{"anchors", array(names)}}), s);
        adapter = std::make_unique<AnchorAdapter>(data, build_event_graph(data), policy, guide.guide_plan, guide.scene);
    }
    std::string task_block() const { return data.task.value.value().block; }
    bool program_allowed(const EventCursor& cursor, const Program& program) const {
        return pkc::program_allowed(*guide.scene, guide.anchors, cursor.group_end.value(), cursor.anchor_index.value(),
                                    task_block(), program);
    }
    std::function<bool(const std::string&)> feet_allowed(const EventCursor& cursor, const Program& program) const {
        return feet_allowed_fn(*guide.scene, guide.anchors, cursor.group_end.value(), task_block(), program);
    }
};

const Value kPositions = json(R"({"positions": [[0.5, 0.5], [0.5, 0.5]]})");

std::set<std::string> goal_blocks(const std::vector<GoalRequest>& requests) {
    std::set<std::string> out;
    for (const GoalRequest& r : requests) out.insert(r.goal.block);
    return out;
}

TEST(AnchorPolicyTests, GroupEndArrivalRequiresEveryAnchorInsideTheGroup) {
    const Scene s = scene("[5, 0, 0, 6, 2.5, 1]");
    AdapterView view(s, {"mid"});
    const Program root = history(s, {});
    const EventCursor cursor = view.adapter->initial_cursor({root});
    EXPECT_EQ(std::optional<std::int64_t>(0), cursor.anchor_index);
    EXPECT_EQ(std::optional<std::int64_t>(1), cursor.group_end);
    const GoalBatch goals = view.adapter->next_goals(cursor, {root}, false, [] {});
    const std::vector<GoalRequest>& requests = goals.requests;
    EXPECT_EQ((std::set<std::string>{"goal"}), goal_blocks(requests));
    ASSERT_FALSE(requests.empty());  // requests[0]
    const GoalRequest request = requests.at(0);
    const Program skipped = history(s, {"goal"}), visited = history(s, {"mid", "goal"});
    EXPECT_FALSE(view.program_allowed(cursor, skipped));
    EXPECT_TRUE(view.program_allowed(cursor, visited));
    const auto candidate = view.adapter->candidate(skipped, request, cursor, false);
    const FilterVerdict verdict = candidate(Plan{}, test::candidate(kPositions), VerticalCheck{}, SolveScope{});
    EXPECT_EQ(std::optional<AnchorFilterReason>(AnchorFilterReason::missing_prior_anchor),
              verdict.reason.value().value);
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

// The objective of moving from `point` toward `target` in the XZ plane.
Value aim(const Value& point, const Value& target) {
    const Array &p = items(point), &t = items(target);
    return to_value(direction_objective(num(t[0]).value - num(p[0]).value, num(t[2]).value - num(p[2]).value));
}

TEST(AnchorPolicyTests, BackwardGuidesFiniteTerminalAndOnwardObjective) {
    const Scene s = scene();
    const RouteDomain data = landing_domain(s);
    const AnchorPolicy policy = anchor_settings(json(R"({"anchors": ["mid"]})"), s);
    const GuidePlan plan = build_guides(data, policy);
    const Value guides = codec::encode(plan);
    const Array& points = items(key(guides, "points"));
    EXPECT_TRUE(json_eq(json("[0.5, 3, 3]"), points.back()));
    EXPECT_TRUE(json_eq(key(to_value(s.initial), "position"), points.front()));
    EXPECT_TRUE(json_eq(codec::encode(nearest(*plan.covers.find("mid"), plan.points.back())), points.at(1)));
    EXPECT_FALSE(plan.turns.empty());
    const Value objective = to_value(onward_objective(plan, 0, s.objective));
    ASSERT_EQ(3u, points.size());
    const Array &e = items(points.at(1)), &n = items(points.at(2));
    const double expected = std::atan2(-(num(n[0]).value - num(e[0]).value), num(n[2]).value - num(e[2]).value) * (180.0 / M_PI);
    EXPECT_NEAR(expected, num(key(objective, "customYaw")).value, 5e-8);  // equal to 7 decimal places
    EXPECT_NO_THROW(dumps(guides, false, false));  // no NaN or infinity
}

TEST(AnchorPolicyTests, DecisionObjectiveAimsFromTheLastBlockTowardTheNextRequiredAnchor) {
    const Scene s = scene();
    const RouteDomain data = landing_domain(s);
    GuideView adapter = guide_view(data, s, {"mid"});
    Array points = items(codec::encode(adapter.guide_plan.points));
    // The start's guide point is the initial position.
    EXPECT_TRUE(json_eq(aim(points[0], points[1]), adapter.program_objective(history(s, {"start"}))));
    // Landing on the group's last anchor aims as the group end does.
    const Program landed = history(s, {"start", "mid"});
    EXPECT_TRUE(
        json_eq(to_value(onward_objective(adapter.guide_plan, 0, s.objective)), adapter.program_objective(landed)));
    // Ending airborne aims from the block it took off from.
    Program airborne = history(s, {"start", "mid"});
    airborne.terminal_support.value.reset();
    airborne.profile.grounded.back() = false;
    EXPECT_TRUE(json_eq(adapter.program_objective(landed), adapter.program_objective(airborne)));
    // Inside the next anchor's turnaround a program aims past it.
    EXPECT_TRUE(classify(adapter.guide_plan, 0, 6.5, 0.5).is_turnaround);
    EXPECT_TRUE(json_eq(aim(json("[6.5, 2, 0.5]"), points[2]), adapter.program_objective(history(s, {"start", "optional"}))));
    // The finish keeps the scene objective.
    EXPECT_TRUE(json_eq(to_value(s.objective), adapter.program_objective(history(s, {"start", "mid", "goal"}))));
    // A block that is not an anchor aims from its top-face centre.
    adapter = guide_view(data, s, {"optional"});
    points = items(codec::encode(adapter.guide_plan.points));
    EXPECT_FALSE(classify(adapter.guide_plan, 0, 4.5, 0.5).is_turnaround);
    EXPECT_TRUE(json_eq(aim(json("[4.5, 2, 0.5]"), points[1]), adapter.program_objective(history(s, {"start", "mid"}))));
    // Turnaround membership reads the end point's X and Z, never its height.
    GuidePlan g;
    g.id = "g";
    g.points = {{whole(0), whole(0), whole(0)}, {whole(5), whole(0), whole(0)}, {whole(10), whole(0), whole(0)},
                {whole(0), whole(0), whole(10)}};
    GuideTurn t;
    t.id = "t";
    t.index = 2;
    t.spans = {1, 2};
    t.normal = {flt(0.), flt(1.)};
    t.offset = flt(0.);
    t.margin = flt(.3);
    g.turns = {t};
    EXPECT_TRUE(json_eq(aim(json("[3, 5, -1]"), json("[10, 0, 0]")),
                        to_value(decision_objective(g, 1, GuidePoint{whole(3), whole(5), whole(-1)}, s.objective))));
    EXPECT_TRUE(json_eq(aim(json("[3, -5, 1]"), json("[0, 0, 10]")),
                        to_value(decision_objective(g, 1, GuidePoint{whole(3), whole(-5), whole(1)}, s.objective))));
}

TEST(AnchorPolicyTests, NearestPreservesDisconnectedCoverAndStableTies) {
    const std::vector<NumBox> boxes{{whole(0), whole(1), whole(0), whole(1), whole(1), whole(1)},
                                    {whole(3), whole(1), whole(0), whole(4), whole(1), whole(1)}};
    const GuidePoint point{whole(2), whole(1), flt(.5)};
    EXPECT_TRUE(json_eq(json("[1, 1, 0.5]"), codec::encode(nearest(boxes, point))));
    EXPECT_TRUE(json_eq(json("[1, 1, 0.5]"), codec::encode(nearest({boxes.rbegin(), boxes.rend()}, point))));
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
        t.normal = {flt(normal[0]), flt(normal[1])};
        t.offset = flt(0.);
        t.margin = flt(.3);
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
    t.normal = {flt(1.), flt(0.)};
    t.offset = flt(0.);
    t.margin = flt(.3);
    g.turns = {t};
    const Scene s = scene();
    Program p = history(s, {"mid"});
    p.notes.decision_node = Nullable<std::string>{"n"};
    p.notes.decision_point = {flt(-.4), flt(0.)};
    Observations observations;  // enabled by default
    observations.enabled = true;
    for (int i = 0; i < 2; ++i)
        observe(observations, g, p, 0, 0, "m", NodeStatus::feasible, flt(0.), ObservationKind::node, std::nullopt,
                QueryService{});
    EXPECT_EQ(1u, observations.decisions.items.size());
    EXPECT_EQ(1u, observations.decisions.find("n")->queries.size());
    const Value before = to_value(p);
    replay(observations, g, "n", 0, {flt(1.), flt(0.)}, "later");
    const TurnsSummary turns = turns_summary(observations);
    ASSERT_NE(nullptr, turns.find("0"));
    EXPECT_EQ(1, turns.find("0")->replay_flips);
    EXPECT_TRUE(json_eq(before, to_value(p)));
    EXPECT_EQ(ComparisonMode::ordinary, observations.decisions.find("n")->mode);
    Observations disabled;
    observe(disabled, g, p, 0, 0, "m", NodeStatus::feasible, flt(0.), ObservationKind::node, std::nullopt,
            QueryService{});
    EXPECT_TRUE(disabled.decisions.items.empty());
    EXPECT_NO_THROW(dumps(observations_value(observations), false, false));
}

TEST(AnchorPolicyTests, InternalNodeDoesNotRequireFutureLandingOrRegion) {
    const Scene s = scene();
    AdapterView view(s, {"mid"});
    const Program root = history(s, {});
    const EventCursor cursor = view.adapter->initial_cursor({root});
    const GoalBatch goals = view.adapter->next_goals(cursor, {root}, false, [] {});
    const std::vector<GoalRequest>& requests = goals.requests;
    EXPECT_EQ((std::set<std::string>{"mid"}), goal_blocks(requests));
    ASSERT_FALSE(requests.empty());  // requests[0]
    const GoalRequest request = requests.at(0);
    const Program p = history(s, {"start"});
    const auto node = view.adapter->candidate(p, request, cursor, true);
    EXPECT_TRUE(node(Plan{}, test::candidate(kPositions), VerticalCheck{}, SolveScope{}).accepted);
    const auto bound = view.adapter->candidate(p, request, cursor, false);
    EXPECT_FALSE(bound(Plan{}, test::candidate(kPositions), VerticalCheck{}, SolveScope{}).accepted);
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

TEST(AnchorPolicyTests, DynamicRepairProgressDoesNotChangeNodeIdentityButScopeDoes) {
    const Program p = history(scene(), {"mid"});
    Program q = p;
    q.repair_state = test::repair_state(json(R"({"seen": ["cursor"]})"));
    EXPECT_EQ(node_identity(p, DecisionPolicy{}), node_identity(q, DecisionPolicy{}));
    q.solve_scope = ScopeRequest{SolvePurpose::preliminary, std::nullopt, std::nullopt};
    EXPECT_NE(node_identity(p, DecisionPolicy{}), node_identity(q, DecisionPolicy{}));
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
    p.terminal_support.value.reset();
    p.profile.contact_events.clear();
    p.profile.case_events = {
        case_event(0, MovementType::stepping, MovementCase::corner_jump_cancel, {solid(s, "mid")})};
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
    p.profile.position[2] = flt(2.);
    p.profile.case_events = {case_event(1, MovementType::stepping, MovementCase::blip_up, {solid(s, "start")})};
    EXPECT_EQ(std::optional<AnchorFilterReason>(AnchorFilterReason::departed_owner_return), a.audit(p, {"mid"}).reason);
    p.profile.case_events = {case_event(0, MovementType::stepping, MovementCase::blip_up, {solid(s, "start")})};
    EXPECT_FALSE(a.audit(p, {"mid"}).reason.has_value());
    p.profile.case_events = {case_event(1, MovementType::ceiling, MovementCase::ceiling_hit, {solid(s, "start")})};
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
    p.profile.position[2] = flt(2.);
    CaseEvent e = case_event(1, MovementType::stepping, MovementCase::blip, {solid(s, "mid")});
    e.lower_boxes = std::vector<Box>{solid(s, "optional")};
    p.profile.case_events = {e};
    p.terminal_support.value = "mid";
    std::vector<Visit> at_two;
    for (const Visit& v : a.visits(p))
        if (v.first == 2) at_two.push_back(v);
    EXPECT_EQ((std::vector<Visit>{{2, "optional"}, {2, "mid"}, {2, "mid"}}), at_two);
    EXPECT_FALSE(a.audit(p, {"mid"}).reason.has_value());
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

TEST(AnchorPolicyTests, AnchorsStartAndGoalMustBeWholeFaces) {
    const Scene s = flush_scene();
    EXPECT_TRUE(json_eq(json("[]"), key(settings(json("{}"), s), "anchors")));
    expect_invalid([&] { settings(json(R"({"anchors": ["A"]})"), s); },
                   "^A shares its top face with B; declare them as one block$");
    for (const auto& entry : std::vector<std::pair<std::string, std::string>>{{"start", "[1, 0, 0, 1.5, 1, 1]"},
                                                                              {"goal", "[7, 0, 0, 8, 1, 1]"}}) {
        const std::string &name = entry.first, &box = entry.second;
        SCOPED_TRACE(name);
        expect_invalid([&] { settings(json("{}"), flush_scene(block_json("pad", box))); },
                       "^" + name + " shares its top face with .*pad");
    }
}

TEST(AnchorPolicyTests, TopsLessThanTheFreeWidthApartAreOneFace) {
    // Gaps are 0.6 or 0.625 in practice; 0.612 absorbs rounding between them (user, 2026-11-23).
    for (const auto& [gap, shared] : std::vector<std::pair<double, bool>>{{.6, true}, {.605, true}, {.625, false}}) {
        const Value pad = object({{"id", text("pad")},
                                  {"boxes", array({array({real(7 + gap), integer_value(0), integer_value(0),
                                                          real(8 + gap), integer_value(1), integer_value(1)})})}});
        const Scene s = flush_scene(", " + dumps(pad, false, false));
        SCOPED_TRACE(gap);
        if (shared)
            expect_invalid([&] { settings(json("{}"), s); }, "^goal shares its top face with pad");
        else
            EXPECT_TRUE(json_eq(json("[]"), key(settings(json("{}"), s), "anchors")));
    }
}

TEST(AnchorPolicyTests, FaceNamerNamesOneBlockByItsFaceAndCutPiecesByTheirOwner) {
    // wall stands through C's top and cuts it in two; E is flush with C's right piece only.
    const Scene s = flush_scene(block_json("C", "[10, 0, 0, 13, 1, 1]") + block_json("W", "[11, 0, 0, 12, 3, 1]") +
                                block_json("E", "[13, 0, 0, 14, 1, 1]"));
    const AnchorScene a(s);
    using Name = std::optional<std::string>;
    EXPECT_EQ((std::vector<Name>{"A+B", "A+B", "A+B"}),
              (std::vector<Name>{a.face({solid(s, "A")}), a.face({solid(s, "B")}), a.face({solid(s, "A"), solid(s, "B")})}));
    EXPECT_EQ((std::vector<Name>{"C", "C+E", "C+E"}),
              (std::vector<Name>{a.face({solid(s, "C")}), a.face({solid(s, "E")}), a.face({solid(s, "C"), solid(s, "E")})}));
    EXPECT_EQ((std::vector<Name>{"start", std::nullopt}),
              (std::vector<Name>{a.face({solid(s, "start")}), a.face({box_of(json("[50, 0, 0, 51, 1, 1]"))})}));
    std::vector<std::string> faces;
    for (const char* b : {"A", "B", "start", "A+B"}) faces.push_back(a.support_face(b));
    EXPECT_EQ((std::vector<std::string>{"A+B", "A+B", "start", "A+B"}), faces);
}

TEST(AnchorPolicyTests, AMergedPairGivesOneAdvantageousEntryAndOneTargetKey) {
    // P+Q is a raised merged pair beside start (a step-up or slab boost), C+D a lower one (a run-off).
    const Scene s = flush_scene(block_json("P", "[0, 0, 1, 1, 1.5, 2]") + block_json("Q", "[0, 0, 2, 1, 1.5, 3]") +
                                block_json("C", "[0, 0, -2, 1, 0.5, -1]") + block_json("D", "[0, 0, -3, 1, 0.5, -2]"));
    InteractionGate gate(s);
    const AnchorScene a(s);
    Array keys;
    for (const AdvantageousEntry& e :
         advantageous_candidates(gate, a, std::string("start"), flt(1.), "goal",
                                  {MovementType::normal, MovementType::stepping}, flt(0.))) {
        const Value k = json(e.key);
        const std::string target = as_text(items(k).at(1));
        if (target != "A+B" && target != "goal") keys.push_back(k);
    }
    EXPECT_TRUE(json_eq(json(R"([["corner_jump_cancel", "P+Q"], ["landing", "C+D"], ["slab_boost", "P+Q"], ["step", "P+Q"]])"),
                      array(keys)));
    const Program base = history(s, {"start"});
    Program child = history(s, {"start", "start"});
    child.profile.contact_events.pop_back();
    child.profile.grounded.back() = false;
    child.terminal_support.value.reset();
    child.profile.case_events = {case_event(1, MovementType::stepping, MovementCase::slab_boost, {solid(s, "Q")})};
    using Target = std::pair<std::string, std::optional<std::string>>;
    EXPECT_EQ((std::set<Target>{{"slab_boost", "P+Q"}}), a.advantageous_targets(base, child, "goal"));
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
            c.terminal_support.value.reset();
        }
        c.profile.contact_events.insert(c.profile.contact_events.end(), contacts.begin(), contacts.end());
        c.profile.case_events.insert(c.profile.case_events.end(), cases.begin(), cases.end());
        return c;
    };
    using Target = std::pair<std::string, std::optional<std::string>>;
    using Targets = std::set<Target>;
    auto targets = [&](const Program& c) { return a.advantageous_targets(base, c, "mid"); };
    EXPECT_EQ((Targets{{"anchor", "mid"}}), targets(child("mid")));
    EXPECT_EQ((Targets{{"anchor", "mid"}}), targets(child("mid", false)));
    EXPECT_EQ(Targets{}, targets(child("optional")));
    EXPECT_EQ(Targets{}, targets(child("start")));
    auto ceiling = [&](std::vector<std::string> names, std::int64_t offset = 1) {
        ContactEvent e;
        e.offset = offset;
        e.axis = Axis::y;
        e.direction = 1;
        e.role = ContactRole::ceiling;
        std::vector<Box> boxes;
        for (const auto& n : names) boxes.push_back(solid(s, n));
        e.boxes = boxes;
        return std::vector<ContactEvent>{e};
    };
    EXPECT_EQ((Targets{{"ceiling", "optional"}}), targets(child(std::nullopt, true, ceiling({"optional"}))));
    EXPECT_EQ((Targets{{"ceiling", "goal+optional"}}), targets(child(std::nullopt, true, ceiling({"optional", "goal"}))));
    EXPECT_EQ(Targets{}, targets(child(std::nullopt, false, ceiling({"optional"}))));
    EXPECT_EQ(Targets{}, targets(child(std::nullopt, true, ceiling({"optional"}, 0))));
    for (const MovementCase c :
         {MovementCase::grind, MovementCase::slab_boost, MovementCase::corner_jump_cancel})
        EXPECT_EQ((Targets{{std::string(codec::enum_name(c)), "optional"}}),
                  targets(child(std::nullopt, true, {},
                                {case_event(1, c == MovementCase::grind ? MovementType::ceiling
                                                                        : MovementType::stepping,
                                            c, {solid(s, "optional")})})));
    for (const MovementCase c : {MovementCase::normal_step, MovementCase::blip, MovementCase::blip_up,
                                 MovementCase::corner_blip, MovementCase::corner_blip_up})
        EXPECT_EQ(Targets{}, targets(child(std::nullopt, true, {},
                                           {case_event(1, MovementType::stepping, c, {solid(s, "optional")})})));
}

TEST(AnchorPolicyTests, AdvantageousCandidatesMatchTheGeneratorsAirtimes) {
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
        object(with(fields(to_value(empty_program(s.initial, 0.))), "terminalSupport", text("start"))));
    using Child = std::pair<MovementChoice, Program>;
    // The open generators' choices of `kinds` from `p` over the current scene `s` (no gate).
    auto generated = [&](const Program& p, const std::vector<MovementType>& kinds) {
        GenerationContext c;
        c.program = std::make_shared<const Program>(p);
        c.state = boundary_state(p);
        c.max_inputs = 40;
        c.threshold = flt(0.);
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
    auto landed = [](const Program& child) { return child.profile.grounded.back() && child.terminal_support.value.has_value(); };
    using Target = std::pair<std::string, std::optional<std::string>>;
    // Airtime from base of the generators' fastest jump with this key (ceilings/grinds through their landing).
    auto built = [&](const Program& base, const Target& target) {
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
            if (c.profile.jump.at(0) == jump && landed(child) && child.terminal_support.value == owner)
                best = best ? std::min(*best, child.profile.duration) : child.profile.duration;
        if (!best) throw std::invalid_argument("no values");
        return *best;
    };
    auto entries_of = [&](const std::vector<MovementType>& kinds) {
        InteractionGate gate(s);
        std::map<std::string, Value> out;
        for (const AdvantageousEntry& e :
             advantageous_candidates(gate, AnchorScene(s), std::string("start"), flt(2.), "goal", kinds, flt(0.)))
            out[e.key] = codec::encode(e);  // the last entry of a key wins
        return out;
    };
    std::map<std::string, Value> entries = entries_of(types);
    for (const auto& [k, e] : entries) {
        SCOPED_TRACE(k);
        const Array parsed = items(json(k));
        const std::string kind = as_text(parsed.at(0)), target = as_text(parsed.at(1));
        // A run-off's walk-off input and a step-up's step input are run ticks, not airtime.
        if (kind == "landing") {
            // A run-off competes with the jump-now landing on the same block, whatever follows either.
            EXPECT_TRUE(json_eq(array({integer_value(fastest(target, false) - 1), integer_value(fastest(target, true)), text(target)}),
                              array({key(e, "A"), key(e, "limit"), key(e, "via")})));
        } else if (kind == "step") {
            EXPECT_TRUE(json_eq(array({integer_value(fastest(target, false) - 1), boolean(false), text(target)}),
                              array({key(e, "A"), boolean(get(fields(e), "limit") != nullptr), key(e, "via")})));
        } else {
            EXPECT_TRUE(is_null(key(e, "via")));
            EXPECT_TRUE(json_eq(integer_value(kind == "slab_boost" ? 2 : built(root, {kind, target})), key(e, "A")));
        }
    }
    std::set<std::string> keys;
    for (const auto& [k, e] : entries) keys.insert(k);
    EXPECT_EQ((std::set<std::string>{R"(["anchor", "goal"])", R"(["ceiling", "lid"])", R"(["grind", "lid"])",
                                     R"(["slab_boost", "slab"])", R"(["corner_jump_cancel", "slab"])", R"(["landing", "low"])",
                                     R"(["step", "slab"])"}),
              keys);
    const std::string cancel = R"(["corner_jump_cancel", "slab"])";
    EXPECT_TRUE(json_eq(json("2"), key(entries.at(cancel), "A")));
    // A ledge below the take-off adds its fall to the airtime: the generators' fastest cancel landing on it.
    s = course(real(1.5));
    entries = entries_of(types);
    std::optional<std::int64_t> on_ledge;
    {
        const AnchorScene a(s);
        for (const auto& [c, m] : children(root, types)) {
            if (!(c.profile.jump.at(0) && a.advantageous_targets(root, m, "goal").count(Target{"corner_jump_cancel", "slab"})))
                continue;
            for (const auto& [c2, e] : children(m, types))
                if (landed(e) && e.terminal_support.value == std::string("ledge"))
                    on_ledge = on_ledge ? std::min(*on_ledge, e.profile.duration) : e.profile.duration;
        }
    }
    ASSERT_TRUE(on_ledge.has_value());
    EXPECT_TRUE(json_eq(integer_value(*on_ledge), key(entries.at(cancel), "A")));
    EXPECT_GT(*on_ledge, 2);
    // With no ledge there is no corner jump cancel.
    s = course(kNull);
    EXPECT_EQ(0u, entries_of(types).count(cancel));
    std::vector<MovementChoice> cancels;
    for (const MovementChoice& c : generated(root, types))
        for (const CaseEvent& event : c.profile.case_events)
            if (event.movement_case == MovementCase::corner_jump_cancel) {
                cancels.push_back(c);
                break;
            }
    EXPECT_TRUE(cancels.empty());
    std::set<std::string> kinds;
    for (const auto& [k, e] : entries_of({MovementType::normal})) kinds.insert(as_text(items(json(k)).at(0)));
    EXPECT_EQ((std::set<std::string>{"anchor", "landing"}), kinds);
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

TEST(AnchorPolicyTests, TransferUsesCurrentAnchorBoundaryAndPhysicalOwnerAliases) {
    const Scene s = scene();
    const Program p = history(s, {"mid", "mid", "goal"});
    const Value result = transfer(s, p, 1, "mid", "goal", true);
    EXPECT_TRUE(valid(result));
    EXPECT_TRUE(json_eq(json("[1]"), key(result, "preparationJumps")));
    EXPECT_TRUE(json_eq(json("[2]"), key(result, "transferJumps")));
    Scene aliased = s;
    for (Support& b : aliased.blocks)
        if (b.id == "optional") {
            b.source_block = "start";
            break;
        }
    EXPECT_TRUE(valid(transfer(aliased, history(aliased, {"optional", "mid"}), 0, "start", "mid", true)));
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
    const Program program = program_from_value(key(key(key(saved, "result"), "best"), "movementProgram"));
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

TEST(AnchorPolicyTests, AJumpBackOntoItsFaceFitsWhenTheRoomAheadExceedsMostOfItsNaturalJump) {
    const double deg = M_PI / 180.0;
    std::vector<Num> sprint_m{flt(.3274)}, sprint_f{flt(.546)};
    for (int i = 0; i < 11; ++i) {
        sprint_m.push_back(flt(.026));
        sprint_f.push_back(flt(.91));
    }
    struct Schedule {
        std::vector<Num> magnitudes, frictions;
    };
    const Schedule sprint{sprint_m, sprint_f};
    auto fit = [](const Value& point, const Value& velocity, std::array<double, 2> leg, const Value& regions,
                  const Schedule& schedule) {
        return codec::encode(same_face_fit(nums(point), nums(velocity), leg,
                                           codec::from_value<std::vector<Region>>(regions, "regions"),
                                           schedule.magnitudes, schedule.frictions));
    };
    auto radius = [](double speed, const Schedule& schedule) {
        return travel_radii(speed, schedule.magnitudes, schedule.frictions, 0.).back();
    };
    // Faces are player-centre regions [x0, z0, x1, z1]: a 5x1 top widened by the half-width.
    const Value long_face = json("[-0.3, -0.3, 5.3, 1.3]");
    const double long_x1 = 5.3;
    // An 11 degree leg is along +X: the room runs to the face's +X edge from the player's position.
    std::array<double, 2> leg{std::cos(11 * deg), std::sin(11 * deg)};
    const Value back = fit(json("[0.3, 0.5]"), json("[0, 0]"), leg, array({long_face}), sprint);
    EXPECT_TRUE(json_eq(array({real(long_x1 - .3), real(radius(0, sprint))}), array({key(back, "room"), key(back, "jump")})));
    EXPECT_TRUE(is_truthy(key(back, "fits")));
    // The same face from near its forward edge: the natural jump overshoots it.
    EXPECT_TRUE(json_eq(real(long_x1 - 4.), key(fit(json("[4.0, 0.5]"), json("[0, 0]"), leg, array({long_face}), sprint), "room")));
    EXPECT_FALSE(is_truthy(key(fit(json("[4.0, 0.5]"), json("[0, 0]"), leg, array({long_face}), sprint), "fits")));
    // A merged face of two rectangles: the room reaches the farther one.
    const Value merged = json("[[-0.3, -0.3, 1.3, 1.3], [1.3, 0.2, 4.3, 0.8]]");
    EXPECT_TRUE(json_eq(real(4.3 - .5), key(fit(json("[0.5, 0.5]"), json("[0, 0]"), {1, 0}, merged, sprint), "room")));
    // A 40 degree leg is diagonal: the room is the projection onto the quadrant's diagonal.
    leg = {std::cos(40 * deg), std::sin(40 * deg)};
    const Value cube = json("[-0.3, -0.3, 1.3, 1.3]");
    const double cube_x1 = 1.3;
    const Value diagonal = fit(json("[0.5, 0.5]"), array({real(.25 * leg[0]), real(.25 * leg[1])}), leg, array({cube}), sprint);
    EXPECT_TRUE(json_eq(real(2 * (cube_x1 - .5) * std::sqrt(.5)), key(diagonal, "room")));
    EXPECT_TRUE(json_eq(real(radius(.25 * std::pow(leg[0], 2) + .25 * std::pow(leg[1], 2), sprint)), key(diagonal, "jump")));
    EXPECT_FALSE(is_truthy(key(diagonal, "fits")));
    // Fitting is strict: room equal to the factor times the jump is held.
    const Schedule exact{nums(json("[0.5, 0.25]")), nums(json("[0.5, 0.5]"))};
    const double edge = cube_x1 - kSameFaceFitFactor * radius(0, exact);
    const Value at_edge = array({real(edge), real(.5)});
    EXPECT_TRUE(json_eq(real(kSameFaceFitFactor * radius(0, exact)), key(fit(at_edge, json("[0, 0]"), {1, 0}, array({cube}), exact), "room")));
    EXPECT_FALSE(is_truthy(key(fit(at_edge, json("[0, 0]"), {1, 0}, array({cube}), exact), "fits")));
    EXPECT_TRUE(is_truthy(key(fit(array({real(edge - .01), real(.5)}), json("[0, 0]"), {1, 0}, array({cube}), exact), "fits")));
    // A two-tick jump (a grind's jump tick and one air tick) fits a 2-block face.
    const Schedule two{nums(json("[0.3274, 0.026]")), nums(json("[0.546, 0.91]"))};
    const Value grind = fit(json("[0.5, 0.5]"), json("[0.28, 0]"), {1, 0}, json("[[-0.3, -0.3, 2.3, 1.3]]"), two);
    EXPECT_TRUE(json_eq(real(radius(.28, two)), key(grind, "jump")));
    EXPECT_TRUE(is_truthy(key(grind, "fits")));
}

TEST(AnchorPolicyTests, RepairExhaustionBacktracksWithoutOracleOrAncestorRejection) {
    const Value result = json(R"({"status": "unknown", "best": null, "repairState": {"completed": [
        {"branch": "native-invalid", "status": "feasible", "validationStatus": "rejected"}]}})");
    EXPECT_TRUE(json_eq(json(R"("exhausted")"),
                        codec::encode(outcome(test::solve_result(result), "model", policy_spec(kNull, false)).status)));
}

}  // namespace
}  // namespace pkc
