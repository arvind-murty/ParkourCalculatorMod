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
#include "pkc/search/goals.hpp"
#include "pkc/search/anchors/adapter.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/feasibility.hpp"
#include "pkc/search/node.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/observability/turns.hpp"
#include "pkc/search/dfs_state.hpp"
#include "pkc/spatial/event_routes.hpp"
#include "envelopes_internal.hpp"
#include "search/anchors/policy_internal.hpp"
#include "search/application_internal.hpp"
#include "search/node_internal.hpp"
#include "schema.hpp"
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

Value scene(const std::string& goal = "[0, 0, 2, 1, 3, 3]", const std::string& extra = "") {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "maxWallHits": 0,
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": 0},
        "geometryBounds": [-5, -5, -5, 12, 10, 10], "startBlock": "start", "goalBlock": "goal", "blocks": [
            {"id": "start", "boxes": [[0, 0, 0, 1, 1, 1]]}, {"id": "mid", "boxes": [[4, 0, 0, 5, 2, 1]]},
            {"id": "optional", "boxes": [[6, 0, 0, 7, 2, 1]]}, {"id": "goal", "boxes": [)" + goal + "]}" + extra + R"(],
        "objective": {"axis": "Z", "sense": "MAX"}, "movementSearch": {"types": ["normal"], "maxInputs": 60}})"));
}

// `extra` is the JSON of further blocks, each with a leading comma.
Value flush_scene(const std::string& extra = "") {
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
Value solid_value(const Value& s, const std::string& name) {
    for (const Value& b : items(key(s, "blocks")))
        if (as_text(key(b, "id")) == name)
            return items(key(key(s, "collisionScene"), "solids")).at(std::get<std::int64_t>(key(b, "solidIndex").data));
    throw std::out_of_range(name);
}
Box solid(const Value& s, const std::string& name) { return box_of(solid_value(s, name)); }

// The name of the top face holding block `name` in scene `s`.
std::string top_face(const Value& s, const std::string& name) {
    const SceneGeometry geometry = scene_geometry(s);
    for (const Value& b : items(key(s, "blocks")))
        if (as_text(key(b, "id")) == name) return geometry.faces_of(as_int(key(b, "solidIndex")), 1, 1).at(0)->name;
    throw std::invalid_argument("no block " + name);
}

// A program from the scene's initial state (threshold 0) with one grounded jump tick per named block, each with a
// landing contact on that block.
Program history(const Value& s, const std::vector<std::string>& names) {
    const Object& initial = fields(key(s, "initial"));
    Program p;
    p.initial.position = num(items(at(initial, "position")).at(1));
    p.initial.velocity = num(items(at(initial, "velocity")).at(1));
    const Value* ground = get(initial, "onGround");
    p.initial.on_ground = ground ? std::get<bool>(ground->data) : true;
    const Value* hit = get(initial, "previousHorizontalCollision");
    p.initial.previous_horizontal_collision = hit ? std::get<bool>(hit->data) : false;
    p.threshold = flt(0.);
    p.terminal = "open";
    const std::size_t n = names.size();
    Profile& f = p.profile;
    f.duration = static_cast<std::int64_t>(n);
    f.position.assign(n + 1, flt(1.));
    f.velocity.assign(n + 1, flt(0.));
    f.grounded.assign(n + 1, true);
    f.jump.assign(n, true);
    f.sneak.assign(n, false);
    f.ladder_ticks.assign(n + 1, false);
    f.composition = "movement_program";
    f.landing_phase = "post";
    for (std::size_t i = 0; i < n; ++i) {
        ContactEvent e;
        e.offset = static_cast<std::int64_t>(i);
        e.axis = "Y";
        e.direction = -1;
        e.boxes = std::vector<Box>{solid(s, names[i])};
        e.face = top_face(s, names[i]);
        f.contact_events.push_back(e);
    }
    p.terminal_support.value = top_face(s, n ? names.back() : as_text(key(s, "startBlock")));
    return p;
}

CaseEvent case_event(std::int64_t input, const std::string& type, const std::string& movement_case,
                     std::vector<Box> boxes = {}, std::optional<std::string> face = std::nullopt) {
    CaseEvent e;
    e.input = input;
    e.type = type;
    e.movement_case = movement_case;
    e.boxes = std::move(boxes);
    e.face = std::move(face);
    return e;
}

// comparison_label's T, J, R, A and start.
Value local_counts(const Program& p, std::int64_t start = 0) {
    const Value c = comparison_label(p, start, std::nullopt, "", "ordinary", {}, {});
    Object out;
    for (const char* name : {"T", "J", "R", "A", "start"}) out.emplace_back(name, key(c, name));
    return object(out);
}

// priority_key of comparison_label.
Value priority(const Program& p, std::int64_t start, bool turnaround, const std::string& identity = "") {
    return priority_key(comparison_label(p, start, std::nullopt, identity, turnaround ? "turnaround" : "ordinary", {}, {}));
}

Value head(const Value& list, std::size_t n) {
    const Array& all = items(list);
    return array(Array(all.begin(), all.begin() + static_cast<std::ptrdiff_t>(n)));
}

Value transfer(const Value& s, const Program& p, std::int64_t start, const std::string& source, const std::string& target,
               bool complete = false, bool until_arrival = false) {
    return AnchorScene(s).transfer_structure(p, start, source, target, complete, until_arrival);
}

bool valid(const Value& structure) { return is_truthy(key(structure, "valid")); }

Value settings(const Value& value, const Value& s) { return anchor_settings(value, s); }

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
    const Value s = prepare_scene(request);
    InteractionGate gate(s);
    std::vector<std::string> names{gate.geometry().start_face(s).name};
    for (const auto& a : anchors) names.push_back(gate.geometry().block_top(a).name);
    names.push_back(gate.geometry().goal_face(s).name);
    std::map<std::pair<std::int64_t, std::int64_t>, Value> out;
    const Value all = encounter_groups(names, gate);
    for (const Value& g : items(all))
        out.emplace(std::make_pair(std::get<std::int64_t>(key(g, "first").data), std::get<std::int64_t>(key(g, "last").data)),
                    g);
    return out;
}

// The blocks of a group's member faces, sorted.
Value member_blocks(const Value& request, const Value& group) {
    const Value s = prepare_scene(request);
    const SceneGeometry geometry = scene_geometry(s);
    std::set<std::string> blocks;
    const Value faces = geometry.faces_value();  // members as block ids
    for (const Value& name : items(key(group, "members")))
        for (const Value& f : items(faces))
            if (json_equal(key(f, "name"), name))
                for (const Value& b : items(key(f, "members"))) blocks.insert(as_text(b));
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
    const Value s = scene();
    Program p = history(s, {"mid"});
    p.profile.case_events = {case_event(0, "stepping", "slab_boost")};
    EXPECT_TRUE(json_eq(json(R"("stepping_during_hard_transfer")"), key(transfer(s, p, 0, "start", "mid", true), "reason")));
    p.profile.case_events[0].type = "ceiling";
    p.profile.case_events[0].movement_case = "grind";
    EXPECT_TRUE(valid(transfer(s, p, 0, "start", "mid", true)));
    p = history(s, {"start", "mid"});
    p.profile.case_events = {case_event(0, "stepping", "corner_jump_cancel")};
    EXPECT_TRUE(valid(transfer(s, p, 0, "start", "mid", true)));
    // Until a pending cancelled flight lands, it may still close on S as
    // preparation. Do not prohibit that setup by guessing its destination.
    p = history(s, {"mid"});
    p.profile.contact_events.clear();
    p.terminal_support.value.reset();
    p.profile.grounded.back() = false;
    p.profile.case_events = {case_event(0, "stepping", "corner_jump_cancel")};
    EXPECT_TRUE(valid(transfer(s, p, 0, "start", "mid")));
}

TEST(AnchorPolicyTests, GroupPairTransferIgnoresHistoryAfterItsArrival) {
    const Value s = scene();
    const Program p = history(s, {"mid", "optional"});
    EXPECT_TRUE(json_eq(json(R"("intermediate_support_between_anchors")"),
                      key(transfer(s, p, 0, "start", "mid", true), "reason")));
    EXPECT_TRUE(valid(transfer(s, p, 0, "start", "mid", true, true)));
}

// The landing task on block goal's face.
Value landing_task(const Value& s) { return goal_spec(s, json(R"({"kind": "landing", "block": "goal"})")); }

// The anchor adapter's guide plan for `anchors` (with its encounter groups, as the session builds it) and the program
// objective over it.
struct GuideView {
    Value guide_plan;
    std::vector<std::string> anchors;
    std::shared_ptr<AnchorScene> scene;
    Value program_objective(const Program& p) const { return scene->program_objective(p, guide_plan, anchors); }
};

GuideView guide_view(const Value& task, const Value& s, const std::vector<std::string>& anchors) {
    Array names;
    for (const auto& a : anchors) names.push_back(text(a));
    const Value policy = settings(object({{"anchors", array(names)}}), s);
    Object plan = fields(build_guides(s, task, policy));
    InteractionGate tables(s);
    put(plan, "groups", encounter_groups(strings(at(plan, "anchors")), tables));
    return {object(std::move(plan)), strings(key(policy, "anchors")), std::make_shared<AnchorScene>(s)};
}

// The anchor adapter over the landing task, and its stage view for a goal request and cursor (a copy of the cursor):
// program_allowed, candidate and feet_allowed_fn over the view's scene, anchors, group end and task block.
struct AdapterView {
    Value task;
    GuideView guide;
    std::unique_ptr<AnchorAdapter> adapter;
    AdapterView(const Value& s, const std::vector<std::string>& anchors)
        : task(landing_task(s)), guide(guide_view(task, s, anchors)) {
        Array names;
        for (const auto& a : anchors) names.push_back(text(a));
        const Value policy = settings(object({{"anchors", array(names)}}), s);
        adapter = std::make_unique<AnchorAdapter>(s, task, policy, guide.guide_plan, semantic_settings(policy), guide.scene);
    }
    std::string task_face() const { return as_text(key(task, "face")); }
    bool program_allowed(const Value& cursor, const Program& program) const {
        return pkc::program_allowed(*guide.scene, guide.anchors, as_int(key(cursor, "groupEnd")),
                                    as_int(key(cursor, "anchorIndex")), task_face(), program);
    }
    std::function<bool(const std::string&)> feet_allowed(const Value& cursor, const Program& program) const {
        return feet_allowed_fn(*guide.scene, guide.anchors, as_int(key(cursor, "groupEnd")), task_face(), program);
    }
};

const Value kPositions = json(R"({"positions": [[0.5, 0.5], [0.5, 0.5]]})");

std::set<std::string> goal_faces(const Value& requests) {
    std::set<std::string> out;
    for (const Value& r : items(requests)) out.insert(as_text(key(key(r, "goal"), "face")));
    return out;
}

TEST(AnchorPolicyTests, GroupEndArrivalRequiresEveryAnchorInsideTheGroup) {
    const Value s = scene("[5, 0, 0, 6, 2.5, 1]");
    AdapterView view(s, {"mid"});
    const Program root = history(s, {});
    const Value cursor = view.adapter->initial_cursor({to_value(root)});
    EXPECT_TRUE(json_eq(json("[0, 1]"), array({key(cursor, "anchorIndex"), key(cursor, "groupEnd")})));
    const Value goals = view.adapter->next_goals(cursor, {to_value(root)}, kNull, [] {});
    const Value requests = key(goals, "requests");
    EXPECT_EQ((std::set<std::string>{"goal"}), goal_faces(requests));
    ASSERT_FALSE(items(requests).empty());  // requests[0]
    const Value request = items(requests).at(0);
    const Program skipped = history(s, {"goal"}), visited = history(s, {"mid", "goal"});
    EXPECT_FALSE(view.program_allowed(cursor, skipped));
    EXPECT_TRUE(view.program_allowed(cursor, visited));
    const auto candidate = view.adapter->candidate(to_value(skipped), request, cursor, false);
    EXPECT_TRUE(json_eq(text("missing_prior_anchor"), key(candidate(json("{}"), kPositions, json("{}"), kNull), "reason")));
    EXPECT_TRUE(view.feet_allowed(cursor, history(s, {"mid"}))("goal"));
}

TEST(AnchorPolicyTests, OwnerReturnsExcludedButAllSameOwnerJumpsPreserved) {
    const Value s = scene();
    const AnchorScene a(s);
    for (const std::vector<std::string>& names : std::vector<std::vector<std::string>>{
             {"start", "start", "mid"}, {"start", "optional", "mid"}, {"mid", "mid", "goal"}}) {
        const Program p = history(s, names);
        EXPECT_TRUE(a.visit_state(p).valid);
        EXPECT_TRUE(json_eq(integer_value(static_cast<std::int64_t>(names.size())), key(local_counts(p), "J")));
    }
    EXPECT_FALSE(a.visit_state(history(s, {"optional", "start"})).valid);
    EXPECT_EQ(std::optional<std::string>("departed_owner_return"), a.audit(history(s, {"optional", "start"}), {"mid"}).reason);
}

TEST(AnchorPolicyTests, AnchorOrderOptionalContactsAndSpanCounts) {
    const Value s = scene();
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
    const Value s = scene();
    const Value nan_margin = object({{"turnaround", object({{"spatialMargin", real(NAN)}})}});
    for (const Value& value : {json(R"({"anchors": ["mid", "mid"]})"), json(R"({"anchors": ["start"]})"),
                               json(R"({"solveEveryDecisionLevels": 0})"), nan_margin,
                               json(R"({"turnaround": {"degrees": 180}})")})
        EXPECT_THROW(settings(value, s), std::invalid_argument);
}

// The objective of moving from `point` toward `target` in the XZ plane.
Value aim(const Value& point, const Value& target) {
    const Array &p = items(point), &t = items(target);
    return direction_objective(num(t[0]).value - num(p[0]).value, num(t[2]).value - num(p[2]).value);
}

TEST(AnchorPolicyTests, BackwardGuidesFiniteTerminalAndOnwardObjective) {
    const Value s = scene();
    const Value policy = settings(json(R"({"anchors": ["mid"]})"), s);
    const Value guides = build_guides(s, landing_task(s), policy);
    const Array& points = items(key(guides, "points"));
    // The goal face's far edge, in player space: the block edge 3 plus the half-width.
    EXPECT_TRUE(json_eq(json("[0.5, 3, 3.300000011920929]"), points.back()));
    EXPECT_TRUE(json_eq(key(key(s, "initial"), "position"), points.front()));
    EXPECT_TRUE(json_eq(nearest(items(key(key(guides, "covers"), "mid")), points.back()), points.at(1)));
    EXPECT_TRUE(is_truthy(key(guides, "turns")));
    const Value objective = onward_objective(guides, 0, key(s, "objective"));
    ASSERT_EQ(3u, points.size());
    const Array &e = items(points.at(1)), &n = items(points.at(2));
    const double expected = std::atan2(-(num(n[0]).value - num(e[0]).value), num(n[2]).value - num(e[2]).value) * (180.0 / M_PI);
    EXPECT_NEAR(expected, num(key(objective, "customYaw")).value, 5e-8);  // equal to 7 decimal places
    EXPECT_NO_THROW(dumps(guides, false, false));  // no NaN or infinity
}

TEST(AnchorPolicyTests, DecisionObjectiveAimsFromTheLastBlockTowardTheNextRequiredAnchor) {
    const Value s = scene();
    const Value task = landing_task(s);
    GuideView adapter = guide_view(task, s, {"mid"});
    Array points = items(key(adapter.guide_plan, "points"));
    // The start's guide point is the initial position.
    EXPECT_TRUE(json_eq(aim(points[0], points[1]), adapter.program_objective(history(s, {"start"}))));
    // Landing on the group's last anchor aims as the group end does.
    const Program landed = history(s, {"start", "mid"});
    EXPECT_TRUE(json_eq(onward_objective(adapter.guide_plan, 0, key(s, "objective")), adapter.program_objective(landed)));
    // Ending airborne aims from the block it took off from.
    Program airborne = history(s, {"start", "mid"});
    airborne.terminal_support.value.reset();
    airborne.profile.grounded.back() = false;
    EXPECT_TRUE(json_eq(adapter.program_objective(landed), adapter.program_objective(airborne)));
    // Inside the next anchor's turnaround a program aims past it.
    EXPECT_TRUE(is_truthy(key(classify(adapter.guide_plan, 0, json("[6.5, 0.5]")), "isTurnaround")));
    EXPECT_TRUE(json_eq(aim(json("[6.5, 2, 0.5]"), points[2]), adapter.program_objective(history(s, {"start", "optional"}))));
    // The finish keeps the scene objective.
    EXPECT_TRUE(json_eq(key(s, "objective"), adapter.program_objective(history(s, {"start", "mid", "goal"}))));
    // A block that is not an anchor aims from its top-face centre.
    adapter = guide_view(task, s, {"optional"});
    points = items(key(adapter.guide_plan, "points"));
    EXPECT_FALSE(is_truthy(key(classify(adapter.guide_plan, 0, json("[4.5, 0.5]")), "isTurnaround")));
    EXPECT_TRUE(json_eq(aim(json("[4.5, 2, 0.5]"), points[1]), adapter.program_objective(history(s, {"start", "mid"}))));
    // Turnaround membership reads the end point's X and Z, never its height.
    const Value g = json(R"({"id": "g", "points": [[0, 0, 0], [5, 0, 0], [10, 0, 0], [0, 0, 10]],
        "turns": [{"id": "t", "index": 2, "spans": [1, 2], "normal": [0.0, 1.0], "offset": 0.0, "margin": 0.3}]})");
    EXPECT_TRUE(json_eq(aim(json("[3, 5, -1]"), json("[10, 0, 0]")), decision_objective(g, 1, json("[3, 5, -1]"), key(s, "objective"))));
    EXPECT_TRUE(json_eq(aim(json("[3, -5, 1]"), json("[0, 0, 10]")), decision_objective(g, 1, json("[3, -5, 1]"), key(s, "objective"))));
    // The target is the point the objective aims at; past the last point there is none.
    EXPECT_TRUE(json_eq(json("[10, 0, 0]"), decision_target(g, 1, json("[3, 5, -1]"))));
    EXPECT_TRUE(json_eq(json("[0, 0, 10]"), decision_target(g, 1, json("[3, -5, 1]"))));
    EXPECT_TRUE(is_null(decision_target(g, 3, json("[3, 5, -1]"))));
    EXPECT_TRUE(json_eq(points[1], adapter.scene->program_target(history(s, {"start", "mid"}), adapter.guide_plan,
                                                                 adapter.anchors)));
}

TEST(AnchorPolicyTests, NearestPreservesDisconnectedCoverAndStableTies) {
    const Array boxes = items(json("[[0, 1, 0, 1, 1, 1], [3, 1, 0, 4, 1, 1]]"));
    EXPECT_TRUE(json_eq(json("[1, 1, 0.5]"), nearest(boxes, json("[2, 1, 0.5]"))));
    EXPECT_TRUE(json_eq(json("[1, 1, 0.5]"), nearest(Array(boxes.rbegin(), boxes.rend()), json("[2, 1, 0.5]"))));
}

TEST(AnchorPolicyTests, AxisAndDiagonalBinaryEdgeEqualityScopeAndReflection) {
    for (const std::array<double, 2>& normal :
         {std::array<double, 2>{1., 0.}, std::array<double, 2>{std::pow(2., -.5), std::pow(2., -.5)},
          std::array<double, 2>{-1., 0.}}) {
        const Value g = object({{"id", text("g")},
                                {"turns", array({object({{"id", text("t")}, {"spans", json("[0, 1]")},
                                                         {"normal", array({real(normal[0]), real(normal[1])})},
                                                         {"offset", real(0.)}, {"margin", real(.3)}})})}});
        for (const auto& [distance, expected] :
             std::vector<std::pair<double, bool>>{{-.31, false}, {-.3, true}, {-.29, true}, {1., true}}) {
            std::array<double, 2> point{distance * normal[0], distance * normal[1]};
            // Diagonal roundoff should not obscure exact axis equality.
            if (distance == -.3 && normal[1] != 0.) point[0] += 1e-15;
            const Value label = classify(g, 0, array({real(point[0]), real(point[1])}));
            EXPECT_TRUE(json_eq(boolean(expected), key(label, "isTurnaround")));
            EXPECT_TRUE(std::holds_alternative<bool>(key(label, "isTurnaround").data));
        }
        EXPECT_TRUE(json_eq(boolean(false), key(classify(g, 2, json("[100.0, 100.0]")), "isTurnaround")));
        EXPECT_TRUE(json_eq(json("[]"), key(classify(g, 2, json("[0.0, 0.0]")), "distances")));
    }
}

// The observations a DFS state saves, as turns_summary reads them.
Value observations_value(const Observations& o) {
    DfsState state;
    state.observations = o;
    return key(to_value(state), "observations");
}

TEST(AnchorPolicyTests, ObservabilityIsBinaryIdempotentAndLogsReplayFlip) {
    const Value g = json(R"({"id": "g", "turns": [{"id": "t", "spans": [0, 1], "normal": [1.0, 0.0], "offset": 0.0, "margin": 0.3}]})");
    const Value s = scene();
    Program p = history(s, {"mid"});
    put(p.annotations, "decisionNode", text("n"));
    put(p.annotations, "decisionPoint", json("[-0.4, 0.0]"));
    const Value program = to_value(p);
    Observations observations;  // enabled by default
    observations.enabled = true;
    for (int i = 0; i < 2; ++i)
        observe(observations, g, program, 0, 0, text("m"), "feasible", flt(0.), "node", kNull, QueryService{});
    EXPECT_EQ(1u, observations.decisions.items.size());
    EXPECT_EQ(1u, observations.decisions.find("n")->queries.size());
    const Value before = to_value(p);
    replay(observations, g, "n", 0, json("[1.0, 0.0]"), text("later"));
    EXPECT_TRUE(json_eq(json("1"), key(key(turns_summary(observations_value(observations)), "0"), "replayFlips")));
    EXPECT_TRUE(json_eq(before, to_value(p)));
    EXPECT_EQ("ordinary", observations.decisions.find("n")->mode);
    Observations disabled;
    observe(disabled, g, program, 0, 0, text("m"), "feasible", flt(0.), "node", kNull, QueryService{});
    EXPECT_TRUE(disabled.decisions.items.empty());
    EXPECT_NO_THROW(dumps(observations_value(observations), false, false));
}

TEST(AnchorPolicyTests, InternalNodeDoesNotRequireFutureLandingOrRegion) {
    const Value s = scene();
    AdapterView view(s, {"mid"});
    const Program root = history(s, {});
    const Value cursor = view.adapter->initial_cursor({to_value(root)});
    const Value goals = view.adapter->next_goals(cursor, {to_value(root)}, kNull, [] {});
    const Value requests = key(goals, "requests");
    EXPECT_EQ((std::set<std::string>{"mid"}), goal_faces(requests));
    ASSERT_FALSE(items(requests).empty());  // requests[0]
    const Value request = items(requests).at(0);
    const Program p = history(s, {"start"});
    const auto node = view.adapter->candidate(to_value(p), request, cursor, true);
    EXPECT_TRUE(is_truthy(key(node(json("{}"), kPositions, json("{}"), kNull), "accepted")));
    const auto bound = view.adapter->candidate(to_value(p), request, cursor, false);
    EXPECT_FALSE(is_truthy(key(bound(json("{}"), kPositions, json("{}"), kNull), "accepted")));
    const auto feet_allowed = view.feet_allowed(cursor, p);
    EXPECT_TRUE(feet_allowed("optional"));
    EXPECT_TRUE(feet_allowed("start"));
    EXPECT_FALSE(feet_allowed("goal"));
}

TEST(AnchorPolicyTests, ExactFailureHasNoAncestorSideEffectOrOrParentShortcut) {
    const Value policy = policy_spec(json(R"({"purpose": "node", "oracleRejection": true})"), true);
    Value result = json(R"({"best": null, "status": "unknown",
                            "repairState": {"completed": [{"branch": "b", "oracleRejected": true}]}})");
    Object state{{"parent", json(R"({"status": "untested"})")}};
    put(state, "child", outcome(result, "child-model", policy));
    EXPECT_TRUE(json_eq(json(R"("oracle_rejected")"), key(at(state, "child"), "status")));
    EXPECT_TRUE(json_eq(json(R"("untested")"), key(at(state, "parent"), "status")));
    for (const auto& [field, given] : std::vector<std::pair<std::string, Value>>{
             {"pending", json("[{}]")}, {"inFlight", json("{}")}, {"constraintGeneration", json(R"({"exhausted": false})")}}) {
        Value v = given;
        if (field == "inFlight") v = json(R"({"branch": "future"})");
        const Value other = with_field(result, "repairState", with_field(key(result, "repairState"), field, v));
        EXPECT_TRUE(json_eq(json(R"("suspended")"), key(outcome(other, "m", policy), "status")));
    }
    // An unresolved branch is infeasible, not unfinished work.
    const Value other = with_field(result, "repairState", with_field(key(result, "repairState"), "unresolved",
                                                                     json(R"([{"rows": [], "passages": [], "hits": [], "cause": "done"}])")));
    EXPECT_TRUE(json_eq(json(R"("oracle_rejected")"), key(outcome(other, "m", policy), "status")));
    result = with_field(result, "status", text("error"));
    EXPECT_TRUE(json_eq(json(R"("error")"), key(outcome(result, "m", policy), "status")));
}

TEST(AnchorPolicyTests, DynamicRepairProgressDoesNotChangeNodeIdentityButScopeDoes) {
    const Program p = history(scene(), {"mid"});
    Program q = p;
    q.repair_state = json(R"({"cursor": 1})");
    EXPECT_EQ(node_identity(p, text("ctx")), node_identity(q, text("ctx")));
    q.solve_scope = json(R"({"purpose": "preliminary"})");
    EXPECT_NE(node_identity(p, text("ctx")), node_identity(q, text("ctx")));
}

TEST(AnchorPolicyTests, EmptyExhaustedConstraintDomainBacktracksWithoutSolverRejection) {
    const Value policy = policy_spec(json(R"({"purpose": "node", "oracleRejection": true})"), true);
    const Value result = json(R"({"status": "unknown", "best": null, "termination": "contact_search_exhausted",
        "repairState": {"completed": [], "pending": [], "unresolved": [], "inFlight": null,
                        "constraintGeneration": {"exhausted": true, "emitted": 0, "pending": []}}})");
    const Value original = json(dumps(result, false, false));
    const Value verdict = outcome(result, "empty-node", policy);
    EXPECT_TRUE(json_eq(json(R"("exhausted")"), key(verdict, "status")));
    EXPECT_TRUE(json_eq(json("[]"), key(verdict, "rejectedAlternatives")));
    EXPECT_TRUE(json_eq(json(R"("empty-node")"), key(verdict, "model")));
    EXPECT_TRUE(json_eq(original, result));
    const Value restored = json(dumps(result, false, false));
    EXPECT_TRUE(json_eq(verdict, outcome(restored, "empty-node", policy)));
    for (const auto& [field, v] : std::vector<std::pair<std::string, Value>>{
             {"pending", json("[{}]")}, {"inFlight", json(R"({"branch": "unfinished"})")},
             {"constraintGeneration", json(R"({"exhausted": false})")}}) {
        const Value unfinished = with_field(result, "repairState", with_field(key(result, "repairState"), field, v));
        EXPECT_TRUE(json_eq(json(R"("suspended")"), key(outcome(unfinished, "empty-node", policy), "status")));
    }
    const Value unresolved = with_field(result, "repairState", with_field(key(result, "repairState"), "unresolved",
        json(R"([{"rows": [], "passages": [], "hits": [], "cause": "uncertain_interactions"}])")));
    EXPECT_TRUE(json_eq(json(R"("oracle_rejected")"), key(outcome(unresolved, "empty-node", policy), "status")));
    const Value no_evidence = json(R"({"status": "unknown", "best": null, "repairState": {"completed": []}})");
    EXPECT_TRUE(json_eq(json(R"("suspended")"), key(outcome(no_evidence, "unqueried", policy), "status")));
}

TEST(AnchorPolicyTests, CeilingAndCornerCancelAreImpulsesWithoutInventedSupportVisits) {
    const Value s = scene();
    Program p = history(s, {"start"});
    p.terminal_support.value.reset();
    p.profile.contact_events.clear();
    // An untyped case event: the empty type.
    p.profile.case_events = {case_event(0, "", "corner_jump_cancel", {solid(s, "mid")}, top_face(s, "mid"))};
    p.profile.grounded.back() = false;
    const VisitState state = AnchorScene(s).visit_state(p);
    EXPECT_EQ(std::optional<std::string>("start"), state.current);
    EXPECT_EQ(std::vector<std::string>{}, state.departed);
    EXPECT_TRUE(json_eq(json("1"), key(local_counts(p), "J")));
}

TEST(AnchorPolicyTests, FeetCasesCannotTouchADepartedOwnerButCeilingsCan) {
    const Value s = scene();
    const AnchorScene a(s);
    Program p = history(s, {"start", "mid"});
    p.profile.position[2] = flt(2.);
    p.profile.case_events = {case_event(1, "stepping", "blip_up", {solid(s, "start")}, top_face(s, "start"))};
    EXPECT_EQ(std::optional<std::string>("departed_owner_return"), a.audit(p, {"mid"}).reason);
    p.profile.case_events = {case_event(0, "stepping", "blip_up", {solid(s, "start")}, top_face(s, "start"))};
    EXPECT_FALSE(a.audit(p, {"mid"}).reason.has_value());
    p.profile.case_events = {case_event(1, "ceiling", "ceiling_hit", {solid(s, "start")}, top_face(s, "start"))};
    const VisitState state = a.visit_state(p);
    EXPECT_TRUE(state.valid);
    EXPECT_EQ(std::optional<std::string>("mid"), state.current);
    EXPECT_EQ(std::vector<std::string>{"start"}, state.departed);
    EXPECT_FALSE(a.audit(p, {"mid"}).reason.has_value());
}

TEST(AnchorPolicyTests, ABlipLandingOnOneOwnerAndSteppingOntoAnotherIsNotAReturn) {
    const Value s = scene();
    const AnchorScene a(s);
    Program p = history(s, {"start", "start"});
    p.profile.contact_events.resize(1);
    p.profile.position[2] = flt(2.);
    CaseEvent e = case_event(1, "stepping", "blip", {solid(s, "mid")}, top_face(s, "mid"));
    e.lower_boxes = std::vector<Box>{solid(s, "optional")};
    e.lower_face = top_face(s, "optional");
    p.profile.case_events = {e};
    p.terminal_support.value = "mid";
    std::vector<Visit> at_two;
    for (const Visit& v : a.visits(p))
        if (v.first == 2) at_two.push_back(v);
    EXPECT_EQ((std::vector<Visit>{{2, "optional"}, {2, "mid"}, {2, "mid"}}), at_two);
    EXPECT_FALSE(a.audit(p, {"mid"}).reason.has_value());
}

TEST(AnchorPolicyTests, RunTicksAcrossAFlushSeamStayOnOneFace) {
    const Value s = flush_scene();
    const AnchorScene a(s);
    const Program p = history(s, {"start", "A", "B", "A"});
    EXPECT_EQ((std::vector<Visit>{{0, "start"}, {1, "start"}, {2, "A+B"}, {3, "A+B"}, {4, "A+B"}, {4, "A+B"}}),
              a.visits(p));
    const VisitState state = a.visit_state(p);
    EXPECT_TRUE(state.valid);
    EXPECT_EQ(std::optional<std::string>("A+B"), state.current);
    EXPECT_EQ(std::vector<std::string>{"start"}, state.departed);
    EXPECT_EQ(std::optional<std::string>("departed_owner_return"), a.audit(history(s, {"start", "A", "B", "start"}), {}).reason);
}

// An anchor, the start or the goal on a merged top is that merged face.
TEST(AnchorPolicyTests, AnchorsStartAndGoalOnMergedTopsAreTheirFaces) {
    const Value s = flush_scene();
    EXPECT_TRUE(json_eq(json(R"(["A+B"])"), key(settings(json(R"({"anchors": ["A"]})"), s), "anchors")));
    const Value padded_start = flush_scene(block_json("pad", "[1, 0, 0, 1.5, 1, 1]"));
    EXPECT_EQ("A+B+pad+start", scene_geometry(padded_start).start_face(padded_start).name);  // pad bridges both gaps
    const Value padded_goal = flush_scene(block_json("pad", "[7, 0, 0, 8, 1, 1]"));
    EXPECT_TRUE(json_eq(json(R"({"kind": "landing", "face": "goal+pad"})"), goal_spec(padded_goal, kNull)));
}

// A merged anchor face is reached by landing on either member, and its encounter group ends on it.
TEST(AnchorPolicyTests, AMergedAnchorFaceIsReachedThroughEitherMember) {
    const Value s = flush_scene();
    const AnchorScene a(s);
    for (const char* member : {"A", "B"}) {
        SCOPED_TRACE(member);
        const Audit audit = a.audit(history(s, {"start", member}), {"A+B"});
        EXPECT_EQ(1, audit.reached);
        EXPECT_FALSE(audit.reason.has_value());
    }
    InteractionGate gate(s);
    const Value groups = encounter_groups({"start", "A+B", "goal"}, gate);
    ASSERT_FALSE(items(groups).empty());
    EXPECT_TRUE(json_eq(json(R"(["A+B"])"), key(items(groups).at(0), "anchors")));
}

// Landing on any member of a merged goal face is a landing prefix on that face.
TEST(AnchorPolicyTests, ALandingOnAMergedGoalMemberEndsOnTheGoalFace) {
    const Value s = flush_scene(block_json("pad", "[7, 0, 0, 8, 1, 1]"));
    const SceneGeometry geometry = scene_geometry(s);
    const Face& goal = geometry.goal_face(s);
    ASSERT_EQ("goal+pad", goal.name);
    const std::vector<LandingPrefix> prefixes = landing_prefixes(history(s, {"start", "pad"}), goal, false);
    ASSERT_EQ(1u, prefixes.size());
    EXPECT_EQ(2, prefixes[0].program.profile.duration);
    EXPECT_EQ("goal+pad", *prefixes[0].program.terminal_support.value);
}

// A notch cut into the goal's far edge leaves the terminal anchor guide point on the face, at its far edge.
TEST(AnchorPolicyTests, ANotchedGoalKeepsItsTerminalPointOnTheFace) {
    const Value s = prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "maxWallHits": 0,
        "initial": {"position": [0.5, 1, -2.5], "velocity": [0, -0.0784000015258789, 0], "yaw": 0},
        "geometryBounds": [-5, -5, -5, 10, 10, 10], "startBlock": "start", "goalBlock": "goal",
        "blocks": [{"id": "start", "boxes": [[0, 0, -3, 1, 1, -2]]}, {"id": "goal", "boxes": [[0, 0, 0, 4, 1, 4]]},
                   {"id": "notch", "boxes": [[1, 1, 2, 3, 4, 5]]}],
        "objective": {"axis": "Z", "sense": "MAX"}, "movementSearch": {"types": ["normal"], "maxInputs": 60}})"));
    const Value guides = build_guides(s, goal_spec(s, kNull), settings(json("{}"), s));
    const Array& point = items(items(key(guides, "points")).back());
    const SceneGeometry geometry = scene_geometry(s);
    const Face& goal = geometry.goal_face(s);
    double far = -INFINITY;
    bool on = false;
    for (const Value& r : goal.cover) {
        const Array& c = items(r);
        far = std::max(far, num(c[3]).value);
        on = on || (num(c[0]).value <= num(point[0]).value && num(point[0]).value <= num(c[2]).value &&
                    num(c[1]).value <= num(point[2]).value && num(point[2]).value <= num(c[3]).value);
    }
    EXPECT_TRUE(on) << canonical_json(array(point));
    EXPECT_EQ(far, num(point[2]).value);
    EXPECT_NE(2., num(point[0]).value);  // the far edge's midpoint (x 2) is in the notch
}

TEST(AnchorPolicyTests, TopsLessThanTheFreeWidthApartAreOneFace) {
    // Gaps are 0.6 or 0.625 in practice; 0.612 absorbs rounding between them (user, 2026-11-23).
    for (const auto& [gap, shared] : std::vector<std::pair<double, bool>>{{.6, true}, {.605, true}, {.625, false}}) {
        const Value pad = object({{"id", text("pad")},
                                  {"boxes", array({array({real(7 + gap), integer_value(0), integer_value(0),
                                                          real(8 + gap), integer_value(1), integer_value(1)})})}});
        const Value s = flush_scene(", " + dumps(pad, false, false));
        SCOPED_TRACE(gap);
        EXPECT_EQ(shared ? "goal+pad" : "goal", scene_geometry(s).goal_face(s).name);
    }
}

TEST(AnchorPolicyTests, TheFaceTableNamesMergedTopsAndCutPieces) {
    // wall stands through C's top and cuts it in two; E is flush with C's right piece only.
    const Value s = flush_scene(block_json("C", "[10, 0, 0, 13, 1, 1]") + block_json("W", "[11, 0, 0, 12, 3, 1]") +
                                block_json("E", "[13, 0, 0, 14, 1, 1]"));
    const SceneGeometry geometry = scene_geometry(s);
    auto tops = [&](const std::string& block) {
        std::vector<std::string> out;
        for (const Value& b : items(key(s, "blocks")))
            if (as_text(key(b, "id")) == block)
                for (const Face* f : geometry.faces_of(as_int(key(b, "solidIndex")), 1, 1)) out.push_back(f->name);
        return out;
    };
    EXPECT_EQ((std::vector<std::string>{"A+B"}), tops("A"));
    EXPECT_EQ((std::vector<std::string>{"A+B"}), tops("B"));
    EXPECT_EQ((std::vector<std::string>{"C", "C+E"}), tops("C"));
    EXPECT_EQ((std::vector<std::string>{"C+E"}), tops("E"));
    EXPECT_EQ("start", geometry.block_top("start").name);
}

TEST(AnchorPolicyTests, AMergedPairGivesOneAdvantageousEntryAndOneTargetKey) {
    // P+Q is a raised merged pair beside start (a step-up or slab boost), C+D a lower one (a run-off).
    const Value s = flush_scene(block_json("P", "[0, 0, 1, 1, 1.5, 2]") + block_json("Q", "[0, 0, 2, 1, 1.5, 3]") +
                                block_json("C", "[0, 0, -2, 1, 0.5, -1]") + block_json("D", "[0, 0, -3, 1, 0.5, -2]"));
    InteractionGate gate(s);
    const AnchorScene a(s);
    Array keys;
    for (const Value& e : advantageous_candidates(gate, a, std::string("start"), flt(1.), "goal", {"normal", "stepping"}, flt(0.))) {
        const Value k = json(as_text(key(e, "key")));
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
    child.profile.case_events = {case_event(1, "", "slab_boost", {solid(s, "Q")}, top_face(s, "Q"))};
    using Target = std::pair<std::string, std::optional<std::string>>;
    EXPECT_EQ((std::set<Target>{{"slab_boost", "P+Q"}}), a.advantageous_targets(base, child, "goal"));
}

TEST(AnchorPolicyTests, NextAnchorFollowsTheRequiredOrderThenTheTaskBlock) {
    const Value s = scene();
    const AnchorScene a(s);
    const std::vector<std::string> anchors{"mid", "optional"};
    EXPECT_EQ("mid", a.next_anchor(history(s, {"start"}), anchors, "goal"));
    EXPECT_EQ("mid", a.next_anchor(history(s, {"start", "optional"}), anchors, "goal"));
    EXPECT_EQ("optional", a.next_anchor(history(s, {"start", "mid"}), anchors, "goal"));
    EXPECT_EQ("goal", a.next_anchor(history(s, {"start", "mid", "optional"}), anchors, "goal"));
}

TEST(AnchorPolicyTests, AdvantageousTargetsAreTheNextAnchorCeilingsAndNamedJumpCases) {
    const Value s = scene();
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
    auto ceiling = [&](const std::string& face, std::int64_t offset = 1) {  // a ceiling hit on an underside face
        ContactEvent e;
        e.offset = offset;
        e.axis = "Y";
        e.direction = 1;
        e.role = "ceiling";
        e.face = face;
        return std::vector<ContactEvent>{e};
    };
    EXPECT_EQ((Targets{{"ceiling", "optional under"}}), targets(child(std::nullopt, true, ceiling("optional under"))));
    EXPECT_EQ((Targets{{"ceiling", "goal+optional under"}}),
              targets(child(std::nullopt, true, ceiling("goal+optional under"))));
    EXPECT_EQ(Targets{}, targets(child(std::nullopt, false, ceiling("optional under"))));
    EXPECT_EQ(Targets{}, targets(child(std::nullopt, true, ceiling("optional under", 0))));
    for (const char* c : {"grind", "slab_boost", "corner_jump_cancel"})
        EXPECT_EQ((Targets{{c, "optional"}}),
                  targets(child(std::nullopt, true, {}, {case_event(1, "", c, {solid(s, "optional")}, top_face(s, "optional"))})));
    for (const char* c : {"normal_step", "blip", "blip_up", "corner_blip", "corner_blip_up"})
        EXPECT_EQ(Targets{}, targets(child(std::nullopt, true, {}, {case_event(1, "", c, {solid(s, "optional")}, top_face(s, "optional"))})));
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
    Value s = course(integer_value(2));
    const std::vector<std::string> types{"normal", "ceiling", "stepping"};
    const Program root = program_from_value(
        object(with(fields(empty_program(key(s, "initial"), 0.)), "terminalSupport", text("start"))));
    using Child = std::pair<MovementChoice, Program>;
    // The open generators' choices of `kinds` from `p` over the current scene `s` (no gate).
    auto generated = [&](const Program& p, const std::vector<std::string>& kinds) {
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
    auto children = [&](const Program& p, const std::vector<std::string>& kinds) {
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
    auto entries_of = [&](const std::vector<std::string>& kinds) {
        InteractionGate gate(s);
        std::map<std::string, Value> out;
        for (const Value& e : advantageous_candidates(gate, AnchorScene(s), std::string("start"), flt(2.), "goal", kinds, flt(0.)))
            out[as_text(key(e, "key"))] = e;  // the last entry of a key wins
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
    EXPECT_EQ((std::set<std::string>{R"(["anchor", "goal"])", R"(["ceiling", "lid under"])", R"(["grind", "lid under"])",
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
            if (event.movement_case == "corner_jump_cancel") {
                cancels.push_back(c);
                break;
            }
    EXPECT_TRUE(cancels.empty());
    std::set<std::string> kinds;
    for (const auto& [k, e] : entries_of({"normal"})) kinds.insert(as_text(items(json(k)).at(0)));
    EXPECT_EQ((std::set<std::string>{"anchor", "landing"}), kinds);
}

TEST(AnchorPolicyTests, HardStructureExcludesSetupHopRunoffAndZeroJumpFinish) {
    const Value s = scene();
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
    const Value s = scene();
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
        EXPECT_FALSE(a.within_caps(fields(object({{"maxJumps", integer_value(hops)}})), p));
    }
}

TEST(AnchorPolicyTests, SetupDoesNotAdmitAnIntermediateBlockOrTwoTransferImpulses) {
    const Value s = scene();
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
    const Value s = scene();
    const Program p = history(s, {"mid", "mid", "goal"});
    const Value result = transfer(s, p, 1, "mid", "goal", true);
    EXPECT_TRUE(valid(result));
    EXPECT_TRUE(json_eq(json("[1]"), key(result, "preparationJumps")));
    EXPECT_TRUE(json_eq(json("[2]"), key(result, "transferJumps")));
}

TEST(AnchorPolicyTests, SourceContactAtTargetArrivalIsPartOfTheSameTransfer) {
    const Value s = scene();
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
    const Value s = prepare_scene(key(fixture, "request"));
    const Value saved = current_events(read_json(std::string(PKC_TEST_FIXTURES) + "/virtual-finish/initial0-cold.json.gz"));
    const Program program = program_from_value(with_event_faces(key(key(key(saved, "result"), "best"), "movementProgram"), s));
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
    const Value s = scene();
    const AnchorScene a(s);
    Program p = history(s, std::vector<std::string>(11, "start"));
    p.profile.jump.assign(11, false);
    EXPECT_TRUE(a.within_caps({}, p));
    EXPECT_TRUE(a.within_caps(fields(json(R"({"maxRunTicksPerJump": 11, "maxTotalRunTicks": 11})")), p));
    EXPECT_FALSE(a.within_caps(fields(json(R"({"maxRunTicksPerJump": 10})")), p));
    put(p.annotations, "restoredRun", json(R"({"frame": 0, "candidate": "r"})"));
    EXPECT_FALSE(a.within_caps(fields(json(R"({"maxTotalRunTicks": 10})")), p));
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
    EXPECT_EQ((Moves{{"X", 1}, {"Z", 1}, {"Z", -1}}), c.allowed);
    c = at(22);
    EXPECT_EQ((Heading{1., 0.}), c.heading);
    EXPECT_EQ((Moves{{"X", 1}, {"Z", 1}, {"Z", -1}}), c.allowed);
    c = at(23);
    EXPECT_EQ((Heading{std::sqrt(.5), std::sqrt(.5)}), c.heading);
    EXPECT_EQ((Moves{{"X", 1}, {"Z", 1}}), c.allowed);
    c = at(100);
    EXPECT_EQ((Heading{0., 1.}), c.heading);
    EXPECT_EQ((Moves{{"Z", 1}, {"X", 1}, {"X", -1}}), c.allowed);
    c = at(-135);
    EXPECT_EQ((Heading{-std::sqrt(.5), -std::sqrt(.5)}), c.heading);
    EXPECT_EQ((Moves{{"X", -1}, {"Z", -1}}), c.allowed);
}

TEST(AnchorPolicyTests, AJumpBackOntoItsFaceFitsWhenTheRoomAheadExceedsMostOfItsNaturalJump) {
    const double deg = M_PI / 180.0;
    Array sprint_m{real(.3274)}, sprint_f{real(.546)};
    for (int i = 0; i < 11; ++i) {
        sprint_m.push_back(real(.026));
        sprint_f.push_back(real(.91));
    }
    struct Schedule {
        Array magnitudes, frictions;
    };
    const Schedule sprint{sprint_m, sprint_f};
    auto fit = [](const Value& point, const Value& velocity, std::array<double, 2> leg, const Value& regions,
                  const Schedule& schedule) {
        return same_face_fit(items(point), items(velocity), leg, items(regions), schedule.magnitudes, schedule.frictions);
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
    const Schedule exact{items(json("[0.5, 0.25]")), items(json("[0.5, 0.5]"))};
    const double edge = cube_x1 - kSameFaceFitFactor * radius(0, exact);
    const Value at_edge = array({real(edge), real(.5)});
    EXPECT_TRUE(json_eq(real(kSameFaceFitFactor * radius(0, exact)), key(fit(at_edge, json("[0, 0]"), {1, 0}, array({cube}), exact), "room")));
    EXPECT_FALSE(is_truthy(key(fit(at_edge, json("[0, 0]"), {1, 0}, array({cube}), exact), "fits")));
    EXPECT_TRUE(is_truthy(key(fit(array({real(edge - .01), real(.5)}), json("[0, 0]"), {1, 0}, array({cube}), exact), "fits")));
    // A two-tick jump (a grind's jump tick and one air tick) fits a 2-block face.
    const Schedule two{items(json("[0.3274, 0.026]")), items(json("[0.546, 0.91]"))};
    const Value grind = fit(json("[0.5, 0.5]"), json("[0.28, 0]"), {1, 0}, json("[[-0.3, -0.3, 2.3, 1.3]]"), two);
    EXPECT_TRUE(json_eq(real(radius(.28, two)), key(grind, "jump")));
    EXPECT_TRUE(is_truthy(key(grind, "fits")));
}

TEST(AnchorPolicyTests, RepairExhaustionBacktracksWithoutOracleOrAncestorRejection) {
    const Value result = json(R"({"status": "unknown", "best": null, "repairState": {"completed": [
        {"branch": "native-invalid", "status": "feasible", "validationStatus": "rejected"}]}})");
    EXPECT_TRUE(json_eq(json(R"("exhausted")"), key(outcome(result, "model", policy_spec(kNull, false)), "status")));
}

}  // namespace
}  // namespace pkc
