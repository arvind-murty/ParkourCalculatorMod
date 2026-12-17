#include "pkc/constraints/contacts.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/io/store.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/vertical.hpp"
#include "constraints/contact_records.hpp"
#include "gate_internal.hpp"
#include "program_records.hpp"
#include "search/application_internal.hpp"
#include "schema.hpp"
#include "search/repair_internal.hpp"
#include "support/generation.hpp"
#include "support/movement.hpp"
#include "support/random.hpp"
#include "support/spatial.hpp"
#include "support/values.hpp"
#include "constraints/contact_records.hpp"
#include "screen_records.hpp"

namespace pkc {
namespace {

using test::faces_of;
using test::json;
using test::key;
using test::json_eq;
using test::current_events;
using test::empty_program;
using test::generated;
using test::nodes;
using test::random_box_request;
using test::real11_inputs;
using test::standalone_json;

const double kBodyHeight = f32(1.8);     // the player's height
const double kHalfWidth = f32(0.6) / 2;  // half the player's width

using Named = std::vector<std::pair<std::string, Value>>;

Scene box_scene(const Value& solids, const Named& tops) {
    Scene scene;
    scene.collision_scene.emplace().solids = test::boxes_of(solids);
    for (std::size_t i = 0; i < tops.size(); ++i) {
        const Box& box = scene.collision_scene->solids.at(i);
        scene.blocks.push_back({tops[i].first, static_cast<std::int64_t>(i), {box[0], box[3], box[2], box[5]},
                                num(tops[i].second)});
    }
    scene.geometry = build_scene_geometry(scene);
    return scene;
}

// ---- FloorContactTests

// The descending scene: a start block topped at 2 and a goal block topped at `goal_top`, plus `extra` blocks.
Scene descending_collision_scene(double goal_top = 1, const Array& extra = {}) {
    Array blocks{json(R"({"id": "start", "boxes": [[0, 1, 0, 1, 2, 1]]})"),
                 object({{"id", text("goal")},
                         {"boxes", array({array({integer_value(2), real(goal_top - 1), integer_value(0), integer_value(3),
                                                 real(goal_top), integer_value(1)})})}})};
    blocks.insert(blocks.end(), extra.begin(), extra.end());
    Object request = fields(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-5, -5, -5, 10, 10, 10],
        "initial": {"position": [0.5, 2, 0.5], "velocity": [0, -0.0784000015258789, 0]}, "startBlock": "start",
        "goalBlock": "goal"})"));
    put(request, "blocks", array(blocks));
    return prepare_scene(object(request));
}

RouteProfile route_profile(const Profile& p) {  // a route profile with no faces named
    RouteProfile out;
    out.profile = p;
    return out;
}

// The ordinary jump profile between the two tops with the default threshold.
std::optional<RouteProfile> ordinary_jump_profile(std::int64_t source_top, std::int64_t target_top) {
    const std::optional<Profile> profile = ordinary_jump_program_profile(
        static_cast<double>(source_top), static_cast<double>(target_top), .005);
    if (!profile) return std::nullopt;
    return route_profile(*profile);
}

std::vector<std::string> check_faces(const std::vector<ContactCheck>& checks) {  // each check's face
    std::vector<std::string> out;
    for (const ContactCheck& c : checks) out.push_back(c.face);
    return out;
}

TEST(FloorContactTests, HigherIntermediateFloorIsCheckedEvenIfItIsNotInTheRoute) {
    const Scene scene = descending_collision_scene(1, {json(R"({"id": "unselected", "boxes": [[5, 1.5, 0, 6, 2.5, 1]]})")});
    const std::optional<RouteProfile> profile = ordinary_jump_profile(2, 1);
    ASSERT_TRUE(profile.has_value());
    const std::vector<std::string> ids = check_faces(floor_checks(scene, *profile, nullptr));
    EXPECT_NE(std::find(ids.begin(), ids.end(), "unselected"), ids.end());
    EXPECT_EQ(std::find(ids.begin(), ids.end(), "goal"), ids.end());
}

TEST(FloorContactTests, EqualHeightLandingDoesNotForbidTheSelectedFloor) {
    const Scene scene = descending_collision_scene(2);
    const std::optional<RouteProfile> profile = ordinary_jump_profile(2, 2);
    ASSERT_TRUE(profile.has_value());
    EXPECT_TRUE(floor_checks(scene, *profile, nullptr).empty());
}

Program run_off(const Scene& scene) {  // the first normal landing program with no jump
    for (const Program& p : test::landing_programs(scene, MovementType::normal))
        if (std::none_of(p.profile.jump.begin(), p.profile.jump.end(), [](bool j) { return j; })) return p;
    throw std::out_of_range("no run-off");
}

Program ordinary_jump(const Scene& scene) {  // the first normal landing program jumping at once in one unit
    for (const Program& p : test::landing_programs(scene, MovementType::normal))
        if (p.profile.jump.at(0) && items(key(to_value(p), "movementUnits")).size() == 1) return p;
    throw std::out_of_range("no ordinary jump");
}

RouteProfile profile_of(const Program& p) { return route_profile(p.profile); }

TEST(FloorContactTests, RunoffChecksTheDepartureFloorOnItsFirstInput) {
    const Scene scene = descending_collision_scene();
    bool found = false;
    for (const ContactCheck& c : floor_checks(scene, profile_of(run_off(scene)), nullptr))
        if (c.reason == ContactCheckReason::earlier_floor && c.face == "start" && c.offset == 0) found = true;
    EXPECT_TRUE(found);
}

TEST(FloorContactTests, NoJumpFirstMovementUsesItsOwnStepEligibility) {
    const Scene scene = descending_collision_scene(1, {json(R"({"id": "low_step", "boxes": [[3, 1.25, 0, 4, 2.25, 1]]})")});
    const auto stair = [](const std::vector<ContactCheck>& checks) {
        return std::any_of(checks.begin(), checks.end(), [](const ContactCheck& c) {
            return c.face == "low_step" && c.reason == ContactCheckReason::unplanned_stair;
        });
    };
    EXPECT_TRUE(stair(floor_checks(scene, profile_of(run_off(scene)), nullptr)));
    EXPECT_FALSE(stair(floor_checks(scene, profile_of(ordinary_jump(scene)), nullptr)));
}

TEST(FloorContactTests, OrdinaryProfileMustAvoidAnUnplannedFirstMovementStairCancel) {
    Scene scene = descending_collision_scene(2.5);
    const RouteProfile ordinary = profile_of(ordinary_jump(scene));
    const std::vector<ContactCheck> checks = floor_checks(scene, ordinary, nullptr);
    std::vector<std::pair<ContactCheckReason, std::int64_t>> described;
    for (const ContactCheck& c : checks) described.emplace_back(c.reason, c.offset);
    EXPECT_EQ((std::vector<std::pair<ContactCheckReason, std::int64_t>>{{ContactCheckReason::unplanned_stair, 1}}),
              described);
    scene.stair_boost = false;
    const std::vector<ContactCheck> without_stairs = floor_checks(scene, ordinary, nullptr);
    EXPECT_TRUE(json_eq(codec::encode(checks), codec::encode(without_stairs)));
    const auto stairs = test::landing_programs(scene, MovementType::stepping, "goal",
                                               std::set<MovementCase>{MovementCase::slab_boost});
    ASSERT_FALSE(stairs.empty());
    EXPECT_TRUE(floor_checks(scene, profile_of(stairs[0]), nullptr).empty());
}

TEST(FloorContactTests, EachSteppingCaseSkipsOnlyTheStairItSelects) {
    // A normal step or slab boost on its first input selects the stair onto its top; any other case is checked against
    // an unplanned stair onto the case's face on the first movement when that top is within a stair of the start (a
    // corner jump cancel must not step onto the top it jumps beside; the blip fixture's top is 0.5 above its start).
    const std::map<std::string, bool> checked{
        {"normal_step", false},       {"slab_boost", false},     {"blip", true},
        {"blip_up", false},           {"corner_blip", false},    {"corner_blip_up", false},
        {"corner_jump_cancel", true}, {"grind", false}};
    for (const auto& [name, expected] : checked) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const std::string& face = program.profile.case_events.back().face.value();
        bool stair = false;
        for (const ContactCheck& c : floor_checks(scene, profile_of(program), nullptr))
            stair = stair || (c.reason == ContactCheckReason::unplanned_stair && c.face == face && c.offset == 1);
        EXPECT_EQ(expected, stair);
    }
}

TEST(FloorContactTests, DescendingProfileMustMissTheDepartureFloorBeforeTheLowerTarget) {
    const Scene scene = descending_collision_scene();
    const Route route = compile_program(scene, scene_geometry(scene), ordinary_jump(scene), true);
    const std::vector<ContactCheck> checks = floor_checks(scene, route.profile, nullptr);
    std::vector<std::pair<std::string, std::int64_t>> described;
    for (const ContactCheck& c : checks) described.emplace_back(c.face, c.offset);
    EXPECT_EQ((std::vector<std::pair<std::string, std::int64_t>>{{"start", 11}}), described);
    const Plan plan = schedule(route);
    Candidate candidate;
    candidate.positions.assign(static_cast<std::size_t>(plan.ticks + 1), {10., 10.});
    candidate.positions.at(11) = {.5, .5};
    const std::vector<ContactConflict> conflicts = contact_conflicts(checks, candidate);
    ASSERT_EQ(1u, conflicts.size());
    const ContactConflict& conflict = conflicts[0];
    EXPECT_EQ(11, conflict.state);
    const ContactCheck& c = conflict.check;
    const auto rows = avoid_contact_rows(c.offset, std::string(codec::enum_name(c.reason)), c.face, c.region,
                                         conflict.position[0], conflict.position[1]);
    std::set<std::pair<std::string, std::string>> kinds;
    bool placed = true;
    for (const ConstraintRow& r : rows) {
        kinds.insert({as_text(codec::encode(r.mode)), as_text(codec::encode(r.cmp))});
        placed = placed && r.t1 == 11;
    }
    EXPECT_EQ((std::set<std::pair<std::string, std::string>>{{"X", "LE"}, {"X", "GE"}, {"Z", "LE"}, {"Z", "GE"}}), kinds);
    EXPECT_TRUE(placed);
    candidate.positions.at(11) = {2., .5};
    EXPECT_TRUE(contact_conflicts(checks, candidate).empty());
}

const double kRestCarry = -kGravity * kYDrag;  // the vertical carry at rest

// ExposedTopTests' state: position 1.2, REST_CARRY, on the ground.
const Value& landing_state() {
    static const Value state = object({{"position", real(1.2)}, {"velocity", real(kRestCarry)}, {"onGround", boolean(true)},
                                       {"previousHorizontalCollision", boolean(false)}});
    return state;
}

using test::scalar_program;

// A context for the normal choices (maxInputs 30, threshold 0, no gate).
GenerationContext landing_context(const Scene& scene) {
    GenerationContext c;
    c.program = std::make_shared<const Program>(scalar_program(landing_state()));
    c.state = ScalarState{true, 1.2, false, kRestCarry};
    c.max_inputs = 30;
    c.scene = std::make_shared<const GenerationScene>(scene);
    return c;
}

std::vector<MovementChoice> floor_landings(GenerationContext c) {
    std::vector<MovementChoice> out;
    for (MovementChoice& choice : generate_choices(MovementType::normal, c))
        if (choice.terminal_support == std::string("floor")) out.push_back(std::move(choice));
    return out;
}

// ExposedTopTests.landings with no extra context keys.
std::vector<MovementChoice> landings(const Scene& scene) {
    return floor_landings(landing_context(scene));
}

Scene l_scene() {
    return box_scene(json("[[0, 0, 0, 2, 1, 2], [2, 0, 1, 3, 3, 2]]"), {{"floor", integer_value(1)}, {"pillar", integer_value(3)}});
}

TEST(ExposedTopTests, AMergedFaceGetsOneLandingPerApproach) {
    // floor and pad are flush at one height: one face, named for both, which the landings name.
    const Scene scene = box_scene(json("[[0, 0, 0, 2, 1, 2], [2, 0, 0, 4, 1, 2]]"), {{"floor", integer_value(1)}, {"pad", integer_value(1)}});
    const std::vector<MovementChoice> choices = generate_choices(MovementType::normal, landing_context(scene));
    Array supports;
    for (const MovementChoice& c : choices) supports.push_back(c.terminal_support ? text(*c.terminal_support) : kNull);
    EXPECT_TRUE(json_eq(json(R"(["floor+pad", "floor+pad"])"), array(supports)));
    bool all = true;
    for (const MovementChoice& c : choices) {
        const Value profile = to_value(c.profile);
        for (const Value& e : items(key(profile, "contactEvents")))
            all = all && json_equal(key(e, "face"), text("floor+pad")) && !get(fields(e), "boxes");
    }
    EXPECT_TRUE(all);
}

TEST(ExposedTopTests, LandingNextToATallerNeighbourIsTheClippedL) {
    const Scene scene = l_scene();
    GenerationContext c = landing_context(scene);
    c.region_items = true;
    const std::vector<MovementChoice> walk = floor_landings(c);
    EXPECT_FALSE(walk.empty());
    for (const MovementChoice& choice : walk) {
        const Value profile = to_value(choice.profile);
        const Array& events = items(key(profile, "contactEvents"));
        ASSERT_EQ(1u, events.size());
        EXPECT_TRUE(json_eq(json(R"(["floor", "landing"])"), array({key(events[0], "face"), key(events[0], "role")})));
        EXPECT_EQ(2u, items(key(events[0], "regions")).size());
        const Array& entries = items(key(profile, "regionChoices"));
        ASSERT_EQ(1u, entries.size());
        EXPECT_TRUE(json_eq(json(R"(["floor", 2])"),
                          array({key(entries[0], "face"),
                                 integer_value(static_cast<std::int64_t>(items(key(entries[0], "options")).size()))})));
        EXPECT_TRUE(json_eq(json("[]"), key(profile, "positionConstraints")));
    }
    bool none = true;
    for (const MovementChoice& choice : landings(scene)) none = none && !choice.profile.region_choices.has_value();
    EXPECT_TRUE(none);
}

TEST(ExposedTopTests, ALandingBehindAnOrdinaryDecisionIsNotHeldForItsPosition) {
    // The leg runs +Z; the L's short rectangle ends at z 0.7, 0.8 behind a decision point at z 1.5, and at z 3 the
    // whole face is behind. With the landing rules off nothing is backward: each landing keeps both rectangles, a hop
    // back onto the launch face included (O11's fit, not O10, governs those).
    const Scene scene = l_scene();
    const std::vector<MovementChoice> plain = landings(scene);
    ASSERT_FALSE(plain.empty());
    for (const std::array<double, 2> point : {std::array<double, 2>{1., 1.5}, std::array<double, 2>{1., 3.}})
        for (const bool launch : {false, true}) {
            GenerationContext c = landing_context(scene);
            c.forward = Forward{point, leg_class(0., 1.).allowed};
            if (launch) c.launch = scene_geometry(scene).launch_on("floor");
            const std::vector<MovementChoice> found = floor_landings(c);
            ASSERT_EQ(plain.size(), found.size());
            for (std::size_t i = 0; i < found.size(); ++i) {
                EXPECT_FALSE(found[i].backward_verdict.has_value());
                EXPECT_EQ(2u, found[i].profile.contact_events.at(0).regions->size());
                EXPECT_TRUE(json_eq(to_value(plain[i].profile), to_value(found[i].profile)));
            }
        }
}

// A landing context whose decision at `d` heads to the target point `t` under `rules` (no gate: no reach clip).
GenerationContext rule_context(const Scene& scene, std::array<double, 2> d, std::array<double, 2> t,
                               BackwardRules rules) {
    GenerationContext c = landing_context(scene);
    c.forward = Forward{d, leg_class(t[0] - d[0], t[1] - d[1]).allowed, {{t[0], 1., t[1], t[0], 1., t[1]}}, "goal",
                        rules};
    return c;
}

Region floor_region(const MovementChoice& choice) { return choice.profile.contact_events.at(0).regions->at(0); }

TEST(ExposedTopTests, LandingRulesMeasureAgainstTheTargetAndReserveOnlyWhenOn) {
    const Scene scene = box_scene(json("[[0, 0, 0, 2, 1, 2]]"), {{"floor", integer_value(1)}});
    const BackwardRules count{RuleMode::count, RuleMode::count, 0., 0.};
    // From (-3, 1) toward (-3, 3) the floor lies to the +X side; its corner nearest the target is (x0, z1), farther from
    // the target than the decision point and before the target's line.
    const std::vector<MovementChoice> sideways = floor_landings(rule_context(scene, {-3., 1.}, {-3., 3.}, count));
    ASSERT_FALSE(sideways.empty());
    for (const MovementChoice& m : sideways) {
        const Region r = floor_region(m);
        ASSERT_EQ(1u, m.backward.size());
        EXPECT_EQ(std::hypot(-3. - r[0], 3. - r[3]) - 2., m.backward[0].closer);
        EXPECT_EQ(((r[0] - -3.) * 0. + (r[3] - 3.) * 2.) / 2., m.backward[0].arrives_away);
        EXPECT_GT(*m.backward[0].closer, .5);
        EXPECT_LT(*m.backward[0].arrives_away, 0.);
        EXPECT_FALSE(m.backward_verdict.has_value());  // count only measures
    }
    // closer on makes it a backward variant above its margin only (its one region: the move has no other choice);
    // arrives away on keeps it forward.
    const auto verdicts = [&](std::array<double, 2> d, std::array<double, 2> t, BackwardRules rules) {
        std::vector<std::optional<BackwardReason>> out;
        for (const MovementChoice& m : floor_landings(rule_context(scene, d, t, rules))) {
            out.push_back(m.backward_verdict ? std::optional(m.backward_verdict->reason) : std::nullopt);
            if (m.backward_verdict)  // its need is the rule's measure
                EXPECT_EQ(m.backward_verdict->reason == BackwardReason::closer ? m.backward.at(0).closer
                                                                               : m.backward.at(0).arrives_away,
                          m.backward_verdict->need);
        }
        return out;
    };
    const std::size_t n = sideways.size();
    EXPECT_EQ(std::vector<std::optional<BackwardReason>>(n, BackwardReason::closer),
              verdicts({-3., 1.}, {-3., 3.}, {RuleMode::on, RuleMode::off, .5, {}}));
    EXPECT_EQ(std::vector<std::optional<BackwardReason>>(n), verdicts({-3., 1.}, {-3., 3.}, {RuleMode::on, RuleMode::off, 1., {}}));
    EXPECT_EQ(std::vector<std::optional<BackwardReason>>(n), verdicts({-3., 1.}, {-3., 3.}, {RuleMode::off, RuleMode::on, {}, 0.}));

    // From (1, -3) toward (1, -1) the floor lies past the target: its nearest point (1, z0) is z0 + 1 past its line.
    const std::vector<MovementChoice> past = floor_landings(rule_context(scene, {1., -3.}, {1., -1.}, count));
    ASSERT_FALSE(past.empty());
    for (const MovementChoice& m : past) {
        const Region r = floor_region(m);
        EXPECT_EQ(std::hypot(0., -1. - r[1]) - 2., m.backward.at(0).closer);
        EXPECT_EQ(((1. - 1.) * 0. + (r[1] - -1.) * 2.) / 2., m.backward.at(0).arrives_away);
    }
    EXPECT_EQ(std::vector<std::optional<BackwardReason>>(past.size(), BackwardReason::arrives_away),
              verdicts({1., -3.}, {1., -1.}, {RuleMode::off, RuleMode::on, {}, .5}));
    EXPECT_EQ(std::vector<std::optional<BackwardReason>>(past.size()),
              verdicts({1., -3.}, {1., -1.}, {RuleMode::off, RuleMode::on, {}, .8}));

    // A landing on the target fires neither rule, even at margin 0.
    const BackwardRules strict{RuleMode::on, RuleMode::on, 0., 0.};
    const std::vector<MovementChoice> on_target = floor_landings(rule_context(scene, {1., -3.}, {1., 1.}, strict));
    ASSERT_FALSE(on_target.empty());
    for (const MovementChoice& m : on_target) {
        EXPECT_LT(*m.backward.at(0).closer, 0.);
        EXPECT_EQ(0., m.backward.at(0).arrives_away);
    }

    // A landing back on the launch face or on the target's face (here past the target's guide point, as when its guide
    // edge faces the approach), or with every rule off, gets no measures and is never dropped.
    GenerationContext launch = rule_context(scene, {1., -3.}, {1., -1.}, {RuleMode::off, RuleMode::on, {}, .5});
    launch.launch = scene_geometry(scene).launch_on("floor");
    const std::vector<MovementChoice> hops = floor_landings(launch);
    EXPECT_EQ(past.size(), hops.size());
    for (const MovementChoice& m : hops) EXPECT_TRUE(m.backward.empty());
    GenerationContext anchor = rule_context(scene, {1., -3.}, {1., -1.}, {RuleMode::off, RuleMode::on, {}, .5});
    anchor.forward->target_face = "floor";
    const std::vector<MovementChoice> arrivals = floor_landings(anchor);
    EXPECT_EQ(past.size(), arrivals.size());
    for (const MovementChoice& m : arrivals) EXPECT_TRUE(m.backward.empty());
    for (const MovementChoice& m : floor_landings(rule_context(scene, {1., -3.}, {1., -1.}, {})))
        EXPECT_TRUE(m.backward.empty());
}

TEST(ExposedTopTests, ADepartedBlockGetsNoLanding) {
    const Scene scene = l_scene();
    EXPECT_FALSE(landings(scene).empty());
    GenerationContext no_floor = landing_context(scene);
    no_floor.feet_allowed_fn = [](const std::string& name) { return name != "floor"; };
    EXPECT_TRUE(floor_landings(no_floor).empty());
    GenerationContext no_pillar = landing_context(scene);
    no_pillar.feet_allowed_fn = [](const std::string& name) { return name != "pillar"; };
    EXPECT_FALSE(floor_landings(no_pillar).empty());
}

// A context at the program's boundary state; a null `gate` means no gate, reading `scene`.
GenerationContext program_context(const Program& program, InteractionGate* gate, const Scene& scene, std::int64_t max_inputs) {
    GenerationContext c;
    c.program = std::make_shared<const Program>(program);
    c.state = boundary_state(program);
    c.max_inputs = max_inputs;
    c.gate = gate;
    if (!gate) c.scene = std::make_shared<const GenerationScene>(scene);
    return c;
}

TEST(ExposedTopTests, Real11RunTickLandingDropsTheRectangleItCannotReach) {
    const Scene scene = prepare_scene(key(standalone_json("cases/real11/physical-anchors.json"), "request"));
    const Program program = empty_program(to_value(scene.initial));
    auto b1 = [&](InteractionGate* gate) {
        GenerationContext c = program_context(program, gate, scene, 8);
        c.region_items = true;
        std::vector<MovementChoice> found;
        for (MovementChoice& choice : generate_choices(MovementType::normal, c))
            if (choice.terminal_support == std::string("b1")) found.push_back(std::move(choice));
        if (found.size() != 1) throw std::invalid_argument("expected one b1 landing");
        const Value profile = to_value(found[0].profile);
        const Array& events = items(key(profile, "contactEvents"));
        if (events.size() != 1) throw std::invalid_argument("expected one contact event");
        const Value* given = get(fields(profile), "regionChoices");
        return std::make_pair(key(events[0], "regions"), given ? *given : array({}));
    };
    const auto [regions, first_items] = b1(nullptr);
    EXPECT_TRUE(json_eq(json("[2, 1]"), array({integer_value(static_cast<std::int64_t>(items(regions).size())),
                                             integer_value(static_cast<std::int64_t>(items(first_items).size()))})));
    InteractionGate gate(scene);
    const auto [reached, reached_items] = b1(&gate);
    EXPECT_TRUE(json_eq(json("[]"), reached_items));
    EXPECT_EQ(1u, items(reached).size());
    EXPECT_TRUE(contains(items(regions), items(reached).at(0)));
    EXPECT_GE(num(items(items(reached).at(0)).at(0)), 742.3);
}

TEST(ExposedTopTests, TheApproachRunsUntilItFallsThroughTheLaunchFacesLowestLandingTop) {
    // `deep` (top -20) is the scene's lowest top but far outside the start's table, so generation never asks about it:
    // the approach stops two ticks after its trace falls through `near` (top 1), the lowest top it can land on.
    Scene scene = box_scene(json("[[0, 1, 0, 1, 2, 1], [2, 0, 0, 3, 1, 1], [100, -21, 0, 101, -20, 1]]"),
                            {{"start", integer_value(2)}, {"near", integer_value(1)}, {"deep", integer_value(-20)}});
    scene.initial.position = {0.5, 2., 0.5};
    scene.initial.velocity = {0., -kGravity * kYDrag, 0.};
    scene.start_block = "start";
    scene.goal_block = "near";
    InteractionGate gate(scene);
    const Program root = empty_program(to_value(scene.initial));
    std::map<bool, std::size_t> jump_states;
    for (const bool launched : {true, false}) {
        SCOPED_TRACE(launched);
        GenerationContext c = test::context(root, gate);
        if (launched) c.launch = gate.geometry().launch_on("start");
        for (const Approach& a : approaches(c)) {
            SCOPED_TRACE(a.jumping);
            const std::optional<std::int64_t> through = first_descent(a.trace, launched ? 1. : -20.);
            const std::int64_t horizon = through ? std::min<std::int64_t>(*through + 2, c.max_inputs) : c.max_inputs;
            const std::size_t states = gate.approach(c, 0, a.jumping)->states.size();
            EXPECT_EQ(static_cast<std::size_t>(horizon + 1), states);
            if (a.jumping) jump_states[launched] = states;
        }
    }
    // After a ladder tick (no launch face) every top is a candidate, so the jump approach runs down to `deep`.
    EXPECT_LT(jump_states.at(true), jump_states.at(false));
}

TEST(ExposedTopTests, OneLongApproachAnswersEveryShorterApproachExactly) {
    const Scene scene = prepare_scene(key(standalone_json("cases/real11/physical-anchors.json"), "request"));
    const Program root = empty_program(to_value(scene.initial));
    const std::int64_t horizon = 24;
    InteractionGate gate(scene);
    std::optional<MovementChoice> landed;
    for (MovementChoice& c : generate_choices(MovementType::normal, program_context(root, nullptr, scene, horizon)))
        if (c.terminal_support == std::string("b1")) {
            landed = std::move(c);
            break;
        }
    ASSERT_TRUE(landed.has_value());
    const std::optional<Program> first = append_choice(root, *landed);
    ASSERT_TRUE(first.has_value());
    for (const Program& prefix : {root, *first}) {
        const std::int64_t start = prefix.profile.duration;
        for (const bool jumping : {false, true}) {
            const GenerationContext ctx = program_context(prefix, nullptr, scene, horizon);
            auto envelope = [&](std::int64_t inputs) {
                const auto choice = event_choice(ctx, MovementType::normal, ctx.state, inputs, jumping, {});
                if (!choice) throw std::invalid_argument("no normal choice to append");
                std::optional<Program> child = append_choice(prefix, *choice);
                if (!child) throw std::invalid_argument("append_choice returned no program");
                const auto analysis = gate.analysis(std::make_shared<const Program>(std::move(*child)));
                if (!analysis) throw std::invalid_argument("no analysis");
                return analysis->envelopes;
            };
            auto prefix_of = [](const Value& list, std::int64_t n) {
                const Array& all = items(list);
                return array(Array(all.begin(), all.begin() + std::min<std::int64_t>(n, static_cast<std::int64_t>(all.size()))));
            };
            const Value long_envelope = to_value(envelope(horizon));
            for (const std::int64_t inputs : std::vector<std::int64_t>{1, 5, 12, horizon - 1}) {
                const Value short_envelope = to_value(envelope(inputs));
                const std::int64_t end = start + inputs;
                EXPECT_TRUE(json_eq(prefix_of(key(long_envelope, "states"), end + 1), key(short_envelope, "states")));
                EXPECT_TRUE(json_eq(prefix_of(key(long_envelope, "phases"), end), key(short_envelope, "phases")));
                EXPECT_TRUE(json_eq(prefix_of(key(long_envelope, "radii"), end + 1), key(short_envelope, "radii")));
            }
        }
    }
    const Box far{10000., 0., 10000., 10001., 1., 10001.};
    const GateLabel label{"far", "test"};
    const std::vector<MovementPhase> phases{MovementPhase::y, MovementPhase::x, MovementPhase::z};
    const GenerationContext ctx = program_context(root, &gate, scene, horizon);
    EXPECT_TRUE(gate.query_many(ctx, {far}, 3, label, true, phases).at(0).ruled_out);
    const std::int64_t* built = gate.metrics().counts.find("approachBuilds");
    ASSERT_NE(nullptr, built);
    const std::int64_t builds = *built;
    const GenerationContext other = program_context(root, &gate, scene, horizon);
    EXPECT_TRUE(gate.query_many(other, {far}, 5, label, true, phases).at(0).ruled_out);
    EXPECT_EQ(builds, *gate.metrics().counts.find("approachBuilds"));
    // A motion question at the horizon is a bug in what generation asks, and so is an approach that can't be built (the
    // gate's approach-choice seam refuses long approaches).
    const std::int64_t reach = gate.approach(ctx, 0, true)->states.size() - root.profile.duration - 1;
    EXPECT_THROW(gate.query_many(ctx, {far}, reach, label, true, phases), std::invalid_argument);
    InteractionGate fresh_gate(scene);
    fresh_gate.approach_choice = [](const GenerationContext& context, std::int64_t inputs, bool jumping) {
        return inputs == 4 ? event_choice(context, MovementType::normal, context.state, inputs, jumping, {})
                           : std::nullopt;
    };
    const GenerationContext fresh = program_context(root, &fresh_gate, scene, horizon);
    EXPECT_THROW(fresh_gate.query_many(fresh, {far}, 3, label, true, phases), std::invalid_argument);
}

TEST(ExposedTopTests, AnApproachAnswersItsLastStateButNoMotionAfterIt) {
    // A move can end on the approach's last state: a position question there reads that state from the same build. A
    // motion phase of the input after it, or a later state, is still a question the approach can't answer.
    const Scene scene = prepare_scene(key(standalone_json("cases/real11/physical-anchors.json"), "request"));
    const Program root = empty_program(to_value(scene.initial));
    InteractionGate gate(scene);
    const GenerationContext ctx = program_context(root, &gate, scene, 24);
    const GateLabel label{"last", "test"};
    const std::shared_ptr<const Envelopes> envelope = gate.approach(ctx, 0, true);
    const std::int64_t last = static_cast<std::int64_t>(envelope->states.size()) - root.profile.duration - 1;
    const SpaceBox end = envelope->states.back();
    const std::int64_t builds = *gate.metrics().counts.find("approachBuilds");
    const std::optional<SpaceBox> read = approach_state(ctx, last, true);
    ASSERT_TRUE(read);
    EXPECT_EQ(end.x, read->x);
    EXPECT_EQ(end.y, read->y);
    EXPECT_EQ(end.z, read->z);
    const Box around{end.x[0], 0., end.z[0], end.x[1], 1., end.z[1]};
    const Box far{10000., 0., 10000., 10001., 1., 10001.};
    const std::vector<ReachVerdict> verdicts =
        gate.query_many(ctx, {around, far}, last, label, true, {MovementPhase::state});
    EXPECT_FALSE(verdicts.at(0).ruled_out);
    EXPECT_TRUE(verdicts.at(1).ruled_out);
    EXPECT_EQ(builds, *gate.metrics().counts.find("approachBuilds"));
    for (const MovementPhase phase : {MovementPhase::y, MovementPhase::x, MovementPhase::z})
        EXPECT_THROW(gate.query_many(ctx, {around}, last, label, true, {phase}), std::invalid_argument);
    EXPECT_THROW(gate.query_many(ctx, {around}, last + 1, label, true, {MovementPhase::state}), std::invalid_argument);
    EXPECT_THROW(approach_state(ctx, last + 1, true), std::invalid_argument);
}

TEST(ExposedTopTests, ExactHeightSlotKeepsItsFloor) {
    const Scene scene = box_scene(array({json("[0, 0, 0, 1, 1, 1]"),
                                         array({integer_value(0), real(1 + kBodyHeight), integer_value(0), integer_value(1),
                                                integer_value(3), integer_value(1)})}),
                                  {{"floor", integer_value(1)}, {"roof", integer_value(3)}});
    const SceneGeometry& geometry = scene_geometry(scene);
    const std::vector<const Face*> floors = faces_of(geometry, 0, 1, 1);
    ASSERT_EQ(1u, floors.size());
    EXPECT_EQ(1u, floors[0]->regions.size());
}

TEST(ExposedTopTests, FloorChecksFollowEachExposedRectangleOfAClippedTop) {
    const Scene scene = box_scene(json("[[0, 0, 0, 2, 1, 2], [2, 0, 1, 3, 3, 2]]"), {{"floor", integer_value(1)}, {"pillar", integer_value(3)}});
    RouteProfile profile;
    profile.profile.duration = 2;
    profile.profile.position = {1.5, 1.2, .9};
    profile.profile.velocity = {-.1, -.2, -.3};
    profile.profile.jump = profile.profile.sneak = {false, false};
    profile.profile.ladder_ticks = {false, false, false};
    Scene toward_pillar = scene;  // a target the floor is not
    toward_pillar.goal_face = "pillar";
    std::vector<ContactCheck> checks;
    for (const ContactCheck& c : floor_checks(toward_pillar, profile, nullptr))
        if (c.face == "floor" && c.reason == ContactCheckReason::earlier_floor) checks.push_back(c);
    EXPECT_EQ(2u, checks.size());
    Candidate inside, notch;
    inside.positions = {{0., 0.}, {1., 1.5}, {0., 0.}};
    notch.positions = {{0., 0.}, {2., 1.5}, {0., 0.}};
    EXPECT_EQ(1u, contact_conflicts(checks, inside).size());
    EXPECT_TRUE(contact_conflicts(checks, notch).empty());
    const std::vector<ContactConflict> conflicts = contact_conflicts(checks, inside);
    ASSERT_EQ(1u, conflicts.size());
    const ContactCheck& conflict = conflicts[0].check;
    const Region& region = conflict.region;
    const auto rows = avoid_contact_rows(conflict.offset, std::string(codec::enum_name(conflict.reason)), conflict.face,
                                         region, conflicts[0].position[0], conflicts[0].position[1]);
    std::set<std::tuple<std::string, std::string, double>> found;
    for (const ConstraintRow& r : rows)
        found.insert({as_text(codec::encode(r.mode)), as_text(codec::encode(r.cmp)), r.rhs});
    const auto edge = [&](std::size_t i) { return region.at(i); };
    const std::set<std::tuple<std::string, std::string, double>> expected{
        {"X", "LE", edge(0) - kSolverMargin}, {"X", "GE", edge(2) + kSolverMargin},
        {"Z", "LE", edge(1) - kSolverMargin}, {"Z", "GE", edge(3) + kSolverMargin}};
    EXPECT_EQ(expected, found);
}

using test::boxes_request;

struct Faces {
    WalkOffFaces result;
    std::vector<std::pair<std::string, std::string>> faces;
    std::string launch;  // the launch face
};

// walk_off_faces at tick 1 after landing on `start`'s top face (plane 1) at tick 0, under a box envelope at state 1,
// toward `landing`'s top face; `blocks` follow start and goal in order. The program has only the fields walk_off_faces
// reads.
std::optional<Faces> faces(const std::string& landing, const Named& blocks, std::pair<double, double> x = {-9., 9.},
                           std::pair<double, double> z = {-9., 9.}) {
    Named all{{"start", json("[0, 0, 0, 2, 1, 2]")}, {"goal", json("[8, -1, 8, 9, 0, 9]")}};
    all.insert(all.end(), blocks.begin(), blocks.end());
    const Scene scene = prepare_scene(boxes_request(json("[1, 1, 1]"), json("[0, -0.0784000015258789, 0]"), 0, all));
    const SceneGeometry& geometry = scene_geometry(scene);
    Program program;
    program.profile.grounded = {true, true};
    program.profile.ladder_ticks = {false, false};
    program.profile.position = {1., 1.};
    ContactEvent landed;
    landed.offset = 0;
    landed.role = ContactRole::landing;
    landed.face = geometry.block_top("start").name;
    program.profile.contact_events = {landed};
    const double inf = std::numeric_limits<double>::infinity();
    const Interval open{-inf, inf};
    const SpaceBox state{{x.first, x.second}, open, {z.first, z.second}};
    const SpaceBox unknown{open, open, open};
    Envelopes envelopes;
    envelopes.states = {state, state};
    envelopes.phases = {{state, unknown, unknown}, {state, unknown, unknown}};
    const std::optional<WalkOffFaces> found =
        walk_off_faces(scene, geometry, program, 1, envelopes, geometry.block_top(landing).regions);
    if (!found) return std::nullopt;
    Faces out{*found, {}, found->face};
    for (const ConstraintRow& r : found->options) out.faces.emplace_back(as_text(codec::encode(r.mode)), as_text(codec::encode(r.cmp)));
    return out;
}

using Rows = std::vector<std::pair<std::string, std::string>>;

Value rows_value(const Rows& rows) {
    Array out;
    for (const auto& [mode, cmp] : rows) out.push_back(array({text(mode), text(cmp)}));
    return array(out);
}

TEST(WalkOffFaceTests, LeaveSetsFollowTheLandingDirection) {
    // A footprint x 0..1, z 0..1. Beyond +z (overlapping in x, its centre at +x): +z, then toward the landing (+x)
    // and away (-x); else -z. Diagonal, farther in x: +x and +z, else -x and -z. Overlapping or no landing: the
    // caller's order.
    const Region footprint{0., 0., 1., 1.};
    const std::vector<LeaveFace> mine{{Axis::z, -1}, {Axis::x, 1}, {Axis::x, -1}, {Axis::z, 1}};
    const LeaveSets ahead = leave_sets(footprint, Region{.5, 2., 1.5, 3.}, mine);
    EXPECT_FALSE(ahead.diagonal);
    EXPECT_EQ((std::vector<std::vector<LeaveFace>>{{{Axis::z, 1}, {Axis::x, 1}, {Axis::x, -1}}, {{Axis::z, -1}}}),
              ahead.sets);
    const LeaveSets diagonal = leave_sets(footprint, Region{4., 1.5, 5., 2.5}, mine);
    EXPECT_TRUE(diagonal.diagonal);
    EXPECT_EQ((std::vector<std::vector<LeaveFace>>{{{Axis::x, 1}, {Axis::z, 1}}, {{Axis::x, -1}, {Axis::z, -1}}}),
              diagonal.sets);
    EXPECT_EQ((std::vector<std::vector<LeaveFace>>{mine}), leave_sets(footprint, std::nullopt, mine).sets);
    EXPECT_EQ((std::vector<std::vector<LeaveFace>>{mine}), leave_sets(footprint, Region{.2, .2, .8, .8}, mine).sets);
}

TEST(WalkOffFaceTests, FacesFollowTheLandingDirectionAndSkipBlockedOnes) {
    const Named beyond{{"low", json("[4, -1, 1, 6, 0, 3]")}};
    auto with_blocks = [](Named first, const Named& rest) {
        first.insert(first.end(), rest.begin(), rest.end());
        return first;
    };
    EXPECT_EQ((Rows{{"X", "GE"}, {"Z", "GE"}, {"Z", "LE"}}), faces("low", beyond).value().faces);
    EXPECT_EQ((Rows{{"Z", "GE"}, {"Z", "LE"}}), faces("low", with_blocks({{"wall", json("[2, 0, 0, 3, 3, 2]")}}, beyond)).value().faces);
    EXPECT_EQ((Rows{{"X", "GE"}, {"Z", "GE"}, {"Z", "LE"}}),
              faces("low", with_blocks({{"wall", json("[2, 0, 0, 3, 3, 1]")}}, beyond)).value().faces);
    const Named walls{{"east", json("[2, 0, -1, 3, 3, 3]")}, {"north", json("[-1, 0, 2, 3, 3, 3]")},
                      {"south", json("[-1, 0, -1, 3, 3, 0]")}};
    EXPECT_EQ((Rows{{"X", "LE"}}), faces("low", with_blocks(walls, beyond)).value().faces);
    EXPECT_EQ(Rows{}, faces("low", with_blocks(with_blocks({{"west", json("[-1, 0, -1, 0, 3, 3]")}}, walls), beyond)).value().faces);
    const Named diagonal{{"low", json("[3, -1, 3, 5, 0, 5]")}};
    Faces f = faces("low", diagonal).value();
    EXPECT_TRUE(json_eq(json(R"([[["X", "GE"], ["Z", "GE"]], true])"),
                        array({rows_value(f.faces), boolean(f.result.diagonal)})));
    EXPECT_EQ((Rows{{"X", "LE"}, {"Z", "LE"}}),
              faces("low", with_blocks({walls[0], walls[1]}, diagonal)).value().faces);
    f = faces("floor", {{"floor", json("[-2, -1, -2, 4, 0, 4]")}}, {-1., 3.2}, {-1., 2.6}).value();
    EXPECT_TRUE(json_eq(json(R"([[["Z", "LE"], ["X", "GE"], ["X", "LE"], ["Z", "GE"]], false])"),
                      array({rows_value(f.faces), boolean(f.result.diagonal)})));
    EXPECT_EQ(Rows{}, faces("low", beyond, {.5, 1.5}, {.5, 1.5}).value().faces);
}

TEST(WalkOffFaceTests, ALaterLeaveSetIsTakenWhenThePreferredSidesAreOutOfReach) {
    // Start's player-space top is x, z -.3..2.3. From x -1..0, z .5..1.5 a landing beyond +x prefers +x and the z sides,
    // all out of reach, so the walk-off leaves by -x. Diagonal beyond +x+z from x .5..1.5, z -1..0: +x and +z, then -x
    // and -z, of which only -z is in reach.
    EXPECT_EQ((Rows{{"X", "LE"}}), faces("low", {{"low", json("[4, -1, 1, 6, 0, 3]")}}, {-1., 0.}, {.5, 1.5}).value().faces);
    EXPECT_EQ((Rows{{"Z", "LE"}}), faces("low", {{"low", json("[3, -1, 3, 5, 0, 5]")}}, {.5, 1.5}, {-1., 0.}).value().faces);
}

TEST(WalkOffFaceTests, TheSupportIsTheLaunchComponentAndMustTileARectangle) {
    const Value north = json("[0, -1, 3, 2, 0, 5]");
    EXPECT_EQ("start", faces("low", {{"far", json("[3, 0, 0, 4, 1, 2]")}, {"low", north}}).value().launch);
    const Faces f = faces("low", {{"ext", json("[2, 0, 0, 3, 1, 2]")}, {"low", north}}).value();
    EXPECT_TRUE(json_eq(array({text("ext+start"), real(3 + kHalfWidth)}),
                      array({text(f.launch), value(f.result.region.at(2))})));
    EXPECT_FALSE(faces("low", {{"ext", json("[2, 0, 0, 3, 1, 1]")}, {"low", north}}).has_value());
}

// The gate's proof for the program, appending a run-off's launch-support selection to the program's walkOffs.
Value check_program(InteractionGate& gate, Program& program) {
    auto [proof, selection] = gate.check_program(std::make_shared<const Program>(program), std::nullopt);
    if (selection) {
        std::vector<WalkOff> walk_offs = program.walk_offs.value_or(std::vector<WalkOff>{});
        walk_offs.push_back(std::move(*selection));
        program.walk_offs = std::move(walk_offs);
    }
    return proof ? codec::encode(*proof) : kNull;
}

std::vector<std::int64_t> excluded_inputs(const InteractionGate& gate, const std::optional<std::string>& owner = std::nullopt) {
    std::vector<std::int64_t> out;
    for (const GateExclusion& e : gate.exclusions) {
        if (e.proof.reason == ProofReason::launch_support_not_left && (!owner || e.owner == *owner))
            out.push_back(e.input);
    }
    return out;
}

TEST(WalkOffFaceTests, RunoffSceneWalksOffOnceTheEdgeIsReachable) {
    const Scene scene = prepare_scene(boxes_request(json("[0.5, 1, 0.5]"), json("[0.25, -0.0784000015258789, 0]"), -90,
                                                    {{"start", json("[-2, 0, -2, 1, 1, 2]")}, {"middle", json("[1, -1, -2, 4, 0, 2]")},
                                                     {"goal", json("[6, -1, -1, 7, 0, 1]")}}));
    InteractionGate gate(scene);
    auto choices = [&](const Program& program, bool gated, const std::string& support) {
        std::vector<MovementChoice> out;
        for (MovementChoice& c :
             generate_choices(MovementType::normal, program_context(program, gated ? &gate : nullptr, scene, 30)))
            if (c.terminal_support == support && !c.profile.jump.at(0)) out.push_back(std::move(c));
        return out;
    };
    Program program = empty_program(to_value(scene.initial));
    std::vector<std::vector<std::optional<Program>>> generated;
    std::optional<Program> ungated_runoff;
    for (int k = 0; k < 4; ++k) {
        std::vector<std::optional<Program>> level;
        for (const MovementChoice& c : choices(program, true, "middle")) level.push_back(append_choice(program, c));
        generated.push_back(level);
        if (k == 1) {
            const std::vector<MovementChoice> found = choices(program, false, "middle");
            ASSERT_EQ(1u, found.size());
            ungated_runoff = append_choice(program, found[0]);
        }
        program = append_choice(program, choices(program, false, "start").at(0)).value();
    }
    std::vector<std::size_t> sizes;
    for (const auto& g : generated) sizes.push_back(g.size());
    EXPECT_EQ((std::vector<std::size_t>{0, 0, 0, 1}), sizes);
    std::vector<std::int64_t> inputs = excluded_inputs(gate);
    std::sort(inputs.begin(), inputs.end());
    EXPECT_EQ((std::vector<std::int64_t>{0, 1, 2}), inputs);
    EXPECT_TRUE(json_eq(text("launch_support_not_left"), key(check_program(gate, ungated_runoff.value()), "reason")));
    ASSERT_EQ(1u, generated[3].size());
    Program runoff = generated[3][0].value();
    EXPECT_TRUE(is_null(check_program(gate, runoff)));
    const Value value = to_value(runoff);
    const Array& selections = items(key(value, "walkOffs"));
    ASSERT_EQ(1u, selections.size());
    const Array& rows = items(key(selections[0], "options"));
    ASSERT_EQ(1u, rows.size());
    EXPECT_TRUE(json_eq(array({integer_value(3), text("start"), text("X"), text("GE"), integer_value(3)}),
                      array({key(selections[0], "offset"), key(selections[0], "face"), key(rows[0], "mode"),
                             key(rows[0], "cmp"), key(rows[0], "t1")})));
}

TEST(WalkOffFaceTests, InputZeroCannotLeaveAnInitialSupportOfAnyShape) {
    // Standing on start and ext, an L whose faces the selection cannot express; state 0 is still on it.
    const Scene scene = prepare_scene(boxes_request(json("[0.5, 1, 1.9]"), json("[0.25, -0.0784000015258789, 0]"), -90,
                                                    {{"start", json("[-2, 0, -2, 1, 1, 2]")}, {"ext", json("[0, 0, 2, 1, 1, 3]")},
                                                     {"middle", json("[1, -1, -2, 4, 0, 2]")}, {"goal", json("[6, -1, -1, 7, 0, 1]")}}));
    InteractionGate gate(scene);
    const Program program = empty_program(to_value(scene.initial));
    auto runoffs = [&](InteractionGate* g) {
        std::vector<std::optional<Program>> out;
        for (const MovementChoice& c : generate_choices(MovementType::normal, program_context(program, g, scene, 30)))
            if (c.terminal_support == std::string("middle") && !c.profile.jump.at(0))
                out.push_back(append_choice(program, c));
        return out;
    };
    EXPECT_TRUE(runoffs(&gate).empty());
    EXPECT_EQ((std::vector<std::int64_t>{0}), excluded_inputs(gate));
    const std::vector<std::optional<Program>> found = runoffs(nullptr);
    ASSERT_EQ(1u, found.size());
    Program ungated_runoff = found[0].value();
    const Value proof = check_program(gate, ungated_runoff);
    EXPECT_TRUE(json_eq(array({text("launch_support_not_left"), integer_value(0), text("ext+start")}),
                      array({key(proof, "reason"), key(proof, "input"), key(proof, "face")})));
}

TEST(WalkOffFaceTests, SteppingFlightCasesFromARunOffWaitForTheEdgeToo) {
    Object request = fields(boxes_request(json("[0.5, 1, 0.5]"), json("[0.25, -0.0784000015258789, 0]"), -90,
                                          {{"start", json("[-2, 0, -2, 1, 1, 2]")}, {"middle", json("[1, -1, -2, 2, 0, 2]")},
                                           {"slab", json("[2, -1, -2, 3, 0.5, 2]")}, {"goal", json("[8, -1, -1, 9, 0, 1]")}}));
    put(request, "movementSearch", json(R"({"types": ["normal", "stepping"], "maxInputs": 30})"));
    const Scene scene = prepare_scene(object(request));
    InteractionGate gate(scene);
    Program program = empty_program(to_value(scene.initial));
    std::vector<std::vector<bool>> offered;
    for (int k = 0; k < 4; ++k) {
        std::vector<bool> row;
        for (InteractionGate* g : {static_cast<InteractionGate*>(nullptr), &gate}) {
            bool any = false;
            for (const MovementChoice& c :
                 generate_choices(MovementType::stepping, program_context(program, g, scene, 30)))
                any = any || !c.profile.jump.at(0);
            row.push_back(any);
        }
        offered.push_back(row);
        std::optional<MovementChoice> next;
        for (MovementChoice& c : generate_choices(MovementType::normal, program_context(program, nullptr, scene, 30)))
            if (c.terminal_support == std::string("start") && c.profile.duration == 1) {
                next = std::move(c);
                break;
            }
        program = append_choice(program, next.value()).value();
    }
    EXPECT_EQ((std::vector<std::vector<bool>>{{true, false}, {true, false}, {true, false}, {true, true}}), offered);
    std::vector<std::int64_t> inputs = excluded_inputs(gate, std::string("middle"));
    std::sort(inputs.begin(), inputs.end());
    EXPECT_EQ((std::vector<std::int64_t>{0, 1, 2}), inputs);
}

TEST(WalkOffFaceTests, ADiagonalTieCarriesBothFacingFaces) {
    const Scene scene = prepare_scene(boxes_request(json("[0.5, 1, 0.5]"), json("[0, -0.0784000015258789, 0]"), -45,
                                                    {{"start", json("[-2, 0, -2, 1, 1, 1]")}, {"corner", json("[1.65, -1, 1.65, 4, 0, 4]")},
                                                     {"goal", json("[7, -1, 7, 8, 0, 8]")}}));
    InteractionGate gate(scene);
    Program program = empty_program(to_value(scene.initial));
    auto choices = [&](const std::string& support) {
        std::vector<MovementChoice> out;
        for (MovementChoice& c : generate_choices(MovementType::normal, program_context(program, nullptr, scene, 30)))
            if (c.terminal_support == support && !c.profile.jump.at(0)) out.push_back(std::move(c));
        return out;
    };
    for (int i = 0; i < 6; ++i) program = append_choice(program, choices("start").at(0)).value();
    Program runoff = append_choice(program, choices("corner").at(0)).value();
    const Value proof = check_program(gate, runoff);
    EXPECT_TRUE(is_null(proof)) << dumps(proof, true, false);
    const Value value = to_value(runoff);
    const Array& selections = items(key(value, "walkOffs"));
    ASSERT_EQ(1u, selections.size());
    Array rows;
    for (const Value& r : items(key(selections[0], "options"))) rows.push_back(array({key(r, "mode"), key(r, "cmp")}));
    EXPECT_TRUE(json_eq(json(R"([["X", "GE"], ["Z", "GE"]])"), array(rows)));
    const auto shared = std::make_shared<const Program>(runoff);
    const auto analysis = gate.analysis(shared);
    ASSERT_TRUE(analysis);
    for (const ConstraintRow& row : runoff.walk_offs->at(0).options) {
        const std::optional<DiskScreen> verdict = gate.relaxation(shared, *analysis, scene.objective, {row});
        EXPECT_FALSE(verdict && verdict->outcome == DiskOutcome::infeasible);
    }
}

TEST(WalkOffFaceTests, ARunOffLeavesByAReachableSideAwayFromItsLanding) {
    // `deep` lies far below, diagonal to start past its +x+z corner, and the player starts near start's -z edge moving
    // -z. A walk-off on input 1 reaches neither side facing deep (+x, +z), so it leaves by -z, the side of the opposite
    // pair it reaches, and goes around start as it falls: generation offers it and the screen passes it.
    Object request = fields(boxes_request(json("[-0.5, 1, -2.2]"), json("[0, -0.0784000015258789, -0.25]"), 180,
                                          {{"start", json("[-2, 0, -2, 1, 1, 2]")}, {"deep", json("[3, -31, 3, 6, -30, 6]")},
                                           {"goal", json("[12, -31, 8, 13, -30, 9]")}}));
    put(request, "geometryBounds", json("[-10, -32, -10, 20, 12, 10]"));
    const Scene scene = prepare_scene(object(request));
    InteractionGate gate(scene);
    auto choices = [&](const Program& from, InteractionGate* g, const std::string& support) {
        std::vector<MovementChoice> out;
        for (MovementChoice& c : generate_choices(MovementType::normal, program_context(from, g, scene, 60)))
            if (c.terminal_support == support && !c.profile.jump.at(0)) out.push_back(std::move(c));
        return out;
    };
    Program program = empty_program(to_value(scene.initial));
    std::optional<MovementChoice> stay;  // one grounded tick on start: input 0 cannot leave the initial support
    for (MovementChoice& c : choices(program, nullptr, "start"))
        if (c.profile.duration == 1) {
            stay = std::move(c);
            break;
        }
    program = append_choice(program, stay.value()).value();
    const std::vector<MovementChoice> gated = choices(program, &gate, "deep");
    EXPECT_EQ(1u, gated.size());
    EXPECT_TRUE(excluded_inputs(gate).empty());
    const std::vector<MovementChoice> ungated = choices(program, nullptr, "deep");
    ASSERT_EQ(1u, ungated.size());
    Program runoff = append_choice(program, ungated[0]).value();
    const Value proof = check_program(gate, runoff);
    EXPECT_TRUE(is_null(proof)) << dumps(proof, true, false);
    const Value value = to_value(runoff);
    const Array& selections = items(key(value, "walkOffs"));
    ASSERT_EQ(1u, selections.size());
    Array rows;
    for (const Value& r : items(key(selections[0], "options"))) rows.push_back(array({key(r, "mode"), key(r, "cmp")}));
    EXPECT_TRUE(json_eq(json(R"([["Z", "LE"]])"), array(rows)));
    EXPECT_TRUE(json_eq(array({integer_value(1), text("start")}), array({key(selections[0], "offset"), key(selections[0], "face")})));
}

// The names of the faces of the given blocks in one direction, or in all six without `axis`.
std::set<std::string> faces_of_blocks(const SceneGeometry& geometry, const Scene& scene, const std::set<std::string>& blocks,
                                      std::optional<std::pair<int, std::int64_t>> direction = std::nullopt) {
    std::set<std::string> out;
    for (const Support& b : scene.blocks)
        if (blocks.count(b.id))
            for (int axis = 0; axis < 3; ++axis)
                for (std::int64_t sign : {-1, 1})
                    if (!direction || *direction == std::pair<int, std::int64_t>{axis, sign})
                        for (const Face* f : faces_of(geometry, b.solid_index.value(), axis, sign)) out.insert(f->name);
    return out;
}

TEST(FaceTableTests, FarBlockIsExcludedAndAnAdjacentOneKept) {
    const Scene scene = box_scene(json("[[0, 0, 0, 1, 1, 1], [1, 0, 3, 2, 1, 4], [100, 0, 0, 101, 1, 1], [0, 30, 0, 1, 31, 1]]"),
                                  {{"start", integer_value(1)}, {"near", integer_value(1)}, {"far", integer_value(1)},
                                   {"high", integer_value(31)}});
    const FaceTable& table = scene_geometry(scene).reachable(std::string("start"));
    EXPECT_EQ(faces_of_blocks(scene_geometry(scene), scene, {"start", "near"}), table.reach);
    EXPECT_EQ((std::set<std::string>{"start", "near"}), table.landing);
    EXPECT_TRUE(table.ceiling.empty());
}

TEST(FaceTableTests, AWalkOffReachesLessThanAJump) {
    // From `start` (top 2), `near` (top 1) is 0.4 away and `far` (top 1) about 3.4. A jump's radius (a jump tick, then
    // its rise and fall through top 1) reaches both; a walk-off's (a run tick, then the fall from 2) only `near`.
    const Scene scene = box_scene(json("[[0, 1, 0, 1, 2, 1], [2, 0, 0, 3, 1, 1], [5, 0, 0, 6, 1, 1]]"),
                                  {{"start", integer_value(2)}, {"near", integer_value(1)}, {"far", integer_value(1)}});
    const FaceTable& table = scene_geometry(scene).reachable(std::string("start"));
    EXPECT_EQ((std::set<std::string>{"start", "near", "far"}), table.landing);
    EXPECT_EQ((std::set<std::string>{"start", "near"}), table.walk_off);
}

TEST(FaceTableTests, EachFaceIsTestedAtItsOwnAirtime) {
    // From `start` (top 2), four tops .125 lower (a jump lands on them at airtime 12, radius 5.1; a walk-off at airtime
    // 2, radius .9) and a floor 5 lower (airtime 19, radius 7.9; a walk-off at airtime 12, radius 4.9). Player-space
    // gaps: `near` .8, `mid` 1.9, `far` 5.9, `floor` 5.9. The floor's flight reaches `far`, but its own landing does not.
    const Scene scene = box_scene(json("[[0, 1, 0, 1, 2, 1], [2.4, 0.875, 0, 3.4, 1.875, 1], "
                                       "[-3.5, 0.875, 0, -2.5, 1.875, 1], [0, 0.875, 7.5, 1, 1.875, 8.5], "
                                       "[0, -4, -7.5, 1, -3, -6.5]]"),
                                  {{"start", integer_value(2)}, {"near", real(1.875)}, {"mid", real(1.875)},
                                   {"far", real(1.875)}, {"floor", integer_value(-3)}});
    const FaceTable& table = scene_geometry(scene).reachable(std::string("start"));
    EXPECT_EQ((std::set<std::string>{"start", "near", "mid", "floor"}), table.landing);
    EXPECT_EQ((std::set<std::string>{"start", "near"}), table.walk_off);
    EXPECT_TRUE(table.reach.count("far"));
    EXPECT_EQ(19, table.flight);
}

TEST(FaceTableTests, AnUndersideIsTestedAtTheJumpsHitOnIt) {
    // Undersides .9 above start's top 2 meet the jump's third input (airtime 3, radius 1.5): `lid` .9 away is in the
    // ceiling set, `wide` 2.4 away is not, though the jump's flight (12, radius 5.1) reaches it.
    const Scene scene = box_scene(json("[[0, 1, 0, 1, 2, 1], [2.5, 4.7, 0, 3.5, 5.7, 1], [-4, 4.7, 0, -3, 5.7, 1]]"),
                                  {{"start", integer_value(2)}, {"lid", real(5.7)}, {"wide", real(5.7)}});
    const FaceTable& table = scene_geometry(scene).reachable(std::string("start"));
    EXPECT_EQ((std::set<std::string>{"lid under"}), table.ceiling);
    EXPECT_TRUE(table.reach.count("wide under"));
}

TEST(FaceTableTests, APretendFacesTableIsBuiltFromItsFeetAndAStandingOnesIsTheTopsOwn) {
    // `start` (top 1) and `far` (top 0, the lowest), far placed just inside a jump's reach from feet 2 over start (a
    // pretend face) at its landing airtime from there, which is later than from start's own top.
    auto airtime = [](double feet) {
        const Trace jump = replay(ScalarState{true, feet, false, -kGravity * kYDrag}, 200, true, {}, {}, kVerticalThreshold);
        return first_descent(jump, 0.).value() + 1;
    };
    const std::int64_t standing = airtime(1.), raised = airtime(2.);
    ASSERT_GT(raised, standing);
    // Player-space covers: start's x -.3..1.3; far's from x0 - .3, so the gap is x0 - 1.6.
    const double x0 = 1.6 + reach_radius(Takeoff::jump, raised) - .05;
    const Scene scene = box_scene(array({json("[0, 0, 0, 1, 1, 1]"),
                                         array({real(x0), integer_value(-1), integer_value(0), real(x0 + 1),
                                                integer_value(0), integer_value(1)})}),
                                  {{"start", integer_value(1)}, {"far", integer_value(0)}});
    const SceneGeometry& geometry = scene_geometry(scene);
    const FaceTable& own = geometry.reachable(std::string("start"));
    EXPECT_EQ(standing, own.flight);
    EXPECT_FALSE(own.reach.count("far"));
    EXPECT_FALSE(own.landing.count("far"));
    // A launch standing on its top gets the top's own table whatever feet it carries; so does a pretend face at it.
    EXPECT_EQ(&own, &geometry.reachable(geometry.launch_on("start")));
    EXPECT_EQ(&own, &geometry.reachable(Launch{"start", 2., true}));
    EXPECT_EQ(&own, &geometry.reachable(Launch{"start", 1., false}));
    const FaceTable& pretend = geometry.reachable(Launch{"start", 2., false});
    EXPECT_NE(&own, &pretend);
    EXPECT_EQ(&pretend, &geometry.reachable(Launch{"start", 2., false}));
    EXPECT_EQ(raised, pretend.flight);
    EXPECT_TRUE(pretend.reach.count("far"));
    EXPECT_TRUE(pretend.landing.count("far"));
    EXPECT_TRUE(pretend.walk_off.count("start"));  // the player falls onto the face under the pretend face
}

TEST(FaceTableTests, StepNeighboursAreHigherTopsOneStepAway) {
    // From `low` (top 1), in player space: `step`'s cover meets low's and is 0.5 higher; `wide` is as high but 1.4 away
    // (more than an air tick and a jump tick); `tall` meets it but is 4.6 higher, beyond a tick's fastest fall plus a
    // step; `level` meets it at its height.
    const Scene scene =
        box_scene(json("[[0, 0, 0, 1, 1, 1], [1.5, 0, 0, 2.5, 1.5, 1], [0, 0, 3, 1, 1.5, 4], "
                       "[-1.5, 0, 0, -0.5, 5.6, 1], [0, 0, -2, 1, 1, -1]]"),
                  {{"low", integer_value(1)}, {"step", real(1.5)}, {"wide", real(1.5)}, {"tall", real(5.6)},
                   {"level", integer_value(1)}});
    std::vector<std::string> names;
    for (const Face* f : scene_geometry(scene).face("low").step_neighbours) names.push_back(f->name);
    EXPECT_EQ(std::vector<std::string>{"step"}, names);
}

TEST(FaceTableTests, AMergedLaunchFaceMeasuresFromItsWholeRegions) {
    // A's top merges with B's; `far` is 8.4 from A's box but 1.4 from the merged face.
    const Scene scene = box_scene(json("[[0, 0, 0, 1, 1, 1], [1, 0, 0, 8, 1, 1], [10, 0, 0, 11, 1, 1]]"),
                                  {{"A", integer_value(1)}, {"B", integer_value(1)}, {"far", integer_value(1)}});
    InteractionGate gate(scene);
    const FaceTable& table = gate.geometry().reachable(std::string("A+B"));
    EXPECT_EQ((std::set<std::string>{"A+B", "far"}), table.landing);
    EXPECT_EQ(faces_of_blocks(gate.geometry(), scene, {"A", "B", "far"}), table.reach);
}

TEST(FaceTableTests, Real11ExtendedTableKindsForB5) {
    // Each kind holds faces of the listed blocks: landing their tops, ceiling their undersides, and reach every face of
    // theirs but the two far Z+ sides, whose covers lie beyond the radius, and the faces lying wholly above the jump's
    // peak. Landing and ceiling test each face at its own airtime: b13b's and b18's tops, 1 above b5's, lie beyond the
    // radius of the jump's landing on them (airtime 9), and b8's and b9a/b9b/b10's undersides beyond that of the jump's
    // hit on them; all four are within the longest flight's.
    const Scene scene = prepare_scene(key(standalone_json("cases/real11/extended-anchors.json"), "request"));
    const SceneGeometry& geometry = scene_geometry(scene);
    const FaceTable& table = geometry.reachable(std::string("b5"));
    const std::pair<int, std::int64_t> top{1, 1}, under{1, -1};
    EXPECT_EQ(faces_of_blocks(geometry, scene, {"b5", "b7", "b11", "b12", "b13a"}, top), table.landing);
    EXPECT_EQ(faces_of_blocks(geometry, scene, {"b22"}, under), table.ceiling);
    EXPECT_TRUE(table.reach.count("b10+b9a+b9b under"));
    for (const char* name : {"b13b", "b18"}) {
        const Face& f = geometry.block_top(name);
        EXPECT_FALSE(within_reach(geometry.face("b5"), f, Takeoff::jump, 9)) << name;
        EXPECT_TRUE(table.reach.count(f.name)) << name;
    }
    EXPECT_FALSE(within_reach(geometry.face("b5"), geometry.face("b8 under"), Takeoff::jump, 2));
    EXPECT_TRUE(table.reach.count("b8 under"));
    std::set<std::string> reach = faces_of_blocks(geometry, scene, {"b4", "b5", "b6", "b7", "b8", "b9a", "b9b", "b10", "b11",
                                                                    "b12", "b13a", "b13b", "b14", "b18", "b19", "b20", "b22"});
    for (const char* far : {"b14+b15+b17+b18+b19 Z+", "b20 Z+"}) EXPECT_EQ(1u, reach.erase(far)) << far;
    // A face is in reach by its own lowest point, not its blocks': out of reach above the jump's peak (b5's top 6 plus
    // the rise, about 7.25) are the tops at 7.5 and higher and the side faces whose lower part other blocks cover
    // (lowest exposed point 8.2 to 11).
    for (const char* high : {"b4", "b6", "b8", "b9a", "b9b", "b10", "b14", "b19", "b20", "b22", "b6 Z+", "b8 Z+#2",
                             "b9a Z+", "b10 Z-", "b14 X+", "b14+b15+b17 Z-"})
        EXPECT_EQ(1u, reach.erase(high)) << high;
    EXPECT_EQ(reach, table.reach);
}

TEST(FaceTableTests, Real11HeightEdgesAndRegionMarginsFollowTheCut) {
    const Scene scene = prepare_scene(key(standalone_json("cases/real11/extended-anchors.json"), "request"));
    InteractionGate gate(scene);
    const SceneGeometry& geometry = gate.geometry();
    // b22+b6+b7 Z- as its maximal rectangles [x0, y0, x1, y1]: b7's column from its own bottom to its own top (open
    // height edges), the ones rising from b5's top at feet 6, which hides the face below them (closed), and those from
    // b22's bottom (open). b7's column ends at x 729.7 where b5 hides the face (closed).
    const Face& merged = geometry.face("b22+b6+b7 Z-");
    ASSERT_EQ(5u, merged.cover.size());
    EXPECT_EQ((std::vector<std::array<bool, 4>>{{false, false, true, false}, {false, true, false, false},
                                                 {false, false, false, false}, {false, true, false, false},
                                                 {false, false, false, false}}),
              merged.closed);
    // b14's Z- strip between b13b's top (feet 7) and b10's underside (feet 7.2): both edges hidden by another block.
    const Face& strip = geometry.face("b14 Z-#2");
    ASSERT_EQ(1u, strip.cover.size());
    EXPECT_EQ(7., strip.cover[0][1]);
    EXPECT_EQ((std::vector<std::array<bool, 4>>{{false, true, false, true}}), strip.closed);
    // b18's landing strip between b14 (-x) and b19 (+x): both clipped edges keep the margin inside the cover.
    const Face& b18 = geometry.block_top("b18");
    bool found = false;
    for (const Rect& c : b18.cover)
        for (const Rect& r : b18.regions)
            if (c[0] > 731. && c[2] < 732. && r[0] > 731. && r[2] < 732.) {
                found = true;
                EXPECT_EQ(c[0] + kSolverMargin, r[0]);
                EXPECT_EQ(c[2] - kSolverMargin, r[2]);
            }
    EXPECT_TRUE(found);
}

using test::context;

Value support_value(const MovementChoice& c) {
    return c.terminal_support ? text(*c.terminal_support) : kNull;
}

Value described(const std::vector<std::vector<MovementChoice>>& kinds) {  // [[(profile, terminalSupport)]]
    Array out;
    for (const auto& kind : kinds) {
        Array row;
        for (const MovementChoice& c : kind) row.push_back(array({to_value(c.profile), support_value(c)}));
        out.push_back(array(row));
    }
    return array(out);
}

// The choices generated with a launch face's table are those generated without it, in order, less some whose child
// the screen's required-contact check rejects; returns the faces outside the tables, and counts the nodes launching
// from a pretend face into `pretends` when given.
std::int64_t assert_table_keeps_every_choice(const Scene& scene, const std::vector<Program>& roots,
                                             std::int64_t* pretends = nullptr) {
    std::int64_t removed = 0;
    InteractionGate gate(scene);
    const AnchorScene anchors(scene);
    for (const Program& node : nodes(roots, gate)) {
        const std::optional<Launch> launched = anchors.launch_of(node);
        if (!launched) throw std::invalid_argument("no launch");
        const std::string& owner = launched->face;
        if (pretends) *pretends += !launched->supported;
        const std::vector<std::vector<MovementChoice>> plain = generated(node, gate, std::nullopt);
        const std::vector<std::vector<MovementChoice>> tabled = generated(node, gate, launched);
        for (std::size_t kind = 0; kind < plain.size(); ++kind) {
            std::size_t kept = 0;
            for (const MovementChoice& choice : plain[kind]) {
                if (kept < tabled[kind].size() &&
                    json_eq(described({{choice}}), described({{tabled[kind][kept]}}))) {
                    ++kept;
                    continue;
                }
                std::optional<Program> child = append_choice(node, choice);
                EXPECT_TRUE(child.has_value()) << owner << " " << node.profile.duration;
                if (child)
                    EXPECT_TRUE(gate.required(std::make_shared<const Program>(std::move(*child))).has_value())
                        << owner << " " << node.profile.duration;
            }
            EXPECT_EQ(tabled[kind].size(), kept) << owner << " " << node.profile.duration;
        }
        std::int64_t faces = 0;
        for (int axis = 0; axis < 3; ++axis)
            for (std::int64_t sign : {-1, 1}) faces += static_cast<std::int64_t>(gate.geometry().faces(axis, sign).size());
        removed += faces - static_cast<std::int64_t>(gate.geometry().reachable(*launched).reach.size());
    }
    return removed;
}

using test::stepping_fixture;

std::vector<std::string> stepping_fixture_names() {
    const std::set<std::string> retired{"blip-wall", "corner_blip_up", "corner_blip_up-low"};
    std::vector<std::string> out{"corner_blip", "corner_blip_up"};
    for (const auto& entry : std::filesystem::directory_iterator(std::string(PKC_TEST_FIXTURES) + "/movement/stepping"))
        if (entry.path().extension() == ".json" && !retired.count(entry.path().stem().string()))
            out.push_back(entry.path().stem().string());
    std::sort(out.begin(), out.end());
    return out;
}

TEST(FaceTableTests, TableKeepsEveryReal11Choice) {
    for (const auto& [scene, roots] : real11_inputs()) EXPECT_GT(assert_table_keeps_every_choice(scene, roots), 0);
}

TEST(FaceTableTests, TableKeepsEverySteppingFixtureChoice) {
    std::int64_t pretends = 0;  // nodes after a blip-up, corner blip or corner blip-up, screened from the retained height
    for (const std::string& name : stepping_fixture_names()) {
        SCOPED_TRACE(name);
        const Scene scene = prepare_scene(key(stepping_fixture(name), "request"));
        assert_table_keeps_every_choice(scene, {empty_program(to_value(scene.initial))}, &pretends);
    }
    EXPECT_GT(pretends, 0);
}

TEST(FaceTableTests, TableKeepsEveryChoiceInRandomBoxScenes) {
    test::Random rng(20261118);
    std::int64_t removed = 0;
    for (int index = 0; index < 20; ++index) {
        SCOPED_TRACE(index);
        const Scene scene = prepare_scene(random_box_request(rng));
        removed += assert_table_keeps_every_choice(scene, {empty_program(to_value(scene.initial))});
    }
    EXPECT_GT(removed, 0);
}

TEST(RunTickChoiceTests, WithheldRunTickChoicesAreExactlyTheGroundedNoJumpOnes) {
    std::vector<std::pair<Scene, std::vector<Program>>> cases = real11_inputs();
    for (const std::string& name : stepping_fixture_names()) {
        const Scene scene = prepare_scene(key(stepping_fixture(name), "request"));
        cases.push_back({scene, {empty_program(to_value(scene.initial))}});
    }
    std::set<std::pair<MovementType, std::optional<MovementCase>>> withheld;
    std::int64_t airborne = 0;
    for (const auto& [scene, roots] : cases) {
        InteractionGate gate(scene);
        for (const Program& node : nodes(roots, gate)) {
            const bool grounded = boundary_state(node).on_ground;
            airborne += !grounded;
            for (MovementType kind : {MovementType::normal, MovementType::stepping, MovementType::ceiling}) {
                auto choices = [&](bool run_ticks) {
                    GenerationContext c = context(node, gate);
                    c.run_tick_choices = run_ticks;
                    return generate_choices(kind, c);
                };
                const std::vector<MovementChoice> every = choices(true);
                Array kept, every_values;
                std::vector<const MovementChoice*> dropped;
                for (const MovementChoice& c : every) every_values.push_back(array({to_value(c.profile), support_value(c)}));
                for (std::size_t i = 0; i < every.size(); ++i)
                    if (!grounded || every[i].profile.jump.at(0)) kept.push_back(every_values[i]);
                for (std::size_t i = 0; i < every.size(); ++i)
                    if (!contains(kept, every_values[i])) dropped.push_back(&every[i]);
                Array withheld_choices;
                for (const MovementChoice& c : choices(false)) withheld_choices.push_back(array({to_value(c.profile), support_value(c)}));
                EXPECT_TRUE(json_eq(array(kept), array(withheld_choices)))
                    << codec::enum_name(kind) << " " << node.profile.duration;
                for (const MovementChoice* c : dropped) {
                    for (const CaseEvent& e : c->profile.case_events) withheld.insert({kind, e.movement_case});
                    withheld.insert({kind, std::nullopt});
                }
            }
        }
    }
    EXPECT_GT(airborne, 0);
    const std::set<std::pair<MovementType, std::optional<MovementCase>>> wanted{
        {MovementType::normal, std::nullopt}, {MovementType::stepping, MovementCase::normal_step}};
    EXPECT_TRUE(std::includes(withheld.begin(), withheld.end(), wanted.begin(), wanted.end()));
}

TEST(RunTickChoiceTests, FasterTakeoffRunTicksStopBeforeAFlatJumpCouldLand) {
    ScalarState rest;
    rest.position = 0.;
    rest.velocity = kRestCarry;
    rest.on_ground = true;
    const std::optional<std::int64_t> descent = first_descent(replay(rest, 30, true, {}, {}, 0.), 0.);
    ASSERT_TRUE(descent.has_value());
    EXPECT_EQ(flat_jump_ticks(), *descent + 1);
    EXPECT_EQ((std::pair<std::int64_t, std::int64_t>{12, 11}), (std::pair{flat_jump_ticks(), max_takeoff_run_ticks()}));
}

}  // namespace
}  // namespace pkc
