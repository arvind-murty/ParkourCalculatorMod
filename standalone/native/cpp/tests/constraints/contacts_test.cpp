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
#include "gate_internal.hpp"
#include "search/application_internal.hpp"
#include "schema.hpp"
#include "search/repair_internal.hpp"
#include "support/block_table.hpp"
#include "support/movement.hpp"
#include "support/random.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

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

Value box_scene(const Value& solids, const Named& tops) {
    Array blocks;
    for (std::size_t i = 0; i < tops.size(); ++i)
        blocks.push_back(object({{"id", text(tops[i].first)}, {"solidIndex", integer_value(static_cast<std::int64_t>(i))}, {"top", tops[i].second}}));
    return object({{"collisionScene", object({{"solids", solids}})}, {"blocks", array(blocks)}});
}

// ---- FloorContactTests

Value descending_scene() {
    return json(R"({"version": 1, "sceneModel": "support_planes",
        "initial": {"position": [0.5, 2, 0.5], "velocity": [0, -0.0784000015258789, 0]},
        "startBlock": "start", "goalBlock": "goal",
        "blocks": [{"id": "start", "bounds": [0, 1, 0, 1], "top": 2}, {"id": "goal", "bounds": [2, 3, 0, 1], "top": 1}]})");
}

// The ordinary jump profile between the two tops with the default threshold.
Value ordinary_jump_profile(std::int64_t source_top, std::int64_t target_top) {
    return ordinary_jump_profile_value(Num{static_cast<double>(source_top), true},
                                       Num{static_cast<double>(target_top), true}, Num{.005, false});
}

std::vector<std::string> check_blocks(const Array& checks) {  // each check's block id
    std::vector<std::string> out;
    for (const Value& c : checks) out.push_back(as_text(key(key(c, "block"), "id")));
    return out;
}

TEST(FloorContactTests, HigherIntermediateFloorIsCheckedEvenIfItIsNotInTheRoute) {
    Object scene = fields(prepare_scene(descending_scene()));
    Array blocks = items(at(scene, "blocks"));
    blocks.push_back(json(R"({"id": "unselected", "bounds": [5, 6, 0, 1], "top": 2.5})"));
    put(scene, "blocks", array(blocks));
    const Value profile = ordinary_jump_profile(2, 1);
    ASSERT_FALSE(is_null(profile));
    const std::vector<std::string> ids = check_blocks(floor_checks(object(scene), fields(profile), nullptr));
    EXPECT_NE(std::find(ids.begin(), ids.end(), "unselected"), ids.end());
    EXPECT_EQ(std::find(ids.begin(), ids.end(), "goal"), ids.end());
}

TEST(FloorContactTests, EqualHeightLandingDoesNotForbidTheSelectedFloor) {
    Object request = fields(descending_scene());
    Array blocks = items(at(request, "blocks"));
    blocks.at(1) = object(with(fields(blocks.at(1)), "top", integer_value(2)));
    put(request, "blocks", array(blocks));
    const Value scene = prepare_scene(object(request));
    const Value original = scene;
    const Value profile = ordinary_jump_profile(2, 2);
    ASSERT_FALSE(is_null(profile));
    EXPECT_TRUE(json_eq(json("[]"), array(floor_checks(scene, fields(profile), nullptr))));
    EXPECT_TRUE(json_eq(original, scene));  // floor_checks takes the scene by const reference
}

// ---- floor contacts

// The descending scene as collision boxes.
Value descending_collision_scene(double goal_top = 1, const Array& extra = {}) {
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

Program run_off(const Value& scene) {  // the first normal landing program with no jump
    for (const Program& p : test::landing_programs(scene, "normal"))
        if (std::none_of(p.profile.jump.begin(), p.profile.jump.end(), [](bool j) { return j; })) return p;
    throw std::out_of_range("no run-off");
}

Program ordinary_jump(const Value& scene) {  // the first normal landing program jumping at once in one unit
    for (const Program& p : test::landing_programs(scene, "normal"))
        if (p.profile.jump.at(0) && items(key(to_value(p), "movementUnits")).size() == 1) return p;
    throw std::out_of_range("no ordinary jump");
}

Value profile_of(const Program& p) { return to_value(p.profile); }

TEST(FloorContactTests, RunoffChecksTheDepartureFloorOnItsFirstInput) {
    const Value scene = descending_collision_scene();
    bool found = false;
    for (const Value& c : floor_checks(scene, fields(profile_of(run_off(scene))), nullptr))
        if (as_text(key(c, "reason")) == "earlier_floor" && as_text(key(key(c, "block"), "id")) == "start" &&
            json_equal(key(c, "offset"), integer_value(0)))
            found = true;
    EXPECT_TRUE(found);
}

TEST(FloorContactTests, NoJumpFirstMovementUsesItsOwnStepEligibility) {
    const Value scene = descending_collision_scene(1, {json(R"({"id": "low_step", "boxes": [[3, 1.25, 0, 4, 2.25, 1]]})")});
    const auto stair = [](const Array& checks) {
        return std::any_of(checks.begin(), checks.end(), [](const Value& c) {
            return as_text(key(key(c, "block"), "id")) == "low_step" && as_text(key(c, "reason")) == "unplanned_stair";
        });
    };
    EXPECT_TRUE(stair(floor_checks(scene, fields(profile_of(run_off(scene))), nullptr)));
    EXPECT_FALSE(stair(floor_checks(scene, fields(profile_of(ordinary_jump(scene))), nullptr)));
}

TEST(FloorContactTests, OrdinaryProfileMustAvoidAnUnplannedFirstMovementStairCancel) {
    Value scene = descending_collision_scene(2.5);
    const Value ordinary = profile_of(ordinary_jump(scene));
    const Array checks = floor_checks(scene, fields(ordinary), nullptr);
    Array described;
    for (const Value& c : checks) described.push_back(array({key(c, "reason"), key(c, "offset")}));
    EXPECT_TRUE(json_eq(json(R"([["unplanned_stair", 1]])"), array(described)));
    scene = object(with(fields(scene), "stairBoost", boolean(false)));
    EXPECT_TRUE(json_eq(array(checks), array(floor_checks(scene, fields(ordinary), nullptr))));
    const std::vector<Program> stairs = test::landing_programs(scene, "stepping", "goal", std::set<std::string>{"slab_boost"});
    ASSERT_FALSE(stairs.empty());
    EXPECT_TRUE(json_eq(json("[]"), array(floor_checks(scene, fields(profile_of(stairs[0])), nullptr))));
}

TEST(FloorContactTests, DescendingProfileMustMissTheDepartureFloorBeforeTheLowerTarget) {
    const Value scene = descending_collision_scene();
    const Value compiled = compile_program(scene, scene_geometry(scene), ordinary_jump(scene), true);
    const Array checks = floor_checks(scene, fields(key(compiled, "profile")), nullptr);
    Array described;
    for (const Value& c : checks) described.push_back(array({key(key(c, "block"), "id"), key(c, "offset")}));
    EXPECT_TRUE(json_eq(json(R"([["start", 11]])"), array(described)));
    const Value plan = schedule(key(compiled, "route"));
    Array positions(static_cast<std::size_t>(as_int(key(plan, "ticks")) + 1), json("[10, 10]"));
    positions.at(11) = json("[0.5, 0.5]");
    const Array conflicts = contact_conflicts(checks, {{"positions", array(positions)}});
    ASSERT_EQ(1u, conflicts.size());
    const Value& conflict = conflicts[0];
    EXPECT_TRUE(json_eq(json("11"), key(conflict, "state")));
    const Value region = key(conflict, "region");
    const Array& position = items(key(conflict, "position"));
    const Array rows = avoid_contact_rows(as_int(key(conflict, "offset")),
                                          as_text(key(conflict, "reason")), as_text(key(key(conflict, "block"), "id")),
                                          items(region), num(position.at(0)).value, num(position.at(1)).value);
    std::set<std::pair<std::string, std::string>> kinds;
    bool placed = true;
    for (const Value& r : rows) {
        kinds.insert({as_text(key(r, "mode")), as_text(key(r, "cmp"))});
        placed = placed && json_equal(key(r, "t1"), integer_value(11));
    }
    EXPECT_EQ((std::set<std::pair<std::string, std::string>>{{"X", "LE"}, {"X", "GE"}, {"Z", "LE"}, {"Z", "GE"}}), kinds);
    EXPECT_TRUE(placed);
    positions.at(11) = json("[2, 0.5]");
    EXPECT_TRUE(contact_conflicts(checks, {{"positions", array(positions)}}).empty());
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
GenerationContext landing_context(const Value& scene) {
    GenerationContext c;
    c.program = std::make_shared<const Program>(scalar_program(landing_state()));
    c.state = ScalarState{true, Num{1.2, false}, false, Num{kRestCarry, false}};
    c.max_inputs = 30;
    c.threshold = Num{0., false};
    c.scene = std::make_shared<const GenerationScene>(scene);
    return c;
}

std::vector<MovementChoice> floor_landings(GenerationContext c) {
    std::vector<MovementChoice> out;
    for (MovementChoice& choice : generate_choices("normal", c))
        if (choice.terminal_support.value == std::string("floor")) out.push_back(std::move(choice));
    return out;
}

// ExposedTopTests.landings with no extra context keys.
std::vector<MovementChoice> landings(const Value& scene) {
    return floor_landings(landing_context(scene));
}

Value l_scene() {
    return box_scene(json("[[0, 0, 0, 2, 1, 2], [2, 0, 1, 3, 3, 2]]"), {{"floor", integer_value(1)}, {"pillar", integer_value(3)}});
}

TEST(ExposedTopTests, AMergedFaceGetsOneLandingPerApproach) {
    // floor and pad are flush at one height: one face, named for both, carrying both boxes.
    const Value scene = box_scene(json("[[0, 0, 0, 2, 1, 2], [2, 0, 0, 4, 1, 2]]"), {{"floor", integer_value(1)}, {"pad", integer_value(1)}});
    const std::vector<MovementChoice> choices = generate_choices("normal", landing_context(scene));
    Array supports;
    for (const MovementChoice& c : choices) supports.push_back(c.terminal_support.value ? text(*c.terminal_support.value) : kNull);
    EXPECT_TRUE(json_eq(json(R"(["floor+pad", "floor+pad"])"), array(supports)));
    bool all = true;
    for (const MovementChoice& c : choices) {
        const Value profile = to_value(c.profile);
        for (const Value& e : items(key(profile, "contactEvents")))
            all = all && json_equal(key(e, "boxes"), key(key(scene, "collisionScene"), "solids"));
    }
    EXPECT_TRUE(all);
}

TEST(ExposedTopTests, LandingNextToATallerNeighbourIsTheClippedL) {
    const Value scene = l_scene();
    GenerationContext c = landing_context(scene);
    c.region_items = true;
    const std::vector<MovementChoice> walk = floor_landings(c);
    EXPECT_FALSE(walk.empty());
    for (const MovementChoice& choice : walk) {
        const Value profile = to_value(choice.profile);
        const Array& events = items(key(profile, "contactEvents"));
        ASSERT_EQ(1u, events.size());
        EXPECT_TRUE(json_eq(json(R"([[[0, 0, 0, 2, 1, 2]], "landing"])"), array({key(events[0], "boxes"), key(events[0], "role")})));
        EXPECT_EQ(2u, items(key(events[0], "regions")).size());
        const Array& entries = items(key(profile, "regionChoices"));
        ASSERT_EQ(1u, entries.size());
        EXPECT_TRUE(json_eq(json(R"(["floor", 2])"),
                          array({key(entries[0], "owner"),
                                 integer_value(static_cast<std::int64_t>(items(key(entries[0], "options")).size()))})));
        EXPECT_TRUE(json_eq(json("[]"), key(profile, "positionConstraints")));
    }
    bool none = true;
    for (const MovementChoice& choice : landings(scene)) none = none && !choice.profile.region_choices.has_value();
    EXPECT_TRUE(none);
}

TEST(ExposedTopTests, AnOrdinaryDecisionKeepsOnlyTheRectanglesItReachesWithoutGoingBack) {
    const Value scene = l_scene();
    Array regions;
    for (const MovementChoice& c : landings(scene)) {
        const Value profile = to_value(c.profile);
        regions.push_back(key(items(key(profile, "contactEvents")).at(0), "regions"));
    }
    bool pairs = !regions.empty();
    for (const Value& r : regions) pairs = pairs && items(r).size() == 2;
    EXPECT_TRUE(pairs);
    // The leg runs +Z; the L's short rectangle ends at z 0.7, 0.8 behind a decision point at z 1.5.
    const Forward forward{{1., 1.5}, leg_class(0., 1.).allowed, Num{.3, false}};
    GenerationContext c = landing_context(scene);
    c.forward = forward;
    c.region_items = true;
    const std::vector<MovementChoice> walk = floor_landings(c);
    Array walked, firsts;
    bool no_items = true;
    for (const MovementChoice& w : walk) {
        const Value profile = to_value(w.profile);
        walked.push_back(key(items(key(profile, "contactEvents")).at(0), "regions"));
        no_items = no_items && !w.profile.region_choices.has_value();
    }
    for (const Value& r : regions) firsts.push_back(array({items(r).at(0)}));
    EXPECT_TRUE(json_eq(array(firsts), array(walked)));
    EXPECT_TRUE(no_items);
    // At z 3 the whole face is more than 0.3 behind.
    GenerationContext far = landing_context(scene);
    far.forward = Forward{{1., 3.}, forward.allowed, forward.margin};
    EXPECT_TRUE(floor_landings(far).empty());
}

TEST(ExposedTopTests, ADepartedBlockGetsNoLanding) {
    const Value scene = l_scene();
    EXPECT_FALSE(landings(scene).empty());
    GenerationContext no_floor = landing_context(scene);
    no_floor.feet_allowed_fn = [](const std::string& name) { return name != "floor"; };
    EXPECT_TRUE(floor_landings(no_floor).empty());
    GenerationContext no_pillar = landing_context(scene);
    no_pillar.feet_allowed_fn = [](const std::string& name) { return name != "pillar"; };
    EXPECT_FALSE(floor_landings(no_pillar).empty());
}

// A context at the program's boundary state; a null `gate` means no gate, reading `scene`.
GenerationContext program_context(const Program& program, InteractionGate* gate, const Value& scene, std::int64_t max_inputs) {
    GenerationContext c;
    c.program = std::make_shared<const Program>(program);
    c.state = boundary_state(program);
    c.max_inputs = max_inputs;
    c.threshold = Num{0., false};
    c.gate = gate;
    if (!gate) c.scene = std::make_shared<const GenerationScene>(scene);
    return c;
}

TEST(ExposedTopTests, Real11RunTickLandingDropsTheRectangleItCannotReach) {
    const Value scene = prepare_scene(key(standalone_json("cases/real11/physical-anchors.json"), "request"));
    const Program program = empty_program(key(scene, "initial"), false);
    auto b1 = [&](InteractionGate* gate) {
        GenerationContext c = program_context(program, gate, scene, 8);
        c.region_items = true;
        std::vector<MovementChoice> found;
        for (MovementChoice& choice : generate_choices("normal", c))
            if (choice.terminal_support.value == std::string("b1")) found.push_back(std::move(choice));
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
    EXPECT_GE(num(items(items(reached).at(0)).at(0)).value, 742.3);
}

TEST(ExposedTopTests, OneLongApproachAnswersEveryShorterApproachExactly) {
    const Value scene = prepare_scene(key(standalone_json("cases/real11/physical-anchors.json"), "request"));
    const Program root = empty_program(key(scene, "initial"));
    const std::int64_t horizon = 24;
    InteractionGate gate(scene);
    std::optional<MovementChoice> landed;
    for (MovementChoice& c : generate_choices("normal", program_context(root, nullptr, scene, horizon)))
        if (c.terminal_support.value == std::string("b1")) {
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
                const std::optional<MovementChoice> choice = event_choice(ctx, "normal", ctx.state, inputs, jumping, {});
                if (!choice) throw std::invalid_argument("append_choice(prefix, None)");
                std::optional<Program> child = append_choice(prefix, *choice);
                if (!child) throw std::invalid_argument("gate.envelopes(None)");
                const auto analysis = gate.analysis(std::make_shared<const Program>(std::move(*child)));
                if (!analysis) throw std::invalid_argument("no analysis");
                return analysis->envelopes;
            };
            auto prefix_of = [](const Value& list, std::int64_t n) {
                const Array& all = items(list);
                return array(Array(all.begin(), all.begin() + std::min<std::int64_t>(n, static_cast<std::int64_t>(all.size()))));
            };
            const Value long_envelope = envelope(horizon);
            for (const std::int64_t inputs : std::vector<std::int64_t>{1, 5, 12, horizon - 1}) {
                const Value short_envelope = envelope(inputs);
                const std::int64_t end = start + inputs;
                EXPECT_TRUE(json_eq(prefix_of(key(long_envelope, "states"), end + 1), key(short_envelope, "states")));
                EXPECT_TRUE(json_eq(prefix_of(key(long_envelope, "phases"), end), key(short_envelope, "phases")));
                EXPECT_TRUE(json_eq(prefix_of(key(long_envelope, "radii"), end + 1), key(short_envelope, "radii")));
            }
        }
    }
    const Array far = items(json("[10000.0, 0.0, 10000.0, 10001.0, 1.0, 10001.0]"));
    const Object label = fields(json(R"({"owner": "far", "role": "test"})"));
    const std::vector<std::string> phases{"Y", "X", "Z"};
    const GenerationContext ctx = program_context(root, &gate, scene, horizon);
    EXPECT_TRUE(is_truthy(key(gate.query_many(ctx, {far}, 3, label, true, phases).at(0), "ruledOut")));
    EXPECT_EQ(nullptr, get(gate.metrics(), "approachFallbacks"));
    const Value builds = at(gate.metrics(), "approachBuilds");
    const GenerationContext other = program_context(root, &gate, scene, horizon);
    EXPECT_TRUE(is_truthy(key(gate.query_many(other, {far}, 5, label, true, phases).at(0), "ruledOut")));
    EXPECT_TRUE(json_eq(builds, at(gate.metrics(), "approachBuilds")));
    // The gate's approach-choice seam refuses long approaches.
    InteractionGate fresh_gate(scene);
    fresh_gate.approach_choice = [](const GenerationContext& context, std::int64_t inputs, bool jumping) {
        return inputs == 4 ? event_choice(context, "normal", context.state, inputs, jumping, {}) : std::nullopt;
    };
    const GenerationContext fresh = program_context(root, &fresh_gate, scene, horizon);
    EXPECT_TRUE(is_truthy(key(fresh_gate.query_many(fresh, {far}, 3, label, true, phases).at(0), "ruledOut")));
    EXPECT_TRUE(json_eq(integer_value(1), at(fresh_gate.metrics(), "approachFallbacks")));
}

TEST(ExposedTopTests, ExactHeightSlotKeepsItsFloor) {
    const Value scene = box_scene(array({json("[0, 0, 0, 1, 1, 1]"),
                                         array({integer_value(0), real(1 + kBodyHeight), integer_value(0), integer_value(1),
                                                integer_value(3), integer_value(1)})}),
                                  {{"floor", integer_value(1)}, {"roof", integer_value(3)}});
    const SceneGeometry geometry = scene_geometry(scene);
    const std::vector<const Face*> floors = geometry.faces_of(0, 1, 1);
    ASSERT_EQ(1u, floors.size());
    EXPECT_EQ(1u, floors[0]->regions.size());
}

TEST(ExposedTopTests, FloorChecksFollowEachExposedRectangleOfAClippedTop) {
    const Value scene = box_scene(json("[[0, 0, 0, 2, 1, 2], [2, 0, 1, 3, 3, 2]]"), {{"floor", integer_value(1)}, {"pillar", integer_value(3)}});
    const Value profile = json(R"({"duration": 2, "position": [1.5, 1.2, 0.9], "velocity": [-0.1, -0.2, -0.3],
                                   "jump": [false, false], "sneak": [false, false]})");
    const Value toward_pillar = object(with(fields(scene), "goalFace", text("pillar")));  // a target the floor is not
    Array checks;
    for (const Value& c : floor_checks(toward_pillar, fields(profile), nullptr))
        if (as_text(key(key(c, "block"), "id")) == "floor" && as_text(key(c, "reason")) == "earlier_floor") checks.push_back(c);
    EXPECT_EQ(2u, checks.size());
    const Object inside = fields(json("{\"positions\": [[0, 0], [1, 1.5], [0, 0]]}"));
    const Object notch = fields(json("{\"positions\": [[0, 0], [2.0, 1.5], [0, 0]]}"));
    EXPECT_EQ(1u, contact_conflicts(checks, inside).size());
    EXPECT_TRUE(json_eq(json("[]"), array(contact_conflicts(checks, notch))));
    const Array conflicts = contact_conflicts(checks, inside);
    ASSERT_EQ(1u, conflicts.size());  // conflict, = ...
    const Value& conflict = conflicts[0];
    const Value region_value = key(conflict, "region");
    const Array& region = items(region_value);
    const Array& position = items(key(conflict, "position"));
    const Array rows = avoid_contact_rows(as_int(key(conflict, "offset")),
                                          as_text(key(conflict, "reason")), as_text(key(key(conflict, "block"), "id")),
                                          region, num(position.at(0)).value, num(position.at(1)).value);
    std::set<std::tuple<std::string, std::string, double>> found;
    for (const Value& r : rows) found.insert({as_text(key(r, "mode")), as_text(key(r, "cmp")), num(key(r, "rhs")).value});
    const auto edge = [&](std::size_t i) { return num(region.at(i)).value; };
    const std::set<std::tuple<std::string, std::string, double>> expected{
        {"X", "LE", edge(0) - kSolverMargin}, {"X", "GE", edge(2) + kSolverMargin},
        {"Z", "LE", edge(1) - kSolverMargin}, {"Z", "GE", edge(3) + kSolverMargin}};
    EXPECT_EQ(expected, found);
}

using test::boxes_request;

struct Faces {
    Value result;
    std::vector<std::pair<std::string, std::string>> faces;
    std::vector<std::string> ids;
};

// walk_off_faces at tick 1 after landing on `start` (top 1) at tick 0, under a box envelope at state 1; `blocks`
// follow start and goal in order. The program has only the fields walk_off_faces reads.
std::optional<Faces> faces(const std::string& landing, const Named& blocks, std::pair<double, double> x = {-9., 9.},
                           std::pair<double, double> z = {-9., 9.}) {
    Named all{{"start", json("[0, 0, 0, 2, 1, 2]")}, {"goal", json("[8, -1, 8, 9, 0, 9]")}};
    all.insert(all.end(), blocks.begin(), blocks.end());
    const Value scene = prepare_scene(boxes_request(json("[1, 1, 1]"), json("[0, -0.0784000015258789, 0]"), 0, all));
    const Value& solids = key(key(scene, "collisionScene"), "solids");
    const Array& scene_blocks = items(key(scene, "blocks"));
    std::int64_t start = -1;
    for (const Value& b : scene_blocks)
        if (as_text(key(b, "id")) == "start") {
            start = as_int(key(b, "solidIndex"));
            break;
        }
    Program program;
    program.profile.grounded = {true, true};
    program.profile.ladder_ticks = {false, false};
    program.profile.position = {whole(1), whole(1)};
    ContactEvent landed;
    landed.offset = 0;
    landed.role = "landing";
    Box box;
    for (std::size_t a = 0; a < 6; ++a) box[a] = num(items(items(solids).at(start)).at(a));
    landed.boxes = std::vector<Box>{box};
    program.profile.contact_events = {landed};
    const Value state = object({{"X", array({real(x.first), real(x.second)})}, {"Z", array({real(z.first), real(z.second)})}});
    const double inf = std::numeric_limits<double>::infinity();
    const Value phase = object({{"Y", object(with(fields(state), "Y", array({real(-inf), real(inf)})))}});
    const Value envelopes = object({{"states", array({state, state})}, {"phases", array({phase, phase})}});
    Array landing_boxes;
    for (const Value& b : scene_blocks)
        if (as_text(key(b, "id")) == landing) landing_boxes.push_back(items(solids).at(as_int(key(b, "solidIndex"))));
    const std::optional<Value> found =
        walk_off_faces(scene, SceneGeometry(solids), program, 1, envelopes, array(landing_boxes));
    if (!found) return std::nullopt;
    Faces out{*found, {}, {}};
    for (const Value& r : items(key(*found, "options"))) out.faces.emplace_back(as_text(key(r, "mode")), as_text(key(r, "cmp")));
    for (const Value& b : scene_blocks)
        if (contains(items(key(*found, "solids")), key(b, "solidIndex"))) out.ids.push_back(as_text(key(b, "id")));
    std::sort(out.ids.begin(), out.ids.end());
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
    const std::array<double, 4> footprint{0., 0., 1., 1.};
    const std::vector<LeaveFace> mine{{"Z", -1}, {"X", 1}, {"X", -1}, {"Z", 1}};
    const LeaveSets ahead = leave_sets(footprint, std::array<double, 4>{.5, 2., 1.5, 3.}, mine);
    EXPECT_FALSE(ahead.diagonal);
    EXPECT_EQ((std::vector<std::vector<LeaveFace>>{{{"Z", 1}, {"X", 1}, {"X", -1}}, {{"Z", -1}}}), ahead.sets);
    const LeaveSets diagonal = leave_sets(footprint, std::array<double, 4>{4., 1.5, 5., 2.5}, mine);
    EXPECT_TRUE(diagonal.diagonal);
    EXPECT_EQ((std::vector<std::vector<LeaveFace>>{{{"X", 1}, {"Z", 1}}, {{"X", -1}, {"Z", -1}}}), diagonal.sets);
    EXPECT_EQ((std::vector<std::vector<LeaveFace>>{mine}), leave_sets(footprint, std::nullopt, mine).sets);
    EXPECT_EQ((std::vector<std::vector<LeaveFace>>{mine}),
              leave_sets(footprint, std::array<double, 4>{.2, .2, .8, .8}, mine).sets);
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
    EXPECT_TRUE(json_eq(json(R"([[["X", "GE"], ["Z", "GE"]], true])"), array({rows_value(f.faces), key(f.result, "diagonal")})));
    EXPECT_EQ((Rows{{"X", "LE"}, {"Z", "LE"}}),
              faces("low", with_blocks({walls[0], walls[1]}, diagonal)).value().faces);
    f = faces("floor", {{"floor", json("[-2, -1, -2, 4, 0, 4]")}}, {-1., 3.2}, {-1., 2.6}).value();
    EXPECT_TRUE(json_eq(json(R"([[["Z", "LE"], ["X", "GE"], ["X", "LE"], ["Z", "GE"]], false])"),
                      array({rows_value(f.faces), key(f.result, "diagonal")})));
    EXPECT_EQ(Rows{}, faces("low", beyond, {.5, 1.5}, {.5, 1.5}).value().faces);
}

TEST(WalkOffFaceTests, TheSupportIsTheLaunchComponentAndMustTileARectangle) {
    const Value north = json("[0, -1, 3, 2, 0, 5]");
    EXPECT_EQ(std::vector<std::string>{"start"}, faces("low", {{"far", json("[3, 0, 0, 4, 1, 2]")}, {"low", north}}).value().ids);
    const Faces f = faces("low", {{"ext", json("[2, 0, 0, 3, 1, 2]")}, {"low", north}}).value();
    Array ids;
    for (const std::string& id : f.ids) ids.push_back(text(id));
    EXPECT_TRUE(json_eq(array({json(R"(["ext", "start"])"), real(3 + kHalfWidth)}),
                      array({array(ids), items(key(f.result, "region")).at(2)})));
    EXPECT_FALSE(faces("low", {{"ext", json("[2, 0, 0, 3, 1, 1]")}, {"low", north}}).has_value());
}

// The gate's proof for the program, appending a run-off's launch-support selection to the program's walkOffs.
Value check_program(InteractionGate& gate, Program& program) {
    auto [proof, selection] = gate.check_program(std::make_shared<const Program>(program), kNull);
    if (!is_null(selection)) {
        Object v = fields(to_value(program));
        const Value* walk_offs = get(v, "walkOffs");
        Array all = walk_offs ? items(*walk_offs) : Array{};
        all.push_back(selection);
        put(v, "walkOffs", array(all));
        program = program_from_value(object(v));
    }
    return proof;
}

std::vector<std::int64_t> excluded_inputs(const InteractionGate& gate, const std::optional<std::string>& owner = std::nullopt) {
    std::vector<std::int64_t> out;
    for (const Value& e : gate.exclusions)
        if (json_equal(key(key(e, "proof"), "reason"), text("launch_support_not_left")) &&
            (!owner || json_equal(key(e, "owner"), text(*owner))))
            out.push_back(as_int(key(e, "input")));
    return out;
}

TEST(WalkOffFaceTests, RunoffSceneWalksOffOnceTheEdgeIsReachable) {
    const Value scene = prepare_scene(boxes_request(json("[0.5, 1, 0.5]"), json("[0.25, -0.0784000015258789, 0]"), -90,
                                                    {{"start", json("[-2, 0, -2, 1, 1, 2]")}, {"middle", json("[1, -1, -2, 4, 0, 2]")},
                                                     {"goal", json("[6, -1, -1, 7, 0, 1]")}}));
    std::optional<std::int64_t> start;
    for (const Value& b : items(key(scene, "blocks")))
        if (as_text(key(b, "id")) == "start") {
            start = as_int(key(b, "solidIndex"));
            break;
        }
    ASSERT_TRUE(start);
    InteractionGate gate(scene);
    auto choices = [&](const Program& program, bool gated, const std::string& support) {
        std::vector<MovementChoice> out;
        for (MovementChoice& c : generate_choices("normal", program_context(program, gated ? &gate : nullptr, scene, 30)))
            if (c.terminal_support.value == support && !c.profile.jump.at(0)) out.push_back(std::move(c));
        return out;
    };
    Program program = empty_program(key(scene, "initial"));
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
    EXPECT_TRUE(json_eq(array({integer_value(3), array({integer_value(*start)}), text("X"), text("GE"), integer_value(3)}),
                      array({key(selections[0], "offset"), key(selections[0], "solids"), key(rows[0], "mode"),
                             key(rows[0], "cmp"), key(rows[0], "t1")})));
}

TEST(WalkOffFaceTests, InputZeroCannotLeaveAnInitialSupportOfAnyShape) {
    // Standing on start and ext, an L whose faces the selection cannot express; state 0 is still on it.
    const Value scene = prepare_scene(boxes_request(json("[0.5, 1, 1.9]"), json("[0.25, -0.0784000015258789, 0]"), -90,
                                                    {{"start", json("[-2, 0, -2, 1, 1, 2]")}, {"ext", json("[0, 0, 2, 1, 1, 3]")},
                                                     {"middle", json("[1, -1, -2, 4, 0, 2]")}, {"goal", json("[6, -1, -1, 7, 0, 1]")}}));
    std::vector<std::int64_t> standing;
    for (const Value& b : items(key(scene, "blocks")))
        if (as_text(key(b, "id")) == "start" || as_text(key(b, "id")) == "ext") standing.push_back(as_int(key(b, "solidIndex")));
    std::sort(standing.begin(), standing.end());
    InteractionGate gate(scene);
    const Program program = empty_program(key(scene, "initial"));
    auto runoffs = [&](InteractionGate* g) {
        std::vector<std::optional<Program>> out;
        for (const MovementChoice& c : generate_choices("normal", program_context(program, g, scene, 30)))
            if (c.terminal_support.value == std::string("middle") && !c.profile.jump.at(0)) out.push_back(append_choice(program, c));
        return out;
    };
    EXPECT_TRUE(runoffs(&gate).empty());
    EXPECT_EQ((std::vector<std::int64_t>{0}), excluded_inputs(gate));
    const std::vector<std::optional<Program>> found = runoffs(nullptr);
    ASSERT_EQ(1u, found.size());
    Program ungated_runoff = found[0].value();
    const Value proof = check_program(gate, ungated_runoff);
    Array solids;
    for (std::int64_t s : standing) solids.push_back(integer_value(s));
    EXPECT_TRUE(json_eq(array({text("launch_support_not_left"), integer_value(0), array(solids)}),
                      array({key(proof, "reason"), key(proof, "input"), key(proof, "solids")})));
}

TEST(WalkOffFaceTests, SteppingFlightCasesFromARunOffWaitForTheEdgeToo) {
    Object request = fields(boxes_request(json("[0.5, 1, 0.5]"), json("[0.25, -0.0784000015258789, 0]"), -90,
                                          {{"start", json("[-2, 0, -2, 1, 1, 2]")}, {"middle", json("[1, -1, -2, 2, 0, 2]")},
                                           {"slab", json("[2, -1, -2, 3, 0.5, 2]")}, {"goal", json("[8, -1, -1, 9, 0, 1]")}}));
    put(request, "movementSearch", json(R"({"types": ["normal", "stepping"], "maxInputs": 30})"));
    const Value scene = prepare_scene(object(request));
    InteractionGate gate(scene);
    Program program = empty_program(key(scene, "initial"));
    std::vector<std::vector<bool>> offered;
    for (int k = 0; k < 4; ++k) {
        std::vector<bool> row;
        for (InteractionGate* g : {static_cast<InteractionGate*>(nullptr), &gate}) {
            bool any = false;
            for (const MovementChoice& c : generate_choices("stepping", program_context(program, g, scene, 30)))
                any = any || !c.profile.jump.at(0);
            row.push_back(any);
        }
        offered.push_back(row);
        std::optional<MovementChoice> next;
        for (MovementChoice& c : generate_choices("normal", program_context(program, nullptr, scene, 30)))
            if (c.terminal_support.value == std::string("start") && c.profile.duration == 1) {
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
    const Value scene = prepare_scene(boxes_request(json("[0.5, 1, 0.5]"), json("[0, -0.0784000015258789, 0]"), -45,
                                                    {{"start", json("[-2, 0, -2, 1, 1, 1]")}, {"corner", json("[1.5, -1, 1.5, 4, 0, 4]")},
                                                     {"goal", json("[7, -1, 7, 8, 0, 8]")}}));
    InteractionGate gate(scene);
    Program program = empty_program(key(scene, "initial"));
    auto choices = [&](const std::string& support) {
        std::vector<MovementChoice> out;
        for (MovementChoice& c : generate_choices("normal", program_context(program, nullptr, scene, 30)))
            if (c.terminal_support.value == support && !c.profile.jump.at(0)) out.push_back(std::move(c));
        return out;
    };
    for (int i = 0; i < 4; ++i) program = append_choice(program, choices("start").at(0)).value();
    Program runoff = append_choice(program, choices("corner").at(0)).value();
    EXPECT_TRUE(is_null(check_program(gate, runoff)));
    const Value value = to_value(runoff);
    const Array& selections = items(key(value, "walkOffs"));
    ASSERT_EQ(1u, selections.size());
    Array rows;
    for (const Value& r : items(key(selections[0], "options"))) rows.push_back(array({key(r, "mode"), key(r, "cmp")}));
    EXPECT_TRUE(json_eq(json(R"([["X", "GE"], ["Z", "GE"]])"), array(rows)));
    const auto shared = std::make_shared<const Program>(runoff);
    const auto analysis = gate.analysis(shared);
    ASSERT_TRUE(analysis);
    for (const Value& row : items(key(selections[0], "options"))) {
        const Value verdict = gate.relaxation(shared, *analysis, key(scene, "objective"), {row});
        EXPECT_FALSE(json_equal(key(verdict, "outcome"), text("infeasible")));
    }
}

// The names of the faces of the given blocks in one direction, or in all six without `axis`.
std::set<std::string> faces_of_blocks(const SceneGeometry& geometry, const Value& scene, const std::set<std::string>& blocks,
                                      std::optional<std::pair<int, std::int64_t>> direction = std::nullopt) {
    std::set<std::string> out;
    for (const Value& b : items(key(scene, "blocks")))
        if (blocks.count(as_text(key(b, "id"))))
            for (int axis = 0; axis < 3; ++axis)
                for (std::int64_t sign : {-1, 1})
                    if (!direction || *direction == std::pair<int, std::int64_t>{axis, sign})
                        for (const Face* f : geometry.faces_of(as_int(key(b, "solidIndex")), axis, sign)) out.insert(f->name);
    return out;
}

TEST(FaceTableTests, FarBlockIsExcludedAndAnAdjacentOneKept) {
    const Value scene = box_scene(json("[[0, 0, 0, 1, 1, 1], [1, 0, 3, 2, 1, 4], [100, 0, 0, 101, 1, 1], [0, 30, 0, 1, 31, 1]]"),
                                  {{"start", integer_value(1)}, {"near", integer_value(1)}, {"far", integer_value(1)},
                                   {"high", integer_value(31)}});
    InteractionGate gate(scene);
    const FaceTable& table = gate.reachable_faces(std::string("start"));
    EXPECT_EQ(faces_of_blocks(gate.geometry(), scene, {"start", "near"}), table.reach);
    EXPECT_EQ((std::set<std::string>{"start", "near"}), table.landing);
    EXPECT_EQ(table.landing, table.stepping);
    EXPECT_TRUE(table.ceiling.empty());
}

TEST(FaceTableTests, AMergedLaunchFaceMeasuresFromItsWholeRegions) {
    // A's top merges with B's; `far` is 8.4 from A's box but 1.4 from the merged face.
    const Value scene = box_scene(json("[[0, 0, 0, 1, 1, 1], [1, 0, 0, 8, 1, 1], [10, 0, 0, 11, 1, 1]]"),
                                  {{"A", integer_value(1)}, {"B", integer_value(1)}, {"far", integer_value(1)}});
    InteractionGate gate(scene);
    const FaceTable& table = gate.reachable_faces(std::string("A+B"));
    EXPECT_EQ((std::set<std::string>{"A+B", "far"}), table.landing);
    EXPECT_EQ(faces_of_blocks(gate.geometry(), scene, {"A", "B", "far"}), table.reach);
}

TEST(FaceTableTests, Real11ExtendedTableKindsForB5) {
    // Each kind holds the faces of the blocks the block table held: landing, stepping and ceiling their tops and
    // undersides, reach every face of theirs but the two far Z+ sides, whose covers lie beyond the radius, and the
    // faces lying wholly above the jump's peak.
    const Value scene = prepare_scene(key(standalone_json("cases/real11/extended-anchors.json"), "request"));
    InteractionGate gate(scene);
    const SceneGeometry& geometry = gate.geometry();
    const FaceTable& table = gate.reachable_faces(std::string("b5"));
    const std::pair<int, std::int64_t> top{1, 1}, under{1, -1};
    EXPECT_EQ(faces_of_blocks(geometry, scene, {"b5", "b7", "b11", "b12", "b13a", "b13b", "b18"}, top), table.landing);
    EXPECT_EQ(faces_of_blocks(geometry, scene, {"b5", "b7", "b11", "b12", "b13a", "b13b", "b18", "b19"}, top),
              table.stepping);
    EXPECT_EQ(faces_of_blocks(geometry, scene, {"b8", "b9a", "b9b", "b10", "b22"}, under), table.ceiling);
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
    const Value scene = prepare_scene(key(standalone_json("cases/real11/extended-anchors.json"), "request"));
    InteractionGate gate(scene);
    const SceneGeometry& geometry = gate.geometry();
    auto at = [](const Value& rect, std::size_t i) { return num(items(rect).at(i)).value; };
    // b22+b6+b7 Z-: b7's strip runs from its own bottom to its own top (open), b6's from b5's top, which hides the face
    // below it (closed), to its own top, and b22's from its own bottom to its own top.
    const Face& merged = geometry.face("b22+b6+b7 Z-");
    ASSERT_EQ(3u, merged.cover.size());
    EXPECT_EQ((std::vector<std::array<bool, 2>>{{false, false}, {true, false}, {false, false}}), merged.closed);
    // b14's Z- strip between b13b's top (feet 7) and b10's underside (feet 7.2): both edges hidden by another block.
    const Face& strip = geometry.face("b14 Z-#2");
    ASSERT_EQ(1u, strip.cover.size());
    EXPECT_EQ(7., at(strip.cover[0], 1));
    EXPECT_EQ((std::vector<std::array<bool, 2>>{{true, true}}), strip.closed);
    // b18's landing strip between b14 (-x) and b19 (+x): both clipped edges keep the margin inside the cover.
    const Face& b18 = geometry.block_top("b18");
    bool found = false;
    for (const Value& c : b18.cover)
        for (const Value& r : b18.regions)
            if (at(c, 0) > 731. && at(c, 2) < 732. && at(r, 0) > 731. && at(r, 2) < 732.) {
                found = true;
                EXPECT_EQ(at(c, 0) + kSolverMargin, at(r, 0));
                EXPECT_EQ(at(c, 2) - kSolverMargin, at(r, 2));
            }
    EXPECT_TRUE(found);
}

using test::context;

Value support_value(const MovementChoice& c) {
    return c.terminal_support.value ? text(*c.terminal_support.value) : kNull;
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

// Every choice generated without a launch face is also generated with its table; returns the faces outside the tables.
std::int64_t assert_table_keeps_every_choice(const Value& scene, const std::vector<Program>& roots) {
    std::int64_t removed = 0;
    InteractionGate gate(scene);
    const AnchorScene anchors(scene);
    for (const Program& node : nodes(roots, gate)) {
        const std::optional<Visit> launched = anchors.launch(node);
        if (!launched) throw std::invalid_argument("no launch");
        const std::string& owner = launched->second;
        const Value plain = described(generated(node, gate, std::nullopt));
        const Value tabled = described(generated(node, gate, owner));
        EXPECT_TRUE(json_eq(plain, tabled)) << owner << " " << node.profile.duration;
        std::int64_t faces = 0;
        for (int axis = 0; axis < 3; ++axis)
            for (std::int64_t sign : {-1, 1}) faces += static_cast<std::int64_t>(gate.geometry().faces(axis, sign).size());
        removed += faces - static_cast<std::int64_t>(gate.reachable_faces(owner).reach.size());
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
    for (const std::string& name : stepping_fixture_names()) {
        SCOPED_TRACE(name);
        const Value scene = prepare_scene(key(stepping_fixture(name), "request"));
        assert_table_keeps_every_choice(scene, {empty_program(key(scene, "initial"))});
    }
}

TEST(FaceTableTests, TableKeepsEveryChoiceInRandomBoxScenes) {
    test::Random rng(20261118);
    std::int64_t removed = 0;
    for (int index = 0; index < 20; ++index) {
        SCOPED_TRACE(index);
        const Value scene = prepare_scene(random_box_request(rng));
        removed += assert_table_keeps_every_choice(scene, {empty_program(key(scene, "initial"))});
    }
    EXPECT_GT(removed, 0);
}

TEST(RunTickChoiceTests, WithheldRunTickChoicesAreExactlyTheGroundedNoJumpOnes) {
    std::vector<std::pair<Value, std::vector<Program>>> cases = real11_inputs();
    for (const std::string& name : stepping_fixture_names()) {
        const Value scene = prepare_scene(key(stepping_fixture(name), "request"));
        cases.push_back({scene, {empty_program(key(scene, "initial"))}});
    }
    std::set<std::pair<std::string, std::optional<std::string>>> withheld;
    std::int64_t airborne = 0;
    for (const auto& [scene, roots] : cases) {
        InteractionGate gate(scene);
        for (const Program& node : nodes(roots, gate)) {
            const bool grounded = boundary_state(node).on_ground;
            airborne += !grounded;
            for (const std::string kind : {"normal", "stepping", "ceiling"}) {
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
                EXPECT_TRUE(json_eq(array(kept), array(withheld_choices))) << kind << " " << node.profile.duration;
                for (const MovementChoice* c : dropped) {
                    for (const CaseEvent& e : c->profile.case_events) withheld.insert({kind, e.movement_case});
                    withheld.insert({kind, std::nullopt});
                }
            }
        }
    }
    EXPECT_GT(airborne, 0);
    const std::set<std::pair<std::string, std::optional<std::string>>> wanted{{"normal", std::nullopt},
                                                                               {"stepping", "normal_step"}};
    EXPECT_TRUE(std::includes(withheld.begin(), withheld.end(), wanted.begin(), wanted.end()));
}

TEST(RunTickChoiceTests, AdvantageousRunTicksStopBeforeAFlatJumpCouldLand) {
    ScalarState rest;
    rest.position = flt(0.);
    rest.velocity = flt(kRestCarry);
    rest.on_ground = true;
    const std::optional<std::int64_t> descent = first_descent(replay(rest, 30, true, {}, {}, flt(0.)), 0.);
    ASSERT_TRUE(descent.has_value());
    EXPECT_EQ(flat_jump_ticks(), *descent + 1);
    EXPECT_EQ((std::pair<std::int64_t, std::int64_t>{12, 11}), (std::pair{flat_jump_ticks(), max_advantageous_run_ticks()}));
}

}  // namespace
}  // namespace pkc
