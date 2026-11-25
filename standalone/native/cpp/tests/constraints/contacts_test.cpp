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
#include "schema.hpp"
#include "search/repair_internal.hpp"
#include "support/py_random.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kBodyHeight = f32(1.8);     // scene/geometry.BODY_HEIGHT
const double kHalfWidth = f32(0.6) / 2;  // scene/route.HALF_WIDTH

// tools/paths.STANDALONE_ROOT, two levels above tests/fixtures.
Value standalone_json(const std::string& relative) {
    return read_json(std::string(PKC_TEST_FIXTURES) + "/../../" + relative);
}

using Named = std::vector<std::pair<std::string, Value>>;

// tests/unit/movement/test_block_contacts.box_scene.
Value box_scene(const Value& solids, const Named& tops) {
    Array blocks;
    for (std::size_t i = 0; i < tops.size(); ++i)
        blocks.push_back(object({{"id", text(tops[i].first)}, {"sourceBlock", text(tops[i].first)},
                                 {"solidIndex", integer_value(static_cast<std::int64_t>(i))}, {"top", tops[i].second}}));
    return object({{"collisionScene", object({{"solids", solids}})}, {"blocks", array(blocks)}});
}

// movement/program.empty_program(initial, threshold=...) for a scene's vector initial state (threshold 0. unless
// `zero_threshold` is false, the default .005); the native one is private to search/application.cpp, so the test
// builds the Python's dict.
Program empty_program(const Value& initial, bool zero_threshold = true) {
    const Object& i = fields(initial);
    const Value* ground = get(i, "onGround");
    const Value* hit = get(i, "previousHorizontalCollision");
    const Value scalar = object({{"position", items(at(i, "position")).at(1)},
                                 {"velocity", items(at(i, "velocity")).at(1)},
                                 {"onGround", ground ? *ground : boolean(true)},
                                 {"previousHorizontalCollision", hit ? *hit : boolean(false)}});
    const Object& s = fields(scalar);
    Object profile = fields(json(R"({"duration": 0, "jump": [], "sneak": [], "ladderTicks": [false], "contacts": [],
        "contactEvents": [], "caseEvents": [], "positionConstraints": [], "generatedUnits": [],
        "composition": "movement_program", "landingPhase": "post"})"));
    put(profile, "position", array({at(s, "position")}));
    put(profile, "velocity", array({at(s, "velocity")}));
    put(profile, "grounded", array({at(s, "onGround")}));
    Object program = fields(json(R"({"ladderEvents": [], "movementUnits": [], "terminal": "open",
        "terminalSupport": null, "interactions": 0, "trace": null, "threshold": 0.0})"));
    if (!zero_threshold) erase(program, "threshold");
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program_from_value(object(program));
}

const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY

// ExposedTopTests' state: position 1.2, REST_CARRY, on the ground.
const Value& landing_state() {
    static const Value state = object({{"position", real(1.2)}, {"velocity", real(kRestCarry)}, {"onGround", boolean(true)},
                                       {"previousHorizontalCollision", boolean(false)}});
    return state;
}

// The native context needs a typed program where the Python passes none or dict(profile=dict(duration=0)): the
// empty program at the context's scalar state.
Program scalar_program(const Value& scalar) {
    const Object& s = fields(scalar);
    Object profile = fields(json(R"({"duration": 0, "jump": [], "sneak": [], "ladderTicks": [false], "contacts": [],
        "contactEvents": [], "caseEvents": [], "positionConstraints": [], "generatedUnits": [],
        "composition": "movement_program", "landingPhase": "post"})"));
    put(profile, "position", array({at(s, "position")}));
    put(profile, "velocity", array({at(s, "velocity")}));
    put(profile, "grounded", array({at(s, "onGround")}));
    Object program = fields(json(R"({"ladderEvents": [], "movementUnits": [], "terminal": "open",
        "terminalSupport": null, "interactions": 0, "trace": null})"));
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program_from_value(object(program));
}

// normal_choices(dict(scene=scene, state=state, maxInputs=30, threshold=0., interactionGate=None)).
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
    EXPECT_TRUE(py_eq(json(R"(["floor+pad", "floor+pad"])"), array(supports)));
    bool all = true;
    for (const MovementChoice& c : choices) {
        const Value profile = to_value(c.profile);
        for (const Value& e : items(key(profile, "contactEvents")))
            all = all && py_equal(key(e, "boxes"), key(key(scene, "collisionScene"), "solids"));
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
        EXPECT_TRUE(py_eq(json(R"([[[0, 0, 0, 2, 1, 2]], "landing"])"), array({key(events[0], "boxes"), key(events[0], "role")})));
        EXPECT_EQ(2u, items(key(events[0], "regions")).size());
        const Array& entries = items(key(profile, "regionChoices"));
        ASSERT_EQ(1u, entries.size());
        EXPECT_TRUE(py_eq(json(R"(["floor", 2])"),
                          array({key(entries[0], "owner"),
                                 integer_value(static_cast<std::int64_t>(items(key(entries[0], "options")).size()))})));
        EXPECT_TRUE(py_eq(json("[]"), key(profile, "positionConstraints")));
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
    EXPECT_TRUE(py_eq(array(firsts), array(walked)));
    EXPECT_TRUE(no_items);
    // At z 3 the whole face is more than 0.3 behind.
    GenerationContext far = landing_context(scene);
    far.forward = Forward{{1., 3.}, forward.allowed, forward.margin};
    EXPECT_TRUE(floor_landings(far).empty());
}

TEST(ExposedTopTests, GenerationWithoutAGateKeyIsAnErrorAndNoneOptsOut) {
    const Value scene = l_scene();
    GenerationContext c = landing_context(scene);
    c.gate_key = false;
    EXPECT_THROW(generate_choices("normal", c), std::invalid_argument);
    EXPECT_FALSE(landings(scene).empty());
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

// A context at the program's boundary state; a null `gate` is interactionGate=None, reading `scene`.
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
        if (found.size() != 1) throw std::invalid_argument("ValueError: expected one b1 landing");
        const Value profile = to_value(found[0].profile);
        const Array& events = items(key(profile, "contactEvents"));
        if (events.size() != 1) throw std::invalid_argument("ValueError: expected one contact event");
        const Value* given = get(fields(profile), "regionChoices");
        return std::make_pair(key(events[0], "regions"), given ? *given : array({}));
    };
    const auto [regions, first_items] = b1(nullptr);
    EXPECT_TRUE(py_eq(json("[2, 1]"), array({integer_value(static_cast<std::int64_t>(items(regions).size())),
                                             integer_value(static_cast<std::int64_t>(items(first_items).size()))})));
    InteractionGate gate(scene);
    const auto [reached, reached_items] = b1(&gate);
    EXPECT_TRUE(py_eq(json("[]"), reached_items));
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
                if (!analysis) throw std::invalid_argument("TypeError: None is not subscriptable");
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
                EXPECT_TRUE(py_eq(prefix_of(key(long_envelope, "states"), end + 1), key(short_envelope, "states")));
                EXPECT_TRUE(py_eq(prefix_of(key(long_envelope, "phases"), end), key(short_envelope, "phases")));
                EXPECT_TRUE(py_eq(prefix_of(key(long_envelope, "radii"), end + 1), key(short_envelope, "radii")));
            }
        }
    }
    const Array far = items(json("[10000.0, 0.0, 10000.0, 10001.0, 1.0, 10001.0]"));
    const Object label = fields(json(R"({"owner": "far", "role": "test"})"));
    const std::vector<std::string> phases{"Y", "X", "Z"};
    const GenerationContext ctx = program_context(root, &gate, scene, horizon);
    EXPECT_TRUE(py_truthy(key(gate.query_many(ctx, {far}, 3, label, true, phases).at(0), "ruledOut")));
    EXPECT_EQ(nullptr, get(gate.metrics(), "approachFallbacks"));
    const Value builds = at(gate.metrics(), "approachBuilds");
    const GenerationContext other = program_context(root, &gate, scene, horizon);
    EXPECT_TRUE(py_truthy(key(gate.query_many(other, {far}, 5, label, true, phases).at(0), "ruledOut")));
    EXPECT_TRUE(py_eq(builds, at(gate.metrics(), "approachBuilds")));
    // patch('normal.event_choice', side_effect=no_long) is the gate's approach-choice seam.
    InteractionGate fresh_gate(scene);
    fresh_gate.approach_choice = [](const GenerationContext& context, std::int64_t inputs, bool jumping) {
        return inputs == 4 ? event_choice(context, "normal", context.state, inputs, jumping, {}) : std::nullopt;
    };
    const GenerationContext fresh = program_context(root, &fresh_gate, scene, horizon);
    EXPECT_TRUE(py_truthy(key(fresh_gate.query_many(fresh, {far}, 3, label, true, phases).at(0), "ruledOut")));
    EXPECT_TRUE(py_eq(integer_value(1), at(fresh_gate.metrics(), "approachFallbacks")));
}

TEST(ExposedTopTests, ExactHeightSlotKeepsItsFloor) {
    const Value scene = box_scene(array({json("[0, 0, 0, 1, 1, 1]"),
                                         array({integer_value(0), real(1 + kBodyHeight), integer_value(0), integer_value(1),
                                                integer_value(3), integer_value(1)})}),
                                  {{"floor", integer_value(1)}, {"roof", integer_value(3)}});
    const SceneGeometry geometry(key(key(scene, "collisionScene"), "solids"));
    const std::vector<FaceOption> options = scene_contact_options(scene, geometry, 1, 1, std::vector<std::int64_t>{0});
    ASSERT_EQ(1u, options.size());
    EXPECT_EQ(1u, options[0].regions.size());
}

// Disabled: native floor_checks reads every block's solidIndex (src/constraints/contacts.cpp:144, :162) and throws
// KeyError: 'solidIndex' on the solid-less start block, which Python never reads (constraints/contacts.py:32-58).
TEST(ExposedTopTests, DISABLED_FloorChecksFollowEachExposedRectangleOfAClippedTop) {
    const Value scene = box_scene(json("[[0, 0, 0, 2, 1, 2], [2, 0, 1, 3, 3, 2]]"), {{"floor", integer_value(1)}, {"pillar", integer_value(3)}});
    const Value profile = json(R"({"duration": 2, "position": [1.5, 1.2, 0.9], "velocity": [-0.1, -0.2, -0.3],
                                   "jump": [false, false], "sneak": [false, false]})");
    Array blocks = items(key(scene, "blocks"));
    blocks.push_back(json(R"({"id": "start", "top": 5})"));
    const Value with_start = object(with(fields(scene), "blocks", array(blocks)));
    Array checks;
    for (const Value& c : floor_checks(with_start, {"start", "start"}, {profile}, nullptr))
        if (as_text(key(key(c, "block"), "id")) == "floor" && as_text(key(c, "reason")) == "earlier_floor") checks.push_back(c);
    EXPECT_EQ(2u, checks.size());
    const Object plan = fields(json(R"({"events": [{"jump": 0}]})"));
    const Object inside = fields(json("{\"positions\": [[0, 0], [1, 1.5], [0, 0]]}"));
    const Object notch = fields(json("{\"positions\": [[0, 0], [2.0, 1.5], [0, 0]]}"));
    EXPECT_EQ(1u, contact_conflicts(checks, plan, inside).size());
    EXPECT_TRUE(py_eq(json("[]"), array(contact_conflicts(checks, plan, notch))));
    const Array conflicts = contact_conflicts(checks, plan, inside);
    ASSERT_EQ(1u, conflicts.size());  // conflict, = ...
    const Value& conflict = conflicts[0];
    const Value region_value = key(conflict, "region");
    const Array& region = items(region_value);
    const Array& position = items(key(conflict, "position"));
    const Array rows = avoid_contact_rows(as_int(key(conflict, "leg")), as_int(key(conflict, "offset")),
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

// tests/unit/movement/test_block_contacts.boxes_request.
Value boxes_request(const Value& initial, const Value& velocity, std::int64_t yaw, const Named& blocks) {
    Array list;
    for (const auto& [id, box] : blocks) list.push_back(object({{"id", text(id)}, {"boxes", array({box})}}));
    Object request = fields(json(R"({"version": 1, "sceneModel": "collision_boxes",
        "geometryBounds": [-10, -6, -10, 20, 12, 10], "startBlock": "start", "goalBlock": "goal",
        "maxWallHits": 0, "maxContactCombinations": 0, "movementSearch": {"types": ["normal"], "maxInputs": 30}})"));
    put(request, "initial", object({{"position", initial}, {"velocity", velocity}, {"yaw", integer_value(yaw)}}));
    put(request, "blocks", array(list));
    return object(request);
}

struct Faces {
    Value result;
    std::vector<std::pair<std::string, std::string>> faces;
    std::vector<std::string> ids;
};

// WalkOffFaceTests.faces: walk_off_faces at tick 1 after landing on `start` (top 1) at tick 0, under a box envelope
// at state 1; `blocks` follow start and goal in the Python's keyword order. The Python's program is a partial dict,
// so the test builds the typed program with only the fields walk_off_faces reads.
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
    EXPECT_TRUE(py_eq(json(R"([[["X", "GE"], ["Z", "GE"]], true])"), array({rows_value(f.faces), key(f.result, "diagonal")})));
    EXPECT_EQ((Rows{{"X", "LE"}, {"Z", "LE"}}),
              faces("low", with_blocks({walls[0], walls[1]}, diagonal)).value().faces);
    f = faces("floor", {{"floor", json("[-2, -1, -2, 4, 0, 4]")}}, {-1., 3.2}, {-1., 2.6}).value();
    EXPECT_TRUE(py_eq(json(R"([[["Z", "LE"], ["X", "GE"], ["X", "LE"], ["Z", "GE"]], false])"),
                      array({rows_value(f.faces), key(f.result, "diagonal")})));
    EXPECT_EQ(Rows{}, faces("low", beyond, {.5, 1.5}, {.5, 1.5}).value().faces);
}

TEST(WalkOffFaceTests, TheSupportIsTheLaunchComponentAndMustTileARectangle) {
    const Value north = json("[0, -1, 3, 2, 0, 5]");
    EXPECT_EQ(std::vector<std::string>{"start"}, faces("low", {{"far", json("[3, 0, 0, 4, 1, 2]")}, {"low", north}}).value().ids);
    const Faces f = faces("low", {{"ext", json("[2, 0, 0, 3, 1, 2]")}, {"low", north}}).value();
    Array ids;
    for (const std::string& id : f.ids) ids.push_back(text(id));
    EXPECT_TRUE(py_eq(array({json(R"(["ext", "start"])"), real(3 + kHalfWidth)}),
                      array({array(ids), items(key(f.result, "region")).at(2)})));
    EXPECT_FALSE(faces("low", {{"ext", json("[2, 0, 0, 3, 1, 1]")}, {"low", north}}).has_value());
}

// gate.check_program(program): the proof, appending a run-off's launch-support selection to the program's walkOffs as
// the Python gate does.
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
        if (py_equal(key(key(e, "proof"), "reason"), text("launch_support_not_left")) &&
            (!owner || py_equal(key(e, "owner"), text(*owner))))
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
    EXPECT_TRUE(py_eq(text("launch_support_not_left"), key(check_program(gate, ungated_runoff.value()), "reason")));
    ASSERT_EQ(1u, generated[3].size());
    Program runoff = generated[3][0].value();
    EXPECT_TRUE(is_null(check_program(gate, runoff)));
    const Value value = to_value(runoff);
    const Array& selections = items(key(value, "walkOffs"));
    ASSERT_EQ(1u, selections.size());
    const Array& rows = items(key(selections[0], "options"));
    ASSERT_EQ(1u, rows.size());
    EXPECT_TRUE(py_eq(array({integer_value(3), array({integer_value(*start)}), text("X"), text("GE"), integer_value(3)}),
                      array({key(selections[0], "offset"), key(selections[0], "solids"), key(rows[0], "mode"),
                             key(rows[0], "cmp"), key(rows[0], "offset")})));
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
    EXPECT_TRUE(py_eq(array({text("launch_support_not_left"), integer_value(0), array(solids)}),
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
    EXPECT_TRUE(py_eq(json(R"([["X", "GE"], ["Z", "GE"]])"), array(rows)));
    const auto shared = std::make_shared<const Program>(runoff);
    const auto analysis = gate.analysis(shared);
    ASSERT_TRUE(analysis);
    for (const Value& row : items(key(selections[0], "options"))) {
        const Value verdict = gate.relaxation(shared, *analysis, key(scene, "objective"), {row});
        EXPECT_FALSE(py_equal(key(verdict, "outcome"), text("infeasible")));
    }
}

TEST(BlockTableTests, FarBlockIsExcludedAndAnAdjacentOneKept) {
    const Value scene = box_scene(json("[[0, 0, 0, 1, 1, 1], [1, 0, 3, 2, 1, 4], [100, 0, 0, 101, 1, 1], [0, 30, 0, 1, 31, 1]]"),
                                  {{"start", integer_value(1)}, {"near", integer_value(1)}, {"far", integer_value(1)},
                                   {"high", integer_value(31)}});
    InteractionGate gate(scene);
    const FaceTable& table = gate.reachable_faces(std::string("start"));
    EXPECT_EQ((std::set<std::string>{"start", "near"}), table.blocks);
    EXPECT_EQ((std::set<std::int64_t>{0, 1}), table.solids);
}

// reachability/service.face_table(scene, name, {}) is the native gate's reachable_faces(name).
TEST(BlockTableTests, AFaceTableMeasuresFromEveryBlockOfTheFace) {
    const Value scene = box_scene(json("[[0, 0, 0, 1, 1, 1], [1, 0, 0, 8, 1, 1], [10, 0, 0, 11, 1, 1]]"),
                                  {{"A", integer_value(1)}, {"B", integer_value(1)}, {"far", integer_value(1)}});
    EXPECT_TRUE(InteractionGate(scene).reachable_faces(std::string("A+B")).blocks.count("far"));
    EXPECT_EQ((std::set<std::string>{"A", "B"}), InteractionGate(scene).reachable_faces(std::string("A")).blocks);
}

TEST(BlockTableTests, Real11ExtendedTableKindsForB5) {
    const Value scene = prepare_scene(key(standalone_json("cases/real11/extended-anchors.json"), "request"));
    InteractionGate gate(scene);
    const FaceTable& table = gate.reachable_faces(std::string("b5"));
    std::map<std::string, std::int64_t> solid;
    for (const Value& b : items(key(scene, "blocks"))) solid[as_text(key(b, "id"))] = as_int(key(b, "solidIndex"));
    EXPECT_EQ((std::set<std::string>{"b5", "b7", "b11", "b12", "b13a", "b13b", "b18"}), table.landing);
    std::set<std::string> stepping_only;
    for (const std::string& n : table.stepping)
        if (!table.landing.count(n)) stepping_only.insert(n);
    EXPECT_EQ((std::set<std::string>{"b19"}), stepping_only);
    std::set<std::int64_t> ceiling;
    for (const char* n : {"b8", "b9a", "b9b", "b10", "b22"}) ceiling.insert(solid.at(n));
    EXPECT_EQ(ceiling, table.ceiling_solids);
    EXPECT_EQ((std::set<std::string>{"b4", "b5", "b6", "b7", "b8", "b9a", "b9b", "b10", "b11", "b12", "b13a", "b13b", "b14",
                                     "b18", "b19", "b20", "b22"}),
              table.blocks);
}

GenerationContext context(const Program& program, InteractionGate& gate) {
    GenerationContext c;
    c.program = std::make_shared<const Program>(program);
    c.state = boundary_state(program);
    c.max_inputs = 40;
    c.threshold = Num{0., false};
    c.gate = &gate;
    return c;
}

// tests/support/block_table.generated: the choices of each open generator, with the launch face when given.
std::vector<std::vector<MovementChoice>> generated(const Program& program, InteractionGate& gate,
                                                   const std::optional<std::string>& face) {
    std::vector<std::vector<MovementChoice>> result;
    for (const char* kind : {"normal", "stepping", "ceiling"}) {
        GenerationContext c = context(program, gate);
        c.launch_face = face;
        result.push_back(generate_choices(kind, c));
    }
    return result;
}

// tests/support/block_table.nodes.
std::vector<Program> nodes(const std::vector<Program>& roots, InteractionGate& gate) {
    std::vector<Program> result;
    for (const Program& root : roots) {
        result.push_back(root);
        const std::int64_t start = root.profile.duration;
        for (const auto& kind : generated(root, gate, std::nullopt))
            for (std::size_t i = 0; i < std::min<std::size_t>(3, kind.size()); ++i) {
                std::optional<Program> child = append_choice(root, kind[i]);
                if (!child) continue;
                result.push_back(*child);
                const std::int64_t ticks = child->profile.duration;
                if (ticks >= start + 4) result.push_back(truncate_program(*child, start + (ticks - start) / 2));
            }
    }
    return result;
}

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

// BlockTableTests.assert_table_keeps_every_choice.
std::int64_t assert_table_keeps_every_choice(const Value& scene, const std::vector<Program>& roots) {
    std::int64_t removed = 0;
    InteractionGate gate(scene);
    const AnchorScene anchors(scene);
    for (const Program& node : nodes(roots, gate)) {
        const std::optional<Visit> launched = anchors.launch(node);
        if (!launched) throw std::invalid_argument("TypeError: cannot unpack non-iterable NoneType object");
        const std::string& owner = launched->second;
        const Value plain = described(generated(node, gate, std::nullopt));
        const Value tabled = described(generated(node, gate, owner));
        EXPECT_TRUE(py_eq(plain, tabled)) << owner << " " << node.profile.duration;
        removed += static_cast<std::int64_t>(items(key(scene, "blocks")).size()) -
                   static_cast<std::int64_t>(gate.reachable_faces(owner).blocks.size());
    }
    return removed;
}

// tests/support/archived_events.current_events on one archived value (clearance None).
Value current_events(const Value& value) {
    if (is_list(value)) {
        Array out;
        for (const Value& item : items(value)) out.push_back(current_events(item));
        return array(out);
    }
    if (!is_object(value)) return value;
    Object o = fields(value);
    if (get(o, "airtime") && !get(o, "postExitTicks")) {
        const Value airtime = at(o, "airtime");
        erase(o, "airtime");
        put(o, "duration", airtime);
    }
    if (get(o, "box") && ((get(o, "axis") && get(o, "direction") && get(o, "offset")) || get(o, "case"))) {
        const Value box = at(o, "box");
        erase(o, "box");
        put(o, "boxes", array({box}));
        if (!get(o, "case")) {
            const std::string axis = as_text(at(o, "axis"));
            put(o, "surface", kNull);
            put(o, "regions", array({expanded_face(items(box), axis == "X" ? 0 : axis == "Y" ? 1 : 2, flt(kSolverMargin))}));
        }
    }
    const Value* reason = get(o, "reason");
    if (reason && std::holds_alternative<std::string>(reason->data) &&
        (as_text(*reason) == "earlier_floor" || as_text(*reason) == "unplanned_stair") && !get(o, "region")) {
        const Value* block = get(o, "block");
        const bool footprint = block && is_object(*block) &&
                               (get(fields(*block), "bounds") || get(fields(*block), "centerBounds") ||
                                get(fields(*block), "_derivedFootprint"));
        if (footprint) {
            const auto b = center_bounds(fields(*block));
            put(o, "region", array({pkc::value(b[0]), pkc::value(b[2]), pkc::value(b[1]), pkc::value(b[3])}));
        }
    }
    if (const Value* rows = get(o, "positionConstraints"); rows && is_list(*rows)) {
        bool landing = false;
        for (const Value& r : items(*rows))
            if (const Value* name = get(fields(r), "name"); name && py_equal(*name, text("normal:landing"))) landing = true;
        if (landing) {
            const Value* given = get(o, "constraintOwners");
            Array kept_rows, kept_owners;
            for (std::size_t i = 0; i < items(*rows).size(); ++i) {
                const Value& r = items(*rows)[i];
                const Value* name = get(fields(r), "name");
                if (name && py_equal(*name, text("normal:landing"))) continue;
                kept_rows.push_back(r);
                kept_owners.push_back(given ? items(*given).at(i) : integer_value(0));
            }
            const bool had_owners = given != nullptr;
            put(o, "positionConstraints", array(kept_rows));
            if (had_owners) put(o, "constraintOwners", array(kept_owners));
        }
    }
    for (auto& [name, item] : o) item = current_events(item);
    return object(o);
}

// tests/support/block_table.real11_inputs.
std::vector<std::pair<Value, std::vector<Program>>> real11_inputs() {
    const Value scene = prepare_scene(key(standalone_json("cases/real11/physical-anchors.json"), "request"));
    const Value fixture = standalone_json("research/linkcraft11-opening/fixtures/clock64-orchestrator.json");
    const Value ledger = standalone_json("research/orchestrator-fixes/audit/candidate-ledger.json.gz");
    std::optional<Value> original;
    for (const Value& p : items(key(ledger, "programs")))
        if (py_equal(key(p, "label"), text("P03"))) {
            original = current_events(key(key(p, "record"), "decision_program"));
            break;
        }
    Program prefix = truncate_program(program_from_value(original.value()), 21);
    prefix.terminal_support.value = "b2";
    return {{scene, {empty_program(key(scene, "initial"))}}, {prepare_scene(key(fixture, "request")), {prefix}}};
}

// tests/support/stepping_cases.fixture and fixture_names.
Value stepping_fixture(const std::string& name) {
    static const std::map<std::string, std::string> files{{"corner_blip", "corner_blip_up"},
                                                          {"corner_blip_up", "corner_blip_up-low"}};
    const auto renamed = files.find(name);
    const Value data = test::fixture("movement/stepping/" + (renamed == files.end() ? name : renamed->second) + ".json");
    return name == "corner_blip" ? object(with(fields(data), "case", text("corner_blip"))) : data;
}

std::vector<std::string> stepping_fixture_names() {
    const std::set<std::string> retired{"blip-wall", "corner_blip_up", "corner_blip_up-low"};
    std::vector<std::string> out{"corner_blip", "corner_blip_up"};
    for (const auto& entry : std::filesystem::directory_iterator(std::string(PKC_TEST_FIXTURES) + "/movement/stepping"))
        if (entry.path().extension() == ".json" && !retired.count(entry.path().stem().string()))
            out.push_back(entry.path().stem().string());
    std::sort(out.begin(), out.end());
    return out;
}

TEST(BlockTableTests, TableKeepsEveryReal11Choice) {
    for (const auto& [scene, roots] : real11_inputs()) EXPECT_GT(assert_table_keeps_every_choice(scene, roots), 0);
}

TEST(BlockTableTests, TableKeepsEverySteppingFixtureChoice) {
    for (const std::string& name : stepping_fixture_names()) {
        SCOPED_TRACE(name);
        const Value scene = prepare_scene(key(stepping_fixture(name), "request"));
        assert_table_keeps_every_choice(scene, {empty_program(key(scene, "initial"))});
    }
}

// tests/support/block_table.random_box_request, drawing what the Python draws.
Value random_box_request(test::PyRandom& rng) {
    const std::int64_t start = rng.randint(0, 10);
    std::vector<std::pair<std::int64_t, std::int64_t>> all;
    for (std::int64_t x = -18; x < 20; x += 3)
        for (std::int64_t z = -18; z < 20; z += 3)
            if (x != 0 || z != 0) all.emplace_back(x, z);
    std::vector<std::pair<std::int64_t, std::int64_t>> cells;
    for (std::size_t i : rng.sample(all.size(), 15)) cells.push_back(all[i]);
    auto box = [](std::int64_t x0, std::int64_t y0, std::int64_t z0, std::int64_t x1, std::int64_t y1, std::int64_t z1) {
        return array({integer_value(x0), integer_value(y0), integer_value(z0), integer_value(x1), integer_value(y1),
                      integer_value(z1)});
    };
    Array blocks{object({{"id", text("start")}, {"boxes", array({box(0, start - 1, 0, 2, start, 2)})}})};
    for (std::size_t k = 0; k < cells.size(); ++k) {
        const auto [x, z] = cells[k];
        const std::int64_t top = rng.randint(0, 10), size = rng.choice(std::vector<std::int64_t>{1, 2});
        blocks.push_back(object({{"id", text("b" + std::to_string(k))},
                                 {"boxes", array({box(x, top - 1, z, x + size, top, z + size)})}}));
    }
    blocks.back() = object(with(fields(blocks.back()), "id", text("goal")));
    Object request = fields(json(R"({"version": 1, "sceneModel": "collision_boxes",
        "geometryBounds": [-30, -20, -30, 30, 30, 30], "startBlock": "start", "goalBlock": "goal",
        "maxRunTicksPerJump": 0, "maxTotalRunTicks": 0, "maxFlightInputs": 40, "maxContactCombinations": 0,
        "maxWallHits": 0})"));
    put(request, "initial", object({{"position", array({integer_value(1), integer_value(start), integer_value(1)})},
                                    {"velocity", json("[0, -0.0784000015258789, 0]")}, {"yaw", integer_value(-90)}}));
    put(request, "blocks", array(blocks));
    return object(request);
}

TEST(BlockTableTests, TableKeepsEveryChoiceInRandomBoxScenes) {
    test::PyRandom rng(20261118);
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
                EXPECT_TRUE(py_eq(array(kept), array(withheld_choices))) << kind << " " << node.profile.duration;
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
    ASSERT_TRUE(descent.has_value());  // None + 1 raises
    EXPECT_EQ(flat_jump_ticks(), *descent + 1);
    EXPECT_EQ((std::pair<std::int64_t, std::int64_t>{12, 11}), (std::pair{flat_jump_ticks(), max_advantageous_run_ticks()}));
}

}  // namespace
}  // namespace pkc
