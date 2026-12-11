#include "pkc/movement/generation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "gate_internal.hpp"
#include "program_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "search/application_internal.hpp"
#include "support/compiler.hpp"
#include "support/movement.hpp"
#include "support/spatial.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

const double kRestCarry = -kGravity * kYDrag;  // the vertical carry at rest

using test::rest_state;

// The empty program at the context's scalar state, which a context needs as its program.
Program empty_program(const Value& scalar) {
    const Object& s = fields(scalar);
    Object profile = fields(json(R"({"duration": 0, "jump": [], "sneak": [], "ladderTicks": [false], "contacts": [],
        "contactEvents": [], "caseEvents": [], "positionConstraints": [], "generatedUnits": [],
        "landingPhase": "post"})"));
    put(profile, "position", array({at(s, "position")}));
    put(profile, "velocity", array({at(s, "velocity")}));
    put(profile, "grounded", array({at(s, "onGround")}));
    Object program = fields(json(R"({"ladderEvents": [], "movementUnits": [], "terminal": "open",
        "terminalSupport": null, "interactions": 0, "trace": null})"));
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program_from_value(object(program));
}

// The open ceiling choices (maxInputs 20, threshold 0, no gate): a context with no gate reads its own scene.
struct Ceiling {
    std::shared_ptr<const GenerationScene> scene;
    explicit Ceiling(const Value& solids) : scene(std::make_shared<const GenerationScene>(scene_of(solids))) {}
    static Scene scene_of(const Value& solids) {
        Scene scene;
        CollisionScene& collision = scene.collision_scene.emplace();
        for (std::size_t i = 0; i < items(solids).size(); ++i) {
            const Box box = test::box_of(items(solids)[i]);
            collision.solids.push_back(box);
            scene.blocks.push_back(
                {"c" + std::to_string(i), static_cast<std::int64_t>(i), {box[0], box[3], box[2], box[5]}, box[4]});
        }
        scene.ceiling_hits = true;
        scene.geometry = build_scene_geometry(scene);
        return scene;
    }
    GenerationContext context() const {
        GenerationContext c;
        c.program = std::make_shared<const Program>(empty_program(rest_state()));
        c.state = ScalarState{true, 1., false, kRestCarry};
        c.max_inputs = 20;
        c.threshold = 0.;
        c.scene = scene;
        return c;
    }
};

using test::landing_programs;

bool has_ceiling_event(const Program& p) {  // a contact event with role ceiling
    const Value events = key(to_value(p.profile), "contactEvents");
    for (const Value& e : items(events))
        if (json_equal(get_or_null(fields(e), "role"), text("ceiling"))) return true;
    return false;
}

// A wide start block under a ceiling box with the given bottom, the goal out of one jump's reach.
Scene ceiling_scene(const Value& bottom) {
    Object request = fields(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-5, -5, -5, 20, 10, 10],
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0]}, "startBlock": "start",
        "goalBlock": "goal"})"));
    const Value top = value(num(bottom) + 1.);
    put(request, "blocks",
        array({json(R"({"id": "start", "boxes": [[-2, 0, -2, 5, 1, 3]]})"),
               object({{"id", text("ceiling")},
                       {"boxes", array({array({integer_value(-2), bottom, integer_value(-2), integer_value(5), top,
                                               integer_value(3)})})}}),
               json(R"({"id": "goal", "boxes": [[15, 0, 0, 16, 1, 1]]})")}));
    return prepare_scene(object(request));
}

TEST(CeilingProfileTests, ExistingYModelRegeneratesSingleHitAndShorterLanding) {
    for (const Value& bottom : {json("3"), json("3.4"), json("3.9")}) {
        SCOPED_TRACE(canonical_json(bottom));
        const Scene scene = ceiling_scene(bottom);
        std::vector<Program> hits;
        for (const Program& p : landing_programs(scene, MovementType::ceiling, "start"))
            if (has_ceiling_event(p)) hits.push_back(p);
        EXPECT_FALSE(hits.empty());
        if (hits.empty()) continue;  // hits[0] raises, ending the subTest
        const Value profile = to_value(hits[0].profile);
        std::optional<std::int64_t> found;
        for (const Value& e : items(key(profile, "contactEvents")))
            if (json_equal(get_or_null(fields(e), "role"), text("ceiling"))) {
                found = as_int(key(e, "offset"));
                break;
            }
        ASSERT_TRUE(found.has_value());
        const std::size_t hit = static_cast<std::size_t>(*found);
        const auto ordinary = ordinary_jump_profile(1., 1., .005);
        ASSERT_TRUE(ordinary.has_value());
        EXPECT_LT(as_int(key(profile, "duration")), ordinary->first);
        const Array& velocity = items(key(profile, "velocity"));
        const Array& position = items(key(profile, "position"));
        EXPECT_TRUE(json_eq(real(kRestCarry), velocity.at(hit + 1)));
        EXPECT_LT(num(position.at(hit + 2)), num(position.at(hit + 1)));
        std::int64_t upward = 0;
        for (const Value& c : items(key(profile, "contacts"))) upward += num(key(c, "direction")) > 0;
        EXPECT_EQ(1, upward);
        const double plane = num(bottom) - f32(1.8);
        bool below = true, strictly = true;
        for (std::size_t t = 0; t < std::min(hit + 1, position.size()); ++t) below = below && num(position[t]) <= plane;
        for (std::size_t t = hit + 2; t < position.size(); ++t) strictly = strictly && num(position[t]) < plane;
        EXPECT_TRUE(below);
        EXPECT_TRUE(strictly);
    }
    bool any = false;
    for (const Program& p : landing_programs(ceiling_scene(json("5")), MovementType::ceiling, "start"))
        any = any || has_ceiling_event(p);
    EXPECT_FALSE(any);
}

using test::worker;
using test::route_compiler;

TEST(CeilingContactIntegrationTests, GeometryDiscoversBonkAndTheHitRouteSolves) {
    REQUIRE_WORKER();
    const Scene scene = prepare_scene(test::fixture("movement/ceiling-bonk.json"));
    bool jumping = false;
    for (const Program& p : landing_programs(scene, MovementType::normal)) jumping = jumping || p.profile.jump.at(0);
    EXPECT_TRUE(jumping);
    const std::vector<Program> ceiling = landing_programs(scene, MovementType::ceiling);
    const auto bonk = std::find_if(ceiling.begin(), ceiling.end(), has_ceiling_event);
    ASSERT_NE(ceiling.end(), bonk);
    EXPECT_EQ(3, bonk->profile.duration);
    const Route route = compile_program(scene, scene_geometry(scene), *bonk, true);
    const SolveHooks compiler = route_compiler();
    RepairOptions options;
    options.seconds = 15;
    options.candidate_seconds = 1;
    options.retries = 0;
    options.geometry = scene.collision_scene;
    options.faces = scene.geometry;
    const std::vector<ContactCheck> checks = floor_checks(scene, route.profile, nullptr);
    const Value result = to_value(solve_contact_branches(route, route.profile, checks, compiler, options, nullptr));
    ASSERT_TRUE(json_eq(json(R"("feasible")"), key(result, "status"))) << canonical_json(result);
    const Value best = key(result, "best");
    const Value candidate = key(best, "candidate");
    EXPECT_TRUE(json_eq(json("3"), key(key(best, "plan"), "ticks")));
    EXPECT_TRUE(is_truthy(key(key(best, "geometryCheck"), "feasible")));
    bool sprinting = true, collided = false;
    for (const Value& s : items(key(key(candidate, "movement"), "sprinting"))) sprinting = sprinting && is_truthy(s);
    for (const Value& c : items(key(key(candidate, "movement"), "horizontalCollision"))) collided = collided || is_truthy(c);
    EXPECT_TRUE(sprinting);
    EXPECT_FALSE(collided);
    const Value plan = to_value(schedule(route));
    std::optional<std::int64_t> first_up;
    for (const Value& c : items(key(plan, "sceneContacts")))
        if (as_int(key(c, "axis")) == 1 && num(key(c, "direction")) > 0) {
            const std::int64_t state = as_int(key(c, "state"));
            first_up = first_up ? std::min(*first_up, state) : state;
        }
    ASSERT_TRUE(first_up.has_value());
    EXPECT_EQ(1, *first_up);
    EXPECT_TRUE(validate_vertical_schedule(route, route.profile.profile, plan_from_value(plan)).feasible);
    const Value missing = object(with(fields(key(best, "plan")), "sceneContacts", array({})));
    const Object vertical{{"vertical", key(best, "vertical")},
                          {"y", key(candidate, "y")},
                          {"vy", key(candidate, "vy")},
                          {"onGround", key(candidate, "onGround")}};
    EXPECT_FALSE(is_truthy(key(test::geometry_check(to_value(scene.collision_scene.value()), fields(missing),
                                                    fields(candidate), vertical,
                                              compiler, 5),
                               "feasible")));
}

// OpenCeilingTests.choices: the choices with contact events.
std::vector<MovementChoice> choices(const Value& solids, bool region_items = false) {
    Ceiling ceiling(solids);
    GenerationContext c = ceiling.context();
    c.region_items = region_items;
    std::vector<MovementChoice> out;
    for (MovementChoice& choice : generate_choices(MovementType::ceiling, c))
        if (!choice.profile.contact_events.empty()) out.push_back(std::move(choice));
    return out;
}

// The moves leg_class allows along the heading `degrees`.
std::set<Move> leg(double degrees) {
    const double r = degrees * (3.141592653589793 / 180.0);
    return leg_class(std::cos(r), std::sin(r)).allowed;
}

Value offered(const std::optional<Forward>& forward = std::nullopt) {
    Ceiling ceiling(json("[[0, 3, 0, 1, 4, 1]]"));
    GenerationContext c = ceiling.context();
    c.forward = forward;
    if (forward) c.decision_point = std::vector<double>{forward->point[0], forward->point[1]};
    std::vector<std::string> kinds;
    for (const MovementChoice& choice : generate_choices(MovementType::ceiling, c)) {
        std::vector<std::string> entry;
        for (const ConstraintRow& r : choice.profile.position_constraints)
            if (r.name == std::string("grind:outside")) entry.push_back(std::string(codec::enum_name(r.mode)) + (r.cmp == Comparison::greater_equal ? "+" : "-"));
        // A backward variant (O10) is offered for holding, named as such.
        kinds.push_back((choice.backward_verdict ? "backward " : "") + (entry.empty() ? "ceiling" : "grind " + entry[0]));
    }
    std::sort(kinds.begin(), kinds.end());
    Array out;
    for (const std::string& k : kinds) out.push_back(text(k));
    return array(out);
}

Forward forward(double x, double z, const std::set<Move>& allowed) { return Forward{{x, z}, allowed, .3}; }

TEST(OpenCeilingTests, AnOrdinaryDecisionHoldsWhatLiesBehindItAndGrindsEnteredFromBehind) {
    // The ceiling's player-centre region spans x and z [-0.3, 1.3].
    const Value all = json(R"(["ceiling", "grind X+", "grind X-", "grind Z+", "grind Z-"])");
    const Value all_backward = json(
        R"(["backward ceiling", "backward grind X+", "backward grind X-", "backward grind Z+", "backward grind Z-"])");
    EXPECT_TRUE(json_eq(all, offered()));
    // Under the ceiling no side is faced: the leg decides (O12). Along +Z a grind entered from Z+ moves backwards; X
    // entries move sideways. 10 degrees off +Z is still the +Z class.
    const Forward ahead = forward(.5, .5, leg(90));
    const Value z_back = json(R"(["backward grind Z+", "ceiling", "grind X+", "grind X-", "grind Z-"])");
    EXPECT_TRUE(json_eq(z_back, offered(ahead)));
    EXPECT_TRUE(json_eq(z_back, offered(forward(.5, .5, leg(80)))));
    // A +X+Z diagonal allows only +X and +Z: both entries from those sides are backward.
    EXPECT_TRUE(json_eq(json(R"(["backward grind X+", "backward grind Z+", "ceiling", "grind X-", "grind Z-"])"),
                        offered(forward(.5, .5, leg(45)))));
    // 0.7 behind a decision point at z 2: everything is backward.
    EXPECT_TRUE(json_eq(all_backward, offered(forward(.5, 2., ahead.allowed))));
    // Past the Z+ side the decision point faces it whatever the leg: Z- is backward, the X sides held.
    const Value z_front = json(R"(["backward grind Z-", "ceiling", "grind X+", "grind X-", "grind Z+"])");
    EXPECT_TRUE(json_eq(z_front, offered(forward(.5, 1.5, ahead.allowed))));
    // 20 degrees off +X: only -X is back, so a ceiling 1.7 blocks -Z of the decision point is sideways and stays.
    EXPECT_TRUE(json_eq(z_front, offered(forward(.5, 3., leg(20)))));
    // On the diagonal 0.2 back on Z is not behind, 0.5 is.
    EXPECT_TRUE(json_eq(z_front, offered(forward(.5, 1.5, leg(45)))));
    EXPECT_TRUE(json_eq(all_backward, offered(forward(.5, 1.8, leg(45)))));
}

TEST(OpenCeilingTests, TouchingCoplanarCeilingsAreOneChoiceWithBothMembers) {
    const Value boxes = json("[[0, 3, 0, 1, 4, 1], [1, 3, 0, 2, 4, 1]]");
    const std::vector<MovementChoice> found = choices(boxes);
    ASSERT_EQ(1u, found.size());
    const Value profile = to_value(found[0].profile);
    const Array& events = items(key(profile, "contactEvents"));
    ASSERT_EQ(1u, events.size());
    EXPECT_EQ(1u, items(key(events[0], "regions")).size());
    EXPECT_TRUE(json_eq(text("c0+c1 under"), key(events[0], "face")));
}

TEST(OpenCeilingTests, LShapedCeilingIsARegionItemOnlyInsideTheWalk) {
    const Value ceiling = json("[0, 3, 0, 2, 4, 2]"), pillar = json("[2, 0, 1, 3, 6, 2]");
    const std::vector<MovementChoice> walks = choices(array({ceiling, pillar}), true);
    ASSERT_EQ(1u, walks.size());
    const Value walk = to_value(walks[0].profile);
    const Array& events = items(key(walk, "contactEvents"));
    ASSERT_EQ(1u, events.size());
    const Value& event = events[0];
    EXPECT_TRUE(json_eq(array({text("c0 under"), integer_value(2)}),
                      array({key(event, "face"), integer_value(static_cast<std::int64_t>(items(key(event, "regions")).size()))})));
    const Array& entries = items(key(walk, "regionChoices"));
    ASSERT_EQ(1u, entries.size());
    const Value& entry = entries[0];
    EXPECT_TRUE(json_eq(array({key(event, "offset"), text("c0 under")}), array({key(entry, "offset"), key(entry, "face")})));
    EXPECT_EQ(2u, items(key(entry, "options")).size());
    bool all = true;
    for (const Value& rows : items(key(entry, "options")))
        for (const Value& r : items(rows))
            all = all && json_equal(key(r, "t1"), key(event, "offset"));
    EXPECT_TRUE(all);
    const std::vector<MovementChoice> legacies = choices(array({ceiling, pillar}));
    ASSERT_EQ(1u, legacies.size());
    const Value legacy = to_value(legacies[0].profile);
    EXPECT_FALSE(get(fields(legacy), "regionChoices"));
    EXPECT_TRUE(json_eq(key(walk, "contactEvents"), key(legacy, "contactEvents")));
}

}  // namespace
}  // namespace pkc
