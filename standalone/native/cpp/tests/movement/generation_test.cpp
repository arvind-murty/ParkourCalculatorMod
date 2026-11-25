#include "pkc/movement/generation.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY

// The tests' scalar state: position 1., REST_CARRY, on the ground, no previous horizontal hit.
const Value& rest_state() {
    static const Value state = object({{"position", real(1.)}, {"velocity", real(kRestCarry)}, {"onGround", boolean(true)},
                                       {"previousHorizontalCollision", boolean(false)}});
    return state;
}

// The native context needs a typed program where the Python passes none or dict(profile=dict(duration=0)): the
// empty program (movement/program.empty_program) at the context's scalar state.
Program empty_program(const Value& scalar) {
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

// open_ceiling_choices(dict(scene=scene, state=state, maxInputs=20, threshold=0., ...)) through a native gate on the
// scene, which the decision moved these tests to from interactionGate=None.
struct Ceiling {
    Value scene;
    InteractionGate gate;
    explicit Ceiling(const Value& solids)
        : scene(scene_of(solids)), gate(scene) {}
    static Value scene_of(const Value& solids) {
        Array blocks;
        for (std::size_t i = 0; i < items(solids).size(); ++i)
            blocks.push_back(object({{"id", text("c" + std::to_string(i))},
                                     {"solidIndex", integer_value(static_cast<std::int64_t>(i))}}));
        return object({{"collisionScene", object({{"solids", solids}})}, {"ceilingHits", boolean(true)},
                       {"blocks", array(blocks)}});
    }
    GenerationContext context() {
        GenerationContext c;
        c.program = std::make_shared<const Program>(empty_program(rest_state()));
        c.state = ScalarState{true, Num{1., false}, false, Num{kRestCarry, false}};
        c.max_inputs = 20;
        c.threshold = Num{0., false};
        c.gate = &gate;
        return c;
    }
};

// OpenCeilingTests.choices: the choices with contact events.
std::vector<MovementChoice> choices(const Value& solids, bool region_items = false) {
    Ceiling ceiling(solids);
    GenerationContext c = ceiling.context();
    c.region_items = region_items;
    std::vector<MovementChoice> out;
    for (MovementChoice& choice : generate_choices("ceiling", c))
        if (!choice.profile.contact_events.empty()) out.push_back(std::move(choice));
    return out;
}

// leg(degrees) = leg_class((cos(radians(d)), sin(radians(d))))[1]; math.radians is d * (pi / 180).
std::set<Move> leg(double degrees) {
    const double r = degrees * (3.141592653589793 / 180.0);
    return leg_class(std::cos(r), std::sin(r)).allowed;
}

Value offered(const std::optional<Forward>& forward = std::nullopt) {
    Ceiling ceiling(json("[[0, 3, 0, 1, 4, 1]]"));
    GenerationContext c = ceiling.context();
    c.forward = forward;
    std::vector<std::string> kinds;
    for (const MovementChoice& choice : generate_choices("ceiling", c)) {
        std::vector<std::string> entry;
        for (const PositionConstraint& r : choice.profile.position_constraints)
            if (r.name == std::string("grind:outside")) entry.push_back(r.mode + (r.cmp == "GE" ? "+" : "-"));
        kinds.push_back(entry.empty() ? "ceiling" : "grind " + entry[0]);
    }
    std::sort(kinds.begin(), kinds.end());
    Array out;
    for (const std::string& k : kinds) out.push_back(text(k));
    return array(out);
}

Forward forward(double x, double z, const std::set<Move>& allowed) { return Forward{{x, z}, allowed, Num{.3, false}}; }

TEST(OpenCeilingTests, AnOrdinaryDecisionOffersNothingBehindItAndNoGrindEnteredAgainstItsLeg) {
    EXPECT_TRUE(py_eq(json(R"(["ceiling", "grind X+", "grind X-", "grind Z+", "grind Z-"])"), offered()));
    // The leg runs +Z: a grind entered from Z+ moves backwards; X entries move sideways.
    const Forward ahead = forward(.5, .5, leg(90));
    EXPECT_TRUE(py_eq(json(R"(["ceiling", "grind X+", "grind X-", "grind Z-"])"), offered(ahead)));
    // The ceiling's player-centre region ends at z 1.3, 0.7 behind a decision point at z 2.
    EXPECT_TRUE(py_eq(json("[]"), offered(forward(.5, 2., ahead.allowed))));
    EXPECT_TRUE(py_eq(json(R"(["ceiling", "grind X+", "grind X-", "grind Z-"])"), offered(forward(.5, 1.5, ahead.allowed))));
    // 10 degrees off +Z is still the +Z class.
    EXPECT_TRUE(py_eq(json(R"(["ceiling", "grind X+", "grind X-", "grind Z-"])"), offered(forward(.5, .5, leg(80)))));
    // 20 degrees off +X: only -X is back, so a ceiling 1.7 blocks -Z of the decision point is sideways and stays.
    EXPECT_TRUE(py_eq(json(R"(["ceiling", "grind X-", "grind Z+", "grind Z-"])"), offered(forward(.5, 3., leg(20)))));
    // A +X+Z diagonal allows only +X and +Z: both facing entries go, and 0.5 back on Z is behind, 0.2 is not.
    const Forward diagonal = forward(.5, 1.5, leg(45));
    EXPECT_TRUE(py_eq(json(R"(["ceiling", "grind X-", "grind Z-"])"), offered(diagonal)));
    EXPECT_TRUE(py_eq(json("[]"), offered(forward(.5, 1.8, diagonal.allowed))));
}

TEST(OpenCeilingTests, TouchingCoplanarCeilingsAreOneChoiceWithBothMembers) {
    const Value boxes = json("[[0, 3, 0, 1, 4, 1], [1, 3, 0, 2, 4, 1]]");
    const std::vector<MovementChoice> found = choices(boxes);
    ASSERT_EQ(1u, found.size());
    const Value profile = to_value(found[0].profile);
    const Array& events = items(key(profile, "contactEvents"));
    ASSERT_EQ(1u, events.size());
    EXPECT_TRUE(py_eq(array({boxes, integer_value(1)}),
                      array({key(events[0], "boxes"),
                             integer_value(static_cast<std::int64_t>(items(key(events[0], "regions")).size()))})));
    EXPECT_TRUE(py_eq(text("c0+c1"), key(events[0], "blockId")));
}

TEST(OpenCeilingTests, LShapedCeilingIsARegionItemOnlyInsideTheWalk) {
    const Value ceiling = json("[0, 3, 0, 2, 4, 2]"), pillar = json("[2, 0, 1, 3, 6, 2]");
    const std::vector<MovementChoice> walks = choices(array({ceiling, pillar}), true);
    ASSERT_EQ(1u, walks.size());
    const Value walk = to_value(walks[0].profile);
    const Array& events = items(key(walk, "contactEvents"));
    ASSERT_EQ(1u, events.size());
    const Value& event = events[0];
    EXPECT_TRUE(py_eq(array({array({ceiling}), integer_value(2)}),
                      array({key(event, "boxes"),
                             integer_value(static_cast<std::int64_t>(items(key(event, "regions")).size()))})));
    const Array& entries = items(key(walk, "regionChoices"));
    ASSERT_EQ(1u, entries.size());
    const Value& entry = entries[0];
    EXPECT_TRUE(py_eq(array({key(event, "offset"), text("c0"), key(event, "surface")}),
                      array({key(entry, "offset"), key(entry, "owner"), key(entry, "surface")})));
    EXPECT_EQ(2u, items(key(entry, "options")).size());
    bool all = true;
    for (const Value& rows : items(key(entry, "options")))
        for (const Value& r : items(rows))
            all = all && py_equal(key(r, "offset"), key(event, "offset")) && py_equal(key(r, "leg"), integer_value(0));
    EXPECT_TRUE(all);
    const std::vector<MovementChoice> legacies = choices(array({ceiling, pillar}));
    ASSERT_EQ(1u, legacies.size());
    const Value legacy = to_value(legacies[0].profile);
    EXPECT_FALSE(get(fields(legacy), "regionChoices"));
    EXPECT_TRUE(py_eq(key(walk, "contactEvents"), key(legacy, "contactEvents")));
}

}  // namespace
}  // namespace pkc
