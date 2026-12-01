#include "pkc/frame/moves.hpp"

#include <memory>
#include <string>

#include <gtest/gtest.h>

#include "pkc/frame/held_strats.hpp"
#include "pkc/scene/normalize.hpp"
#include "search/application_internal.hpp"
#include "support/search.hpp"
#include "support/values.hpp"
#include "value_ops.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::number;

// From a start block onto a slab-high block in the direction of the target: the slab boost enters the slab across
// its x- side, which the start face reaches past, moving forward, and ends nearer the target, as does every move
// that ends standing on the slab (a step up adds no contact event, so its face comes from its terminal support).
TEST(ChoiceFactTests, ASlabBoostTowardTheTargetEntersForwardFromBehindItsSideAndMakesProgress) {
    Object request = test::flat_request();
    put(request, "initial", json(R"({"position": [-0.5, 1, 0], "velocity": [0.2, -0.0784000015258789, 0], "yaw": -90})"));
    put(request, "blocks", json(R"([{"id": "start", "boxes": [[-2, 0, -2, 1, 1, 2]]},
                                    {"id": "low", "boxes": [[1, 0, -2, 4, 1.5, 2]]},
                                    {"id": "goal", "boxes": [[8, 0, -1, 9, 1, 1]]}])"));
    put(request, "movementSearch", json(R"({"types": ["normal", "stepping"], "maxInputs": 60})"));
    const Value scene = prepare_scene(object(request));
    GenerationContext context;
    context.scene = std::make_shared<const GenerationScene>(scene);
    context.threshold = Num{0., false};
    context.max_inputs = 60;
    // One run tick first, so the state has a ground contact to depart from.
    Program program = program_from_value(empty_program(key(scene, "initial"), 0.));
    auto from = [&](const Program& p) {
        GenerationContext c = context;
        c.program = std::make_shared<const Program>(p);
        c.state = boundary_state(p);
        c.max_inputs = context.max_inputs - p.profile.duration;
        std::vector<MovementChoice> out;
        for (const char* kind : {"normal", "stepping"})
            for (MovementChoice& choice : generate_choices(kind, c)) out.push_back(std::move(choice));
        return out;
    };
    for (const MovementChoice& choice : from(program))
        if (frame::describe(choice) == "run 1t onto start") {
            program = *append_choice(program, choice);
            break;
        }
    ASSERT_EQ(1, program.profile.duration);
    // The route from the start face's centre (x -0.8, see below) straight down x to the target.
    const std::vector<std::array<double, 2>> route{{-0.8, 0.}, {8.5, 0.}};
    bool boosted = false, stood = false;
    for (const MovementChoice& choice : from(program)) {
        const std::optional<Program> child = append_choice(program, choice);
        if (!child) continue;
        const Value facts = frame::choice_facts(context, program, choice, *child, route);
        EXPECT_GE(number(key(facts, "offset")), 0.) << dumps(facts, false, true);
        // Every move that ends standing on the slab (a step up, a jump onto it) ends nearer the target.
        if (json_equal(key(facts, "onto"), text("low"))) {
            stood = true;
            EXPECT_GT(number(key(facts, "progress")), 0.) << frame::describe(choice) << dumps(facts, false, true);
        }
        if (frame::describe(choice) != "slab_boost x- 1t onto air") continue;
        boosted = true;
        EXPECT_EQ("slab_boost", as_text(key(facts, "kind")));
        EXPECT_TRUE(is_truthy(key(facts, "jumps")));
        ASSERT_EQ(1u, items(key(facts, "entries")).size()) << dumps(facts, false, true);
        const Value& entry = items(key(facts, "entries")).at(0);
        EXPECT_EQ("X", as_text(key(entry, "axis")));
        EXPECT_EQ(1, as_int(key(entry, "sign")));
        EXPECT_TRUE(is_truthy(key(entry, "beyond")));
        EXPECT_EQ("forward", as_text(key(entry, "heading")));
        EXPECT_GT(number(key(facts, "progress")), 0.) << dumps(facts, false, true);
        // It heads for the slab (player space x [0.7, 4.3]), whose centre lies 3.3 further along the route.
        EXPECT_NEAR(3.3, number(key(facts, "routeProgress")), 1e-3) << dumps(facts, false, true);
        // In the air after it, the state departs from the slab it heads for: 4.2 short of the target.
        EXPECT_NEAR(4.2, number(key(frame::state_facts(context, *child, route), "gap")), 1e-3);
    }
    EXPECT_TRUE(boosted);
    EXPECT_TRUE(stood);
    // The state after the run tick: it has stood the whole time, on the start face (player space x [-2.3, 0.7], cut
    // where the slab-high block begins: half 1.5 deep toward a target straight down x, 7.8 short of it).
    const Value state = frame::state_facts(context, program, route);
    EXPECT_EQ(1, as_int(key(state, "ticks")));
    EXPECT_EQ(1, as_int(key(state, "groundTicks"))) << dumps(state, false, true);
    EXPECT_EQ(0, as_int(key(state, "airTicks")));
    EXPECT_NEAR(1.5, number(key(state, "depth")), 1e-3) << dumps(state, false, true);
    EXPECT_NEAR(7.8, number(key(state, "gap")), 1e-3) << dumps(state, false, true);
    EXPECT_NEAR(9.3, number(key(state, "routeLeft")), 1e-3) << dumps(state, false, true);
    // After a flat jump back onto the start face: 0 run ticks since, landed from the jump's airtime.
    bool landed = false;
    for (const MovementChoice& choice : from(program)) {
        if (frame::describe(choice) != "jump 12t onto start") continue;
        const Value after = frame::state_facts(context, *append_choice(program, choice), route);
        EXPECT_EQ(0, as_int(key(after, "groundTicks"))) << dumps(after, false, true);
        EXPECT_EQ(12, as_int(key(after, "airTicks"))) << dumps(after, false, true);
        landed = true;
    }
    EXPECT_TRUE(landed);
}

}  // namespace
}  // namespace pkc
