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
    bool boosted = false, stood = false;
    for (const MovementChoice& choice : from(program)) {
        const std::optional<Program> child = append_choice(program, choice);
        if (!child) continue;
        const Value facts = frame::choice_facts(context, program, choice, *child, {8.5, 0.});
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
    }
    EXPECT_TRUE(boosted);
    EXPECT_TRUE(stood);
}

}  // namespace
}  // namespace pkc
