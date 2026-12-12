#include "pkc/frame/moves.hpp"

#include <memory>
#include <string>

#include <gtest/gtest.h>

#include "pkc/scene/normalize.hpp"
#include "search/application_internal.hpp"
#include "support/search.hpp"
#include "support/values.hpp"
#include "value_ops.hpp"

namespace pkc {
namespace {

using test::json;

// From a start block toward a slab-high block: a move is named by its case or first input, the sides its outside rows
// enter across and the face it lands on; a grounded program stands on its top face in player space.
TEST(MoveNameTests, MovesAreNamedByCaseSidesAndLandingAndAProgramStandsOnItsFace) {
    Object request = test::flat_request();
    put(request, "initial", json(R"({"position": [-0.5, 1, 0], "velocity": [0.2, -0.0784000015258789, 0], "yaw": -90})"));
    put(request, "blocks", json(R"([{"id": "start", "boxes": [[-2, 0, -2, 1, 1, 2]]},
                                    {"id": "low", "boxes": [[1, 0, -2, 4, 1.5, 2]]},
                                    {"id": "goal", "boxes": [[8, 0, -1, 9, 1, 1]]}])"));
    put(request, "movementSearch", json(R"({"types": ["normal", "stepping"], "maxInputs": 60})"));
    const Scene scene = prepare_scene(object(request));
    GenerationContext context;
    context.scene = std::make_shared<const GenerationScene>(scene);
    context.threshold = 0.;
    context.max_inputs = 60;
    const Program start = empty_program(scene.initial, 0.);
    context.program = std::make_shared<const Program>(start);
    context.state = boundary_state(start);
    bool ran = false, boosted = false;
    for (const MovementType kind : {MovementType::normal, MovementType::stepping})
        for (const MovementChoice& choice : generate_choices(kind, context)) {
            const std::string name = frame::describe(choice);
            if (name == "run 1t onto start") {
                ran = true;
                EXPECT_EQ("run", frame::move_of(choice));
                // The start face in player space, x from -2 less the player's float half width to 1 less it
                // (clipped where the slab-high block begins), each edge inset by the 1e-4 region margin.
                const auto face = frame::face_region(context, *append_choice(start, choice));
                ASSERT_TRUE(face);
                const double half = static_cast<double>(0.6f) / 2;
                EXPECT_NEAR(-2 - half + 1e-4, (*face)[0], 1e-12);
                EXPECT_NEAR(1 - half - 1e-4, (*face)[2], 1e-12);
            }
            if (name == "slab_boost x- 2t onto low") {  // its air tick lands on the slab-high top
                boosted = true;
                EXPECT_EQ("slab_boost", frame::move_of(choice));
                EXPECT_TRUE(frame::face_region(context, *append_choice(start, choice)));
            }
        }
    EXPECT_TRUE(ran);
    EXPECT_TRUE(boosted);
}

}  // namespace
}  // namespace pkc
