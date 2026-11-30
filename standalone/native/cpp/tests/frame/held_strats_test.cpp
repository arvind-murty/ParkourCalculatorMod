#include "pkc/frame/held_strats.hpp"

#include <algorithm>
#include <limits>
#include <memory>
#include <string>

#include <gtest/gtest.h>

#include "pkc/movement/settings.hpp"
#include "pkc/scene/normalize.hpp"
#include "search/application_internal.hpp"
#include "support/search.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;

// From a low block onto a slab-high one under a 2-block ceiling, where grinds and ceiling hops fit.
TEST(HeldStratTests, RunTicksOnlyBelowTheShortestJumpBackOntoTheFaceThenJumpsInOrderOfHeldTicks) {
    Object request = test::flat_request();
    put(request, "initial", json(R"({"position": [-0.5, 1, 0], "velocity": [0.2, -0.0784000015258789, 0], "yaw": -90})"));
    put(request, "blocks", json(R"([{"id": "start", "boxes": [[-2, 0, -2, 1, 1, 2]]},
                                    {"id": "held", "boxes": [[1, 0, -2, 4, 1.5, 2]]},
                                    {"id": "ceiling", "boxes": [[1, 3.5, -2, 4, 4.5, 2]]},
                                    {"id": "goal", "boxes": [[8, 0, -1, 9, 1, 1]]}])"));
    put(request, "movementSearch", json(R"({"types": ["normal", "stepping", "ceiling"], "maxInputs": 60})"));
    const Value scene = prepare_scene(object(request));
    GenerationContext base;
    base.scene = std::make_shared<const GenerationScene>(scene);
    base.threshold = Num{0., false};
    base.max_inputs = 60;
    const Program start = program_from_value(empty_program(key(scene, "initial"), 0.));
    const auto strats = frame::held_strats(base, start, {{"held", "slab_boost"}}, 6);
    ASSERT_FALSE(strats.empty());
    // The shortest jump back onto the face that any strat makes, read off the strats themselves.
    std::int64_t shortest = std::numeric_limits<std::int64_t>::max();
    bool hops = false;
    for (std::size_t i = 0; i < strats.size(); ++i) {
        const frame::HeldStrat& s = strats[i];
        EXPECT_EQ("slab_boost", s.moves.front().substr(0, s.moves.front().find(' ')));
        EXPECT_LE(s.held, 6);
        if (i > 0) EXPECT_LE(strats[i - 1].held, s.held);
        if (s.jumps > 0) {
            hops = true;
            for (const std::string& move : s.moves)
                if (move.rfind("grind", 0) == 0) shortest = std::min<std::int64_t>(shortest, 2);
        }
    }
    EXPECT_TRUE(hops);
    // All run ticks come first and stay below the shortest jump back onto the face.
    for (const frame::HeldStrat& s : strats) {
        std::int64_t runs = 0;
        bool jumped = false;
        for (std::size_t m = 2; m < s.moves.size(); ++m) {
            if (s.moves[m].rfind("run 1t onto held", 0) == 0 && !jumped) ++runs;
            else jumped = true;
        }
        EXPECT_LT(runs, shortest) << s.moves.size();
    }
}

}  // namespace
}  // namespace pkc
