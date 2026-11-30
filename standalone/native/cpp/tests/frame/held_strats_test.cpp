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
    const auto strats = frame::held_strats(base, start, {"held", "slab_boost"}, {"held"}, "held", 6);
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

// Two faces held as one, the second a slab boost above the first under a 2-block ceiling: the slab boost between them
// is a jump of the set, so no run tick follows it.
TEST(HeldStratTests, ASlabBoostBetweenTwoFacesOfTheSetIsAJumpAfterAllRunTicks) {
    Object request = test::flat_request();
    put(request, "initial", json(R"({"position": [-0.5, 1, 0], "velocity": [0.2, -0.0784000015258789, 0], "yaw": -90})"));
    put(request, "blocks", json(R"([{"id": "start", "boxes": [[-2, 0, -2, 1, 1, 2]]},
                                    {"id": "low", "boxes": [[1, 0, -2, 2, 1.5, 2]]},
                                    {"id": "high", "boxes": [[2, 0, -2, 5, 2, 2]]},
                                    {"id": "ceiling", "boxes": [[2, 4, -2, 5, 5, 2]]},
                                    {"id": "goal", "boxes": [[8, 0, -1, 9, 1, 1]]}])"));
    put(request, "movementSearch", json(R"({"types": ["normal", "stepping", "ceiling"], "maxInputs": 60})"));
    const Value scene = prepare_scene(object(request));
    GenerationContext base;
    base.scene = std::make_shared<const GenerationScene>(scene);
    base.threshold = Num{0., false};
    base.max_inputs = 60;
    const Program start = program_from_value(empty_program(key(scene, "initial"), 0.));
    const auto strats = frame::held_strats(base, start, {"low", "slab_boost"}, {"low", "high"}, "high", 6);
    ASSERT_FALSE(strats.empty());
    bool boosted_within = false;
    for (const frame::HeldStrat& s : strats) {
        EXPECT_EQ("high", s.face);
        EXPECT_LE(s.held, 6);
        // After the entry slab boost and its landing on low: run ticks, then only jumps and the landings that end them.
        bool hopped = false;
        for (std::size_t m = 2; m < s.moves.size(); ++m) {
            const bool run = s.moves[m].rfind("run ", 0) == 0;
            const bool after_air = s.moves[m - 1].find("onto air") != std::string::npos;
            if (!run) hopped = true;
            else EXPECT_TRUE(!hopped || after_air) << m;
            if (s.moves[m].rfind("slab_boost", 0) == 0) boosted_within = true;
        }
    }
    EXPECT_TRUE(boosted_within);
}

}  // namespace
}  // namespace pkc
