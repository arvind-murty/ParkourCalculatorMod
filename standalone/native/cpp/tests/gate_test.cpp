#include "pkc/gate.hpp"

#include <regex>
#include <string>
#include <utility>

#include <gtest/gtest.h>

#include "support/generation.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::expected;
using test::identical;
using test::json;
using test::key;

// gate_prepare on the scene's own face table.
std::optional<Preparation> prepare(const Scene& scene, const Program& program, bool complete) {
    return gate_prepare(scene, scene_geometry(scene), program, complete);
}
std::optional<Preparation> prepare(const Value& scene, const Program& program, bool complete) {
    return prepare(scene_from_value(scene), program, complete);
}

// Stale: a parity snapshot from the C++ migration (tests/fixtures/expected/gate.json.gz), not maintained.
// The gate's preparation build returns exactly the recorded preparation (without its key).
TEST(GatePreparationTests, DISABLED_Real11PrefixesPrepareAsRecorded) {
    const Value g = expected("gate");
    int checked = 0;
    for (const Value& scene : items(key(g, "scenes")))
        for (const Value& node : items(key(scene, "nodes"))) {
            const Value* build = get(fields(node), "build");
            if (!build) continue;
            const std::optional<Preparation> prepared =
                prepare(key(scene, "scene"), program_from_value(key(node, "program")), false);
            ASSERT_TRUE(prepared.has_value());
            EXPECT_TRUE(identical(*build, to_value(*prepared)));
            ++checked;
        }
    EXPECT_GT(checked, 0);
}

// The clock64 orchestrator scene and its open root prefix (a recorded decision program cut to 21 ticks, on b2).
std::pair<Scene, Program> orchestrator_prefix() {
    const auto inputs = test::real11_inputs();
    return {inputs.at(1).first, inputs.at(1).second.at(0)};
}

TEST(GatePreparationTests, CompleteRoutesAndErrorsCarryOver) {
    const auto entry = orchestrator_prefix();
    const Scene& scene = entry.first;
    const Program& prefix = entry.second;
    const auto raises = [&](const Program& program, bool complete, const char* message) {
        try {
            prepare(scene, program, complete);
            ADD_FAILURE() << "no error";
        } catch (const std::invalid_argument& error) {
            EXPECT_TRUE(std::regex_search(error.what(), std::regex(message))) << error.what();
        }
    };
    raises(prefix, true, "An open prefix is not a completed goal route");
    Program empty = prefix;
    empty.profile.duration = 0;
    raises(empty, false, "An empty prefix is not a complete movement route");
}

// Ladder-event programs are deprecated (docs/design/ROUTE_EVENT_EVALUATION.md): refused, not prepared.
TEST(GatePreparationTests, ALadderProgramIsRefused) {
    const auto [scene, prefix] = orchestrator_prefix();
    ASSERT_TRUE(prepare(scene, prefix, false).has_value());
    Program ladder = prefix;
    ladder.ladder_events.emplace_back();
    try {
        prepare(scene, ladder, false);
        ADD_FAILURE() << "no Unsupported";
    } catch (const Unsupported& error) {
        EXPECT_NE(std::string(error.what()).find("deprecated"), std::string::npos) << error.what();
    }
}

TEST(GatePreparationTests, CompiledRoutesStillRequireTheInitialStartSupport) {
    const auto [original, prefix] = orchestrator_prefix();
    Scene scene = original;
    scene.initial.position[1] = scene.initial.position[1] + 1.;
    EXPECT_THROW(prepare(scene, prefix, false), std::invalid_argument);
    scene = original;
    scene.initial.position[0] = support_named(scene, scene.start_block).bounds[1] + 1.;
    EXPECT_THROW(prepare(scene, prefix, false), std::invalid_argument);
}

}  // namespace
}  // namespace pkc
