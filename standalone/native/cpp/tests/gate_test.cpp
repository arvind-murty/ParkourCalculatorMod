#include "pkc/gate.hpp"

#include <regex>
#include <string>

#include <gtest/gtest.h>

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

// The gate's preparation build returns exactly the recorded preparation (without its key).
TEST(GatePreparationTests, Real11PrefixesPrepareAsRecorded) {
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

TEST(GatePreparationTests, CompleteRoutesAndErrorsCarryOver) {
    const Value g = expected("gate");
    // real11_inputs()[1]: the clock64 orchestrator scene, whose first node is its root prefix.
    const Value& entry = items(key(g, "scenes")).at(1);
    const Value& prefix = key(items(key(entry, "nodes")).at(0), "program");
    const auto raises = [&](const Value& program, bool complete, const char* message) {
        try {
            prepare(key(entry, "scene"), program_from_value(program), complete);
            ADD_FAILURE() << "no error";
        } catch (const std::invalid_argument& error) {
            EXPECT_TRUE(std::regex_search(error.what(), std::regex(message))) << error.what();
        }
    };
    raises(prefix, true, "An open prefix is not a completed goal route");
    const Value empty = object(with(fields(prefix), "profile", object(with(fields(key(prefix, "profile")), "duration", integer_value(0)))));
    raises(empty, false, "An empty prefix is not a complete movement route");
}

// Ladder-event programs are deprecated (docs/design/ROUTE_EVENT_EVALUATION.md): refused, not prepared.
TEST(GatePreparationTests, ALadderProgramIsRefused) {
    const Value g = expected("gate");
    const Value& entry = items(key(g, "scenes")).at(1);
    const Value& prefix = key(items(key(entry, "nodes")).at(0), "program");
    ASSERT_TRUE(prepare(key(entry, "scene"), program_from_value(prefix), false).has_value());
    Program ladder = program_from_value(prefix);
    ladder.ladder_events.emplace_back();
    try {
        prepare(key(entry, "scene"), ladder, false);
        ADD_FAILURE() << "no Unsupported";
    } catch (const Unsupported& error) {
        EXPECT_NE(std::string(error.what()).find("deprecated"), std::string::npos) << error.what();
    }
}

TEST(GatePreparationTests, CompiledRoutesStillRequireTheInitialStartSupport) {
    const Value g = expected("gate");
    const Value& entry = items(key(g, "scenes")).at(1);
    const Program prefix = program_from_value(key(items(key(entry, "nodes")).at(0), "program"));
    Scene scene = scene_from_value(key(entry, "scene"));
    scene.initial.position[1] = scene.initial.position[1] + 1.;
    EXPECT_THROW(prepare(scene, prefix, false), std::invalid_argument);
    scene = scene_from_value(key(entry, "scene"));
    scene.initial.position[0] = support_named(scene, scene.start_block).bounds[1] + 1.;
    EXPECT_THROW(prepare(scene, prefix, false), std::invalid_argument);
}

}  // namespace
}  // namespace pkc
