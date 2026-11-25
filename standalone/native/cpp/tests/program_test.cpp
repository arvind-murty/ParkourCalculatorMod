#include "pkc/program.hpp"

#include <memory>
#include <optional>
#include <regex>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/movement/generation.hpp"
#include "pkc/scene/normalize.hpp"
#include "program_internal.hpp"
#include "search/application_internal.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::golden;
using test::identical;
using test::json;
using test::key;
using test::py_eq;

// Typed native programs must hold everything Python's program dicts hold, and reject what they don't know.
// Opaque search data may hold tuples, so the JSON form is the contract, as for identity.
TEST(ProgramModelTests, Real11ProgramsAndChoicesRoundTrip) {
    const Value g = golden("native_core/programs");
    for (const Value& program : items(key(g, "programs"))) EXPECT_TRUE(identical(program, to_value(program_from_value(program))));
    for (const Value& choice : items(key(g, "choices"))) EXPECT_TRUE(identical(choice, to_value(choice_from_value(choice))));
    EXPECT_FALSE(items(key(g, "programs")).empty());
    EXPECT_FALSE(items(key(g, "choices")).empty());
}

TEST(ProgramModelTests, LadderProgramsWithCeilingEffectsRoundTrip) {
    const Value g = golden("native_core/programs");
    const Value& ladder = key(g, "ladder");
    Program program = program_from_value(key(ladder, "initial"));
    Value last;
    for (const Value& step : items(key(ladder, "steps"))) {
        const Value& choice = key(step, "choice");
        EXPECT_TRUE(identical(choice, to_value(choice_from_value(choice))));
        const std::optional<Program> child = append_choice(program, choice_from_value(choice));
        ASSERT_TRUE(child.has_value());
        EXPECT_TRUE(identical(key(step, "program"), to_value(*child)));
        EXPECT_TRUE(identical(key(step, "program"), to_value(program_from_value(key(step, "program")))));
        program = *child;
        last = key(step, "program");
    }
    bool effects = false;
    for (const Value& unit : items(key(last, "movementUnits")))
        if (const Value* e = get(fields(unit), "effects")) effects = effects || py_truthy(*e);
    EXPECT_TRUE(effects);
}

TEST(ProgramModelTests, Real11AppendsBuildLikePython) {
    const Value g = golden("native_core/programs");
    int built = 0;
    for (const Value& row : items(key(g, "appends"))) {
        const Program parent = program_from_value(key(row, "program"));
        const std::optional<Program> child = append_choice(parent, choice_from_value(key(row, "choice")));
        if (is_null(key(row, "child"))) {
            EXPECT_FALSE(child.has_value());
            continue;
        }
        ASSERT_TRUE(child.has_value());
        EXPECT_TRUE(identical(key(row, "child"), to_value(*child)));
        EXPECT_EQ(as_text(key(row, "physicsKey")), program_physics_key(*child));
        EXPECT_EQ(std::get<std::int64_t>(key(row, "parentTicks").data), child->parent_ticks.value_or(-1));
        ++built;
    }
    EXPECT_GT(built, 0);
}

TEST(ProgramModelTests, NumberKindsAbsentKeysAndAnnotationsSurvive) {
    const Value g = golden("native_core/programs");
    const Value& program = key(g, "numberKinds");
    EXPECT_TRUE(std::holds_alternative<std::int64_t>(key(program, "threshold").data));
    EXPECT_TRUE(identical(program, to_value(program_from_value(program))));
}

TEST(ProgramModelTests, RejectsUnknownKeysAndWrongTypesByPath) {
    const Value g = golden("native_core/programs");
    const Value& base = key(g, "rejectBase");
    struct Case {
        const char *record, *field;
        Value value;
        const char* message;
    };
    const Case cases[] = {{"profile", "typo", integer_value(1), "program.profile: unknown key typo"},
                          {"profile", "duration", real(1.), "program.profile.duration: expected int"},
                          {"initial", "position", text("64"), "program.initial.position: expected number"},
                          {"profile", "velocity", array({integer_value(std::int64_t{1} << 60)}),
                           R"(program.profile.velocity\[0\]: int outside)"}};
    for (const Case& c : cases) {
        SCOPED_TRACE(c.field);
        const Object record = with(fields(key(base, c.record)), c.field, c.value);
        const Value broken = object(with(fields(base), c.record, object(record)));
        try {
            program_from_value(broken);
            ADD_FAILURE() << "accepted";
        } catch (const std::invalid_argument& error) {
            EXPECT_TRUE(std::regex_search(error.what(), std::regex(c.message))) << error.what();
        }
    }
}

// ---- tests/unit/movement/test_block_contacts.py: ParentExtensionTests

using Named = std::vector<std::pair<std::string, Value>>;

// test_block_contacts.boxes_request(initial, velocity, yaw, **blocks).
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

Value program_or_none(const std::optional<Program>& program) { return program ? to_value(*program) : kNull; }

// Python's patch.object(module, '_extend', module._rebuild) is append_choice_rebuilt; the context's
// interactionGate=None is the native null gate (GenerationContext::gate unset, the context's own scene).
TEST(ParentExtensionTests, AChildExtendingItsParentEqualsTheWholeProgramRebuiltAndKeepsItsKey) {
    Object request = fields(boxes_request(json("[0.5, 1, 0.5]"), json("[0.25, -0.0784000015258789, 0]"), -90,
                                          {{"start", json("[-2, 0, -2, 1, 1, 2]")}, {"middle", json("[1, -1, -2, 2, 0, 2]")},
                                           {"slab", json("[2, -1, -2, 3, 0.5, 2]")}, {"goal", json("[8, -1, -1, 9, 0, 1]")}}));
    put(request, "movementSearch", json(R"({"types": ["normal", "stepping"], "maxInputs": 30})"));
    const Value scene = prepare_scene(object(request));
    const auto generation_scene = std::make_shared<const GenerationScene>(scene);
    int compared = 0;
    std::set<std::string> kinds;
    const auto choices = [&](const Program& program) {
        GenerationContext context;
        context.program = std::make_shared<const Program>(program);
        context.state = boundary_state(program);
        context.max_inputs = 30;
        context.threshold = Num{0., false};
        context.scene = generation_scene;
        const std::vector<MovementChoice> normal = generate_choices("normal", context);
        const std::vector<MovementChoice> stepping = generate_choices("stepping", context);
        std::vector<MovementChoice> out;
        for (std::size_t i = 0; i < normal.size(); i += 7) out.push_back(normal[i]);
        for (std::size_t i = 0; i < std::min<std::size_t>(3, stepping.size()); ++i) out.push_back(stepping[i]);
        return out;
    };
    std::vector<Program> level = {program_from_value(empty_program(key(scene, "initial"), 0.))};
    for (int depth = 0; depth < 3; ++depth) {
        std::vector<Program> parents = level;
        for (const Program& p : level)
            if (p.profile.duration > 1) parents.push_back(truncate_program(p, p.profile.duration - 1));
        level.clear();
        for (const Program& parent : parents) {
            const Value before = to_value(parent);
            for (const MovementChoice& choice : choices(parent)) {
                const std::optional<Program> child = append_choice(parent, choice);
                if (child) {
                    // A child resumes its parent's identity chain; folding from scratch gives the same key.
                    Program without_chain = *child;
                    without_chain.prefix_chain.reset();
                    EXPECT_EQ(program_physics_key(*child), program_physics_key(without_chain));
                }
                if (parent.trace.value) {
                    // The rebuild path traces and copies the whole program from scratch.
                    EXPECT_TRUE(py_eq(program_or_none(child), program_or_none(append_choice_rebuilt(parent, choice))));
                    ++compared;
                    if (child) {
                        const Value profile = to_value(child->profile);
                        for (const char* events : {"caseEvents", "contactEvents"})
                            for (const Value& e : items(key(profile, events))) {
                                const Value* kind = get(fields(e), "case");
                                kinds.insert(kind ? as_text(*kind) : "contact");
                            }
                    }
                }
                if (child && level.size() < 12) level.push_back(*child);
            }
            // Passes by construction: append_choice takes the parent by const reference.
            EXPECT_TRUE(identical(before, to_value(parent)));
        }
    }
    EXPECT_GT(compared, 40);
    EXPECT_FALSE(kinds.empty());
}

}  // namespace
}  // namespace pkc
