#include "pkc/program.hpp"

#include <regex>
#include <string>

#include <gtest/gtest.h>

#include "support/values.hpp"

namespace pkc {
namespace {

using test::golden;
using test::identical;
using test::key;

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

}  // namespace
}  // namespace pkc
