#include "pkc/program.hpp"

#include <algorithm>
#include <map>
#include <memory>
#include <optional>
#include <regex>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/scene/normalize.hpp"
#include "program_internal.hpp"
#include "program_records.hpp"
#include "pkc/search/repair.hpp"
#include "search/application_internal.hpp"
#include "support/generation.hpp"
#include "support/search.hpp"
#include "support/values.hpp"
#include "codec.hpp"

namespace pkc {
namespace {

using test::expected;
using test::identical;
using test::json;
using test::key;
using test::json_eq;

// The base the codec tests vary: an empty program at rest on the ground at (1, 64, 1).
Program base_program() { return test::empty_program(json(R"({"position": [1, 64, 1], "velocity": [0, 0.0, 0]})")); }

// Typed programs hold everything their JSON form holds, and reject what they don't know. The JSON form is the
// contract, as for identity. The Real11 nodes and every choice generated from them, as the generators build them now.
TEST(ProgramModelTests, Real11ProgramsAndChoicesRoundTrip) {
    std::size_t programs = 0, choices = 0;
    for (const auto& [scene, roots] : test::real11_inputs()) {
        InteractionGate gate(scene);
        for (const Program& program : test::nodes(roots, gate)) {
            const Value encoded = to_value(program);
            EXPECT_TRUE(identical(encoded, to_value(program_from_value(encoded))));
            ++programs;
            for (const auto& kind : test::generated(program, gate, std::nullopt))
                for (const MovementChoice& choice : kind) {
                    const Value c = to_value(choice);
                    EXPECT_TRUE(identical(c, to_value(choice_from_value(c))));
                    ++choices;
                }
        }
    }
    EXPECT_GT(programs, 0u);
    EXPECT_GT(choices, 0u);
}

// Stale: a parity snapshot from the C++ migration (tests/fixtures/expected/programs.json.gz), not maintained.
TEST(ProgramModelTests, DISABLED_LadderProgramsWithCeilingEffectsRoundTrip) {
    const Value g = expected("programs");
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
        if (const Value* e = get(fields(unit), "effects")) effects = effects || is_truthy(*e);
    EXPECT_TRUE(effects);
}

// Stale: a parity snapshot from the C++ migration (tests/fixtures/expected/programs.json.gz), not maintained.
TEST(ProgramModelTests, DISABLED_Real11AppendsBuildAsRecorded) {
    const Value g = expected("programs");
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

TEST(ProgramModelTests, AChildKeepsTheFacesItsParentsCornersTurnedOnto) {
    const auto [scene, roots] = test::real11_inputs().at(0);
    InteractionGate gate(scene);
    Program parent = roots.at(0);
    parent.turned = std::vector<TurnedSide>{{"b1 Z-", "b1 X+"}};
    for (const auto& kind : test::generated(parent, gate, std::nullopt))
        for (const MovementChoice& choice : kind)
            if (const std::optional<Program> child = append_choice(parent, choice)) {
                EXPECT_EQ(parent.turned, child->turned);
                return;
            }
    FAIL() << "no generated choice builds a child";
}

TEST(ProgramModelTests, AbsentKeysAndAnnotationsSurvive) {
    Object annotated = fields(to_value(base_program()));
    put(annotated, "decisionNode", text("n1"));
    put(annotated, "comparisonCacheToken", json(R"([3, 0, 0, "x", "ordinary"])"));
    const Value program = object(std::move(annotated));
    EXPECT_TRUE(identical(program, to_value(program_from_value(program))));
}

TEST(ProgramModelTests, RejectsUnknownKeysAndWrongTypesByPath) {
    const Value base = to_value(base_program());
    struct Case {
        const char *record, *field;
        Value value;
        const char* message;
    };
    const Case cases[] = {{"profile", "typo", integer_value(1), "program.profile: unknown key typo"},
                          {"profile", "duration", real(1.), "program.profile.duration: expected integer"},
                          {"initial", "position", text("64"), "program.initial.position: expected number"},
                          {"profile", "velocity", array({integer_value(std::int64_t{1} << 60)}),
                           R"(program.profile.velocity\[0\]: integer outside)"}};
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

TEST(ProgramModelTests, MovementTypesRejectInvalidNamesAndKeepEffectsOutOfTheRegistry) {
    for (const auto& [type, name] : codec::EnumNames<MovementType>::values) {
        const Value unit = object({{"type", text(std::string(name))},
                                   {"start", integer_value(0)}, {"end", integer_value(1)}});
        const MovementUnit parsed = codec::from_value<MovementUnit>(unit, "unit");
        EXPECT_EQ(type, parsed.type);
        EXPECT_TRUE(identical(unit, codec::encode(parsed)));
        if (type == MovementType::ladder_ceiling) {
            EXPECT_THROW(movement_unit(type, 0, 1), std::invalid_argument);
            EXPECT_THROW(is_ladder_type(type), std::invalid_argument);
        } else {
            EXPECT_EQ(type, movement_unit(type, 0, 1).type);
            EXPECT_EQ(type == MovementType::ladder_climb || type == MovementType::ladder_fall,
                      is_ladder_type(type));
        }
    }
    for (const Value& bad : {text("unknown"), text(""), integer_value(1), kNull}) {
        const Value unit = object({{"type", bad}, {"start", integer_value(0)}, {"end", integer_value(1)}});
        try {
            codec::from_value<MovementUnit>(unit, "unit");
            ADD_FAILURE() << "accepted invalid movement type";
        } catch (const std::invalid_argument& error) {
            EXPECT_NE(std::string::npos, std::string(error.what()).find("unit.type"));
        }
    }
}

TEST(ProgramModelTests, EncodingFollowsChangesAndANullOptionalReadsAsEmpty) {
    const Value base = to_value(base_program());
    {
        codec::EncodeMemo memo;
        codec::UseMemo use(memo);
        Program parsed = program_from_value(object(with(fields(base), "committedThrough", integer_value(3))));
        const Value before = to_value(parsed);
        parsed.committed_through = 5;
        const Value after = to_value(parsed);
        EXPECT_TRUE(identical(integer_value(3), key(before, "committedThrough")));
        EXPECT_TRUE(identical(integer_value(5), key(after, "committedThrough")));
    }
    // A null optional field reads as empty, and is omitted again on the way out.
    const Program unset = program_from_value(object(with(fields(base), "committedThrough", kNull)));
    EXPECT_FALSE(unset.committed_through.has_value());
    EXPECT_EQ(nullptr, get(fields(to_value(unset)), "committedThrough"));
}

// A variant's value must decode as exactly one alternative: an integer is also a valid real.
TEST(ProgramModelTests, AnAmbiguousVariantValueIsRejected) {
    using Number = std::variant<std::int64_t, double>;
    EXPECT_EQ(Number{2.5}, codec::from_value<Number>(real(2.5), "number"));
    try {
        codec::from_value<Number>(integer_value(2), "number");
        ADD_FAILURE() << "decoded an ambiguous variant value";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string::npos, std::string(error.what()).find("matches more than one alternative"));
    }
}

// ---- parent extension

using test::boxes_request;

Value program_or_null(const std::optional<Program>& program) { return program ? to_value(*program) : kNull; }

// append_choice_rebuilt traces the whole program again; the context has no gate (the context's own scene).
TEST(ParentExtensionTests, AChildExtendingItsParentEqualsTheWholeProgramRebuiltAndKeepsItsKey) {
    Object request = fields(boxes_request(json("[0.5, 1, 0.5]"), json("[0.25, -0.0784000015258789, 0]"), -90,
                                          {{"start", json("[-2, 0, -2, 1, 1, 2]")}, {"middle", json("[1, -1, -2, 2, 0, 2]")},
                                           {"slab", json("[2, -1, -2, 3, 0.5, 2]")}, {"goal", json("[8, -1, -1, 9, 0, 1]")}}));
    put(request, "movementSearch", json(R"({"types": ["normal", "stepping"], "maxInputs": 30})"));
    const Scene scene = prepare_scene(object(request));
    const auto generation_scene = std::make_shared<const GenerationScene>(scene);
    int compared = 0;
    std::set<std::string> kinds;
    const auto choices = [&](const Program& program) {
        GenerationContext context;
        context.program = std::make_shared<const Program>(program);
        context.state = boundary_state(program);
        context.max_inputs = 30;
        context.scene = generation_scene;
        const std::vector<MovementChoice> normal = generate_choices(MovementType::normal, context);
        const std::vector<MovementChoice> stepping = generate_choices(MovementType::stepping, context);
        std::vector<MovementChoice> out;
        for (std::size_t i = 0; i < normal.size(); i += 7) out.push_back(normal[i]);
        for (std::size_t i = 0; i < std::min<std::size_t>(3, stepping.size()); ++i) out.push_back(stepping[i]);
        return out;
    };
    std::vector<Program> level = {empty_program(scene.initial, kVerticalThreshold)};
    for (int depth = 0; depth < 3; ++depth) {
        const std::vector<Program> parents = level;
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
                if (parent.trace) {
                    // The rebuild path traces and copies the whole program from scratch.
                    EXPECT_TRUE(json_eq(program_or_null(child), program_or_null(append_choice_rebuilt(parent, choice))));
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

// A step onto a raised corner block can enter it across either of its sides: one move, two variants.
TEST(MoveKeyTests, VariantsOfOneStepDifferAndTheSameMoveAgrees) {
    Object request = fields(boxes_request(json("[0.5, 1, 0.5]"), json("[0, -0.0784000015258789, 0]"), -45,
                                          {{"start", json("[-2, 0, -2, 1, 1, 3]")},
                                           {"floor", json("[1, 0, -2, 3, 1, 1]")},
                                           {"step", json("[1, 0, 1, 3, 1.5, 3]")},
                                           {"goal", json("[8, -1, -1, 9, 0, 1]")}}));
    put(request, "movementSearch", json(R"({"types": ["stepping"], "maxInputs": 30})"));
    const Scene scene = prepare_scene(object(request));
    GenerationContext context;
    const Program start = empty_program(scene.initial, kVerticalThreshold);
    context.program = std::make_shared<const Program>(start);
    context.state = boundary_state(start);
    context.max_inputs = 30;
    context.scene = std::make_shared<const GenerationScene>(scene);
    std::map<std::string, std::set<std::string>> variants;  // the key without its rows -> the full keys
    for (const MovementChoice& choice : generate_choices(MovementType::stepping, context)) {
        const std::optional<Program> child = append_choice(start, choice);
        if (!child) continue;
        const std::string key = move_key(start, *child);
        EXPECT_EQ(key, move_key(start, *append_choice(start, choice)));
        variants[key.substr(0, key.find("|row:"))].insert(key);
    }
    EXPECT_TRUE(std::any_of(variants.begin(), variants.end(), [](const auto& v) { return v.second.size() > 1; }));
}

// A repair state is the repair loop's progress, scoped to its solve (as engine.cpp scopes it): it names no program,
// and a child never inherits it, so the same move from a parent with or without one is one program.
TEST(ProgramKeyTests, AChildIsOneProgramWhateverItsParentsRepairState) {
    const Scene scene = test::flat_scene();
    const Program parent = test::generated(scene, {{false, "start"}});
    Program repairing = parent;
    auto state = std::make_shared<RepairState>();
    state->context.emplace().scope.scope.emplace().solve_identity = "solve";
    repairing.repair_state = state;
    EXPECT_EQ(program_key(parent), program_key(repairing));
    const std::vector<Program> plain = test::children(scene, parent, false, "start");
    const std::vector<Program> repaired = test::children(scene, repairing, false, "start");
    ASSERT_FALSE(plain.empty());
    ASSERT_EQ(plain.size(), repaired.size());
    for (std::size_t i = 0; i < plain.size(); ++i) {
        EXPECT_FALSE(repaired[i].repair_state);
        EXPECT_EQ(program_key(plain[i]), program_key(repaired[i]));
    }
}

// A row's part says which part of the program key it belongs to, not what it constrains: records keep it, comparison
// does not, and a row without one is written as before.
TEST(ConstraintRowTests, ThePartIsRecordedButNotCompared) {
    const ConstraintRow shared{Comparison::greater_equal, ConstraintMode::x, "row", 1.5, 3};
    EXPECT_TRUE(is_null(get_or_null(fields(codec::encode(shared)), "part")));
    EXPECT_FALSE(codec::from_value<ConstraintRow>(codec::encode(shared), "row").part);
    for (const RowPart part : {RowPart::variant, RowPart::repair}) {
        ConstraintRow tagged = shared;
        tagged.part = part;
        EXPECT_EQ(std::optional<RowPart>(part), codec::from_value<ConstraintRow>(codec::encode(tagged), "row").part);
        EXPECT_TRUE(tagged == shared);
        EXPECT_FALSE(tagged < shared || shared < tagged);
        EXPECT_EQ(1u, (std::set<ConstraintRow>{shared, tagged}.size()));
    }
}

TEST(InputHorizonTests, ProgramsComposeUpToTheInputHorizonMaximum) {
    Object request = fields(boxes_request(json("[0.5, 1, 0.5]"), json("[0, -0.0784000015258789, 0]"), 0,
                                          {{"start", json("[-5, 0, -5, 5, 1, 5]")}, {"goal", json("[10, 0, 0, 11, 1, 1]")}}));
    put(request, "movementSearch", json(R"({"maxInputs": 400})"));
    const Scene scene = prepare_scene(object(request));
    EXPECT_EQ(movement_settings(scene).domain.max_inputs, kMaxInputs);
    put(request, "movementSearch", json(R"({"maxInputs": 401})"));
    EXPECT_THROW(movement_settings(prepare_scene(object(request))), std::invalid_argument);

    GenerationContext context;
    context.scene = std::make_shared<const GenerationScene>(scene);
    const auto floor_choice = [&](const Program& program, std::int64_t ticks) {
        context.state = boundary_state(program);
        ChoiceParts parts;
        for (std::int64_t t = 0; t < ticks; ++t) parts.vertical.push_back(VerticalContact{t + 1, -1, 1.});
        parts.support = "start";
        return event_choice(context, MovementType::normal, context.state, ticks, false, std::move(parts));
    };
    Program program = empty_program(scene.initial, kVerticalThreshold);
    for (std::int64_t i = 0; i < kMaxInputs / 50; ++i) {
        const std::optional<MovementChoice> choice = floor_choice(program, 50);
        ASSERT_TRUE(choice);
        const std::optional<Program> child = append_choice(program, *choice);
        ASSERT_TRUE(child);
        program = *child;
    }
    EXPECT_EQ(program.profile.duration, kMaxInputs);
    const std::optional<MovementChoice> one_more = floor_choice(program, 1);
    ASSERT_TRUE(one_more);
    EXPECT_FALSE(append_choice(program, *one_more));
}

}  // namespace
}  // namespace pkc
