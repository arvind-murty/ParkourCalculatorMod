#include "pkc/program.hpp"

#include <algorithm>
#include <functional>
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
#include "support/movement.hpp"
#include "support/search.hpp"
#include "support/values.hpp"
#include "codec.hpp"

namespace pkc {
namespace {

using test::ChoiceParts;
using test::event_choice;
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
            for (const auto& kind : test::generated(program, gate, AnchorScene(scene).launch_of(program)))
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
    for (const Value& unit : items(key(key(last, "profile"), "generatedUnits")))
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
    for (const auto& kind : test::generated(parent, gate, AnchorScene(scene).launch_of(parent)))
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
    std::vector<Program> all;  // every child of three levels
    const auto choices = [&](const Program& program) {
        GenerationContext context;
        context.program = std::make_shared<const Program>(program);
        context.state = boundary_state(program);
        context.max_inputs = 30;
        context.scene = generation_scene;
        context.launch = AnchorScene(generation_scene->scene).launch_of(program);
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
                // A child resumes its parent's chains; every key is the same folded from scratch (key_disagreements).
                if (child) all.push_back(*child);
                if (parent.last_tick) {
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
    const std::vector<std::string> disagreements = test::key_disagreements(all);
    EXPECT_TRUE(disagreements.empty()) << disagreements.front();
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
    context.launch = AnchorScene(scene).launch_of(start);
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

// Each field of a program is in one part of its key, checked by changing it alone: a shared field changes the sibling
// key and so the program key; a variant or repair row, its owner or a corner turn changes only the program key; a
// field the key leaves out changes neither. A row's order does not matter (owner: "thats intended").
TEST(ProgramKeyTests, EveryFieldIsInItsPart) {
    const Scene scene = test::flat_scene();
    const Program parent = test::generated(scene, {{false, "start"}});
    const std::vector<Program> jumps = test::children(scene, parent, true, "goal");
    ASSERT_FALSE(jumps.empty());
    Program base = jumps[0];
    // Edited at its parent's ticks too, so hashed from tick 0, as retain_prefix leaves a copy with rows at those ticks.
    base.prefix_chain.reset();
    const std::int64_t n = base.profile.duration;
    std::vector<ConstraintRow>& rows = base.profile.position_constraints;
    std::vector<std::int64_t>& owners = *base.profile.constraint_owners;
    ASSERT_EQ(rows.size(), owners.size());
    ASSERT_FALSE(rows.empty());
    const auto first_variant = std::find_if(rows.begin(), rows.end(), [](const ConstraintRow& r) {
        return r.part == std::optional<RowPart>(RowPart::variant);
    });
    ASSERT_NE(rows.end(), first_variant);
    const std::size_t variant = static_cast<std::size_t>(first_variant - rows.begin());
    ConstraintRow repair{Comparison::greater_equal, ConstraintMode::z, "kept", -.5, n};
    repair.part = RowPart::repair;
    rows.push_back(repair);
    owners.push_back(0);
    rows.push_back(ConstraintRow{Comparison::less_equal, ConstraintMode::x, "shared", 9., n});
    owners.push_back(0);
    const std::size_t kept = rows.size() - 2, shared = rows.size() - 1;
    ASSERT_FALSE(base.profile.contact_events.empty());
    enum class Changes { both, program, neither };
    const auto check = [&](const char* what, Changes changes, const std::function<void(Program&)>& change) {
        Program p = base;
        change(p);
        EXPECT_EQ(changes == Changes::both, sibling_key(p) != sibling_key(base)) << what;
        EXPECT_EQ(changes != Changes::neither, program_key(p) != program_key(base)) << what;
    };
    // Shared: the chain's ticks (the last, which a child always hashes itself) and the walked fields.
    check("position", Changes::both, [](Program& p) { p.profile.position.back() += .1; });
    check("velocity", Changes::both, [](Program& p) { p.profile.velocity.back() += .1; });
    check("grounded", Changes::both, [](Program& p) { p.profile.grounded.back() = !p.profile.grounded.back(); });
    check("ladder", Changes::both, [](Program& p) { p.profile.ladder_ticks.back() = !p.profile.ladder_ticks.back(); });
    check("jump", Changes::both, [](Program& p) { p.profile.jump.back() = !p.profile.jump.back(); });
    check("sneak", Changes::both, [](Program& p) { p.profile.sneak.back() = !p.profile.sneak.back(); });
    check("contact", Changes::both, [n](Program& p) { p.profile.contacts.push_back(VerticalContact{n, -1, 1.}); });
    check("contact event face", Changes::both, [](Program& p) { p.profile.contact_events.back().face = "start"; });
    check("event avoid row", Changes::both, [n](Program& p) {
        p.profile.contact_events.back().avoid_after =
            std::vector<ConstraintRow>{{Comparison::greater_equal, ConstraintMode::x, "avoid", 1., n}};
    });
    check("case event", Changes::both, [n](Program& p) {
        CaseEvent e;
        e.input = n - 1;
        p.profile.case_events.push_back(e);
    });
    check("shared row", Changes::both, [shared](Program& p) { p.profile.position_constraints[shared].rhs += .1; });
    check("shared row owner", Changes::both, [shared](Program& p) { (*p.profile.constraint_owners)[shared] = 1; });
    check("initial collision", Changes::both, [](Program& p) {
        p.initial.previous_horizontal_collision = !p.initial.previous_horizontal_collision;
    });
    check("landing phase", Changes::both, [](Program& p) {
        p.profile.landing_phase = p.profile.landing_phase == LandingPhase::pre ? LandingPhase::post : LandingPhase::pre;
    });
    check("profile threshold", Changes::both, [](Program& p) { p.profile.threshold = .25; });
    check("threshold", Changes::both, [](Program& p) { p.threshold = .25; });
    check("terminal support", Changes::both, [](Program& p) { p.terminal_support = "start"; });
    check("ladder events", Changes::both, [](Program& p) { p.ladder_events.emplace_back(); });
    check("committed through", Changes::both, [](Program& p) { p.committed_through = 5; });
    // Variant and repair: rows with their owners, and the corner turns.
    check("variant row", Changes::program, [variant](Program& p) { p.profile.position_constraints[variant].rhs += .1; });
    // Their chains hash only the ticks with such rows, so the tick itself must count.
    check("variant row tick", Changes::program, [variant, n](Program& p) {
        ConstraintRow& row = p.profile.position_constraints[variant];
        row.t1 = row.t1 == n ? n - 1 : n;
        row.t2.reset();
    });
    check("repair row tick", Changes::program,
          [kept, n](Program& p) { p.profile.position_constraints[kept].t1 = n - 1; });
    check("variant owner", Changes::program, [variant](Program& p) { (*p.profile.constraint_owners)[variant] += 1; });
    check("repair row", Changes::program, [kept](Program& p) { p.profile.position_constraints[kept].rhs += .1; });
    check("repair owner", Changes::program, [kept](Program& p) { (*p.profile.constraint_owners)[kept] = 1; });
    check("variant to repair", Changes::program,
          [variant](Program& p) { p.profile.position_constraints[variant].part = RowPart::repair; });
    check("turned", Changes::program, [](Program& p) { p.turned = std::vector<TurnedSide>{{"goal", "start"}}; });
    // Left out.
    check("row order", Changes::neither, [kept, shared](Program& p) {
        std::swap(p.profile.position_constraints[kept], p.profile.position_constraints[shared]);
        std::swap((*p.profile.constraint_owners)[kept], (*p.profile.constraint_owners)[shared]);
    });
    check("row name", Changes::neither, [variant](Program& p) { p.profile.position_constraints[variant].name = "x"; });
    check("last tick", Changes::neither, [](Program& p) { p.last_tick.reset(); });
    check("generated units", Changes::neither, [](Program& p) { p.profile.generated_units.clear(); });
    check("warm yaw", Changes::neither, [](Program& p) { p.guide_seed_yaw = std::vector<double>{1.}; });
    check("repair state", Changes::neither, [](Program& p) { p.repair_state = std::make_shared<RepairState>(); });
    // The stored parent chains are only a speed-up: ParentExtensionTests folds every key from scratch.
    check("parent ticks", Changes::neither, [](Program& p) { p.parent_ticks = 99; });
    check("a note", Changes::neither, [](Program& p) { p.notes.decision_node = std::optional<std::string>("node:1"); });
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
