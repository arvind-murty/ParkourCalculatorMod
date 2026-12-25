#include "pkc/movement/normal.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "gate_internal.hpp"
#include "movement/ladder/choices_internal.hpp"
#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/ladder/choices.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/frontier.hpp"
#include "pkc/search/node.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/vertical.hpp"
#include "search/application_internal.hpp"
#include "support/ladder.hpp"
#include "support/compiler.hpp"
#include "support/movement.hpp"
#include "support/values.hpp"
#include "codec.hpp"
#include "program_records.hpp"
#include "tools/executable.hpp"
#include "work_records.hpp"

namespace pkc {
namespace {

using test::case_contact;
using test::ChoiceParts;
using test::event_choice;
using test::named_choice;
using test::json;
using test::key;
using test::json_eq;

const double kRestCarry = -kGravity * kYDrag;  // the vertical carry at rest

// The test's initial(y=1).
ScalarState initial(std::int64_t y = 1) {
    ScalarState s;
    s.position = static_cast<double>(y);
    s.velocity = kRestCarry;
    s.on_ground = true;
    s.previous_horizontal_collision = false;
    return s;
}

Value scalar_value(const ScalarState& s) {
    return object({{"position", value(s.position)}, {"velocity", value(s.velocity)}, {"onGround", boolean(s.on_ground)},
                   {"previousHorizontalCollision", boolean(s.previous_horizontal_collision)}});
}

// The empty program at the initial state with the default threshold; the solve entry's own is private to
// search/application.cpp.
Program empty_program(const Value& initial_value) {
    const Object& i = fields(initial_value);
    const Value* ground = get(i, "onGround");
    const Value* hit = get(i, "previousHorizontalCollision");
    const bool vector = is_list(at(i, "position"));
    const Value scalar = object({{"position", vector ? items(at(i, "position")).at(1) : at(i, "position")},
                                 {"velocity", vector ? items(at(i, "velocity")).at(1) : at(i, "velocity")},
                                 {"onGround", ground ? *ground : boolean(vector)},
                                 {"previousHorizontalCollision", hit ? *hit : boolean(false)}});
    const Object& s = fields(scalar);
    Object profile = fields(json(R"({"duration": 0, "jump": [], "sneak": [], "ladderTicks": [false], "contacts": [],
        "contactEvents": [], "caseEvents": [], "positionConstraints": [], "generatedUnits": [],
        "landingPhase": "post"})"));
    put(profile, "position", array({at(s, "position")}));
    put(profile, "velocity", array({at(s, "velocity")}));
    put(profile, "grounded", array({at(s, "onGround")}));
    Object program = fields(json(R"({"ladderEvents": [], "movementUnits": [],
        "terminalSupport": null, "trace": null})"));
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program_from_value(object(program));
}

GenerationContext state_context(const Program& program) {  // at the program's boundary state
    GenerationContext c;
    c.state = boundary_state(program);
    return c;
}

std::vector<VerticalContact> floor_contact() {  // state 1, plane 1, direction -1
    VerticalContact c;
    c.state = 1;
    c.plane = 1.;
    c.direction = -1;
    return {c};
}

ChoiceParts supported(const std::string& support) {
    ChoiceParts parts;
    parts.vertical = floor_contact();
    parts.support = support;
    return parts;
}

Value profile_field(const Program& program, const char* name) {
    const Value p = to_value(program);
    const Value profile = key(p, "profile");
    return key(profile, name);
}

Value types(const Value& units) {
    Array out;
    for (const Value& u : items(units)) out.push_back(key(u, "type"));
    return array(out);
}

using test::read_bytes;

TEST(GenericCompositionTests, RepeatedSupportedUnitsDoNotStopReplayAtFirstLanding) {
    Program program = empty_program(scalar_value(initial()));
    for (std::int64_t t = 0; t < 7; ++t) {
        const GenerationContext context = state_context(program);
        const auto choice = event_choice(context, MovementType::normal, context.state, 1, false, supported("floor"));
        ASSERT_TRUE(choice.has_value());
        auto child = append_choice(program, *choice);
        ASSERT_TRUE(child.has_value());
        program = *child;
        EXPECT_EQ(t + 1, program.profile.duration);
    }
    EXPECT_TRUE(json_eq(json("[1, 1, 1, 1, 1, 1, 1, 1]"), profile_field(program, "position")));
    EXPECT_TRUE(json_eq(json("[true, true, true, true, true, true, true, true]"), profile_field(program, "grounded")));
    EXPECT_TRUE(json_eq(array(Array(8, real(kRestCarry))), profile_field(program, "velocity")));
}

TEST(GenericCompositionTests, UnboundedRepeatedEventTypesShareTheSameAppendContract) {
    Program program = empty_program(scalar_value(initial()));
    for (std::int64_t index = 0; index < 5; ++index) {
        const GenerationContext context = state_context(program);
        const double y = context.state.position;
        CaseEvent event;
        event.movement_case = MovementCase::normal_step;
        event.input = 0;
        event.plane = y + .5;
        event.anchors = {{"hit", 1}};
        const auto choice = named_choice(context, MovementType::stepping, context.state, event, false, {}, {},
                                         std::to_string(index), {});
        ASSERT_TRUE(choice.has_value());
        auto child = append_choice(program, *choice);
        ASSERT_TRUE(child.has_value());
        program = *child;
    }
    EXPECT_TRUE(json_eq(json("[1, 1.5, 2, 2.5, 3, 3.5]"), profile_field(program, "position")));
    const Value p = to_value(program);
    EXPECT_TRUE(json_eq(json(R"(["stepping", "stepping", "stepping", "stepping", "stepping"])"), types(key(p, "movementUnits"))));
    Array hits, states;
    const Value case_events = profile_field(program, "caseEvents"), contacts = profile_field(program, "contacts");
    for (const Value& e : items(case_events)) {
        const Value anchors = key(e, "anchors");
        hits.push_back(key(anchors, "hit"));
    }
    for (const Value& c : items(contacts)) states.push_back(key(c, "state"));
    EXPECT_TRUE(json_eq(json("[1, 2, 3, 4, 5]"), array(hits)));
    EXPECT_TRUE(json_eq(json("[1, 2, 3, 4, 5]"), array(states)));
}

TEST(GenericCompositionTests, GrindCanEndInAirThenChooseAnotherMovementType) {
    Program program = empty_program(scalar_value(initial()));
    GenerationContext context = state_context(program);
    CaseEvent grind;
    grind.movement_case = MovementCase::grind;
    grind.input = 0;
    grind.plane = 1.;
    grind.clearance = .1;
    grind.anchors = {{"jump", 1}};
    auto choice = named_choice(context, MovementType::ceiling, context.state, grind, true, {}, {}, std::nullopt, {});
    ASSERT_TRUE(choice.has_value());
    auto child = append_choice(program, *choice);
    ASSERT_TRUE(child.has_value());
    program = *child;
    EXPECT_FALSE(boundary_state(program).on_ground);
    EXPECT_FALSE(program.terminal_support.has_value());
    context = state_context(program);
    choice = event_choice(context, MovementType::normal, context.state, 1, false, supported("floor"));
    ASSERT_TRUE(choice.has_value());
    child = append_choice(program, *choice);
    ASSERT_TRUE(child.has_value());
    program = *child;
    context = state_context(program);
    choice = event_choice(context, MovementType::normal, context.state, 1, true, ChoiceParts{});
    ASSERT_TRUE(choice.has_value());
    child = append_choice(program, *choice);
    ASSERT_TRUE(child.has_value());
    program = *child;
    // equal to 7 decimal places
    EXPECT_LT(std::abs(program.profile.position.back() - (1 + f32(.42))), 0.5e-7);
    EXPECT_TRUE(json_eq(json("[true, false, true]"), profile_field(program, "jump")));
    const Value p = to_value(program);
    EXPECT_TRUE(json_eq(json(R"(["ceiling", "normal", "normal"])"), types(key(p, "movementUnits"))));
}

TEST(GenericCompositionTests, WrongBoundaryAndHorizonAreRejectedWithoutMutatingPrefix) {
    const Program program = empty_program(scalar_value(initial()));
    const Value saved = to_value(program);
    GenerationContext context;
    context.state = initial();
    const auto choice = event_choice(context, MovementType::normal, initial(), 1, true, ChoiceParts{});
    ASSERT_TRUE(choice.has_value());
    MovementChoice bad = *choice;
    bad.initial.velocity = 1.;
    EXPECT_THROW(append_choice(program, bad), std::invalid_argument);
    EXPECT_FALSE(append_choice(program, *choice, 0).has_value());
    // append_choice takes the program by const reference, so this mutation check passes by construction.
    EXPECT_TRUE(json_eq(saved, to_value(program)));
}

using test::stepping_fixture;

// The empty program at the scene's initial state with the default threshold.
Program default_program(const Scene& scene) { return pkc::empty_program(scene.initial, .005); }

TEST(GenericOpenGenerationTests, EachSteppingCaseEndsAtItsEventAndASlabBoostOnItsTop) {
    // A case's choice ends at its event with no landing tail, except a slab boost: its one air tick always lands on
    // its top, so it ends grounded there.
    for (const std::string name :
         {"normal_step", "slab_boost", "blip", "blip_up", "corner_blip", "corner_blip_up", "corner_jump_cancel", "grind"}) {
        SCOPED_TRACE(name);
        const Value data = stepping_fixture(name);
        const Scene scene = prepare_scene(key(data, "request"));
        const Program program = default_program(scene);
        const MovementCase kind_case =
            codec::from_value<MovementCase>(key(data, "case"), "case");
        GenerationContext context;  // no gate: the context's own scene
        context.program = std::make_shared<const Program>(program);
        context.state = boundary_state(program);
        context.max_inputs = 40;
        context.cases = std::set<MovementCase>{kind_case};
        context.scene = std::make_shared<const GenerationScene>(scene);
        context.launch = AnchorScene(scene).launch_of(program);
        std::optional<MovementChoice> choice;
        for (const MovementChoice& c :
             generate_choices(name == "grind" ? MovementType::ceiling : MovementType::stepping, context)) {
            const bool matches = std::any_of(c.profile.case_events.begin(), c.profile.case_events.end(),
                                             [&](const CaseEvent& e) { return e.movement_case == kind_case; });
            if (matches) {
                choice = c;
                break;
            }
        }
        ASSERT_TRUE(choice.has_value());
        const Value profile = to_value(choice->profile);
        const Value events = key(profile, "caseEvents");
        const Value event = items(events).at(0);
        // A grind or corner jump cancel is built whole: it ends at its landing after the case (here, on its jump
        // tick over a face at the take-off height: two inputs).
        const bool whole = name == "grind" || name == "corner_jump_cancel";
        if (!whole) EXPECT_EQ(as_int(key(event, "input")) + (name == "slab_boost" ? 2 : 1), choice->profile.duration);
        EXPECT_TRUE(append_choice(program, *choice).has_value());
        if (name == "blip_up" || name == "corner_blip" || name == "corner_blip_up") {
            EXPECT_TRUE(choice->profile.grounded.back());
            EXPECT_FALSE(choice->terminal_support.has_value());
        }
        if (whole) {
            EXPECT_LE(as_int(key(event, "input")) + 1, choice->profile.duration);  // its case, then its landing
            EXPECT_TRUE(choice->profile.grounded.back());
            EXPECT_TRUE(choice->terminal_support.has_value());
        }
        if (name == "slab_boost") {
            EXPECT_TRUE(choice->profile.grounded.back());
            EXPECT_EQ(as_text(key(event, "face")), choice->terminal_support.value_or(""));
        }
    }
}

TEST(GenericOpenGenerationTests, AProgramWithNoInputsLeftHasNoChoices) {
    // At its input limit a program has no next move: on the ground, and on the ground after a grind's whole move.
    const Scene scene = prepare_scene(key(stepping_fixture("grind"), "request"));
    const Program grounded = default_program(scene);
    GenerationContext context;  // no gate: the context's own scene
    context.scene = std::make_shared<const GenerationScene>(scene);
    const auto at = [&](const Program& program, std::int64_t max_inputs) {
        context.program = std::make_shared<const Program>(program);
        context.state = boundary_state(program);
        context.max_inputs = max_inputs;
        context.launch = AnchorScene(scene).launch_of(program);
        return context;
    };
    std::optional<Program> ground;
    for (const MovementChoice& c : generate_choices(MovementType::ceiling, at(grounded, 40)))
        if (!ground && !c.profile.case_events.empty()) ground = append_choice(grounded, c);
    ASSERT_TRUE(ground.has_value());
    EXPECT_TRUE(ground->profile.grounded.back());
    for (const Program& program : {grounded, *ground})
        for (const std::int64_t left : {0, -1})
            for (const MovementType kind : {MovementType::normal, MovementType::stepping, MovementType::ceiling}) {
                SCOPED_TRACE(std::to_string(program.profile.duration) + " ticks, " + std::to_string(left) + " left, " +
                             std::string(codec::enum_name(kind)));
                EXPECT_TRUE(generate_choices(kind, at(program, left)).empty());
            }
    // A type without an open generator is refused at any budget.
    EXPECT_THROW(generate_choices(MovementType::ladder_climb, at(grounded, 0)), std::invalid_argument);
}

// movement_choice_value builds the choices; replay traces the ladder schedule with ladder flags [true, false].
TEST(GenericOpenGenerationTests, BoundaryEntryHitRefreshesClimbingImmediatelyAndRefinesOwnership) {
    const Program empty = empty_program(scalar_value(initial()));
    ChoiceParts parts;
    parts.finite = contact_events_from_value(json(R"([{"offset": 0, "axis": "X", "direction": 1, "plane": 0.7,
                                                       "box": [1, 0, 0, 2, 3, 1], "role": "contact"}])"));
    const auto choice = event_choice(GenerationContext{}, MovementType::normal, initial(), 1, true, parts);
    ASSERT_TRUE(choice.has_value());
    const std::optional<Program> program = append_choice(empty, *choice);
    ASSERT_TRUE(program.has_value());
    const Value original = to_value(*program);
    const Value state = scalar_value(boundary_state(*program, true));
    EXPECT_TRUE(json_eq(real(kClimbCarry), key(state, "velocity")));
    const Value trace = test::traced(state, json("[true, false]"), json("[false]"), json("[false]"), json("[null]"),
                                              kNull, integer_value(0), json("[]"), kNull, false, real(.005));
    Object event = fields(json(R"({"column": {"id": "ladder", "x": 0, "z": 0, "minY": 1, "maxY": 2},
        "wall": {"mode": "fall_only", "axis": "X", "direction": 1, "plane": 0.5, "parts": []},
        "entryFace": {"family": "side", "channel": "side:Z:-1", "axis": "Z", "direction": -1, "plane": 0},
        "exitFace": {"axis": "Z", "direction": 1, "plane": 1}})"));
    Object schedule = fields(json(R"({"entryFamily": "side", "entryChannel": "side:Z:-1", "entryDelay": 0,
                                      "ticks": 1, "entryState": 0, "exitState": 1, "exitKind": "side", "hit": [false],
                                      "sneak": [false], "ladderTicks": [true, false], "contactEvents": [],
                                      "postExitTicks": 0, "firstClampedInput": 0, "exitInput": 0,
                                      "lastClimbEligibleInput": null})"));
    put(schedule, "trace", trace);
    put(event, "schedule", object(schedule));
    const Array units = items(json(R"([{"type": "ladder_fall", "start": 0, "end": 1, "occupiedStates": [0, 1], "sneakInputs": []}])"));
    const Value child =
        test::movement_choice_value(MovementType::ladder_fall, state, trace, {}, units, {object(event)});
    ASSERT_FALSE(is_null(child));
    const std::optional<Program> combined = append_choice(*program, choice_from_value(child));
    ASSERT_TRUE(combined.has_value());
    EXPECT_TRUE(json_eq(json("[false, true, false]"), profile_field(*combined, "ladderTicks")));
    EXPECT_TRUE(json_eq(real(kClimbCarry), items(profile_field(*combined, "velocity")).at(1)));
    EXPECT_TRUE(json_eq(real(1 + f32(.42)), items(profile_field(*combined, "position")).at(1)));
    const Value combined_value = to_value(*combined);
    const Value unit = items(key(combined_value, "movementUnits")).at(0);
    EXPECT_TRUE(json_eq(json(R"("ladder_climb")"), key(unit, "type")));
    EXPECT_TRUE(json_eq(json("[0]"), key(unit, "hitInputs")));
    // append_choice takes the program by const reference, so this mutation check passes by construction.
    EXPECT_TRUE(json_eq(original, to_value(*program)));
}

TEST(GenericOpenGenerationTests, FiveExistingLadderEpisodesUseTheGenericComposer) {
    const Value evidence = loads(read_bytes(std::string(PKC_TEST_FIXTURES) +
                                            "/contact-combinations/five-airborne-ladders.json"));
    const Value route = key(evidence, "route");
    Program program = empty_program(key(route, "initial"));
    std::int64_t cut = 0;
    for (const Value& event : items(key(route, "ladderEvents"))) {
        const Value choice = test::ladder_event_choice(event, cut);
        ASSERT_FALSE(is_null(choice));
        auto child = append_choice(program, choice_from_value(choice));
        ASSERT_TRUE(child.has_value());
        program = *child;
        cut = program.profile.duration;
    }
    EXPECT_EQ(5u, program.ladder_events.size());
    const Value candidate = key(evidence, "candidate");
    const Array& y = items(key(candidate, "y"));
    ASSERT_LE(static_cast<std::size_t>(cut + 1), y.size());
    EXPECT_TRUE(json_eq(array(Array(y.begin(), y.begin() + cut + 1)), profile_field(program, "position")));
    EXPECT_FALSE(program.profile.grounded.back());
}

// The Frontier over `scene` with no gate, node evaluator, screen, filter or run policy, and a budget from cancellation
// and the deadline (as DfsSearch builds it, src/search/dfs_search.cpp:633). `choices`, when set, replaces the
// generators.
using Choices = std::function<std::vector<MovementChoice>(MovementType kind, const GenerationContext& context)>;
Frontier persistent_programs(Generation& generation, const Scene& scene, const MovementSettings& settings,
                             InteractionGate& gate,
                             const AnchorScene& anchors, std::function<void()> budget, Choices choices = {}) {
    FrontierOptions options;
    options.scene = scene;
    options.settings = settings;
    options.initial_programs = {program_from_value(object(
        with(fields(to_value(pkc::empty_program(scene.initial, .005))), "terminalSupport", text(scene.start_block))))};
    options.policy_context.reset();
    options.threshold = .005;
    options.comparison_policy = kComparisonPolicyVersion;
    FrontierHooks hooks;
    hooks.budget = std::move(budget);
    hooks.priority = [](const Program& p, const std::string& identity) {  // processing_key
        return priority_key(comparison_label(p, 0, std::nullopt, identity, ComparisonMode::ordinary));
    };
    hooks.ineligibility = [](Program&) { return std::optional<ExclusionProof>{}; };
    hooks.live_programs = [] { return std::vector<Program>{}; };
    hooks.evaluate_node = [](Program&, OrderedMap<NodeEntry>&) -> NodeEvaluation {
        ADD_FAILURE() << "no node evaluator";
        throw std::runtime_error("no node evaluator");
    };
    const auto generation_scene = std::make_shared<const GenerationScene>(scene);
    hooks.node_search = [scene, settings, &gate, &anchors, generation_scene, choices](std::string&) {
        NodeSearch search;
        NodeFrame& f = search.frame;
        f.goal_face = gate.geometry().goal_face(scene).name;
        f.scene = scene;
        f.scene.goal_face = f.goal_face;
        f.task_face = f.goal_face;
        f.transfers = {};
        f.guide_plan.anchors = {"start", "goal"};
        f.max_inputs = settings.domain.max_inputs;
        f.types = settings.domain.types;
        f.policy_context.reset();
        search.gate = &gate;
        search.anchors = &anchors;
        search.choices_fn = [generation_scene, choices](MovementType kind, const GenerationContext& context) {
            if (choices) return choices(kind, context);
            GenerationContext ungated = context;
            ungated.gate = nullptr;
            ungated.scene = generation_scene;
            return generate_choices(kind, ungated);
        };
        search.screen_fn = [](Program&, NodeEffects&) -> std::optional<ScreenProof> { return std::nullopt; };
        return search;
    };
    hooks.apply = [](const NodeEffects&, const std::string&) {};
    hooks.ordinary = [](const Program&) { return false; };
    hooks.termination = [] { return std::optional<Termination>{}; };
    return Frontier(generation, std::move(options), std::move(hooks));
}

// Movement types are a closed set, so an out-of-order generator runs as the one existing type the settings allow.
TEST(GenericQueueTests, NewRegisteredTypesAndCostOrderNeedNoPairSpecificQueueLogic) {
    const Scene scene = prepare_scene(test::fixture("movement/generic-grind-blip.json"));
    InteractionGate gate(scene);
    const AnchorScene anchors(scene);
    const std::string goal = scene.goal_block;
    const Choices generator = [goal](MovementType kind, const GenerationContext& context) {
        std::vector<MovementChoice> out;
        for (std::int64_t duration : {2, 1}) {
            std::vector<VerticalContact> contacts;
            for (std::int64_t t = 0; t < duration; ++t)
                contacts.push_back(VerticalContact{t + 1, -1, 1., std::nullopt, std::nullopt, std::nullopt,
                                                   std::nullopt});
            const Trace trace = replay(context.state, duration, false, contacts, {}, .005);
            const std::optional<MovementChoice> choice =
                movement_choice(kind, context.state, std::make_shared<const Trace>(trace), {}, {}, {}, goal,
                                LandingPhase::post);
            if (choice) out.push_back(*choice);
        }
        return out;
    };
    Scene limited = scene;
    limited.movement_search = MovementSearch{};
    limited.movement_search->types = std::vector<MovementType>{MovementType::normal};
    limited.movement_search->max_inputs = 3;
    const MovementSettings settings = movement_settings(limited);
    Generation report;
    Frontier source = persistent_programs(report, scene, settings, gate, anchors, [] {}, generator);
    std::vector<std::int64_t> durations;
    while (std::optional<Program> p = source.next()) durations.push_back(p->profile.duration);
    EXPECT_EQ((std::vector<std::int64_t>{1, 2}), durations);
    ASSERT_TRUE(report.report.has_value());
    EXPECT_TRUE(report.report->continuation.exhausted);
}

double monotonic() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

TEST(GenericQueueTests, CancellationDeadlinesAndLimitsPreserveUnknownCoverage) {
    const Scene scene = prepare_scene(test::fixture("movement/generic-grind-blip.json"));
    InteractionGate gate(scene);
    const AnchorScene anchors(scene);
    bool cancel = true;
    const double deadline = monotonic() - 1;
    const std::vector<std::pair<std::function<void()>, Termination>> cases = {
        {[cancel] {
             if (cancel) throw Timeout(Termination::cancelled);
         },
         Termination::cancelled},
        {[deadline] {
             if (monotonic() >= deadline) throw Timeout(Termination::deadline);
         },
         Termination::deadline}};
    for (const auto& [budget, expected] : cases) {
        SCOPED_TRACE(codec::enum_name(expected));
        Generation report;
        Frontier source = persistent_programs(report, scene, movement_settings(scene), gate, anchors, budget);
        std::vector<Program> emitted;
        while (std::optional<Program> p = source.next()) emitted.push_back(*p);
        EXPECT_TRUE(emitted.empty());
        ASSERT_TRUE(report.report.has_value());
        EXPECT_EQ(expected, report.report->termination);
        EXPECT_FALSE(report.report->minimum_ticks_proven);
        EXPECT_FALSE(report.report->continuation.exhausted);
    }
}

using test::worker;
using test::route_compiler;

// The first generated choice (no gate) the predicate accepts whose program is in reach (test::in_reach), appended to
// the program; the predicate reads the choice's JSON.
Program select(const Program& program, const Scene& scene, MovementType kind,
               const std::function<bool(const Value& choice)>& predicate) {
    GenerationContext context;
    context.program = std::make_shared<const Program>(program);
    context.state = boundary_state(program);
    context.max_inputs = 100 - program.profile.duration;
    context.scene = std::make_shared<const GenerationScene>(scene);
    context.launch = AnchorScene(scene).launch_of(program);
    for (const MovementChoice& choice : generate_choices(kind, context)) {
        if (!predicate(to_value(choice))) continue;
        const std::optional<Program> combined = append_choice(program, choice);
        if (!combined) throw std::runtime_error("Generated choice cannot extend its consumed state");
        if (test::in_reach(scene, *combined)) return *combined;
    }
    throw std::runtime_error("not found");
}

// GenericNumericalTests.solve(scene, program): compile_program, then solve_contact_branches with no generator, so a
// hit ends its branch.
Value numerical_solve(const Scene& scene, const Program& program) {
    const Route route = compile_program(scene, scene_geometry(scene), program, true);
    RepairOptions options;
    options.seconds = 15;
    options.candidate_seconds = 2;
    options.retries = 1;
    options.geometry = scene.collision_scene;
    options.faces = scene.geometry;
    const Value result = to_value(solve_contact_branches(route, route.profile, route_compiler(), options, nullptr));
    if (!json_equal(text("feasible"), key(result, "status"))) {
        ADD_FAILURE() << canonical_json(result);
        throw std::runtime_error("status is not feasible");
    }
    const Value best = key(result, "best");
    const Value candidate = key(best, "candidate");
    const Value initial = to_value(scene.initial);
    EXPECT_TRUE(is_truthy(key(key(best, "geometryCheck"), "feasible")));
    EXPECT_TRUE(json_eq(test::every_other(key(initial, "position")), items(key(candidate, "positions")).at(0)));
    EXPECT_TRUE(json_eq(test::every_other(key(initial, "velocity")), items(key(candidate, "velocity")).at(0)));
    return best;
}

bool none_between(const Value& list) {  // no truthy item but the first and last
    const Array& all = items(list);
    for (std::size_t i = 1; i + 1 < all.size(); ++i)
        if (is_truthy(all[i])) return false;
    return true;
}

Value case_events(const Value& choice) { return key(key(choice, "profile"), "caseEvents"); }

TEST(GenericNumericalTests, GrindThenAirborneBlipComposeIntoOneMovement) {
    REQUIRE_WORKER();
    const Scene scene = prepare_scene(test::fixture("movement/generic-grind-blip.json"));
    // The grind and its blip onto the goal are one whole move.
    const Program program = select(default_program(scene), scene, MovementType::ceiling, [&](const Value& c) {
        const Array& cases = items(case_events(c));
        return cases.size() == 2 && json_equal(key(cases.at(0), "case"), text("grind")) &&
               json_equal(key(cases.at(1), "case"), text("blip")) &&
               json_equal(get_or_null(fields(c), "terminalSupport"), text(scene.goal_block));
    });
    const Value best = numerical_solve(scene, program);
    const Value plan = key(best, "plan");
    EXPECT_TRUE(json_eq(json("5"), key(plan, "ticks")));
    EXPECT_TRUE(json_eq(json(R"(["ceiling", "normal", "stepping"])"), types(key(plan, "movementUnits"))));
    EXPECT_TRUE(none_between(key(key(best, "candidate"), "onGround")));
    EXPECT_TRUE(json_eq(json("[true, false, false, false, false]"), key(plan, "jump")));
}

TEST(GenericNumericalTests, AnchorSearchFindsTheGrindThenBlipOntoTheRaisedFloor) {
    REQUIRE_WORKER();
    const Value request = test::fixture("movement/generic-grind-blip.json");
    SolveCaseOptions options;
    options.worker = worker();
    pkc::Run run{options};
    const Value fixture = object({{"request", request}, {"settings", json(R"({"seconds": 60})")}});
    const SearchTask task = prepare_search_task(fixture);
    const Settings settings = prepare_search_settings(fixture, options, task);
    const Value result = to_value(find_checkpoint_route(run, task, settings, {}), settings);
    EXPECT_TRUE(json_eq(json(R"("exhausted")"), key(result, "termination")));
    const Value frames = key(key(key(result, "searchState"), "dfs"), "frames");
    ASSERT_EQ(1u, items(frames).size());  // (frame,) = ...
    const Value records = key(items(frames)[0], "records");
    const Value* grind_blip = nullptr;
    for (const Value& r : items(records))
        if (is_truthy(get_or_null(fields(r), "witness")) && json_equal(key(r, "ticks"), integer_value(5))) {
            grind_blip = &r;
            break;
        }
    ASSERT_NE(nullptr, grind_blip);
    EXPECT_TRUE(json_eq(json("[true, false, false, false, false]"), key(key(key(*grind_blip, "witness"), "plan"), "jump")));
    // The grind-then-blip finish is the final frame's first: it bounds the frame (frame-best reserves) before a
    // single-jump finish can latch the span as a hard transfer and exclude it, so it is confirmed and wins.
    EXPECT_TRUE(json_eq(json(R"("confirmed")"), key(key(*grind_blip, "frameEnd"), "status")));
    EXPECT_TRUE(json_eq(json("5"), key(key(key(result, "best"), "plan"), "ticks")));
}

TEST(GenericNumericalTests, RepeatedCeilingTypeWithBlipAndGroundMovementBetween) {
    REQUIRE_WORKER();
    const Scene scene = prepare_scene(test::fixture("movement/generic-repeat-ceiling.json"));
    Program program = default_program(scene);
    // The grind under the ceiling and its blip onto the raised floor are one whole move.
    program = select(program, scene, MovementType::ceiling, [](const Value& c) {
        const Array& cases = items(case_events(c));
        return cases.size() == 2 && json_equal(key(cases.at(0), "case"), text("grind")) &&
               json_equal(key(cases.at(0), "face"), text("ceiling under")) &&
               json_equal(key(cases.at(1), "case"), text("blip")) &&
               json_equal(get_or_null(fields(c), "terminalSupport"), text("raised"));
    });
    for (int i = 0; i < 3; ++i)
        program = select(program, scene, MovementType::normal, [](const Value& c) {
            const Value profile = key(c, "profile");
            return json_equal(key(profile, "duration"), integer_value(1)) && !is_truthy(items(key(profile, "jump")).at(0)) &&
                   json_equal(get_or_null(fields(c), "terminalSupport"), text("raised"));
        });
    // The ceiling hit and its landing on the goal are one whole move.
    program = select(program, scene, MovementType::ceiling, [](const Value& c) {
        bool hit = false;
        for (const Value& e : items(key(key(c, "profile"), "contactEvents")))
            hit = hit || json_equal(key(e, "face"), text("second_ceiling under"));
        return hit && json_equal(get_or_null(fields(c), "terminalSupport"), text("goal"));
    });
    const Value best = numerical_solve(scene, program);
    const Value plan = key(best, "plan");
    EXPECT_TRUE(json_eq(json("12"), key(plan, "ticks")));
    std::int64_t ceilings = 0;
    for (const Value& u : items(key(plan, "movementUnits"))) ceilings += json_equal(key(u, "type"), text("ceiling"));
    EXPECT_EQ(2, ceilings);
    const Array& y = items(key(key(best, "candidate"), "y"));
    ASSERT_GE(y.size(), 9u);  // y holds items 5 to 8
    EXPECT_TRUE(json_eq(json("[0.75, 0.75, 0.75, 0.75]"), array(Array(y.begin() + 5, y.begin() + 9))));
    Array jumps;
    const Array& jump = items(key(plan, "jump"));
    for (std::size_t t = 0; t < jump.size(); ++t)
        if (is_truthy(jump[t])) jumps.push_back(integer_value(static_cast<std::int64_t>(t)));
    EXPECT_TRUE(json_eq(json("[0, 8]"), array(jumps)));
}

// test_two_airborne_ladders_continue_into_blip_without_a_support_reset and
// test_five_airborne_ladders_share_the_same_generic_route_compilation were deleted with the deprecated ladder-event
// route evaluation (docs/design/ROUTE_EVENT_EVALUATION.md).

TEST(FreeTraceTests, EachHeightsFreeTraceIsSimulatedOnceAndItsHeadIsAShorterReplay) {
    // The geometry's free trace at a height is the simulator's replay from rest there, one object per height and jump
    // flag; its first n inputs are exactly what a replay of n inputs gives (the approach's move reads them).
    const Scene scene = prepare_scene(key(test::stepping_fixture("blip_up"), "request"));
    const SceneGeometry& geometry = scene_geometry(scene);
    std::size_t heads = 0;
    for (const Face& top : geometry.faces(1, 1))
        for (const bool jumping : {true, false}) {
            SCOPED_TRACE(top.name + (jumping ? " jump" : " fall"));
            const std::shared_ptr<const Trace>& free = geometry.free_trace(top.plane, jumping);
            EXPECT_EQ(free.get(), geometry.free_trace(top.plane, jumping).get());
            const ScalarState rest = rest_state(top.plane);
            EXPECT_TRUE(json_eq(codec::encode(replay(rest, 200, jumping, {}, {}, kVerticalThreshold)),
                                codec::encode(*free)));
            for (std::int64_t n = 1; n <= 200; ++n, ++heads)
                ASSERT_TRUE(json_eq(codec::encode(replay(rest, n, jumping, {}, {}, kVerticalThreshold)),
                                    codec::encode(trace_head(*free, n))))
                    << n;
        }
    EXPECT_GT(heads, 0u);
    EXPECT_THROW(trace_head(*geometry.free_trace(1., true), 201), std::invalid_argument);
}

}  // namespace
}  // namespace pkc
