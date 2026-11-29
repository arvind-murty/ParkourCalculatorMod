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
#include "pkc/constraints/contacts.hpp"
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
#include "support/compiler.hpp"
#include "support/movement.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY, which has no native constant

// The test's initial(y=1).
ScalarState initial(std::int64_t y = 1) {
    ScalarState s;
    s.position = whole(y);
    s.velocity = flt(kRestCarry);
    s.on_ground = true;
    s.previous_horizontal_collision = false;
    return s;
}

Value scalar_value(const ScalarState& s) {
    return object({{"position", value(s.position)}, {"velocity", value(s.velocity)}, {"onGround", boolean(s.on_ground)},
                   {"previousHorizontalCollision", boolean(s.previous_horizontal_collision)}});
}

// movement/program.empty_program(initial) with its default threshold; the native one is private to
// search/application.cpp, so the test builds the Python's dict (scalar_initial included).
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
        "composition": "movement_program", "landingPhase": "post"})"));
    put(profile, "position", array({at(s, "position")}));
    put(profile, "velocity", array({at(s, "velocity")}));
    put(profile, "grounded", array({at(s, "onGround")}));
    Object program = fields(json(R"({"ladderEvents": [], "movementUnits": [], "terminal": "open",
        "terminalSupport": null, "interactions": 0, "trace": null})"));
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program_from_value(object(program));
}

GenerationContext state_context(const Program& program) {  // dict(state=boundary_state(program))
    GenerationContext c;
    c.state = boundary_state(program);
    return c;
}

std::vector<VerticalContact> floor_contact() {  // vertical=[dict(state=1, plane=1, direction=-1)]
    VerticalContact c;
    c.state = 1;
    c.plane = whole(1);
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
        const auto choice = event_choice(context, "normal", context.state, 1, false, supported("floor"));
        ASSERT_TRUE(choice.has_value());
        auto child = append_choice(program, *choice);
        ASSERT_TRUE(child.has_value());
        program = *child;
        EXPECT_EQ(t + 1, program.profile.duration);
    }
    EXPECT_TRUE(py_eq(json("[1, 1, 1, 1, 1, 1, 1, 1]"), profile_field(program, "position")));
    EXPECT_TRUE(py_eq(json("[true, true, true, true, true, true, true, true]"), profile_field(program, "grounded")));
    EXPECT_TRUE(py_eq(array(Array(8, real(kRestCarry))), profile_field(program, "velocity")));
}

TEST(GenericCompositionTests, UnboundedRepeatedEventTypesShareTheSameAppendContract) {
    Program program = empty_program(scalar_value(initial()));
    for (std::int64_t index = 0; index < 5; ++index) {
        const GenerationContext context = state_context(program);
        const Num y = context.state.position;
        CaseEvent event;
        event.movement_case = "normal_step";
        event.input = 0;
        event.plane = add(y, flt(.5));
        event.boxes = {{whole(0), y, whole(0), whole(1), add(y, flt(.5)), whole(1)}};
        event.anchors = {{"hit", 1}};
        const auto choice = named_choice(context, "stepping", context.state, event, false, {}, {}, std::to_string(index), {});
        ASSERT_TRUE(choice.has_value());
        auto child = append_choice(program, *choice);
        ASSERT_TRUE(child.has_value());
        program = *child;
    }
    EXPECT_TRUE(py_eq(json("[1, 1.5, 2, 2.5, 3, 3.5]"), profile_field(program, "position")));
    const Value p = to_value(program);
    EXPECT_TRUE(py_eq(json(R"(["stepping", "stepping", "stepping", "stepping", "stepping"])"), types(key(p, "movementUnits"))));
    Array hits, states;
    const Value case_events = profile_field(program, "caseEvents"), contacts = profile_field(program, "contacts");
    for (const Value& e : items(case_events)) {
        const Value anchors = key(e, "anchors");
        hits.push_back(key(anchors, "hit"));
    }
    for (const Value& c : items(contacts)) states.push_back(key(c, "state"));
    EXPECT_TRUE(py_eq(json("[1, 2, 3, 4, 5]"), array(hits)));
    EXPECT_TRUE(py_eq(json("[1, 2, 3, 4, 5]"), array(states)));
}

TEST(GenericCompositionTests, GrindCanEndInAirThenChooseAnotherMovementType) {
    Program program = empty_program(scalar_value(initial()));
    GenerationContext context = state_context(program);
    CaseEvent grind;
    grind.movement_case = "grind";
    grind.input = 0;
    grind.plane = whole(1);
    grind.clearance = flt(.1);
    grind.boxes = {{whole(1), flt(2.9), whole(0), whole(2), whole(4), whole(1)}};
    grind.anchors = {{"jump", 1}};
    auto choice = named_choice(context, "ceiling", context.state, grind, true, {}, {}, std::nullopt, {});
    ASSERT_TRUE(choice.has_value());
    auto child = append_choice(program, *choice);
    ASSERT_TRUE(child.has_value());
    program = *child;
    EXPECT_FALSE(boundary_state(program).on_ground);
    EXPECT_FALSE(program.terminal_support.value.has_value());
    context = state_context(program);
    choice = event_choice(context, "normal", context.state, 1, false, supported("floor"));
    ASSERT_TRUE(choice.has_value());
    child = append_choice(program, *choice);
    ASSERT_TRUE(child.has_value());
    program = *child;
    context = state_context(program);
    choice = event_choice(context, "normal", context.state, 1, true, ChoiceParts{});
    ASSERT_TRUE(choice.has_value());
    child = append_choice(program, *choice);
    ASSERT_TRUE(child.has_value());
    program = *child;
    // assertAlmostEqual: round(a - b, 7) == 0.
    EXPECT_LT(std::abs(program.profile.position.back().value - (1 + f32(.42))), 0.5e-7);
    EXPECT_TRUE(py_eq(json("[true, false, true]"), profile_field(program, "jump")));
    const Value p = to_value(program);
    EXPECT_TRUE(py_eq(json(R"(["ceiling", "normal", "normal"])"), types(key(p, "movementUnits"))));
}

TEST(GenericCompositionTests, WrongBoundaryAndHorizonAreRejectedWithoutMutatingPrefix) {
    const Program program = empty_program(scalar_value(initial()));
    const Value saved = to_value(program);
    GenerationContext context;
    context.state = initial();
    const auto choice = event_choice(context, "normal", initial(), 1, true, ChoiceParts{});
    ASSERT_TRUE(choice.has_value());
    MovementChoice bad = *choice;
    bad.initial.velocity = whole(1);
    EXPECT_THROW(append_choice(program, bad), std::invalid_argument);
    EXPECT_FALSE(append_choice(program, *choice, 0).has_value());
    // append_choice takes the program by const reference, so this mutation check passes by construction.
    EXPECT_TRUE(py_eq(saved, to_value(program)));
}

using test::stepping_fixture;

// movement/program.empty_program(scene['initial']) with its default threshold.
Program default_program(const Value& scene) { return program_from_value(pkc::empty_program(key(scene, "initial"), .005)); }

TEST(GenericOpenGenerationTests, AllSteppingCasesEndAtTheirEventInsteadOfAForcedLandingTail) {
    for (const std::string name :
         {"normal_step", "slab_boost", "blip", "blip_up", "corner_blip", "corner_blip_up", "corner_jump_cancel", "grind"}) {
        SCOPED_TRACE(name);
        const Value data = stepping_fixture(name);
        const Value scene = prepare_scene(key(data, "request"));
        const Program program = default_program(scene);
        const std::string kind_case = as_text(key(data, "case"));
        GenerationContext context;  // interactionGate=None: the context's own scene
        context.program = std::make_shared<const Program>(program);
        context.state = boundary_state(program);
        context.max_inputs = 40;
        context.cases = std::set<std::string>{kind_case};
        context.scene = std::make_shared<const GenerationScene>(scene);
        std::optional<MovementChoice> choice;
        for (const MovementChoice& c : generate_choices(name == "grind" ? "ceiling" : "stepping", context)) {
            const bool matches = std::any_of(c.profile.case_events.begin(), c.profile.case_events.end(),
                                             [&](const CaseEvent& e) { return e.movement_case == kind_case; });
            if (matches) {
                choice = c;
                break;
            }
        }
        ASSERT_TRUE(choice.has_value());  // next(...) of nothing raises
        const Value profile = to_value(choice->profile);
        const Value events = key(profile, "caseEvents");
        const Value event = items(events).at(0);
        EXPECT_EQ(as_int(key(event, "input")) + 1, choice->profile.duration);
        EXPECT_TRUE(append_choice(program, *choice).has_value());
        if (name == "blip_up" || name == "corner_blip" || name == "corner_blip_up") {
            EXPECT_TRUE(choice->profile.grounded.back());
            EXPECT_FALSE(choice->terminal_support.value.has_value());
        }
        if (name == "slab_boost" || name == "grind" || name == "corner_jump_cancel") {
            EXPECT_EQ(1, choice->profile.duration);
            EXPECT_FALSE(choice->profile.grounded.back());
        }
    }
}

// movement_choice(kind, initial, trace, units=, ladder_events=) is the native movement_choice_value; replay(state, 1,
// ladder=[True, False]) is trace_ladder_schedule with replay's arguments.
TEST(GenericOpenGenerationTests, BoundaryEntryHitRefreshesClimbingImmediatelyAndRefinesOwnership) {
    const Program empty = empty_program(scalar_value(initial()));
    ChoiceParts parts;
    parts.finite = contact_events_from_value(json(R"([{"leg": 0, "offset": 0, "axis": "X", "direction": 1, "plane": 0.7,
                                                       "box": [1, 0, 0, 2, 3, 1], "role": "contact"}])"));
    const auto choice = event_choice(GenerationContext{}, "normal", initial(), 1, true, parts);
    ASSERT_TRUE(choice.has_value());
    const std::optional<Program> program = append_choice(empty, *choice);
    ASSERT_TRUE(program.has_value());
    const Value original = to_value(*program);
    const Value state = scalar_value(boundary_state(*program, true));
    EXPECT_TRUE(py_eq(real(kClimbCarry), key(state, "velocity")));
    const Value trace = trace_ladder_schedule(state, json("[true, false]"), json("[false]"), json("[false]"), json("[null]"),
                                              kNull, integer_value(0), json("[]"), kNull, false, real(.005));
    Object event = fields(json(R"({"column": {"id": "ladder", "x": 0, "z": 0, "minY": 1, "maxY": 2},
        "wall": {"mode": "fall_only", "axis": "X", "direction": 1, "plane": 0.5, "parts": []},
        "entryFace": {"family": "side", "channel": "side:Z:-1", "axis": "Z", "direction": -1, "plane": 0},
        "exitFace": {"axis": "Z", "direction": 1, "plane": 1}})"));
    Object schedule = fields(json(R"({"ticks": 1, "entryState": 0, "exitState": 1, "exitKind": "side", "hit": [false],
                                      "sneak": [false], "ladderTicks": [true, false]})"));
    put(schedule, "trace", trace);
    put(event, "schedule", object(schedule));
    const Array units = items(json(R"([{"type": "ladder_fall", "start": 0, "end": 1, "occupiedStates": [0, 1], "sneakInputs": []}])"));
    const Value child = movement_choice_value("ladder_fall", state, fields(trace), {}, units, {object(event)});
    ASSERT_FALSE(is_null(child));
    const std::optional<Program> combined = append_choice(*program, choice_from_value(child));
    ASSERT_TRUE(combined.has_value());
    EXPECT_TRUE(py_eq(json("[false, true, false]"), profile_field(*combined, "ladderTicks")));
    EXPECT_TRUE(py_eq(real(kClimbCarry), items(profile_field(*combined, "velocity")).at(1)));
    EXPECT_TRUE(py_eq(real(1 + f32(.42)), items(profile_field(*combined, "position")).at(1)));
    const Value combined_value = to_value(*combined);
    const Value unit = items(key(combined_value, "movementUnits")).at(0);
    EXPECT_TRUE(py_eq(json(R"("ladder_climb")"), key(unit, "type")));
    EXPECT_TRUE(py_eq(json("[0]"), key(unit, "hitInputs")));
    // append_choice takes the program by const reference, so this mutation check passes by construction.
    EXPECT_TRUE(py_eq(original, to_value(*program)));
}

TEST(GenericOpenGenerationTests, FiveExistingLadderEpisodesUseTheGenericComposer) {
    const Value evidence = loads(read_bytes(std::string(PKC_TEST_FIXTURES) +
                                            "/../../research/contact-combinations/five-airborne-ladders.json"));
    const Value route = key(evidence, "route");
    Program program = empty_program(key(route, "initial"));
    std::int64_t cut = 0;
    for (const Value& event : items(key(route, "ladderEvents"))) {
        const Value choice = ladder_event_choice(event, cut);
        ASSERT_FALSE(is_null(choice));  // append_choice(program, None) raises in Python
        auto child = append_choice(program, choice_from_value(choice));
        ASSERT_TRUE(child.has_value());
        program = *child;
        cut = program.profile.duration;
    }
    EXPECT_EQ(5u, program.ladder_events.size());
    const Value candidate = key(evidence, "candidate");
    const Array& y = items(key(candidate, "y"));
    ASSERT_LE(static_cast<std::size_t>(cut + 1), y.size());
    EXPECT_TRUE(py_eq(array(Array(y.begin(), y.begin() + cut + 1)), profile_field(program, "position")));
    EXPECT_FALSE(program.profile.grounded.back());
}

// persistent_programs(scene, settings=..., report=..., context_adapter=<interactionGate=None>) with no node evaluator,
// screen, filter or run policy, and the budget closure Python builds from cancel_event and deadline (as DfsSearch
// builds it, src/search/dfs_search.cpp:633). `choices`, when set, replaces the generators (Python's registered
// test generator).
using Choices = std::function<std::vector<MovementChoice>(const std::string& kind, const GenerationContext& context)>;
Frontier persistent_programs(Generation& generation, const Value& scene, const Value& settings, InteractionGate& gate,
                             const AnchorScene& anchors, std::function<void()> budget, Choices choices = {}) {
    FrontierOptions options;
    options.scene = scene;
    options.settings = settings;
    options.initial_programs = {object(with(fields(pkc::empty_program(key(scene, "initial"), .005)), "terminalSupport",
                                            key(scene, "startBlock")))};
    options.policy_context = kNull;
    options.threshold = .005;
    options.comparison_policy = kComparisonPolicyVersion;
    FrontierHooks hooks;
    hooks.budget = std::move(budget);
    hooks.priority = [](const Value& p, const std::string& identity) {  // processing_key
        return priority_key(comparison_label(program_from_value(p), 0, std::nullopt, identity, "ordinary", {}, {}));
    };
    hooks.eligible = [](Value&) { return true; };
    hooks.live_programs = [] { return std::vector<Value>{}; };
    hooks.evaluate_node = [](Value&, OrderedMap<Value>&) -> Value {
        ADD_FAILURE() << "no node evaluator";
        throw std::runtime_error("no node evaluator");
    };
    const auto generation_scene = std::make_shared<const GenerationScene>(scene);
    hooks.node_search = [scene, settings, &gate, &anchors, generation_scene, choices](Value&) {
        NodeSearch search;
        NodeFrame& f = search.frame;
        f.scene = scene;
        f.goal_block = as_text(key(scene, "goalBlock"));
        f.goal_blocks = {f.goal_block};
        f.task_block = f.goal_block;
        f.hard_latches = json("{}");
        f.transfers = json("{}");
        f.guide_plan = json(R"({"anchors": ["start", "goal"], "points": []})");
        f.max_inputs = as_int(key(settings, "maxInputs"));
        for (const Value& t : items(key(settings, "types"))) f.types.push_back(as_text(t));
        f.policy_context = kNull;
        search.gate = &gate;
        search.anchors = &anchors;
        search.choices_fn = [generation_scene, choices](const std::string& kind, const GenerationContext& context) {
            if (choices) return choices(kind, context);
            GenerationContext ungated = context;
            ungated.gate = nullptr;
            ungated.scene = generation_scene;
            return generate_choices(kind, ungated);
        };
        search.screen_fn = [](Program&, NodeEffects&) { return Value{nullptr}; };
        return search;
    };
    hooks.apply = [](const NodeEffects&, const Value&) {};
    hooks.ordinary = [](const Value&) { return false; };
    hooks.termination = [] { return Value{nullptr}; };
    return Frontier(generation, std::move(options), std::move(hooks));
}

// The Python test registered a new movement type; native types are a closed set, so the same out-of-order generator
// runs as the one existing type the settings allow.
TEST(GenericQueueTests, NewRegisteredTypesAndCostOrderNeedNoPairSpecificQueueLogic) {
    const Value scene = prepare_scene(test::fixture("movement/generic-grind-blip.json"));
    InteractionGate gate(scene);
    const AnchorScene anchors(scene);
    const std::string goal = as_text(key(scene, "goalBlock"));
    const Choices generator = [goal](const std::string& kind, const GenerationContext& context) {
        std::vector<MovementChoice> out;
        for (std::int64_t duration : {2, 1}) {
            std::vector<VerticalContact> contacts;
            for (std::int64_t t = 0; t < duration; ++t)
                contacts.push_back(VerticalContact{t + 1, -1, Num{1., false}, std::nullopt, std::nullopt, std::nullopt,
                                                   std::nullopt});
            const Trace trace = replay(context.state, duration, false, contacts, {}, Num{.005, false});
            const std::optional<MovementChoice> choice = movement_choice(kind, context.state, trace, {}, {}, {}, goal,
                                                                         "post", {});
            if (choice) out.push_back(*choice);
        }
        return out;
    };
    const Value settings = movement_settings(
        object(with(fields(scene), "movementSearch", json(R"({"types": ["normal"], "maxInputs": 3})"))));
    Generation report;
    Frontier source = persistent_programs(report, scene, settings, gate, anchors, [] {}, generator);
    std::vector<std::int64_t> durations;
    while (std::optional<Value> p = source.next()) durations.push_back(as_int(key(key(*p, "profile"), "duration")));
    EXPECT_EQ((std::vector<std::int64_t>{1, 2}), durations);
    ASSERT_TRUE(report.report.has_value());
    EXPECT_TRUE(report.report->continuation.exhausted);
}

double monotonic() {  // time.monotonic()
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

TEST(GenericQueueTests, CancellationDeadlinesAndLimitsPreserveUnknownCoverage) {
    const Value scene = prepare_scene(test::fixture("movement/generic-grind-blip.json"));
    InteractionGate gate(scene);
    const AnchorScene anchors(scene);
    bool cancel = true;  // cancel.set()
    const double deadline = monotonic() - 1;
    const std::vector<std::pair<std::function<void()>, std::string>> cases = {
        {[cancel] {
             if (cancel) throw Timeout("cancelled");
         },
         "cancelled"},
        {[deadline] {
             if (monotonic() >= deadline) throw Timeout("deadline");
         },
         "deadline"}};
    for (const auto& [budget, expected] : cases) {
        SCOPED_TRACE(expected);
        Generation report;
        Frontier source = persistent_programs(report, scene, movement_settings(scene), gate, anchors, budget);
        std::vector<Value> emitted;
        while (std::optional<Value> p = source.next()) emitted.push_back(*p);
        EXPECT_TRUE(emitted.empty());
        ASSERT_TRUE(report.report.has_value());  // report['termination'] raises KeyError on an empty report
        EXPECT_EQ(expected, report.report->termination);
        EXPECT_FALSE(report.report->minimum_ticks_proven);
        EXPECT_FALSE(report.report->continuation.exhausted);
    }
}

using test::worker;
using test::coefficient_request;
using test::python_compiler;

// select(program, scene, kind, predicate): the first generated choice (interactionGate=None) the predicate accepts,
// appended to the program; the predicate reads the choice dict.
Program select(const Program& program, const Value& scene, const std::string& kind,
               const std::function<bool(const Value& choice)>& predicate) {
    GenerationContext context;
    context.program = std::make_shared<const Program>(program);
    context.state = boundary_state(program);
    context.max_inputs = 100 - program.profile.duration;
    context.scene = std::make_shared<const GenerationScene>(scene);
    for (const MovementChoice& choice : generate_choices(kind, context)) {
        if (!predicate(to_value(choice))) continue;
        const std::optional<Program> combined = append_choice(program, choice);
        if (!combined) throw std::runtime_error("Generated choice cannot extend its consumed state");
        return *combined;
    }
    throw std::runtime_error("StopIteration");
}

// GenericNumericalTests.solve(scene, program): compile_program, then solve_contact_branches with the scene's floor
// checks.
Value numerical_solve(const Value& scene, const Program& program) {
    const Value compiled = compile_program(scene, program, true);
    const Value profiles = key(compiled, "profiles");
    RepairOptions options;
    options.seconds = 15;
    options.candidate_seconds = 2;
    options.retries = 1;
    options.geometry = key(scene, "collisionScene");
    const Array checks = floor_checks(scene, {as_text(key(scene, "startBlock")), as_text(key(scene, "goalBlock"))},
                                      items(profiles), nullptr);
    const Value result = solve_contact_branches(key(compiled, "route"), profiles, array(checks), python_compiler(), options, nullptr);
    if (!py_equal(text("feasible"), key(result, "status"))) {
        ADD_FAILURE() << canonical_json(result);
        throw std::runtime_error("status is not feasible");  // assertEqual ends the test
    }
    const Value best = key(result, "best");
    const Value candidate = key(best, "candidate");
    const Value initial = key(scene, "initial");
    EXPECT_TRUE(py_truthy(key(key(best, "geometryCheck"), "feasible")));
    EXPECT_TRUE(py_eq(every_other(key(initial, "position")), items(key(candidate, "positions")).at(0)));
    EXPECT_TRUE(py_eq(every_other(key(initial, "velocity")), items(key(candidate, "velocity")).at(0)));
    return best;
}

bool none_between(const Value& list) {  // not any(list[1:-1])
    const Array& all = items(list);
    for (std::size_t i = 1; i + 1 < all.size(); ++i)
        if (py_truthy(all[i])) return false;
    return true;
}

Value case_events(const Value& choice) { return key(key(choice, "profile"), "caseEvents"); }

TEST(GenericNumericalTests, GrindThenAirborneBlipComposeIntoOneMovement) {
    REQUIRE_WORKER();
    const Value scene = prepare_scene(test::fixture("movement/generic-grind-blip.json"));
    Program program = select(default_program(scene), scene, "ceiling", [](const Value& c) {
        for (const Value& e : items(case_events(c)))
            if (py_equal(key(e, "case"), text("grind"))) return true;
        return false;
    });
    program = select(program, scene, "stepping", [&](const Value& c) {
        return py_equal(get_or_null(fields(c), "terminalSupport"), key(scene, "goalBlock")) &&
               py_equal(key(items(case_events(c)).at(0), "case"), text("blip"));
    });
    const Value best = numerical_solve(scene, program);
    const Value plan = key(best, "plan");
    EXPECT_TRUE(py_eq(json("5"), key(plan, "ticks")));
    EXPECT_TRUE(py_eq(json(R"(["ceiling", "normal", "stepping"])"), types(key(plan, "movementUnits"))));
    EXPECT_TRUE(none_between(key(key(best, "candidate"), "onGround")));
    EXPECT_TRUE(py_eq(json("[true, false, false, false, false]"), key(plan, "jump")));
}

TEST(GenericNumericalTests, AnchorSearchFindsTheGrindThenBlipOntoTheRaisedFloor) {
    REQUIRE_WORKER();
    const Value request = test::fixture("movement/generic-grind-blip.json");
    SolveCaseOptions options;
    options.worker = worker();
    pkc::Run run{options};
    Settings settings;
    settings.seconds = 60;
    const Value result = find_checkpoint_route(run, request, json(R"({"anchorSearch": {}})"), settings, kNull, kNull);
    EXPECT_TRUE(py_eq(json(R"("exhausted")"), key(result, "termination")));
    const Value frames = key(key(key(result, "searchState"), "dfs"), "frames");
    ASSERT_EQ(1u, items(frames).size());  // (frame,) = ...
    const Value records = key(items(frames)[0], "records");
    const Value* grind_blip = nullptr;
    for (const Value& r : items(records))
        if (py_truthy(get_or_null(fields(r), "witness")) && py_equal(key(r, "ticks"), integer_value(5))) {
            grind_blip = &r;
            break;
        }
    ASSERT_NE(nullptr, grind_blip);  // next(...) of nothing raises
    EXPECT_TRUE(py_eq(json("[true, false, false, false, false]"), key(key(key(*grind_blip, "witness"), "plan"), "jump")));
    // The grind-then-blip finish is the final frame's first: it bounds the frame (frame-best reserves) before a
    // single-jump finish can latch the span as a hard transfer and exclude it, so it is confirmed and wins.
    EXPECT_TRUE(py_eq(json(R"("confirmed")"), key(key(*grind_blip, "frameEnd"), "status")));
    EXPECT_TRUE(py_eq(json("5"), key(key(key(result, "best"), "plan"), "ticks")));
}

TEST(GenericNumericalTests, RepeatedCeilingTypeWithBlipAndGroundMovementBetween) {
    REQUIRE_WORKER();
    const Value scene = prepare_scene(test::fixture("movement/generic-repeat-ceiling.json"));
    Program program = default_program(scene);
    program = select(program, scene, "ceiling", [](const Value& c) {
        for (const Value& e : items(case_events(c))) {
            const Value boxes = key(e, "boxes");
            if (py_equal(key(e, "case"), text("grind")) && py_equal(items(items(boxes).at(0)).at(0), real(.85))) return true;
        }
        return false;
    });
    program = select(program, scene, "stepping", [](const Value& c) {
        return py_equal(get_or_null(fields(c), "terminalSupport"), text("raised")) &&
               py_equal(key(items(case_events(c)).at(0), "case"), text("blip"));
    });
    for (int i = 0; i < 3; ++i)
        program = select(program, scene, "normal", [](const Value& c) {
            const Value profile = key(c, "profile");
            return py_equal(key(profile, "duration"), integer_value(1)) && !py_truthy(items(key(profile, "jump")).at(0)) &&
                   py_equal(get_or_null(fields(c), "terminalSupport"), text("raised"));
        });
    program = select(program, scene, "ceiling", [](const Value& c) {
        for (const Value& e : items(key(key(c, "profile"), "contactEvents"))) {
            const Value boxes = key(e, "boxes");
            if (py_equal(items(items(boxes).at(0)).at(1), real(2.85))) return true;
        }
        return false;
    });
    program = select(program, scene, "normal", [&](const Value& c) {
        return !py_truthy(items(key(key(c, "profile"), "jump")).at(0)) &&
               py_equal(get_or_null(fields(c), "terminalSupport"), text("goal"));
    });
    const Value best = numerical_solve(scene, program);
    const Value plan = key(best, "plan");
    EXPECT_TRUE(py_eq(json("12"), key(plan, "ticks")));
    std::int64_t ceilings = 0;
    for (const Value& u : items(key(plan, "movementUnits"))) ceilings += py_equal(key(u, "type"), text("ceiling"));
    EXPECT_EQ(2, ceilings);
    const Array& y = items(key(key(best, "candidate"), "y"));
    ASSERT_GE(y.size(), 9u);  // y[5:9] has four items
    EXPECT_TRUE(py_eq(json("[0.75, 0.75, 0.75, 0.75]"), array(Array(y.begin() + 5, y.begin() + 9))));
    Array jumps;
    const Array& jump = items(key(plan, "jump"));
    for (std::size_t t = 0; t < jump.size(); ++t)
        if (py_truthy(jump[t])) jumps.push_back(integer_value(static_cast<std::int64_t>(t)));
    EXPECT_TRUE(py_eq(json("[0, 8]"), array(jumps)));
}

// test_two_airborne_ladders_continue_into_blip_without_a_support_reset and
// test_five_airborne_ladders_share_the_same_generic_route_compilation were deleted with the deprecated ladder-event
// route evaluation (docs/design/ROUTE_EVENT_EVALUATION.md).

}  // namespace
}  // namespace pkc
