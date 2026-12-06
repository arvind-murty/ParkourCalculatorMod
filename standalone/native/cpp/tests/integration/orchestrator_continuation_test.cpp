// Orchestrator continuation across envelopes.cpp, constraints/variants.cpp, search/frontier.cpp and
// search/comparison.cpp: interrupted screens and generators, saved variant sources and queue keys.
#include <algorithm>
#include <cstddef>
#include <functional>
#include <optional>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/constraints/variants.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/reachability/viability.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/dfs_state.hpp"
#include "pkc/search/frontier.hpp"
#include "pkc/search/identity.hpp"
#include "pkc/validation/numerical.hpp"
#include "schema.hpp"
#include "support/numerics.hpp"
#include "support/random.hpp"
#include "search/application_internal.hpp"
#include "support/search.hpp"
#include "support/values.hpp"
#include "support/variants.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

// reachable_envelopes(model, y) with its `model` entry, which reachable_envelopes leaves out.
Value envelopes(const Value& model, const Value& y = kNull) {
    Object e = fields(reachable_envelopes(model, y, std::nullopt));
    e.emplace_back("model", model);
    return object(std::move(e));
}

bool ruled_out(const Value& result) { return is_truthy(key(result, "ruledOut")); }

using test::reals;

using test::wall;
using test::number;

TEST(InteractionReachabilityTests, DiagonalDistanceBoundRejectsBoxRelaxationFalsePositive) {
    const Value envelope = envelopes(object({{"ticks", integer_value(1)}, {"position", json("[0.0, 0.0]")},
                                             {"velocity", json("[0.0, 0.0]")}, {"magnitude", json("[1.0]")},
                                             {"friction", json("[0.9]")},
                                             {"walls", array({wall("X", 1, "GE", .9), wall("Z", 1, "GE", .9)})}}));
    const Value contradiction = key(envelope, "contradiction");
    EXPECT_TRUE(json_eq(json(R"("norm_reach_contradiction")"), key(contradiction, "reason")));
}

TEST(InteractionReachabilityTests, AllAccelerationDirectionsAndSweptPhasesRemainInTheEnvelope) {
    test::Random rng(17923);
    for (int iteration = 0; iteration < 40; ++iteration) {
        const std::int64_t n = 12;
        std::vector<double> position, velocity, magnitude, friction, yaw;
        for (int i = 0; i < 2; ++i) position.push_back(rng.uniform(-3, 3));
        for (int i = 0; i < 2; ++i) velocity.push_back(rng.uniform(-.5, .5));
        for (std::int64_t i = 0; i < n; ++i) magnitude.push_back(rng.uniform(.01, .35));
        for (std::int64_t i = 0; i < n; ++i) friction.push_back(rng.uniform(.5, .95));
        for (std::int64_t i = 0; i < n; ++i) yaw.push_back(rng.uniform(-180, 180));
        Object model = fields(prepare_problem(object(
            {{"version", integer_value(1)}, {"ticks", integer_value(n)}, {"position", reals(position)},
             {"velocity", reals(velocity)}, {"magnitude", reals(magnitude)}, {"friction", reals(friction)},
             {"base", reals(std::vector<double>(n, 0.))}, {"yaw", reals(yaw)}, {"threshold", real(0.)},
             {"walls", array({})},
             {"objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", integer_value(n)}})}})));
        const Value candidate = validate(object(model), at(model, "yaw"));
        const Value positions = key(candidate, "positions");
        Array walls = items(at(model, "walls"));
        for (std::int64_t t : {4, 8, 12}) {
            const Array& point = items(items(positions).at(static_cast<std::size_t>(t)));
            for (std::size_t a = 0; a < 2; ++a) {
                const std::string axis = a == 0 ? "X" : "Z";
                const double coordinate = number(point.at(a));
                walls.push_back(wall(axis, t, "GE", coordinate - .01));
                walls.push_back(wall(axis, t, "LE", coordinate + .01));
            }
        }
        put(model, "walls", array(walls));
        const Value envelope = envelopes(object(model), reals(std::vector<double>(n + 1, 2.)));
        EXPECT_TRUE(is_null(key(envelope, "contradiction")));
        EXPECT_FALSE(ruled_out(interaction_reachability(envelope, object({}), true)));
        const Array& states = items(positions);
        const Value phases = key(envelope, "phases");
        for (std::size_t t = 0; t + 1 < states.size(); ++t) {
            const Array &a = items(states[t]), &b = items(states[t + 1]);
            const Value corner = array({b.at(0), a.at(1)});
            const std::vector<std::pair<std::string, std::vector<Value>>> sweeps{
                {"Y", {states[t]}}, {"X", {states[t], corner}}, {"Z", {corner, states[t + 1]}}};
            for (const auto& [phase, points] : sweeps) {
                const Value phase_box = key(items(phases).at(t), phase);
                for (const Value& p : points)
                    for (std::size_t k = 0; k < 2; ++k) {
                        const Value range = key(phase_box, k == 0 ? "X" : "Z");
                        const double lo = number(items(range).at(0)), hi = number(items(range).at(1));
                        const double v = number(items(p).at(k));
                        EXPECT_LE(lo - 1e-7, v);
                        EXPECT_GE(hi + 1e-7, v);
                    }
            }
        }
    }
}

TEST(InteractionReachabilityTests, RequiredAndUnwantedInteractionsUseTheSameQuery) {
    const Value envelope = envelopes(object({{"ticks", integer_value(1)}, {"position", json("[0.0, 0.0]")},
                                             {"velocity", json("[0.0, 0.0]")}, {"magnitude", json("[0.1]")},
                                             {"friction", json("[0.9]")}, {"walls", array({})}}),
                                     json("[1.0, 1.0]"));
    EXPECT_TRUE(ruled_out(interaction_reachability(envelope, array({wall("X", 1, "GE", 3.)}))));
    const Value distant = json(R"({"regions": [{"tick": 0, "phase": "X", "bounds": [3.0, 0.0, -1.0, 4.0, 2.0, 1.0],
                                                "interior": true}]})");
    EXPECT_TRUE(ruled_out(interaction_reachability(envelope, distant)));
    const Value nearby = json(R"({"regions": [{"tick": 0, "phase": "X", "bounds": [-0.2, 0.0, -0.2, 0.2, 2.0, 0.2],
                                               "interior": true}]})");
    EXPECT_FALSE(ruled_out(interaction_reachability(envelope, nearby)));
    EXPECT_FALSE(ruled_out(interaction_reachability(envelope, object({{"alternatives", array({distant, nearby})}}))));
}

TEST(InteractionReachabilityTests, DiskRelaxationRulesOutVelocityPositionCoupling) {
    Object model{{"ticks", integer_value(2)}, {"position", json("[0.0, 0.0]")}, {"velocity", json("[0.0, 0.0]")},
                 {"magnitude", json("[1.0, 0.0]")}, {"friction", json("[1.0, 1.0]")}, {"threshold", real(0.)},
                 {"walls", array({wall("X", 1, "GE", .9), wall("X", 2, "LE", 1.5)})}};
    const Value envelope = envelopes(object(model));
    EXPECT_FALSE(ruled_out(interaction_reachability(envelope, object({}))));
    EXPECT_TRUE(json_eq(json(R"("disk_control_relaxation_infeasible")"),
                      key(interaction_reachability(envelope, object({}), true), "reason")));
    put(model, "walls", array({wall("X", 1, "GE", .9), wall("X", 2, "LE", 2.1)}));
    EXPECT_FALSE(ruled_out(interaction_reachability(envelopes(object(model)), object({}), true)));
}

TEST(InteractionReachabilityTests, SelectedClipsDoNotExcludeTheirFeasibleControls) {
    test::Random rng(37091);
    for (std::int64_t axis : {0, 1}) {
        for (int iteration = 0; iteration < 15; ++iteration) {
            std::vector<double> yaw;
            for (int i = 0; i < 8; ++i) yaw.push_back(rng.uniform(-180, 180));
            Object model = fields(prepare_problem(object(
                {{"version", integer_value(1)}, {"ticks", integer_value(8)}, {"position", json("[0.0, 0.0]")},
                 {"velocity", json("[0.2, -0.1]")}, {"magnitude", reals(std::vector<double>(8, .2))},
                 {"friction", reals(std::vector<double>(8, .91))}, {"base", reals(std::vector<double>(8, 0.))},
                 {"yaw", reals(yaw)}, {"threshold", real(0.)}, {"walls", array({})},
                 {"objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", integer_value(8)}})}})));
            const Value yaws = at(model, "yaw");
            const Value free = validate(object(model), yaws);
            const Value free_positions = key(free, "positions");
            const double a = number(items(items(free_positions).at(3)).at(static_cast<std::size_t>(axis)));
            const double b = number(items(items(free_positions).at(4)).at(static_cast<std::size_t>(axis)));
            put(model, "contacts", array({object({{"state", integer_value(4)}, {"axis", integer_value(axis)},
                                                  {"plane", real((a + b) / 2)},
                                                  {"direction", integer_value(b > a ? 1 : -1)}})}));
            const Value clipped = validate(object(model), yaws);
            EXPECT_TRUE(is_truthy(key(clipped, "feasible")));
            Array walls = items(at(model, "walls"));
            const Value clipped_positions = key(clipped, "positions");
            for (std::size_t t : {4u, 8u}) {
                const Array& point = items(items(clipped_positions).at(t));
                for (std::size_t k = 0; k < 2; ++k) {
                    const std::string name = k == 0 ? "X" : "Z";
                    const double v = number(point.at(k));
                    walls.push_back(wall(name, static_cast<std::int64_t>(t), "LE", v + 1e-5));
                    walls.push_back(wall(name, static_cast<std::int64_t>(t), "GE", v - 1e-5));
                }
            }
            put(model, "walls", array(walls));
            EXPECT_FALSE(ruled_out(interaction_reachability(envelopes(object(model)), object({}), true)));
        }
    }
}

using test::flat_request;
using test::flat_scene;

// Up to `limit` distinct programs (no gate) of the scene's movement types that end exactly at `tick`, shortest first.
std::vector<Program> programs(const Value& scene, std::int64_t tick, std::size_t limit = 64) {
    const Value cfg = movement_settings(scene);
    const std::int64_t max_inputs = as_int(key(cfg, "maxInputs"));
    const auto generation_scene = std::make_shared<const GenerationScene>(scene);
    const Value empty = empty_program(key(scene, "initial"), 0.);
    const Program root = program_from_value(object(with(fields(empty), "terminalSupport", key(scene, "startBlock"))));
    std::vector<Program> found, pending{root};
    std::set<std::string> seen;
    while (!pending.empty() && found.size() < limit) {
        const Program program = pending.front();
        pending.erase(pending.begin());
        const std::int64_t remaining = tick - program.profile.duration;
        GenerationContext context;
        context.program = std::make_shared<const Program>(program);
        context.state = boundary_state(program);
        context.max_inputs = max_inputs - program.profile.duration;
        context.threshold = Num{0., false};
        context.scene = generation_scene;
        std::vector<MovementChoice> choices;
        for (const Value& kind : items(key(cfg, "types")))
            for (MovementChoice& c : generate_choices(as_text(kind), context)) choices.push_back(std::move(c));
        for (const Approach& a : choice_approaches(context))
            if (std::optional<MovementChoice> c = event_choice(context, "normal", context.state, remaining, a.jumping, {}))
                choices.push_back(std::move(*c));
        for (const MovementChoice& choice : choices) {
            std::optional<Program> child = append_choice(program, choice, max_inputs);
            if (!child) continue;
            if (child->profile.duration > tick) child = truncate_program(*child, tick);
            if (!seen.insert(program_search_key(*child)).second) continue;
            (child->profile.duration == tick ? found : pending).push_back(*child);
        }
        std::stable_sort(pending.begin(), pending.end(),
                         [](const Program& a, const Program& b) { return a.profile.duration < b.profile.duration; });
    }
    if (found.size() > limit) found.resize(limit);
    return found;
}

// The program ending in the air: last position -3., velocity -.5, not grounded.
Program falling(Program p) {
    p.profile.position.back() = Num{-3., false};
    p.profile.velocity.back() = Num{-.5, false};
    p.profile.grounded.back() = false;
    return p;
}

TEST(ScopeAndViabilityTests, CompleteScopeCannotSilentlyOmitABlock) {
    const Value scene = flat_scene();
    const std::vector<Program> found = programs(scene, 2);
    ASSERT_FALSE(found.empty());  // programs(scene, 2)[0]
    const Value p = to_value(found[0]);
    const Value start = text("start");  // the start block's top face
    EXPECT_THROW(solve_scope(scene, p, object({{"purpose", text("complete")}, {"modeledFaces", array({start})}})),
                 std::invalid_argument);
    const Value value = solve_scope(scene, p, object({{"purpose", text("preliminary")}, {"modeledFaces", array({start})}}));
    EXPECT_TRUE(json_eq(json(R"(["start"])"), key(value, "modeledFaces")));
    EXPECT_THROW(solve_scope(scene, p, object({{"purpose", text("preliminary")}, {"modeledFaces", array({text("nowhere")})}})),
                 std::invalid_argument);
}

TEST(ScopeAndViabilityTests, AMergedFaceIsOneModeledFaceAndAnOmittedScopeModelsEveryFace) {
    // `next` sits flush against the start block at its height: their tops merge into one face; `buried` lies under it.
    Object request = flat_request();
    Array blocks = items(at(request, "blocks"));
    blocks.push_back(json(R"({"id": "next", "boxes": [[3, 0, -2, 4, 1, 2]]})"));
    blocks.push_back(json(R"({"id": "buried", "boxes": [[0, -0.5, 0, 0.25, -0.25, 0.25]]})"));
    put(request, "blocks", array(blocks));
    const Value scene = prepare_scene(object(request));
    const std::vector<Program> found = programs(scene, 2);
    ASSERT_FALSE(found.empty());
    const Value p = to_value(found[0]);
    const Value merged = solve_scope(scene, p, object({{"purpose", text("preliminary")},
                                                       {"modeledFaces", array({text("next+start")})}}));
    EXPECT_TRUE(json_eq(json(R"(["next+start"])"), key(merged, "modeledFaces")));
    const SceneGeometry geometry = scene_geometry(scene);
    std::set<std::string> names;
    for (int axis = 0; axis < 3; ++axis)
        for (std::int64_t sign : {-1, 1})
            for (const Face& f : geometry.faces(axis, sign)) names.insert(f.name);
    Array every;
    for (const std::string& name : names) every.push_back(text(name));
    const Value all = solve_scope(scene, p, object({{"purpose", text("complete")}}));
    EXPECT_TRUE(json_eq(array(every), key(all, "modeledFaces")));
}

TEST(ScopeAndViabilityTests, FallBelowEveryFloorIsDeadOnlyWhenAContactIsRequired) {
    const Value scene = flat_scene();
    const std::vector<Program> found = programs(scene, 2);
    ASSERT_FALSE(found.empty());  // programs(scene, 2)[0]
    const Program p = falling(found[0]);
    const SceneGeometry geometry = scene_geometry(scene);
    EXPECT_TRUE(is_truthy(key(prefix_viability(geometry, scene, p, {"goal"}, 20, std::nullopt), "dead")));
    EXPECT_FALSE(is_truthy(key(prefix_viability(geometry, scene, p, {}, 20, std::nullopt), "dead")));
    Object request = flat_request();
    Array blocks = items(at(request, "blocks"));
    blocks.push_back(json(R"({"id": "lower", "boxes": [[-2, -5, -2, 2, -4, 2]]})"));
    put(request, "blocks", array(blocks));
    const Value lower = prepare_scene(object(request));
    EXPECT_FALSE(is_truthy(key(prefix_viability(scene_geometry(lower), lower, p, {"goal"}, 20, std::nullopt), "dead")));
}

TEST(ScopeAndViabilityTests, UnsupportedFirstEventFamilyIsNotProofOfDeath) {
    const Value scene = flat_scene();
    const std::vector<Program> found = programs(scene, 2);
    ASSERT_FALSE(found.empty());  // programs(scene, 2)[0]
    const Program p = falling(found[0]);
    EXPECT_FALSE(is_truthy(key(prefix_viability(scene_geometry(scene), scene, p, {"goal"}, 20,
                                                std::vector<std::string>{"ladder_climb"}),
                               "dead")));
}

using test::saved_and_resumed;

// persistent_programs(scene, settings=cfg, threshold=0., report=..., continuation=..., screen=...) with no node
// evaluator, filter or run policy. The native Frontier always links decision nodes (frontier.cpp), so its hooks are
// the defaults (every program eligible, nothing live, no ordinary decision, no DFS state changes, no node solve: every
// child here is complete) and its NodeSearch has a neutral frame whose screen is `screen` (unset: every proposal
// passes); `choices` replaces generate_choices (empty: generated), `initial` the initial programs.
Frontier persistent_programs(Generation& generation, const Value& scene, const Value& settings, InteractionGate& gate,
                             const AnchorScene& anchors,
                             const std::function<std::vector<MovementChoice>(const std::string&, const GenerationContext&)>& choices,
                             const std::function<Value(Program&)>& screen = {},
                             const std::optional<std::vector<Value>>& initial = std::nullopt) {
    FrontierOptions options;
    options.scene = scene;
    options.settings = settings;
    options.initial_programs = initial ? *initial : std::vector<Value>{empty_program(key(scene, "initial"), 0.)};
    options.policy_context = kNull;
    options.threshold = 0.;
    options.comparison_policy = kComparisonPolicyVersion;
    FrontierHooks hooks;
    hooks.budget = [] {};
    hooks.priority = [](const Value& p, const std::string& identity) {  // processing_key
        return priority_key(comparison_label(program_from_value(p), 0, std::nullopt, identity, "ordinary", {}, {}));
    };
    hooks.ineligibility = [](Value&) { return Value{nullptr}; };
    hooks.live_programs = [] { return std::vector<Value>{}; };
    hooks.evaluate_node = [](Value&, OrderedMap<Value>&) -> Value {
        ADD_FAILURE() << "no node evaluator";
        throw std::runtime_error("no node evaluator");
    };
    hooks.node_search = [scene, settings, &gate, &anchors, choices, screen](Value&) {
        NodeSearch search;
        NodeFrame& f = search.frame;
        f.goal_face = gate.geometry().goal_face(scene).name;
        f.scene = object(with(fields(scene), "goalFace", text(f.goal_face)));
        f.task_face = f.goal_face;
        f.hard_latches = json("{}");
        f.transfers = json("{}");
        f.guide_plan = json(R"({"anchors": ["start", "goal"], "points": []})");
        f.max_inputs = as_int(key(settings, "maxInputs"));
        for (const Value& t : items(key(settings, "types"))) f.types.push_back(as_text(t));
        f.policy_context = kNull;
        search.gate = &gate;
        search.anchors = &anchors;
        search.choices_fn = choices;
        search.screen_fn = [screen](Program& p, NodeEffects&) { return screen ? screen(p) : Value{nullptr}; };
        return search;
    };
    hooks.apply = [](const NodeEffects&, const Value&) {};
    hooks.ordinary = [](const Value&) { return false; };
    hooks.termination = [] { return Value{nullptr}; };
    return Frontier(generation, std::move(options), std::move(hooks));
}

Value with_settings(const Value& base, const char* overrides) {
    Object out = fields(base);
    const Value given = json(overrides);
    for (const auto& [k, v] : fields(given)) put(out, k, v);
    return object(std::move(out));
}

std::vector<Value> drain(Frontier& source) {
    std::vector<Value> out;
    while (std::optional<Value> p = source.next()) out.push_back(*p);
    return out;
}

// A program's marker: the rhs of its one position constraint.
Value marker(const Value& program) {
    const Value rows = key(key(program, "profile"), "positionConstraints");
    if (items(rows).size() != 1) throw std::invalid_argument("expected one marker row");
    return key(items(rows).at(0), "rhs");
}

TEST(PersistentGenerationTests, ChoiceAndQueueSizesDoNotEraseALateCandidateAfterReload) {
    Value scene = flat_scene();
    Value cfg = with_settings(movement_settings(scene),
                              R"({"maxInputs": 1, "maxPrefixes": 1, "maxQueuedPrefixes": 2, "maxChoicesPerType": 2, "types": ["normal"]})");
    scene = object(with(fields(scene), "movementSearch", cfg));
    InteractionGate gate(scene);
    const AnchorScene anchors(scene);
    // The generator yields choices 0..29, each the context's real one-tick run on the floor it stands on (grounded at
    // y 1, since append_choice retraces the physics), relabelled as ending on goal and marked by an X >= number row.
    const auto generated = [](const std::string&, const GenerationContext& context) {
        ChoiceParts floor;
        floor.vertical = {VerticalContact{1, -1, context.state.position, std::nullopt, std::nullopt, std::nullopt, std::nullopt}};
        const std::optional<MovementChoice> tick = event_choice(context, "normal", context.state, 1, false, floor);
        if (!tick) throw std::invalid_argument("no one-tick choice");
        std::vector<MovementChoice> out;
        for (int i = 0; i < 30; ++i) {
            MovementChoice c = *tick;
            c.terminal_support = Nullable<std::string>{std::string("goal")};
            c.profile.position_constraints = {PositionConstraint{"GE", "X", std::nullopt, Num{double(i), false}, 1, std::nullopt}};
            out.push_back(std::move(c));
        }
        return out;
    };
    Generation report;
    std::optional<Value> first;
    Continuation saved;
    {
        Frontier gen = persistent_programs(report, scene, cfg, gate, anchors, generated);
        first = gen.next();
        ASSERT_TRUE(first.has_value());
        saved = saved_and_resumed(report.report.value().continuation);
        gen.close();
    }
    // The automatic route queue shrinks a route's final allocation.
    // Allocation fields can appear in both settings and the scene.
    cfg = with_settings(cfg, R"({"maxPrefixes": 2, "maxQueuedPrefixes": 1, "maxChoicesPerType": 3})");
    scene = object(with(fields(scene), "movementSearch", cfg));
    Generation resumed;
    resumed.report.emplace().continuation = saved;
    Frontier again = persistent_programs(resumed, scene, cfg, gate, anchors, generated);
    const std::vector<Value> rest = drain(again);
    Array markers{marker(*first)};
    for (const Value& p : rest) markers.push_back(marker(p));
    std::set<double> found;
    for (const Value& m : markers) found.insert(num(m).value);
    std::set<double> expected;
    for (int i = 0; i < 30; ++i) expected.insert(i);
    EXPECT_EQ(expected, found);
    EXPECT_EQ(29u, rest.size());
    EXPECT_EQ(0, resumed.report.value().queue_drops);
    EXPECT_TRUE(resumed.report.value().continuation.exhausted);
    const Value changed = object(with(fields(scene), "movementSearch", with_settings(cfg, R"({"maxInputs": 2})")));
    Generation incompatible;
    incompatible.report.emplace().continuation = saved;
    try {
        Frontier source = persistent_programs(incompatible, changed, movement_settings(changed), gate, anchors, generated);
        drain(source);
        ADD_FAILURE() << "expected std::invalid_argument";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string::npos, std::string(error.what()).find("Incompatible movement generation")) << error.what();
    }
}

TEST(PersistentGenerationTests, InterruptedScreenKeepsTheUnprocessedChoice) {
    const Value scene = flat_scene();
    // maxPrefixes 4, not 1: with the real gate the root's normal proposals are a hop back onto start and a run tick,
    // and the first goal arrival needs four expansions.
    const Value cfg = with_settings(movement_settings(scene), R"({"maxPrefixes": 4, "types": ["normal"]})");
    InteractionGate gate(scene);
    const AnchorScene anchors(scene);
    Object root = fields(empty_program(key(scene, "initial"), 0.));
    put(root, "terminalSupport", key(scene, "startBlock"));
    const std::vector<Value> initial{object(root)};
    const auto recording = [](std::vector<std::string>& screened) {
        return [&screened](Program& p) {
            screened.push_back(program_search_key(p));
            return Value{nullptr};
        };
    };
    // An uninterrupted run of the same settings, for what the resumed run must reproduce.
    std::vector<std::string> reference_screened;
    Generation reference;
    std::vector<Value> reference_values;
    {
        Frontier source = persistent_programs(reference, scene, cfg, gate, anchors, {}, recording(reference_screened), initial);
        reference_values = drain(source);
        source.close();
    }
    ASSERT_FALSE(reference_values.empty());
    std::vector<std::string> interrupted_screened;
    Generation report;
    {
        Frontier source = persistent_programs(report, scene, cfg, gate, anchors, {}, [&interrupted_screened](Program& p) -> Value {
            interrupted_screened.push_back(program_search_key(p));
            throw Timeout("screen_deadline");
        }, initial);
        drain(source);
        source.close();
    }
    ASSERT_EQ(1u, interrupted_screened.size());  // the screen was interrupted at its first proposal
    EXPECT_EQ("screen_deadline", report.report.value().termination);
    const Continuation state = saved_and_resumed(report.report.value().continuation);
    // The batch commits nothing when its screen throws, so the root's expansion stays at its first type's cursor 0.
    ASSERT_TRUE(state.expansion.value.has_value());
    const ExpansionState& expansion = *state.expansion.value;
    EXPECT_EQ(0, as_int(key(key(expansion.program, "profile"), "duration")));
    EXPECT_EQ(0, expansion.kind);
    EXPECT_EQ(0, expansion.cursor);
    EXPECT_EQ(0, state.generated);
    std::vector<std::string> resumed_screened;
    Generation resumed;
    resumed.report.emplace().continuation = state;
    std::vector<Value> values;
    {
        Frontier source = persistent_programs(resumed, scene, cfg, gate, anchors, {}, recording(resumed_screened), initial);
        values = drain(source);
        source.close();
    }
    EXPECT_FALSE(values.empty());
    // The interrupted proposal is the first one screened again; the resumed session also expands the prefix whose
    // expansion was in flight, so the reference run's screens and emissions are a prefix of its own.
    ASSERT_FALSE(resumed_screened.empty());
    EXPECT_EQ(interrupted_screened.at(0), resumed_screened.at(0));
    ASSERT_LE(reference_screened.size(), resumed_screened.size());
    EXPECT_TRUE(std::equal(reference_screened.begin(), reference_screened.end(), resumed_screened.begin()));
    ASSERT_LE(reference_values.size(), values.size());
    for (std::size_t i = 0; i < reference_values.size(); ++i)
        EXPECT_EQ(program_search_key(program_from_value(reference_values[i])), program_search_key(program_from_value(values[i])));
}

std::vector<Value> take(ConstraintVariants& source, std::size_t n) {  // up to n variants
    std::vector<Value> out;
    while (out.size() < n)
        if (std::optional<Value> next = source.next()) out.push_back(*next);
        else break;
    return out;
}

TEST(PersistentGenerationTests, ConstraintGenerationCursorSurvivesANewFacingGuess) {
    // ConstraintVariants' plan argument only rides in its arguments; the native constructor takes none.
    VariantInputs inputs;
    inputs.route = json(R"({"passageCaps": {"horizontal": 2, "vertical": 2, "total": 3}})");
    inputs.profile = json(R"({"duration": 4, "position": [1.0, 1.0, 1.0, 1.0, 1.0]})");
    inputs.geometry = json(R"({"solids": [[0.0, 0.0, -0.2, 1.0, 5.0, 0.2]]})");
    inputs.owners = json(R"(["w0"])");
    inputs.envelopes = envelopes(json(R"({"ticks": 4, "position": [-2.0, 0.0], "velocity": [1.0, 0.0],
                                          "magnitude": [0.3, 0.3, 0.3, 0.3], "friction": [0.9, 0.9, 0.9, 0.9],
                                          "walls": []})"),
                                 json("[1.0, 1.0, 1.0, 1.0, 1.0]"));
    inputs.scope = json(R"({"through": 4, "solidIndices": [0]})");
    inputs.refine = true;
    // The player runs from x = -2 into the wall's X- face.
    const Obstacles hit{{0, "w0 X-"}};
    ConstraintVariants source(inputs, hit, kNull);
    const std::optional<Value> first = source.next();
    ASSERT_TRUE(first.has_value());
    const Value saved = loads(dumps(source.state(), false, false));
    const std::vector<Value> expected = take(source, 6);
    VariantInputs restored_inputs = inputs;
    restored_inputs.reference = array(Array(5, json("[99.0, 99.0]")));
    ConstraintVariants restored(restored_inputs, hit, saved);
    const std::vector<Value> actual = take(restored, 6);
    EXPECT_TRUE(json_eq(array(Array(expected.begin(), expected.end())), array(Array(actual.begin(), actual.end()))));
    EXPECT_FALSE(actual.empty());
    ASSERT_FALSE(actual.empty());
    EXPECT_FALSE(json_eq(array({key(*first, "rows"), key(*first, "selectedPassages")}),
                       array({key(actual[0], "rows"), key(actual[0], "selectedPassages")})));
}

// processing_key(p, identity) is the queue key production builds (DfsSearch::priority): priority_key of the program's
// comparison_label from tick 0 in ordinary mode, on a program with only those profile fields.
TEST(QueueKeyTests, QueueKeyCountsEffectiveGroundedInputs) {
    Program p;
    p.profile.duration = 4;
    p.profile.grounded = {true, true, false, false, false};
    p.profile.jump = {false, true, true, false};
    EXPECT_TRUE(json_eq(json(R"([4, -1, 1, "x"])"), priority_key(comparison_label(p, 0, std::nullopt, "x", "ordinary", {}, {}))));
}

}  // namespace
}  // namespace pkc
