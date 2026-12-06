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
#include "constraints/variant_records.hpp"
#include "constraints/variant_state.hpp"
#include "movement/settings_records.hpp"
#include "schema.hpp"
#include "search/exclusion_records.hpp"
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

using test::envelopes;

bool ruled_out(const ReachVerdict& result) { return result.ruled_out; }

using test::reals;

using test::wall;
using test::number;

TEST(InteractionReachabilityTests, DiagonalDistanceBoundRejectsBoxRelaxationFalsePositive) {
    const Envelopes envelope = envelopes(object({{"ticks", integer_value(1)}, {"position", json("[0.0, 0.0]")},
                                             {"velocity", json("[0.0, 0.0]")}, {"magnitude", json("[1.0]")},
                                             {"friction", json("[0.9]")},
                                             {"walls", array({wall("X", 1, "GE", .9), wall("Z", 1, "GE", .9)})}}));
    ASSERT_TRUE(envelope.contradiction);
    EXPECT_EQ(ProofReason::norm_reach_contradiction, envelope.contradiction->reason);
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
        Object model = fields(to_value(prepare_problem(object(
            {{"version", integer_value(1)}, {"ticks", integer_value(n)}, {"position", reals(position)},
             {"velocity", reals(velocity)}, {"magnitude", reals(magnitude)}, {"friction", reals(friction)},
             {"base", reals(std::vector<double>(n, 0.))}, {"yaw", reals(yaw)}, {"threshold", real(0.)},
             {"walls", array({})},
             {"objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", integer_value(n)}})}}))));
        const Value candidate = to_value(validate(prepare_problem(object(model)), nums(at(model, "yaw"))));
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
        const Envelopes envelope = envelopes(prepare_problem(object(model)), reals(std::vector<double>(n + 1, 2.)));
        EXPECT_FALSE(envelope.contradiction);
        EXPECT_FALSE(ruled_out(interaction_reachability(envelope, Interaction{}, true)));
        const Array& states = items(positions);
        const Value phases = key(to_value(envelope), "phases");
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
    const Envelopes envelope = envelopes(object({{"ticks", integer_value(1)}, {"position", json("[0.0, 0.0]")},
                                             {"velocity", json("[0.0, 0.0]")}, {"magnitude", json("[0.1]")},
                                             {"friction", json("[0.9]")}, {"walls", array({})}}),
                                     json("[1.0, 1.0]"));
    EXPECT_TRUE(ruled_out(
        interaction_reachability(envelope, {constraint_rows_from_value(array({wall("X", 1, "GE", 3.)})), {}, {}})));
    auto region = [](double x0, double z0, double x1, double z1) {
        return Interaction{{}, {{0, MovementPhase::x, Box{x0, 0., z0, x1, 2., z1}, true}}, {}};
    };
    const Interaction distant = region(3., -1., 4., 1.);
    EXPECT_TRUE(ruled_out(interaction_reachability(envelope, distant)));
    const Interaction nearby = region(-.2, -.2, .2, .2);
    EXPECT_FALSE(ruled_out(interaction_reachability(envelope, nearby)));
    EXPECT_FALSE(ruled_out(interaction_reachability(envelope, Interaction{{}, {}, {distant, nearby}})));
}

TEST(InteractionReachabilityTests, DiskRelaxationRulesOutVelocityPositionCoupling) {
    Object model{{"ticks", integer_value(2)}, {"position", json("[0.0, 0.0]")}, {"velocity", json("[0.0, 0.0]")},
                 {"magnitude", json("[1.0, 0.0]")}, {"friction", json("[1.0, 1.0]")}, {"threshold", real(0.)},
                 {"walls", array({wall("X", 1, "GE", .9), wall("X", 2, "LE", 1.5)})}};
    const Envelopes envelope = envelopes(object(model));
    EXPECT_FALSE(ruled_out(interaction_reachability(envelope, Interaction{})));
    EXPECT_EQ(ProofReason::disk_control_relaxation_infeasible,
              interaction_reachability(envelope, Interaction{}, true).reason);
    put(model, "walls", array({wall("X", 1, "GE", .9), wall("X", 2, "LE", 2.1)}));
    EXPECT_FALSE(ruled_out(interaction_reachability(envelopes(object(model)), Interaction{}, true)));
}

TEST(InteractionReachabilityTests, SelectedClipsDoNotExcludeTheirFeasibleControls) {
    test::Random rng(37091);
    for (std::int64_t axis : {0, 1}) {
        for (int iteration = 0; iteration < 15; ++iteration) {
            std::vector<double> yaw;
            for (int i = 0; i < 8; ++i) yaw.push_back(rng.uniform(-180, 180));
            Object model = fields(to_value(prepare_problem(object(
                {{"version", integer_value(1)}, {"ticks", integer_value(8)}, {"position", json("[0.0, 0.0]")},
                 {"velocity", json("[0.2, -0.1]")}, {"magnitude", reals(std::vector<double>(8, .2))},
                 {"friction", reals(std::vector<double>(8, .91))}, {"base", reals(std::vector<double>(8, 0.))},
                 {"yaw", reals(yaw)}, {"threshold", real(0.)}, {"walls", array({})},
                 {"objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", integer_value(8)}})}}))));
            const Value yaws = at(model, "yaw");
            const Value free = to_value(validate(prepare_problem(object(model)), nums(yaws)));
            const Value free_positions = key(free, "positions");
            const double a = number(items(items(free_positions).at(3)).at(static_cast<std::size_t>(axis)));
            const double b = number(items(items(free_positions).at(4)).at(static_cast<std::size_t>(axis)));
            put(model, "contacts", array({object({{"state", integer_value(4)}, {"axis", integer_value(axis)},
                                                  {"plane", real((a + b) / 2)},
                                                  {"direction", integer_value(b > a ? 1 : -1)}})}));
            const Value clipped = to_value(validate(prepare_problem(object(model)), nums(yaws)));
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
            EXPECT_FALSE(
                ruled_out(interaction_reachability(envelopes(prepare_problem(object(model))), Interaction{}, true)));
        }
    }
}

using test::flat_request;
using test::flat_scene;

// Up to `limit` distinct programs (no gate) of the scene's movement types that end exactly at `tick`, shortest first.
std::vector<Program> programs(const Scene& scene, std::int64_t tick, std::size_t limit = 64) {
    const MovementDomain domain = movement_settings(scene).domain;
    const std::int64_t max_inputs = domain.max_inputs;
    const auto generation_scene = std::make_shared<const GenerationScene>(scene);
    Program root = empty_program(scene.initial, 0.);
    root.terminal_support = scene.start_block;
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
        context.threshold = 0.;
        context.scene = generation_scene;
        std::vector<MovementChoice> choices;
        for (MovementType kind : domain.types)
            for (MovementChoice& c : generate_choices(kind, context)) choices.push_back(std::move(c));
        for (const Approach& a : choice_approaches(context))
            if (auto c = event_choice(context, MovementType::normal, context.state, remaining, a.jumping, {}))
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
    p.profile.position.back() = -3.;
    p.profile.velocity.back() = -.5;
    p.profile.grounded.back() = false;
    return p;
}

TEST(ScopeAndViabilityTests, CompleteScopeCannotSilentlyOmitABlock) {
    const Scene scene = flat_scene();
    const std::vector<Program> found = programs(scene, 2);
    ASSERT_FALSE(found.empty());  // programs(scene, 2)[0]
    Program p = found[0];
    const std::vector<std::string> start{"start"};  // the start block's top face
    p.solve_scope = ScopeRequest{SolvePurpose::complete, start, std::nullopt};
    EXPECT_THROW(solve_scope(scene, p), std::invalid_argument);
    p.solve_scope->purpose = SolvePurpose::preliminary;
    EXPECT_EQ(start, solve_scope(scene, p).modeled_faces);
    p.solve_scope->modeled_faces = std::vector<std::string>{"nowhere"};
    EXPECT_THROW(solve_scope(scene, p), std::invalid_argument);
}

TEST(ScopeAndViabilityTests, AMergedFaceIsOneModeledFaceAndAnOmittedScopeModelsEveryFace) {
    // `next` sits flush against the start block at its height: their tops merge into one face; `buried` lies under it.
    Object request = flat_request();
    Array blocks = items(at(request, "blocks"));
    blocks.push_back(json(R"({"id": "next", "boxes": [[3, 0, -2, 4, 1, 2]]})"));
    blocks.push_back(json(R"({"id": "buried", "boxes": [[0, -0.5, 0, 0.25, -0.25, 0.25]]})"));
    put(request, "blocks", array(blocks));
    const Scene scene = prepare_scene(object(request));
    const std::vector<Program> found = programs(scene, 2);
    ASSERT_FALSE(found.empty());
    Program p = found[0];
    p.solve_scope = ScopeRequest{SolvePurpose::preliminary, std::vector<std::string>{"next+start"}, std::nullopt};
    EXPECT_EQ(std::vector<std::string>{"next+start"}, solve_scope(scene, p).modeled_faces);
    const SceneGeometry geometry = scene_geometry(scene);
    std::set<std::string> names;
    for (int axis = 0; axis < 3; ++axis)
        for (std::int64_t sign : {-1, 1})
            for (const Face& f : geometry.faces(axis, sign)) names.insert(f.name);
    p.solve_scope = ScopeRequest{SolvePurpose::complete, std::nullopt, std::nullopt};
    EXPECT_EQ(std::vector<std::string>(names.begin(), names.end()), solve_scope(scene, p).modeled_faces);
}

TEST(ScopeAndViabilityTests, SelectedContactMustBelongToTheModeledScope) {
    const Scene scene = flat_scene();
    const std::vector<Program> found = programs(scene, 2);
    ASSERT_FALSE(found.empty());
    Program p = found[0];
    p.solve_scope = ScopeRequest{SolvePurpose::preliminary, std::vector<std::string>{"start"}, std::nullopt};
    ContactEvent contact;
    contact.face = "start";
    p.profile.contact_events.push_back(contact);
    EXPECT_NO_THROW(solve_scope(scene, p));
    p.profile.contact_events.back().face = "goal";
    EXPECT_THROW(solve_scope(scene, p), std::invalid_argument);
}

TEST(ScopeAndViabilityTests, FallBelowEveryFloorIsDeadOnlyWhenAContactIsRequired) {
    Scene scene = flat_scene();
    const std::vector<Program> found = programs(scene, 2);
    ASSERT_FALSE(found.empty());  // programs(scene, 2)[0]
    const Program p = falling(found[0]);
    const SceneGeometry geometry = scene_geometry(scene);
    EXPECT_TRUE(prefix_viability(geometry, scene, p, {"goal"}, 20, std::nullopt).dead);
    EXPECT_FALSE(prefix_viability(geometry, scene, p, {}, 20, std::nullopt).dead);
    Object request = flat_request();
    Array blocks = items(at(request, "blocks"));
    blocks.push_back(json(R"({"id": "lower", "boxes": [[-2, -5, -2, 2, -4, 2]]})"));
    put(request, "blocks", array(blocks));
    const Scene lower = prepare_scene(object(request));
    EXPECT_FALSE(prefix_viability(scene_geometry(lower), lower, p, {"goal"}, 20, std::nullopt).dead);
}

TEST(ScopeAndViabilityTests, UnsupportedFirstEventFamilyIsNotProofOfDeath) {
    const Scene scene = flat_scene();
    const std::vector<Program> found = programs(scene, 2);
    ASSERT_FALSE(found.empty());  // programs(scene, 2)[0]
    const Program p = falling(found[0]);
    EXPECT_FALSE(prefix_viability(scene_geometry(scene), scene, p, {"goal"}, 20,
                                  std::vector<MovementType>{MovementType::ladder_climb})
                     .dead);
}

using test::saved_and_resumed;

// persistent_programs(scene, settings=cfg, threshold=0., report=..., continuation=..., screen=...) with no node
// evaluator, filter or run policy. The native Frontier always links decision nodes (frontier.cpp), so its hooks are
// the defaults (every program eligible, nothing live, no ordinary decision, no DFS state changes, no node solve: every
// child here is complete) and its NodeSearch has a neutral frame whose screen is `screen` (unset: every proposal
// passes); `choices` replaces generate_choices (empty: generated), `initial` the initial programs.
Frontier persistent_programs(Generation& generation, const Scene& scene, const MovementSettings& settings,
                             InteractionGate& gate,
                             const AnchorScene& anchors,
                             const std::function<std::vector<MovementChoice>(MovementType,
                                                                           const GenerationContext&)>& choices,
                             const std::function<Value(Program&)>& screen = {},
                             const std::optional<std::vector<Program>>& initial = std::nullopt) {
    FrontierOptions options;
    options.scene = scene;
    options.settings = settings;
    options.initial_programs =
        initial ? *initial : std::vector<Program>{empty_program(scene.initial, 0.)};
    options.policy_context.reset();
    options.threshold = 0.;
    options.comparison_policy = kComparisonPolicyVersion;
    FrontierHooks hooks;
    hooks.budget = [] {};
    hooks.priority = [](const Program& p, const std::string& identity) {  // processing_key
        return priority_key(comparison_label(p, 0, std::nullopt, identity, ComparisonMode::ordinary));
    };
    hooks.ineligibility = [](Program&) { return std::optional<ExclusionProof>{}; };
    hooks.live_programs = [] { return std::vector<Program>{}; };
    hooks.evaluate_node = [](Program&, OrderedMap<NodeEntry>&) -> NodeEvaluation {
        ADD_FAILURE() << "no node evaluator";
        throw std::runtime_error("no node evaluator");
    };
    hooks.node_search = [scene, settings, &gate, &anchors, choices, screen](std::string&) {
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
        search.choices_fn = choices;
        search.screen_fn = [screen](Program& p, NodeEffects&) -> std::optional<ScreenProof> {
            const Value proof = screen ? screen(p) : kNull;
            if (is_null(proof)) return std::nullopt;
            return codec::from_value<ScreenProof>(proof, "proof");
        };
        return search;
    };
    hooks.apply = [](const NodeEffects&, const std::string&) {};
    hooks.ordinary = [](const Program&) { return false; };
    hooks.termination = [] { return std::optional<Termination>{}; };
    return Frontier(generation, std::move(options), std::move(hooks));
}

std::vector<Program> drain(Frontier& source) {
    std::vector<Program> out;
    while (std::optional<Program> p = source.next()) out.push_back(*p);
    return out;
}

// A program's marker: the rhs of its one position constraint.
Value marker(const Program& program) {
    const std::vector<ConstraintRow>& rows = program.profile.position_constraints;
    if (rows.size() != 1) throw std::invalid_argument("expected one marker row");
    return value(rows.at(0).rhs);
}

TEST(PersistentGenerationTests, ChoiceAndQueueSizesDoNotEraseALateCandidateAfterReload) {
    Scene scene = flat_scene();
    MovementSettings cfg = movement_settings(scene);
    cfg.domain.max_inputs = 1;
    cfg.max_prefixes = 1;
    cfg.max_queued_prefixes = 2;
    cfg.max_choices_per_type = 2;
    cfg.domain.types = std::vector<MovementType>{MovementType::normal};
    scene.movement_search = movement_search(cfg);
    InteractionGate gate(scene);
    const AnchorScene anchors(scene);
    // The generator yields choices 0..29, each the context's real one-tick run on the floor it stands on (grounded at
    // y 1, since append_choice retraces the physics), relabelled as ending on goal and marked by an X >= number row.
    const auto generated = [](MovementType, const GenerationContext& context) {
        ChoiceParts floor;
        floor.vertical = {VerticalContact{1, -1, context.state.position, std::nullopt, std::nullopt, std::nullopt, std::nullopt}};
        const auto tick = event_choice(context, MovementType::normal, context.state, 1, false, floor);
        if (!tick) throw std::invalid_argument("no one-tick choice");
        std::vector<MovementChoice> out;
        for (int i = 0; i < 30; ++i) {
            MovementChoice c = *tick;
            c.terminal_support = std::optional<std::string>{std::string("goal")};
            c.profile.position_constraints = {
                ConstraintRow{Comparison::greater_equal, ConstraintMode::x, std::nullopt, double(i), 1}};
            out.push_back(std::move(c));
        }
        return out;
    };
    Generation report;
    std::optional<Program> first;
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
    cfg.max_prefixes = 2;
    cfg.max_queued_prefixes = 1;
    cfg.max_choices_per_type = 3;
    scene.movement_search = movement_search(cfg);
    Generation resumed;
    resumed.report.emplace().continuation = saved;
    Frontier again = persistent_programs(resumed, scene, cfg, gate, anchors, generated);
    const std::vector<Program> rest = drain(again);
    Array markers{marker(*first)};
    for (const Program& p : rest) markers.push_back(marker(p));
    std::set<double> found;
    for (const Value& m : markers) found.insert(num(m));
    std::set<double> expected;
    for (int i = 0; i < 30; ++i) expected.insert(i);
    EXPECT_EQ(expected, found);
    EXPECT_EQ(29u, rest.size());
    EXPECT_EQ(0, resumed.report.value().queue_drops);
    EXPECT_TRUE(resumed.report.value().continuation.exhausted);
    Scene changed = scene;
    MovementSettings wider = cfg;
    wider.domain.max_inputs = 2;
    changed.movement_search = movement_search(wider);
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
    const Scene scene = flat_scene();
    // maxPrefixes 4, not 1: with the real gate the root's normal proposals are a hop back onto start and a run tick,
    // and the first goal arrival needs four expansions.
    MovementSettings cfg = movement_settings(scene);
    cfg.max_prefixes = 4;
    cfg.domain.types = std::vector<MovementType>{MovementType::normal};
    InteractionGate gate(scene);
    const AnchorScene anchors(scene);
    Object root = fields(to_value(empty_program(scene.initial, 0.)));
    put(root, "terminalSupport", text(scene.start_block));
    const std::vector<Program> initial{program_from_value(object(root))};
    const auto recording = [](std::vector<std::string>& screened) {
        return [&screened](Program& p) {
            screened.push_back(program_search_key(p));
            return Value{nullptr};
        };
    };
    // An uninterrupted run of the same settings, for what the resumed run must reproduce.
    std::vector<std::string> reference_screened;
    Generation reference;
    std::vector<Program> reference_values;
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
            throw Timeout(Termination::deadline, "screen_deadline");
        }, initial);
        drain(source);
        source.close();
    }
    ASSERT_EQ(1u, interrupted_screened.size());  // the screen was interrupted at its first proposal
    EXPECT_EQ(Termination::deadline, report.report.value().termination);
    EXPECT_EQ(std::optional<std::string>("screen_deadline"), report.report.value().message);
    const Continuation state = saved_and_resumed(report.report.value().continuation);
    // The batch commits nothing when its screen throws, so the root's expansion stays at its first type's cursor 0.
    ASSERT_TRUE(state.expansion.has_value());
    const ExpansionState& expansion = *state.expansion;
    EXPECT_EQ(0, expansion.program.profile.duration);
    EXPECT_EQ(0, expansion.kind);
    EXPECT_EQ(0, expansion.cursor);
    EXPECT_EQ(0, state.generated);
    std::vector<std::string> resumed_screened;
    Generation resumed;
    resumed.report.emplace().continuation = state;
    std::vector<Program> values;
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
        EXPECT_EQ(program_search_key(reference_values[i]), program_search_key(values[i]));
}

std::vector<Value> take(ConstraintVariants& source, std::size_t n) {  // up to n variants
    std::vector<Value> out;
    while (out.size() < n)
        if (std::optional<Variant> next = source.next()) out.push_back(codec::encode(*next));
        else break;
    return out;
}

TEST(PersistentGenerationTests, ConstraintGenerationCursorSurvivesANewFacingGuess) {
    // ConstraintVariants' plan argument only rides in its arguments; the native constructor takes none.
    VariantInputs inputs;
    inputs.solids = codec::from_value<std::vector<Box>>(json("[[0.0, 0.0, -0.2, 1.0, 5.0, 0.2]]"), "solids");
    inputs.owners = {"w0"};
    inputs.envelopes = envelopes(json(R"({"ticks": 4, "position": [-2.0, 0.0], "velocity": [1.0, 0.0],
                                          "magnitude": [0.3, 0.3, 0.3, 0.3], "friction": [0.9, 0.9, 0.9, 0.9],
                                          "walls": []})"),
                                 json("[1.0, 1.0, 1.0, 1.0, 1.0]"));
    inputs.through = 4;
    inputs.refine = true;
    // The player runs from x = -2 into the wall's X- face.
    const Obstacles hit{{0, "w0 X-"}};
    ConstraintVariants source(inputs, hit, nullptr);
    const std::optional<Variant> first_variant = source.next();
    ASSERT_TRUE(first_variant.has_value());
    const std::optional<Value> first = codec::encode(*first_variant);
    const Value saved = codec::encode(source.state());
    const std::vector<Value> expected = take(source, 6);
    VariantInputs restored_inputs = inputs;
    restored_inputs.reference = {std::vector<std::array<double, 2>>(5, {99., 99.})};
    ConstraintVariants restored(restored_inputs, hit, variant_state_from_value(saved));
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
    EXPECT_EQ((PriorityKey{4, -1, 1, "x"}),
              priority_key(comparison_label(p, 0, std::nullopt, "x", ComparisonMode::ordinary)));
}

}  // namespace
}  // namespace pkc
