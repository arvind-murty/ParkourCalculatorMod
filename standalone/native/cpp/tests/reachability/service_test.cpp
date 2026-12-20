#include "search/anchors/guide_records.hpp"
#include "pkc/reachability/service.hpp"

#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/gate.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/reachability/screen.hpp"
#include "pkc/screen.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/search/anchors/adapter.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/goals.hpp"
#include "pkc/search/node.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "reachability/records.hpp"
#include "reachability/service_internal.hpp"
#include "screen_records.hpp"
#include "search/application_internal.hpp"
#include "search/node_internal.hpp"
#include "support/compiler.hpp"
#include "support/generation.hpp"
#include "support/movement.hpp"
#include "support/search.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::current_events;
using test::expected;
using test::identical;
using test::json;
using test::key;
using test::json_eq;

// A gate proof as the fixtures record it: null without one.
Value proof_value(const std::optional<ProgramProof>& proof) { return proof ? codec::encode(*proof) : kNull; }

// A gate analysis as JSON, its envelopes carrying the model, which the fixture also records beside them.
Value analysis_value(const GateAnalysis& analysis) {
    return object({{"key", text(analysis.key)},
                   {"model", to_value(*analysis.envelopes.model)},
                   {"envelopes", to_value(analysis.envelopes)},
                   {"coefficient", codec::encode(analysis.coefficients)}, {"y", numbers(analysis.y)}});
}

// A gate preparation as JSON: the key beside the build.
Value prepared_value(const GatePrepared& prepared) {
    Object out{{"key", text(prepared.key)}};
    const Value build = to_value(prepared.result);
    for (const auto& [name, field] : fields(build)) out.emplace_back(name, field);
    return object(std::move(out));
}

// Stale: a parity snapshot from the C++ migration (tests/fixtures/expected/gate.json.gz), not maintained.
// The gate screens as the fixture records: each choice's child's required proof (the fixture's `sequences`), and per
// prefix its required proof, analysis and program check (a run-off's face selection lands on the program); its metrics
// count the same work.
TEST(InteractionGateTests, DISABLED_ScreensAsRecorded) {
    const Value g = expected("gate");
    int checked = 0;
    std::set<std::string> proofs;
    for (const Value& entry : items(key(g, "scenes"))) {
        InteractionGate gate(scene_from_value(key(entry, "scene")));
        for (const Value& node : items(key(entry, "nodes"))) {
            const auto program = std::make_shared<const Program>(program_from_value(key(node, "program")));
            const Array& sequences = items(key(node, "sequences"));
            std::size_t i = 0;
            for (const Value& choice : items(key(node, "choices"))) {
                ASSERT_LT(i, sequences.size());
                std::optional<Program> child = append_choice(*program, choice_from_value(choice));
                ASSERT_TRUE(child.has_value());
                EXPECT_TRUE(identical(sequences[i++],
                                      proof_value(gate.required(std::make_shared<const Program>(std::move(*child))))));
            }
            EXPECT_EQ(sequences.size(), i);
            if (!get(fields(node), "required")) continue;
            const Value required = proof_value(gate.required(program));
            EXPECT_TRUE(identical(key(node, "required"), required));
            proofs.insert(is_null(required) ? "" : as_text(key(required, "reason")));
            const auto [prepared, analysis] = gate.analyzed(program);
            if (is_null(key(node, "analysis"))) {
                EXPECT_FALSE(analysis);
            } else {
                ASSERT_TRUE(analysis);
                EXPECT_TRUE(identical(key(node, "analysis"), analysis_value(*analysis)));
            }
            const auto [proof, selection] = gate.check_program(program, std::nullopt);
            EXPECT_TRUE(identical(key(node, "check"), proof_value(proof)));
            Object checked_program = fields(key(node, "program"));
            if (selection) {
                Array walk_offs = get(checked_program, "walkOffs") ? items(at(checked_program, "walkOffs")) : Array{};
                walk_offs.push_back(codec::encode(*selection));
                put(checked_program, "walkOffs", array(walk_offs));
            }
            EXPECT_TRUE(identical(key(node, "checkedProgram"), object(checked_program)));
            ++checked;
        }
        EXPECT_TRUE(identical(key(entry, "metrics"), codec::encode(gate.metrics())));
    }
    EXPECT_GT(checked, 0);
    EXPECT_TRUE(proofs.count(""));
}

// Stale: a parity snapshot from the C++ migration (tests/fixtures/expected/gate.json.gz), not maintained.
TEST(InteractionGateTests, DISABLED_PreparesAsRecorded) {
    const Value g = expected("gate");
    int checked = 0;
    for (const Value& entry : items(key(g, "scenes"))) {
        InteractionGate gate(scene_from_value(key(entry, "scene")));
        for (const Value& node : items(key(entry, "nodes"))) {
            const Value* prepared = get(fields(node), "prepared");
            if (!prepared) continue;
            const auto program = std::make_shared<const Program>(program_from_value(key(node, "program")));
            for (const Value& row : items(*prepared)) {
                const bool complete = std::get<bool>(key(row, "complete").data);
                if (const Value* error = get(fields(row), "error")) {
                    try {
                        gate.prepared(program, complete);
                        ADD_FAILURE() << "no error; expected " << as_text(*error);
                    } catch (const std::invalid_argument& raised) {
                        EXPECT_EQ(as_text(*error), raised.what());
                    }
                    continue;
                }
                const auto native = gate.prepared(program, complete);
                ASSERT_TRUE(native);
                EXPECT_TRUE(identical(key(row, "result"), prepared_value(*native)));
                ++checked;
            }
        }
    }
    EXPECT_GT(checked, 0);
}


// ---- proposal analysis

std::int64_t metric(const OrderedMap<std::int64_t>& counts, const std::string& name) {
    const std::int64_t* n = counts.find(name);
    return n ? *n : 0;
}

// The gate's session cache over the core prepares with the asking program's warm yaw.
TEST(ProposalAnalysisTests, ACachedPreparationCarriesTheAskingProgramsWarmYaw) {
    const Scene scene = test::flat_scene();
    const Value p = test::flight(scene, 0);
    Compiler compiler(false);
    GateCache cache;
    Gate gate(std::make_shared<InteractionGate>(scene), cache, compiler, 1);
    const std::int64_t n = as_int(key(key(p, "profile"), "duration"));
    std::vector<Value> programs;
    for (double k : {1., 2.})
        programs.push_back(object(with(fields(p), "guideSeedYaw", array(Array(static_cast<std::size_t>(n), real(k))))));
    programs.push_back(p);
    for (const Value& program : programs) {
        GateCache fresh_cache;
        Gate fresh(std::make_shared<InteractionGate>(scene), fresh_cache, compiler, 1);
        const Program typed = program_from_value(program);
        EXPECT_TRUE(json_eq(to_value(*fresh.prepare(typed, scene, false)), to_value(*gate.prepare(typed, scene, false))));
    }
    EXPECT_EQ(1, metric(cache.metrics, "preparationMisses"));
}

// The gate's check_program screens the proposal; the stub compiler's calls are the gate's coefficient misses.
TEST(ProposalAnalysisTests, CompatibilityScreenReusesTheExactProposalAndReportsRealContradiction) {
    const Scene scene = test::flat_scene();
    Object p = fields(test::flight(scene, 0));
    Object profile = fields(at(p, "profile"));
    Array rows = items(at(profile, "positionConstraints")), owners = items(at(profile, "constraintOwners"));
    rows.push_back(json(R"({"mode": "X", "t1": 1, "cmp": "GE", "rhs": 10000.0})"));
    owners.push_back(at(profile, "duration"));
    put(profile, "positionConstraints", array(rows));
    put(profile, "constraintOwners", array(owners));
    put(p, "profile", object(profile));
    InteractionGate gate(scene);
    const auto program = std::make_shared<const Program>(program_from_value(object(p)));
    const Value first = proof_value(gate.check_program(program, std::nullopt).first);
    const Value second = proof_value(gate.check_program(program, std::nullopt).first);
    EXPECT_TRUE(json_eq(first, second));
    EXPECT_TRUE(json_eq(json("1"), key(key(first, "proof"), "state")));
    EXPECT_TRUE(json_eq(json(R"("interval_reach_contradiction")"), key(key(first, "proof"), "reason")));
    EXPECT_EQ(1, metric(gate.metrics().counts, "coefficientMisses"));
}

// The disk solves: every kind's solved runs and cache hits, and its solved runs alone (one per new content).
std::pair<std::int64_t, std::int64_t> disk_calls() {
    std::int64_t calls = 0, solved = 0;
    for (const auto& [kind, counters] : disk_stats()) {
        const std::int64_t s = metric(counters, "solved");
        calls += s + metric(counters, "cacheHits");
        solved += s;
    }
    return {calls, solved};
}

// The decided cache is keyed by content across kinds, so two calls of which one is solved are two calls with one
// content.
TEST(ProposalAnalysisTests, TheCreationScreenSolvesTheRequestTheRepairLoopSends) {
    const Scene scene = test::flat_scene();
    Value p = test::flight(scene, 2);
    const Objective objective{Axis::x, ObjectiveSense::maximize, 30.};
    const auto [calls_before, solved_before] = disk_calls();
    auto core = std::make_shared<InteractionGate>(scene);
    const auto [proof, selection] = core->check_program(std::make_shared<const Program>(program_from_value(p)), objective);
    EXPECT_FALSE(proof);
    if (selection) {  // a run-off's selection joins the program's walkOffs
        const Value* walk_offs = get(fields(p), "walkOffs");
        Array all = walk_offs ? items(*walk_offs) : Array{};
        all.push_back(codec::encode(*selection));
        p = object(with(fields(p), "walkOffs", array(all)));
    }
    // A decision check's bare branch: the prepared route optimizing the decision objective.
    Compiler compiler(false);
    GateCache cache;
    Gate gate(core, cache, compiler, 1);
    Object route = fields(to_value(gate.prepare(program_from_value(p), scene, false)->route));
    put(route, "objective", json(R"({"axis": "X", "sense": "MAX"})"));
    put(route, "guideObjective", to_value(objective));
    const SolveHooks hooks = test::route_compiler();
    RelaxedServices relaxed;
    relaxed.full = hooks.solve;
    relaxed.answer = [core](const std::string& kind, const std::string& fingerprint) { return core->answer(kind, fingerprint); };
    relaxed.remember = [core](const std::string& kind, const std::string& fingerprint, const NumericalResult& result) {
        core->remember_answer(kind, fingerprint, result);
    };
    RouteSearch search;
    search.seconds = 5;
    search.candidate_seconds = 1;
    search.retries = 0;
    search.stop_on_feasible = false;
    search.numerical = [relaxed](const Problem& problem, double seconds, bool stop_on_feasible,
                                 const std::function<void(const Candidate&)>& on_incumbent) {
        return relaxed_dispatch(problem, seconds, stop_on_feasible, DispatchMode::solve, on_incumbent, relaxed);
    };
    const Value result = to_value(find_route(prepare_route(object(route)), hooks, search));
    EXPECT_TRUE(json_eq(json(R"("feasible")"), key(result, "status")));
    // The creation screen and the candidate solve share one content.
    const auto [calls_after, solved_after] = disk_calls();
    EXPECT_EQ((std::pair<std::int64_t, std::int64_t>{2, 1}),
              (std::pair<std::int64_t, std::int64_t>{calls_after - calls_before, solved_after - solved_before}));
}

// expand_type from cursor 3: choices 0-2 consume a different boundary state, so composing any of them throws.
TEST(ProposalOwnershipTests, ResumeSkipsCompositionForConsumedRawOrdinals) {
    const Scene scene = test::flat_scene();
    test::FrontierRun run(scene);
    Program root = pkc::empty_program(scene.initial, kVerticalThreshold);
    root.terminal_support = scene.start_block;
    GenerationContext context;
    context.program = std::make_shared<const Program>(root);
    context.state = boundary_state(root);
    context.max_inputs = 20;
    context.scene = std::make_shared<const GenerationScene>(scene);
    std::vector<MovementChoice> good;
    for (const MovementChoice& c : generate_choices(MovementType::normal, context))
        if (good.size() < 2 && append_choice(root, c)) good.push_back(c);
    ASSERT_EQ(2u, good.size());
    MovementChoice wrong = good[0];
    wrong.initial.position = wrong.initial.position + 1;
    EXPECT_THROW(append_choice(root, wrong), std::invalid_argument);
    const std::vector<MovementChoice> choices{wrong, wrong, wrong, good[0], good[1]};
    NodeSearch search = run.node_search();
    search.choices_fn = [&](MovementType, const GenerationContext&) { return choices; };
    const Array position = items(key(to_value(scene.initial), "position"));
    const double x = num(position.at(0)), z = num(position.at(2));
    const Expansion expansion =
        expand_type(search, root, MovementType::normal, 3, {x, x, z, z}, 200, 5, false, false, {}, [] {});
    std::vector<std::int64_t> ordinals;
    for (const ProposalRecord& r : expansion.records) ordinals.push_back(r.ordinal);
    EXPECT_EQ((std::vector<std::int64_t>{3, 4}), ordinals);
}

// tests/support/proposal_analysis.Coefficients: compile(route, plan, seconds) gives magnitude 1, friction 0.9 and base 0
// per tick, counting its calls; natively the gate's coefficient_compiler seam.
struct CountingCompiler {
    std::shared_ptr<std::int64_t> calls = std::make_shared<std::int64_t>(0);
    Coefficients operator()(const CoefficientRequest& request) const {
        ++*calls;
        const std::size_t n = request.jump.size();
        return {std::vector<double>(n, 1.), std::vector<double>(n, .9), std::vector<double>(n, 0.), std::nullopt,
                "counting"};
    }
};

TEST(ProposalAnalysisTests, ProposalAndRowConditioningSharePhysicsWithoutSharingConstraints) {
    const Scene scene = test::flat_scene();
    const auto p = std::make_shared<const Program>(program_from_value(test::flight(scene, 0)));
    InteractionGate gate(scene);
    const CountingCompiler compiler;
    gate.coefficient_compiler = compiler;
    const auto first = gate.analysis(p);
    ASSERT_TRUE(first);
    EXPECT_EQ(first, gate.analysis(p));
    EXPECT_FALSE(first->envelopes.contradiction);
    EXPECT_EQ(1, *compiler.calls);
    // The solve's conditioning rebuilds over the analysis's own model with the row added, compiling nothing and
    // leaving the gate's analysis as it was.
    const Value before = to_value(first->envelopes);
    const ConstraintRow row{Comparison::less_equal, ConstraintMode::x, std::nullopt, 10000., 1};
    const ConditionedEnvelopes conditioned = condition_envelopes(first->envelopes, {row});
    ASSERT_TRUE(conditioned.envelopes.model);
    EXPECT_EQ(first->envelopes.model->walls.size() + 1, conditioned.envelopes.model->walls.size());
    EXPECT_TRUE(json_eq(codec::encode(first->envelopes.model->magnitude),
                        codec::encode(conditioned.envelopes.model->magnitude)));
    EXPECT_EQ(first, gate.analysis(p));
    EXPECT_TRUE(json_eq(before, to_value(first->envelopes)));
    EXPECT_EQ(1, *compiler.calls);
}

// The node solve reads the screen's analysis (search/engine.cpp): the solve's own preparations, the node's and a leg's
// (the goal face set to the landing, the route complete), model exactly as it does.
TEST(ProposalAnalysisTests, NodeAndLegPreparationsModelAsTheScreensAnalysis) {
    const Scene scene = test::flat_scene();
    const auto p = std::make_shared<const Program>(program_from_value(test::flight(scene, 0)));
    ASSERT_TRUE(p->terminal_support);
    InteractionGate gate(scene);
    const auto [prepared, analysis] = gate.analyzed(p);
    ASSERT_TRUE(analysis);
    ASSERT_TRUE(analysis->envelopes.model);
    Scene leg = scene;
    leg.goal_face = *p->terminal_support;
    for (const bool complete : {false, true}) {
        SCOPED_TRACE(complete);
        const std::optional<Preparation> own = gate_prepare(complete ? leg : scene, gate.geometry(), *p, complete);
        ASSERT_TRUE(own);
        EXPECT_TRUE(json_eq(to_value(*analysis->envelopes.model), to_value(analysis_model(*own, analysis->coefficients))));
        EXPECT_TRUE(json_eq(codec::encode(analysis->coefficients),
                            codec::encode(*gate.coefficients(own->route, own->plan))));
        EXPECT_TRUE(json_eq(codec::encode(analysis->y), codec::encode(own->vertical.y)));
    }
}

// A gate counter's value, zero when never counted.
std::int64_t counted(const InteractionGate& gate, const std::string& name) {
    const std::int64_t* found = gate.metrics().counts.find(name);
    return found ? *found : 0;
}

TEST(ProposalAnalysisTests, CoefficientsAreCompiledOnceForEveryAnalysisOfThePreparation) {
    const Scene scene = test::flat_scene();
    const auto p = std::make_shared<const Program>(program_from_value(test::flight(scene, 0)));
    {
        // Asked before any analysis: one compile, then reused by analyzed, which models with them.
        InteractionGate gate(scene);
        const CountingCompiler compiler;
        gate.coefficient_compiler = compiler;
        const auto prepared = gate.prepared(p);
        ASSERT_TRUE(prepared);
        const auto first = gate.coefficients(prepared->result.route, prepared->result.plan);
        ASSERT_TRUE(first);
        EXPECT_EQ(first, gate.coefficients(prepared->result.route, prepared->result.plan));
        EXPECT_EQ(1, *compiler.calls);
        EXPECT_EQ(0, counted(gate, "analysisMisses"));
        const auto analysis = gate.analysis(p);
        ASSERT_TRUE(analysis);
        EXPECT_EQ(1, *compiler.calls);
        EXPECT_EQ(first->magnitude, analysis->envelopes.model->magnitude);
        EXPECT_EQ(first->friction, analysis->envelopes.model->friction);
        // A warm analysis hit asks for no coefficients.
        const std::int64_t hits = counted(gate, "coefficientHits"), misses = counted(gate, "coefficientMisses");
        EXPECT_EQ(analysis, gate.analysis(p));
        EXPECT_EQ(hits, counted(gate, "coefficientHits"));
        EXPECT_EQ(misses, counted(gate, "coefficientMisses"));
    }
    // The production compiler: the same ticks as compile_coefficients and the analysis model.
    InteractionGate gate(scene);
    const auto prepared = gate.prepared(p);
    ASSERT_TRUE(prepared);
    const auto ticks = gate.coefficients(prepared->result.route, prepared->result.plan);
    const Coefficients direct = compile_coefficients(coefficient_request(prepared->result.route, prepared->result.plan));
    EXPECT_EQ(direct.magnitude, ticks->magnitude);
    EXPECT_EQ(direct.friction, ticks->friction);
    const auto analysis = gate.analysis(p);
    ASSERT_TRUE(analysis);
    EXPECT_EQ(ticks->magnitude, analysis->envelopes.model->magnitude);
    EXPECT_EQ(ticks->friction, analysis->envelopes.model->friction);
}

// The expansion's proposal check (node.cpp): the owned program's screen, then the full program's when that passes.
TEST(ProposalOwnershipTests, ValidOwnedArrivalSurvivesAnImpossibleUnusedTail) {
    const Scene scene = test::flat_scene();
    const Program arrival = program_from_value(test::flight(scene, 0));
    const std::int64_t n = arrival.profile.duration;
    GenerationContext context;  // at the arrival's boundary state, maxInputs 1, threshold 0, no gate
    context.program = std::make_shared<const Program>(arrival);
    context.state = boundary_state(arrival);
    context.max_inputs = 1;
    context.scene = std::make_shared<const GenerationScene>(scene);
    std::optional<MovementChoice> hold;
    for (const MovementChoice& c : generate_choices(MovementType::normal, context))
        if (c.terminal_support == std::optional<std::string>("goal") && !c.profile.jump.at(0)) {
            hold = c;
            break;
        }
    ASSERT_TRUE(hold.has_value());
    const std::optional<Program> appended = append_choice(arrival, *hold);
    ASSERT_TRUE(appended.has_value());
    Object full_value = fields(to_value(*appended));
    Object profile = fields(at(full_value, "profile"));
    Array rows = items(at(profile, "positionConstraints")), owners = items(at(profile, "constraintOwners"));
    rows.push_back(object({{"mode", text("X")}, {"t1", integer_value(n + 1)}, {"cmp", text("GE")}, {"rhs", real(10000.)}}));
    owners.push_back(integer_value(n + 1));
    put(profile, "positionConstraints", array(rows));
    put(profile, "constraintOwners", array(owners));
    put(full_value, "profile", object(profile));
    const Program full = program_from_value(object(full_value));
    std::optional<Program> owned;  // the shortest
    for (LandingPrefix& prefix : landing_prefixes(full, scene_geometry(scene).face("goal"), true))
        if (!owned || prefix.program.profile.duration < owned->profile.duration) owned = std::move(prefix.program);
    ASSERT_TRUE(owned.has_value());  // min of nothing raises
    EXPECT_EQ(n, owned->profile.duration);
    EXPECT_EQ(LandingPhase::pre, owned->profile.landing_phase);
    EXPECT_EQ(std::optional<std::int64_t>(0),
              comparison_label(*owned, 0, std::nullopt, "", ComparisonMode::ordinary).R);
    bool tail_row = false;
    for (const ConstraintRow& r : owned->profile.position_constraints) tail_row = tail_row || r.rhs == 10000.;
    EXPECT_FALSE(tail_row);
    InteractionGate gate(scene);
    const CountingCompiler compiler;
    gate.coefficient_compiler = compiler;
    const Value proof = proof_value(gate.check_program(std::make_shared<const Program>(*owned), std::nullopt).first);
    Value full_proof = kNull;  // the full program is screened when the owned one passes
    if (is_null(proof))
        full_proof = proof_value(gate.check_program(std::make_shared<const Program>(full), std::nullopt).first);
    ASSERT_GT(*compiler.calls, 0);  // the stub compiled the screened models
    EXPECT_TRUE(is_null(proof));
    EXPECT_FALSE(is_null(full_proof));
}

// ---- Real11JointPrerequisiteTests

// The adapter's view context sets feetAllowed (feet_allowed_fn over the adapter's scene, the policy's anchors, the
// cursor's group end and the task block) and the gate's context sets interactionGate; open_stepping_choices is
// generate_choices('stepping'), compiling with compile_coefficients.
TEST(Real11JointPrerequisiteTests, B3LowerHigherConjunctionRejectsAtTheChildScreen) {
    const Value data = current_events(test::fixture("regression/anchor-contexts.json.gz"));
    const Value saved = key(key(data, "contexts"), "b3->b4");
    const Program p = test::at_vertical_threshold(program_from_value(key(saved, "parent")));
    const Scene scene = prepare_scene(key(data, "request"));
    const AnchorPolicy policy = codec::from_value<AnchorPolicy>(key(data, "policy"), "policy");
    const FaceGoal task = goal_spec(
        scene, object({{"kind", text("landing")}, {"block", key(key(key(data, "domain"), "task"), "block")}}));
    GuidePlan plan = build_guides(scene, task, policy);
    plan.groups = encounter_groups(plan.anchors, scene_geometry(scene));
    const auto anchor_scene = std::make_shared<AnchorScene>(scene);
    const AnchorAdapter adapter(scene, task, policy, plan, anchor_scene);
    GenerationContext context;
    context.program = std::make_shared<const Program>(p);
    context.state = boundary_state(p);
    context.max_inputs = 200 - p.profile.duration;
    // The recorded cursor predates encounter groups; b3->b4 is a one-pair group.
    const std::int64_t anchor_index = as_int(key(key(saved, "cursor"), "anchorIndex"));
    const std::int64_t group_end = adapter.group_end(anchor_index);
    EXPECT_EQ(anchor_index, group_end);
    const std::vector<std::string>& anchors = policy.anchors;
    context.feet_allowed_fn = feet_allowed_fn(*anchor_scene, anchors, group_end,
                                              task.face, p);
    std::int64_t corner_calls = 0;
    context.observe_corner_rows = [&corner_calls] { ++corner_calls; };
    InteractionGate gate(scene);
    context.gate = &gate;
    // The sides and corners whose own rows reach are named; each child's screen rejects the lower landing and higher
    // face together, before any numerical solve.
    const std::vector<MovementChoice> choices = generate_choices(MovementType::stepping, context);
    ASSERT_FALSE(choices.empty());
    EXPECT_GT(corner_calls, 0);
    std::int64_t composed = 0;
    for (const MovementChoice& choice : choices) {
        std::optional<Program> child = append_choice(p, choice);
        if (!child) continue;  // not a child, so nothing to screen
        ++composed;
        const auto [proof, selection] = gate.check_program(std::make_shared<const Program>(std::move(*child)), std::nullopt);
        ASSERT_TRUE(proof.has_value());
        EXPECT_EQ(ProofReason::required_interaction_unreachable, proof->reason);
    }
    EXPECT_GT(composed, 0);
}

TEST(InteractionGateTests, ARunOffFirstLandsOnAStepsLowerFace) {
    // The first landing at or after the cut: a flight case's lower face; a ground case records no landing, and these
    // programs have no landing contact, except a slab boost's on its top, the air tick after the case.
    const std::map<std::string, bool> lands{{"normal_step", false},        {"slab_boost", false},
                                            {"blip", true},                {"blip_up", true},
                                            {"corner_blip", true},         {"corner_blip_up", true},
                                            {"corner_jump_cancel", false}, {"grind", false}};
    for (const auto& [name, on_lower] : lands) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const SceneGeometry& geometry = scene_geometry(scene);
        const CaseEvent& event = program.profile.case_events.back();
        const std::vector<Region> expected = on_lower              ? geometry.face(event.lower_face.value()).regions
                                             : name == "slab_boost" ? geometry.face(event.face.value()).regions
                                                                    : std::vector<Region>{};
        EXPECT_EQ(expected, landing_regions(geometry, program, 0));
    }
}

// On its stepping tick an air stepping case or a grind moves at the height where its case stops the move, so its phases
// have finite heights and still reach the case's own face: the screen's required check passes.
TEST(InteractionGateTests, SteppingCasesReachTheirOwnFaceOnTheirSteppingTick) {
    for (const std::string name : {"blip", "blip_up", "corner_blip", "corner_blip_up", "grind"}) {
        SCOPED_TRACE(name);
        Scene scene;
        const auto program = std::make_shared<const Program>(test::stepping_program(name, scene));
        InteractionGate gate(scene);
        EXPECT_FALSE(gate.required(program).has_value());
        const auto analysis = gate.analysis(program);
        ASSERT_TRUE(analysis);
        const PhaseBoxes& tick = analysis->envelopes.phases.at(program->profile.case_events.back().input);
        for (const SpaceBox* phase : {&tick.y, &tick.x, &tick.z})
            EXPECT_TRUE(std::isfinite(phase->y[0]) && std::isfinite(phase->y[1]));
    }
}

// A grind's stepping tick reaches its own underside's contact region, and not the same region far off in x: the heights
// it moves at are bounded.
TEST(InteractionGateTests, AGrindReachesItsUndersideOnlyWhereItIs) {
    Scene scene;
    const auto program = std::make_shared<const Program>(test::stepping_program("grind", scene));
    InteractionGate gate(scene);
    const auto analysis = gate.analysis(program);
    ASSERT_TRUE(analysis);
    const CaseEvent& grind = program->profile.case_events.back();
    const Face& underside = gate.geometry().face(grind.face.value());
    const std::vector<InteractionWindow> windows{
        {grind.input, MovementPhase::y}, {grind.input, MovementPhase::x}, {grind.input, MovementPhase::z}};
    const auto reached = [&](double shift) {
        for (std::size_t k = 0; k < underside.cover.size(); ++k) {
            Box region = contact_region(underside, k);
            region[0] += shift;
            region[3] += shift;
            const InteractionQuery query{std::nullopt, underside.name, underside.cover[k], region,
                                         InteractionRole::required_contact, false, std::nullopt, windows};
            if (query_interaction(query, analysis->envelopes, analysis->key).status != InteractionStatus::absent)
                return true;
        }
        return false;
    };
    EXPECT_TRUE(reached(0.));
    EXPECT_FALSE(reached(10.));
}

}  // namespace
}  // namespace pkc
