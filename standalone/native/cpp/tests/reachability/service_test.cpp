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
// The gate screens as the fixture records: each prefix's analysis and program check (a run-off's face selection lands on
// the program); its metrics count the same work.
TEST(InteractionGateTests, DISABLED_ScreensAsRecorded) {
    const Value g = expected("gate");
    int checked = 0;
    for (const Value& entry : items(key(g, "scenes"))) {
        InteractionGate gate(scene_from_value(key(entry, "scene")));
        for (const Value& node : items(key(entry, "nodes"))) {
            const auto program = std::make_shared<const Program>(program_from_value(key(node, "program")));
            if (!get(fields(node), "analysis")) continue;
            const auto [prepared, analysis] = gate.analyzed(program);
            if (is_null(key(node, "analysis"))) {
                EXPECT_FALSE(analysis);
            } else {
                ASSERT_TRUE(analysis);
                EXPECT_TRUE(identical(key(node, "analysis"), analysis_value(*analysis)));
            }
            const std::optional<ProgramProof> proof = gate.check_program(program);
            EXPECT_TRUE(identical(key(node, "check"), proof_value(proof)));
            EXPECT_TRUE(identical(key(node, "checkedProgram"), key(node, "program")));
            ++checked;
        }
        EXPECT_TRUE(identical(key(entry, "metrics"), codec::encode(gate.metrics())));
    }
    EXPECT_GT(checked, 0);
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
    Object p = fields(test::flight(scene, 8));
    EXPECT_FALSE(InteractionGate(scene).check_program(std::make_shared<const Program>(program_from_value(object(p)))));
    Object profile = fields(at(p, "profile"));
    Array rows = items(at(profile, "positionConstraints")), owners = items(at(profile, "constraintOwners"));
    rows.push_back(json(R"({"mode": "X", "t1": 1, "cmp": "GE", "rhs": 10000.0})"));
    owners.push_back(at(profile, "duration"));
    put(profile, "positionConstraints", array(rows));
    put(profile, "constraintOwners", array(owners));
    put(p, "profile", object(profile));
    InteractionGate gate(scene);
    const auto program = std::make_shared<const Program>(program_from_value(object(p)));
    const Value first = proof_value(gate.check_program(program));
    const Value second = proof_value(gate.check_program(program));
    EXPECT_TRUE(json_eq(first, second));
    EXPECT_TRUE(json_eq(json(R"("disk_control_relaxation_infeasible")"), key(first, "reason")));
    EXPECT_EQ(1, metric(gate.metrics().counts, "coefficientMisses"));
    EXPECT_EQ(1, metric(gate.metrics().counts, "relaxationChecks"));
    EXPECT_EQ(0, metric(gate.metrics().counts, "analysisMisses"));  // it builds no envelopes
}

// A position in reach on each axis but too far off diagonally: only the envelopes' travel check sees it, and the
// program check, which reads no envelopes, rejects it too.
TEST(ProposalAnalysisTests, TheProgramCheckRejectsAPositionPastTheTravelBound) {
    const Scene scene = test::flat_scene();
    InteractionGate gate(scene);
    Program program = program_from_value(test::flight(scene, 8));
    const auto free = std::make_shared<const Program>(program);
    ASSERT_FALSE(gate.check_program(free));
    program.parent_ticks.reset();  // the travel check then pairs every state
    const std::int64_t state = 1;  // one tick from the exact start
    const SpaceBox reach = gate.analysis(free)->envelopes.states.at(static_cast<std::size_t>(state));
    for (const auto& [mode, far] : {std::pair{ConstraintMode::x, reach.x[1]}, std::pair{ConstraintMode::z, reach.z[1]}}) {
        ConstraintRow row;
        row.cmp = Comparison::greater_equal;
        row.mode = mode;
        row.name = "test:far_corner";
        row.rhs = far - 1e-3;
        row.t1 = state;
        program.profile.position_constraints.push_back(row);
    }
    const auto cornered = std::make_shared<const Program>(program);
    InteractionGate fresh(scene);  // the program's key is hashed once, before these rows: `gate` would answer from cache
    const std::optional<ReachContradiction> contradiction = fresh.analysis(cornered)->envelopes.contradiction;
    ASSERT_TRUE(contradiction);
    EXPECT_EQ(ProofReason::norm_reach_contradiction, contradiction->reason);
    const std::optional<ProgramProof> proof = fresh.check_program(cornered);
    ASSERT_TRUE(proof);
    EXPECT_EQ(ProofReason::disk_control_relaxation_infeasible, proof->reason);
}

// The program check holds a program in one piece of its own places; no key, solve or later decision knows them.
TEST(ProposalAnalysisTests, TheProgramCheckHoldsAProgramInItsOwnPlaces) {
    const Scene scene = test::flat_scene();
    InteractionGate gate(scene);
    const Program whole = program_from_value(test::flight(scene, 8));
    const double x = scene.initial.position.at(0), z = scene.initial.position.at(2);
    const Region near{x - .3, z - .3, x + .3, z + .3}, far{x + 5., z - .3, x + 6., z + .3};
    const auto passes = [&](std::vector<OwnPlace> own) {
        Program program = whole;
        program.own_places = std::move(own);
        EXPECT_EQ(program_key(whole), program_key(program));
        return !gate.check_program(std::make_shared<const Program>(program));
    };
    const auto checks = [&] { return metric(gate.metrics().counts, "relaxationChecks"); };
    EXPECT_TRUE(passes({}));
    EXPECT_EQ(1, checks());
    EXPECT_FALSE(passes({{2, {far}}}));  // the same rows, so the same preparation, checked on its own
    EXPECT_EQ(2, checks());
    EXPECT_TRUE(passes({{2, {near}}}));
    EXPECT_TRUE(passes({{2, {far, near}}}));  // one piece is enough
    EXPECT_FALSE(passes({{2, {near}}, {3, {far}}}));  // but one of every place
    EXPECT_TRUE(passes({}));
    EXPECT_EQ(6, checks());  // each asked once: far then near took two

    // A child keeps the places of the moves since its decision, its own shifted to where it starts; a solved decision's
    // are settled.
    GenerationContext c = test::context(empty_program(scene.initial, kVerticalThreshold), gate);
    std::vector<MovementChoice> choices = generate_choices(MovementType::normal, c);
    const auto run = std::find_if(choices.begin(), choices.end(),
                                  [](const MovementChoice& m) { return m.profile.duration == 1 && !m.profile.jump[0]; });
    ASSERT_NE(choices.end(), run);
    run->own_places = {{0, {near}}};
    Program p = append_choice(*c.program, *run).value();
    for (std::int64_t state = 1; state < 3; ++state) p = append_choice(p, *run).value();
    std::vector<std::int64_t> states;
    for (const OwnPlace& place : p.own_places) states.push_back(place.state);
    EXPECT_EQ((std::vector<std::int64_t>{0, 1, 2}), states);
    p.notes.decision_point_tick = 3;
    const Program child = append_choice(p, *run).value();
    ASSERT_EQ(1u, child.own_places.size());
    EXPECT_EQ(3, child.own_places[0].state);
    EXPECT_EQ((std::vector<Region>{near}), child.own_places[0].pieces);
}

TEST(ProposalAnalysisTests, APinnedProblemHoldsTheRowsAndOnePieceOfEachOwnPlace) {
    const Scene scene = test::flat_scene();
    InteractionGate gate(scene);
    Program program = program_from_value(test::flight(scene, 8));
    const std::int64_t end = program.profile.duration;
    const double x = scene.initial.position.at(0), z = scene.initial.position.at(2);
    const Region near{x - .3, z - .3, x + .3, z + .3}, far{x + 5., z - .3, x + 6., z + .3};
    // Whether each problem has a path, its end held in `at`.
    const auto feasible = [&](const Region& at) {
        std::vector<bool> out;
        for (const DiskSpec& spec : gate.pinned(std::make_shared<const Program>(program), finite_rows(1, at, end))) {
            EXPECT_FALSE(spec.objective);
            const DiskDecision found = disk_solve(spec, {}, std::nullopt);
            out.push_back(found.outcome == DiskOutcome::feasible);
            if (!found.controls) continue;
            double px = spec.position[0], pz = spec.position[1], vx = spec.velocity[0], vz = spec.velocity[1];
            for (std::size_t t = 0; t < found.controls->size(); ++t) {
                vx += (*found.controls)[t][0], vz += (*found.controls)[t][1];
                px += vx, pz += vz;
                vx *= spec.friction[t], vz *= spec.friction[t];
            }
            EXPECT_GE(px, at[0] - 1e-6);
            EXPECT_LE(px, at[2] + 1e-6);
            EXPECT_GE(pz, at[1] - 1e-6);
            EXPECT_LE(pz, at[3] + 1e-6);
        }
        return out;
    };
    const Region goal{4.8, -.1, 4.9, .1};
    EXPECT_EQ((std::vector<bool>{true}), feasible(goal));
    EXPECT_EQ((std::vector<bool>{false}), feasible({9., -.1, 9.1, .1}));
    program.own_places = {{2, {far, near}}, {3, {near}}};
    EXPECT_EQ((std::vector<bool>{false, true}), feasible(goal));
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

// ---- Real11JointPrerequisiteTests

// The adapter's view context sets feetAllowed (feet_allowed_fn over the adapter's scene, the policy's anchors, the
// cursor's group end and the task block) and the gate's context sets interactionGate; open_stepping_choices is
// generate_choices('stepping'), compiling with compile_coefficients.
TEST(Real11JointPrerequisiteTests, B3LowerHigherConjunctionIsDroppedInGeneration) {
    const test::Real11Anchors real11 = test::real11_anchors();
    const Scene& scene = real11.scene;
    const AnchorPolicy& policy = real11.policy;
    const FaceGoal& task = real11.task;
    const Program p = test::real11_onto_b3(scene);
    GuidePlan plan = build_guides(scene, task, policy);
    plan.groups = encounter_groups(plan.anchors, scene_geometry(scene));
    const auto anchor_scene = std::make_shared<AnchorScene>(scene);
    const AnchorAdapter adapter(scene, task, policy, plan, anchor_scene);
    GenerationContext context;
    context.program = std::make_shared<const Program>(p);
    context.state = boundary_state(p);
    // The cursor is at the parent's support b3; b3->b4 is a one-pair group.
    const std::int64_t anchor_index =
        std::find(plan.anchors.begin(), plan.anchors.end(), "b3") - plan.anchors.begin();
    const std::int64_t group_end = adapter.group_end(anchor_index);
    EXPECT_EQ(anchor_index, group_end);
    const std::vector<std::string>& anchors = policy.anchors;
    context.feet_allowed_fn = feet_allowed_fn(*anchor_scene, anchors, group_end,
                                              task.face, p);
    context.launch = anchor_scene->launch_of(p);
    InteractionGate gate(scene);
    context.gate = &gate;
    // Every flight case the launch's transfer table lists lands or rises on a face the group's feet rule leaves out, so
    // no child reaches the screen and the gate is asked nothing.
    std::size_t flights = 0;
    for (const AirborneStart& start : gate.transfers(context.launch).starts)
        for (const FlightEnding& ending : start.endings)
            if (ending.kind != EndingKind::land) {
                ++flights;
                EXPECT_FALSE(context.feet_allowed(*ending.via) && context.feet_allowed(*ending.higher));
            }
    EXPECT_GT(flights, 0u);
    const std::vector<MovementChoice> choices = generate_choices(MovementType::stepping, context);
    EXPECT_TRUE(choices.empty());
    EXPECT_TRUE(gate.exclusions.empty());
}

// On its stepping tick an air stepping case or a grind moves at the height where its case stops the move, so its phases
// have finite heights and still reach the case's own face.
TEST(InteractionGateTests, SteppingCasesReachTheirOwnFaceOnTheirSteppingTick) {
    for (const std::string name : {"blip", "blip_up", "corner_blip", "corner_blip_up", "grind"}) {
        SCOPED_TRACE(name);
        Scene scene;
        const auto program = std::make_shared<const Program>(test::stepping_program(name, scene));
        InteractionGate gate(scene);
        const CaseEvent& event = program->profile.case_events.back();
        EXPECT_TRUE(test::envelopes_reach(gate, *program, event.face.value(), event.input));
        const auto analysis = gate.analysis(program);
        ASSERT_TRUE(analysis);
        const PhaseBoxes& tick = analysis->envelopes.phases.at(event.input);
        for (const SpaceBox* phase : {&tick.y, &tick.x, &tick.z})
            EXPECT_TRUE(std::isfinite(phase->y[0]) && std::isfinite(phase->y[1]));
    }
}

// A grind's stepping tick reaches its own underside's contact region, and not the same region far off in x: the heights
// it moves at are bounded.
TEST(InteractionGateTests, AGrindReachesItsUndersideOnlyWhereItIs) {
    Scene scene;
    const Program program = test::stepping_program("grind", scene);
    InteractionGate gate(scene);
    const CaseEvent& grind = program.profile.case_events.back();
    EXPECT_TRUE(test::envelopes_reach(gate, program, grind.face.value(), grind.input));
    EXPECT_FALSE(test::envelopes_reach(gate, program, grind.face.value(), grind.input, 10.));
}

}  // namespace
}  // namespace pkc
