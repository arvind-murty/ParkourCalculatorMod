#include "pkc/reachability/service.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/movement/generation.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/screen.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/search/anchors/adapter.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/goals.hpp"
#include "pkc/search/node.hpp"
#include "pkc/search/ordered_route.hpp"
#include "search/application_internal.hpp"
#include "search/node_internal.hpp"
#include "support/compiler.hpp"
#include "support/search.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::current_events;
using test::golden;
using test::identical;
using test::json;
using test::key;
using test::py_eq;

// The Python result of InteractionGate.analyze for a native analysis (NativeAnalysis.to_python): its envelopes alias
// the model.
Value analysis_value(const GateAnalysis& analysis) {
    const Object envelopes = with(fields(analysis.envelopes), "model", analysis.model);
    return object({{"key", text(analysis.key)}, {"model", analysis.model}, {"envelopes", object(envelopes)},
                   {"coefficient", analysis.coefficient}, {"y", analysis.y}});
}

// InteractionGate.prepare's dict: the key beside the build.
Value prepared_value(const GatePrepared& prepared) {
    Object out{{"key", text(prepared.key)}};
    for (const auto& [name, field] : fields(prepared.result)) out.emplace_back(name, field);
    return object(std::move(out));
}

// The native gate must screen like the Python gate: each choice's sequence proof, and per prefix its required proof,
// analysis and program check (a run-off's face selection lands on the program); its metrics count the same work.
TEST(GatePreparationTests, GateWithTheNativeCoreScreensLikeThePythonGate) {
    const Value g = golden("native_core/gate");
    int checked = 0;
    std::set<std::string> proofs;
    for (const Value& entry : items(key(g, "scenes"))) {
        InteractionGate gate(key(entry, "scene"));
        for (const Value& node : items(key(entry, "nodes"))) {
            const auto program = std::make_shared<const Program>(program_from_value(key(node, "program")));
            GenerationContext context;
            context.program = program;
            context.state = boundary_state(*program);
            const Array& sequences = items(key(node, "sequences"));
            std::size_t i = 0;
            for (const Value& choice : items(key(node, "choices"))) {
                ASSERT_LT(i, sequences.size());
                EXPECT_TRUE(identical(sequences[i++], gate.sequence(context, choice_from_value(choice))));
            }
            EXPECT_EQ(sequences.size(), i);
            if (!get(fields(node), "required")) continue;
            const Value required = gate.required(program);
            EXPECT_TRUE(identical(key(node, "required"), required));
            proofs.insert(is_null(required) ? "" : as_text(key(required, "reason")));
            const auto [prepared, analysis] = gate.analyzed(program);
            if (is_null(key(node, "analysis"))) {
                EXPECT_FALSE(analysis);
            } else {
                ASSERT_TRUE(analysis);
                EXPECT_TRUE(identical(key(node, "analysis"), analysis_value(*analysis)));
            }
            const auto [proof, selection] = gate.check_program(program, kNull);
            EXPECT_TRUE(identical(key(node, "check"), proof));
            Object checked_program = fields(key(node, "program"));
            if (!is_null(selection)) {
                Array walk_offs = get(checked_program, "walkOffs") ? items(at(checked_program, "walkOffs")) : Array{};
                walk_offs.push_back(selection);
                put(checked_program, "walkOffs", array(walk_offs));
            }
            EXPECT_TRUE(identical(key(node, "checkedProgram"), object(checked_program)));
            ++checked;
        }
        EXPECT_TRUE(identical(key(entry, "metrics"), object(gate.metrics())));
    }
    EXPECT_GT(checked, 0);
    EXPECT_TRUE(proofs.count(""));
}

TEST(GatePreparationTests, GateWithTheNativeCorePreparesLikeThePythonGate) {
    const Value g = golden("native_core/gate");
    int checked = 0;
    for (const Value& entry : items(key(g, "scenes"))) {
        InteractionGate gate(key(entry, "scene"));
        for (const Value& node : items(key(entry, "nodes"))) {
            const Value* prepared = get(fields(node), "prepared");
            if (!prepared) continue;
            const auto program = std::make_shared<const Program>(program_from_value(key(node, "program")));
            for (const Value& row : items(*prepared)) {
                const bool complete = std::get<bool>(key(row, "complete").data);
                if (const Value* error = get(fields(row), "error")) {
                    try {
                        gate.prepared(program, complete);
                        ADD_FAILURE() << "no error; Python raised " << as_text(*error);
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


// ---- tests/unit/reachability/test_proposal_analysis.py

// Not ported: test_unprojected_json_resume_screens_identical_model_only_once (assess_proposal on a JSON proposal; native
// proposals are never serialized).

std::int64_t metric(const Object& metrics, const std::string& name) {
    const Value* n = get(metrics, name);
    return n ? as_int(*n) : 0;
}

// The Python test's InteractionGate.prepare is the native Gate's: the session cache over the core, with the asking
// program's warm yaw.
TEST(ProposalAnalysisTests, ACachedPreparationCarriesTheAskingProgramsWarmYaw) {
    const Value scene = test::flat_scene();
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
        EXPECT_TRUE(py_eq(fresh.prepare(program, scene, false), gate.prepare(program, scene, false)));
    }
    EXPECT_EQ(1, metric(cache.metrics, "preparationMisses"));
}

// screen_program(scene, p, compiler, 1., gate=gate) is gate.check_program(p, None); the stub compiler's calls are the
// gate's coefficient misses.
TEST(ProposalAnalysisTests, CompatibilityScreenReusesTheExactProposalAndReportsRealContradiction) {
    const Value scene = test::flat_scene();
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
    const Value first = gate.check_program(program, kNull).first;
    const Value second = gate.check_program(program, kNull).first;
    EXPECT_TRUE(py_eq(first, second));
    EXPECT_TRUE(py_eq(json("1"), key(key(first, "proof"), "state")));
    EXPECT_TRUE(py_eq(json(R"("interval_reach_contradiction")"), key(key(first, "proof"), "reason")));
    EXPECT_EQ(1, metric(gate.metrics(), "coefficientMisses"));
}

// disk.solve's calls: every kind's solved runs and cache hits, and its solved runs alone (one per new content).
std::pair<std::int64_t, std::int64_t> disk_calls() {
    std::int64_t calls = 0, solved = 0;
    const Value stats = disk_stats();
    for (const auto& [kind, counters] : fields(stats)) {
        const std::int64_t s = metric(fields(counters), "solved");
        calls += s + metric(fields(counters), "cacheHits");
        solved += s;
    }
    return {calls, solved};
}

// The Python records disk.solve's contents; the native decided cache is keyed by content across kinds, so two calls
// of which one is solved are two calls with one content.
TEST(ProposalAnalysisTests, TheCreationScreenSolvesTheRequestTheRepairLoopSends) {
    const Value scene = test::flat_scene();
    Value p = test::flight(scene, 2);
    const Value objective = json(R"({"axis": "X", "sense": "MAX", "customYaw": 30.0})");
    const auto [calls_before, solved_before] = disk_calls();
    auto core = std::make_shared<InteractionGate>(scene);
    const auto [proof, selection] = core->check_program(std::make_shared<const Program>(program_from_value(p)), objective);
    EXPECT_TRUE(is_null(proof));
    if (!is_null(selection)) {  // check_program appends a run-off's selection to program['walkOffs']
        const Value* walk_offs = get(fields(p), "walkOffs");
        Array all = walk_offs ? items(*walk_offs) : Array{};
        all.push_back(selection);
        p = object(with(fields(p), "walkOffs", array(all)));
    }
    // A decision check's bare branch: the prepared route optimizing the decision objective.
    Compiler compiler(false);
    GateCache cache;
    Gate gate(core, cache, compiler, 1);
    Object route = fields(key(gate.prepare(p, scene, false), "route"));
    put(route, "objective", json(R"({"axis": "X", "sense": "MAX"})"));
    put(route, "guideObjective", objective);
    const SolveHooks hooks = test::python_compiler();
    RelaxedServices relaxed;
    relaxed.full = hooks.solve;
    relaxed.answer = [core](const std::string& kind, const std::string& fingerprint) { return core->answer(kind, fingerprint); };
    relaxed.remember = [core](const std::string& kind, const std::string& fingerprint, const Value& result) {
        core->remember_answer(kind, fingerprint, result);
    };
    RouteSearch search;
    search.seconds = 5;
    search.candidate_seconds = 1;
    search.retries = 0;
    search.stop_on_feasible = false;
    search.numerical = [relaxed](const Value& problem, double seconds, bool stop_on_feasible,
                                 const std::function<void(const Value&)>& on_incumbent) {
        return relaxed_dispatch(problem, seconds, stop_on_feasible, DispatchMode::solve, on_incumbent, relaxed);
    };
    const Value result = find_route(object(route), hooks, search);
    EXPECT_TRUE(py_eq(json(R"("feasible")"), key(result, "status")));
    // The creation screen and the candidate solve share one content.
    const auto [calls_after, solved_after] = disk_calls();
    EXPECT_EQ((std::pair<std::int64_t, std::int64_t>{2, 1}),
              (std::pair<std::int64_t, std::int64_t>{calls_after - calls_before, solved_after - solved_before}));
}

// propose_choices(..., start=3) is expand_type from cursor 3. The Python patches append_choice to count its calls;
// here choices 0-2 consume a different boundary state, so composing any of them throws.
TEST(ProposalOwnershipTests, ResumeSkipsCompositionForConsumedRawOrdinals) {
    const Value scene = test::flat_scene();
    test::FrontierRun run(scene);
    Program root = program_from_value(pkc::empty_program(key(scene, "initial"), 0.));
    root.terminal_support.value = as_text(key(scene, "startBlock"));
    GenerationContext context;
    context.program = std::make_shared<const Program>(root);
    context.state = boundary_state(root);
    context.max_inputs = 20;
    context.threshold = Num{0., false};
    context.scene = std::make_shared<const GenerationScene>(scene);
    std::vector<MovementChoice> good;
    for (const MovementChoice& c : generate_choices("normal", context))
        if (good.size() < 2 && append_choice(root, c)) good.push_back(c);
    ASSERT_EQ(2u, good.size());
    MovementChoice wrong = good[0];
    wrong.initial.position = Num{wrong.initial.position.value + 1, false};
    EXPECT_THROW(append_choice(root, wrong), std::invalid_argument);
    const std::vector<MovementChoice> choices{wrong, wrong, wrong, good[0], good[1]};
    NodeSearch search = run.node_search();
    search.choices_fn = [&](const std::string&, const GenerationContext&) { return choices; };
    const Array& position = items(key(key(scene, "initial"), "position"));
    const double x = num(position.at(0)).value, z = num(position.at(2)).value;
    const Expansion expansion = expand_type(search, root, "normal", 3, {}, {x, x, z, z}, 200, 5, false, false, {}, [] {});
    std::vector<std::int64_t> ordinals;
    for (const ProposalRecord& r : expansion.records) ordinals.push_back(r.ordinal);
    EXPECT_EQ((std::vector<std::int64_t>{3, 4}), ordinals);
}

// tests/support/proposal_analysis.Coefficients: compile(route, plan, seconds) gives magnitude 1, friction 0.9 and base 0
// per tick, counting its calls; natively the gate's coefficient_compiler seam.
struct Coefficients {
    std::shared_ptr<std::int64_t> calls = std::make_shared<std::int64_t>(0);
    Value operator()(const Value&, const Value& plan) const {
        ++*calls;
        const std::size_t n = static_cast<std::size_t>(as_int(key(plan, "ticks")));
        return object({{"magnitude", array(Array(n, real(1.)))}, {"friction", array(Array(n, real(.9)))},
                       {"base", array(Array(n, real(0.)))}});
    }
};

// The Python test's InteractionGate.condition step is left out: it has no caller in production and no native
// counterpart.
TEST(ProposalAnalysisTests, ProposalAndRowConditioningSharePhysicsWithoutSharingConstraints) {
    const Value scene = test::flat_scene();
    const auto p = std::make_shared<const Program>(program_from_value(test::flight(scene, 0)));
    InteractionGate gate(scene);
    const Coefficients compiler;
    gate.coefficient_compiler = compiler;
    const auto first = gate.analysis(p);
    ASSERT_TRUE(first);
    EXPECT_EQ(first, gate.analysis(p));
    EXPECT_TRUE(is_null(key(first->envelopes, "contradiction")));
    EXPECT_EQ(1, *compiler.calls);
    const auto prepared = gate.prepared(p);
    ASSERT_TRUE(prepared);
    Object plan = fields(key(prepared->result, "plan"));
    Array walls = items(at(plan, "walls"));
    walls.push_back(json(R"({"mode": "X", "t1": 1, "cmp": "LE", "rhs": 10000.0})"));
    put(plan, "walls", array(walls));
    const Value other =
        gate.analyze_model(key(prepared->result, "route"), object(plan), key(prepared->result, "vertical"), kNull);
    EXPECT_TRUE(py_eq(first->coefficient, key(other, "coefficient")));
    EXPECT_NE(first->key, as_text(key(other, "key")));
    EXPECT_EQ(1, *compiler.calls);
}

// assess_proposal(dict(program=owned, fullProgram=full, projected=True), gate.check_program, gate) is inlined in the
// native expansion (node.cpp's check): the owned screen, then the full program's when that passes.
TEST(ProposalOwnershipTests, ValidOwnedArrivalSurvivesAnImpossibleUnusedTail) {
    const Value scene = test::flat_scene();
    const Program arrival = program_from_value(test::flight(scene, 0));
    const std::int64_t n = arrival.profile.duration;
    GenerationContext context;  // dict(scene=scene, state=boundary_state(arrival), maxInputs=1, threshold=0., interactionGate=None)
    context.program = std::make_shared<const Program>(arrival);
    context.state = boundary_state(arrival);
    context.max_inputs = 1;
    context.threshold = Num{0., false};
    context.scene = std::make_shared<const GenerationScene>(scene);
    std::optional<MovementChoice> hold;
    for (const MovementChoice& c : generate_choices("normal", context))
        if (c.terminal_support.value == std::optional<std::string>("goal") && !c.profile.jump.at(0)) {
            hold = c;
            break;
        }
    ASSERT_TRUE(hold.has_value());  // next(...) of nothing raises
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
    std::optional<Program> owned;  // min(..., key=duration)
    for (LandingPrefix& prefix : landing_prefixes(scene, full, "goal", true))
        if (!owned || prefix.program.profile.duration < owned->profile.duration) owned = std::move(prefix.program);
    ASSERT_TRUE(owned.has_value());  // min of nothing raises
    EXPECT_EQ(n, owned->profile.duration);
    EXPECT_EQ("pre", owned->profile.landing_phase);
    EXPECT_TRUE(py_eq(json("0"), key(comparison_label(*owned, 0, std::nullopt, "", "ordinary", {}, {}), "R")));
    bool tail_row = false;
    for (const PositionConstraint& r : owned->profile.position_constraints) tail_row = tail_row || r.rhs.value == 10000.;
    EXPECT_FALSE(tail_row);
    InteractionGate gate(scene);
    const Coefficients compiler;
    gate.coefficient_compiler = compiler;
    const Value proof = gate.check_program(std::make_shared<const Program>(*owned), kNull).first;
    Value full_proof = kNull;  // projected=True: the full program is screened when the owned one passes
    if (is_null(proof)) full_proof = gate.check_program(std::make_shared<const Program>(full), kNull).first;
    ASSERT_GT(*compiler.calls, 0);  // the stub compiled the screened models
    EXPECT_TRUE(is_null(proof));
    EXPECT_FALSE(is_null(full_proof));
}

// ---- Real11JointPrerequisiteTests

// The adapter's view context sets feetAllowed (feet_allowed_fn over the adapter's scene, the policy's anchors, the
// cursor's group end and the task block) and the gate's context sets interactionGate; open_stepping_choices is
// generate_choices('stepping'). The Python's PythonCompiler is the native compile_coefficients.
TEST(Real11JointPrerequisiteTests, B3LowerHigherConjunctionRejectsBeforeWallAndCornerFanout) {
    const Value data = current_events(test::fixture("regression/anchor-contexts.json.gz"));
    const Value saved = key(key(data, "contexts"), "b3->b4");
    const Program p = program_from_value(key(saved, "parent"));
    const Value scene = prepare_scene(key(data, "request"));
    const Value& domain = key(data, "domain");
    const Value& policy = key(data, "policy");
    Object plan = fields(build_guides(domain, policy));
    const Value& domain_scene = key(domain, "scene");
    InteractionGate tables(domain_scene);
    std::vector<std::string> names;
    for (const Value& n : items(at(plan, "anchors"))) names.push_back(as_text(n));
    put(plan, "groups", encounter_groups(domain_scene, names, tables, AnchorScene(domain_scene)));
    const auto anchor_scene = std::make_shared<AnchorScene>(domain_scene);
    const AnchorAdapter adapter(domain, key(data, "graph"), policy, object(plan), semantic_settings(policy), anchor_scene);
    GenerationContext context;
    context.program = std::make_shared<const Program>(p);
    context.state = boundary_state(p);
    context.max_inputs = 200 - p.profile.duration;
    context.threshold = Num{0., false};
    // The recorded cursor predates encounter groups; b3->b4 is a one-pair group.
    const std::int64_t anchor_index = as_int(key(key(saved, "cursor"), "anchorIndex"));
    const std::int64_t group_end = adapter.group_end(anchor_index);
    EXPECT_EQ(anchor_index, group_end);
    std::vector<std::string> anchors;
    for (const Value& a : items(key(policy, "anchors"))) anchors.push_back(as_text(a));
    context.feet_allowed_fn = feet_allowed_fn(*anchor_scene, anchors, group_end,
                                              as_text(key(key(domain, "task"), "block")), p);
    std::int64_t corner_calls = 0;
    context.observe_corner_rows = [&corner_calls] { ++corner_calls; };
    GenerationContext ungated = context;  // precondition: without the gate's sequence screen the corner fanout runs
    ungated.scene = std::make_shared<const GenerationScene>(scene);
    generate_choices("stepping", ungated);
    ASSERT_GT(corner_calls, 0);
    corner_calls = 0;
    InteractionGate gate(scene);
    context.gate = &gate;
    const std::vector<MovementChoice> choices = generate_choices("stepping", context);
    EXPECT_EQ(0, corner_calls);  // patch('...stepping.corner_rows', side_effect=AssertionError('late corner fanout'))
    EXPECT_TRUE(choices.empty());
    EXPECT_GE(metric(gate.metrics(), "sequenceExclusions"), 2);
}

}  // namespace
}  // namespace pkc
