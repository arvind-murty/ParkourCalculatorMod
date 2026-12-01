// One node solve after the gate's preparation, segment solids and numerical counts.
#include "pkc/search/engine.hpp"
#include "engine_internal.hpp"

#include <algorithm>
#include <chrono>
#include <optional>
#include <utility>
#include <vector>

#include "../schema.hpp"
#include "result_records.hpp"
#include "../value_ops.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/constraints/variants.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/feasibility.hpp"
#include "pkc/search/goals.hpp"
#include "pkc/search/identity.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/validation/numerical.hpp"

namespace pkc {
namespace {

double monotonic() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

const Value& get_or(const Object& object, const char* key, const Value& fallback) {
    const Value* found = get(object, key);
    return found ? *found : fallback;
}

}  // namespace

std::vector<std::pair<std::int64_t, std::vector<std::int64_t>>> segment_solids(
    const Scene& scene, const Program& program, const Object& profile, std::int64_t through,
    const std::function<Value(const std::string&)>& reachable_faces) {
    std::vector<std::pair<std::int64_t, std::vector<std::int64_t>>> result;
    const auto segments = landing_segments(profile, through);
    if (segments.empty()) return result;
    const AnchorScene anchors(scene);
    for (const auto& [begin, end] : segments) {
        const auto found = anchors.launch(program, begin, end);
        if (!found) continue;
        const Value table = reachable_faces(found->second);
        if (end - found->first > as_int(at(fields(table), "ticks"))) continue;
        std::vector<std::int64_t> solids;
        for (const auto& s : items(at(fields(table), "solids"))) solids.push_back(as_int(s));
        std::sort(solids.begin(), solids.end());
        result.emplace_back(begin, std::move(solids));  // landing_segments ascend, so the list stays sorted by begin
    }
    return result;
}

WorkCounts numerical_counts(const std::vector<RouteAttempt>& attempts) {
    WorkCounts counts;  // a key exists once incremented, even by zero
    auto bump = [&](const std::string& key, std::int64_t by) { counts[key] += by; };
    const std::vector<NumericalDiagnostic> none;
    for (const RouteAttempt& attempt : attempts)
        for (const NumericalDiagnostic& d : attempt.diagnostics ? *attempt.diagnostics : none) {
            const bool ipopt = d.backend.value_or("ipopt") == "ipopt";
            bump("workerLaunches", d.worker_launched);
            const bool feasible = d.status == "feasible";
            bump("feasibleSeedReturns", ipopt && !d.confirmation && !d.worker_launched && feasible);
            bump("conicCandidates", !ipopt && feasible);
            if (d.confirmation) {
                const Object& c = fields(*d.confirmation);
                bump("confirmations", 1);
                // A pipeline confirmation counts its own IPOPT calls (none when cached); an IPOPT one is one call.
                const Value* calls = get(c, "ipoptCalls");
                bump("confirmationIpoptCalls", calls ? as_int(*calls) : !is_truthy(at(c, "cached")));
                const Value* solves = get(c, "clarabelSolves");
                bump("confirmationClarabelSolves", solves ? as_int(*solves) : 0);
                double material = 0;
                if (!numeric(at(c, "material"), material)) fail("material must be a number");
                bump("materialGaps", static_cast<std::int64_t>(material));
            }
            if (d.fallback && !d.fallback->empty()) {
                bump("relaxedFallbacks", 1);
                bump("relaxedFallback:" + *d.fallback, 1);
            }
        }
    return counts;
}

SolveResult evaluate_prepared(const Scene& scene, const Program& program, const Route& route,
                        const Value& profiles, const VerticalCheck& vertical, const EvaluateHooks& hooks,
                        const EvaluateOptions& options) {
    Object timings = options.timings;
    double marked = monotonic();
    auto mark = [&](const char* name) {
        const double now = monotonic();
        put(timings, name, real(now - marked));
        marked = now;
    };
    const Value program_value = to_value(program);
    const Value route_value = to_value(route);
    const SolvePolicy& policy = options.policy;
    const Value policy_value = codec::encode(policy);  // for the identity and context keys
    const SolveScope scope = solve_scope(scene, program);
    const Value scope_value = codec::encode(scope);  // for the identity keys and the variant generator
    const std::int64_t through = scope.through;
    Array owners;
    for (const Support& b : scene.blocks) owners.push_back(text(b.source_block.value()));

    Plan plan = schedule(route, {0});
    if (!vertical.feasible) {
        SolveResult unscheduled;
        unscheduled.status = "unknown";
        unscheduled.termination = "vertical_schedule";
        unscheduled.attempts.emplace();
        unscheduled.contact_attempts.emplace();
        unscheduled.work = hooks.work_summary();
        unscheduled.solve_scope = scope;
        unscheduled.full_scene_validated = false;
        return unscheduled;
    }
    plan.vertical = with_reference(vertical);
    mark("scopeAndVerticalPreparation");
    const std::shared_ptr<const GateAnalysis> analysis = hooks.analyze_model(route, plan, vertical, scope);
    const Value& coefficients = analysis->coefficient;
    mark("coefficientCompilation");
    const Value objective = route.guide_objective ? *route.guide_objective : to_value(route.objective);
    auto planar = [](const std::array<Num, 3>& v) { return array({value(v[0]), value(v[2])}); };
    Object model = fields(coefficients);
    put(model, "version", integer_value(1));
    put(model, "ticks", integer_value(plan.ticks));
    put(model, "walls", to_value(plan.walls));
    put(model, "contacts", array(plan.contacts));
    put(model, "position", planar(scene.initial.position));
    put(model, "velocity", planar(scene.initial.velocity));
    put(model, "threshold", route.physics_threshold ? value(*route.physics_threshold) : real(.005));
    put(model, "vertical", to_value(vertical.vertical));
    put(model, "objective", object(with(fields(objective), "tick", integer_value(plan.ticks))));
    const Envelopes& envelopes = analysis->envelopes;
    mark("reachability");
    const Value reference_yaw = initial_guess(route, plan, nullptr);
    const Candidate reference_check =
        validate(prepare_problem(object(with(model, "yaw", reference_yaw))), reference_yaw);
    Array reference_points;
    for (const auto& p : reference_check.positions) reference_points.push_back(array({value(p[0]), value(p[1])}));
    const Value reference = array(std::move(reference_points));
    const Value walk_offs_value = get_or(fields(program_value), "walkOffs", array({}));
    const Array& walk_offs = items(walk_offs_value);
    // A carried walk-off face selection replaces the generic floor checks on its support at its tick.
    Array checks;
    const std::vector<std::int64_t>& solid_indices = scope.solid_indices;
    for (const auto& c_value : floor_checks(scene, {scene.start_block, scene.goal_block},
                                            items(profiles), &envelopes)) {
        const Object& c = fields(c_value);
        const Value& solid = at(fields(at(c, "block")), "solidIndex");
        if (std::find(solid_indices.begin(), solid_indices.end(), as_int(solid)) == solid_indices.end() ||
            as_int(at(c, "offset")) >= through)
            continue;
        const bool replaced = std::any_of(walk_offs.begin(), walk_offs.end(), [&](const Value& w) {
            return json_equal(at(c, "offset"), at(fields(w), "offset")) && contains(items(at(fields(w), "solids")), solid);
        });
        if (!replaced) checks.push_back(c_value);
    }
    const std::string identity = solve_identity(
        scene, program_value, objective, scope_value,
        object({{"adapter", options.adapter_identity}, {"policy", policy_value},
                {"nodeQuery", boolean(options.node_query)}}),
        coefficients);
    const Value saved_context = program.repair_state ? program.repair_state->context : object({});
    const Value& saved_scope = get_or_null(fields(saved_context), "scope");
    const Value saved_inner = is_truthy(saved_scope) ? get_or(fields(saved_scope), "scope", object({})) : object({});
    const bool same_policy = json_equal(get_or_null(fields(saved_inner), "solvePolicy"), policy_value);
    const Value& repair_route = is_null(options.final_route) ? route_value : options.final_route;

    const Value geometry = to_value(scene.collision_scene.value());
    VariantInputs inputs;
    inputs.route = route_value;
    inputs.profile = items(profiles).at(0);
    inputs.geometry = geometry;
    inputs.envelopes = envelopes;
    inputs.scope = scope_value;
    inputs.checks = checks;
    inputs.walk_offs = walk_offs;
    inputs.reference = reference;
    inputs.owners = array(owners);
    inputs.objective = objective;
    inputs.settled = program.settled_through.value_or(0);
    inputs.segment_solids = segment_solids(scene, program, fields(inputs.profile), through,
                                           hooks.reachable_faces);
    inputs.check = hooks.check_generation;
    // Conflict-driven: obstacles join the generator only once a solve hits them.
    const Value saved_generation =
        same_policy && program.repair_state ? program.repair_state->constraint_generation : kNull;
    ConstraintVariants variants(std::move(inputs), Obstacles{}, saved_generation);
    if (hooks.observe_variants) hooks.observe_variants(variants);
    mark("eligibilityAndVariantConstruction");

    RepairOptions repair;
    repair.seconds = options.seconds;
    repair.candidate_seconds = options.candidate_seconds;
    repair.retries = 0;
    repair.improve = true;
    repair.rank_equal_cost = policy.rank_equal_cost;
    repair.optimize_goal = true;
    repair.stop_on_feasible = policy.stop_on_feasible;
    repair.oracle_rejection = policy.oracle_rejection;
    repair.climb_families = options.climb_families;
    repair.geometry = geometry;
    repair.solid_blocks = array(owners);
    repair.resume_state = program.repair_state;
    repair.repair_scope = object({{"solveIdentity", text(identity)},
                                  {"scope", scope_value},
                                  {"solvePolicy", policy_value},
                                  {"assemblyVersion", integer_value(14)}});
    repair.validation_scope = scope;
    repair.numerical = hooks.numerical;
    repair.confirm = hooks.confirm;
    repair.on_progress = hooks.on_progress;
    repair.candidate_filter = [&](const Plan& plan_in, const Candidate& candidate, const VerticalCheck& full_vertical) {
        const auto [p, c, v] = validation_prefix(plan_in, candidate, full_vertical, through);
        // Anchor search always validates a partial corridor: its frames see only their own goal.
        FilterVerdict verdict = hooks.candidate(p, c, v, scope);
        if (verdict.accepted && !is_null(options.required_landing) &&
            !landing_satisfied(scene, as_text(options.required_landing), full_vertical)) {
            verdict.accepted = false;
            verdict.reason = Nullable<std::string>{"spatial_goal_not_satisfied"};
        }
        return verdict;
    };
    // Finalization re-solves a relaxed witness's own branch route with IPOPT.
    ConstraintVariants* initial_variants = is_null(options.final_route) ? &variants : nullptr;
    SolveResult result =
        solve_contact_branches(repair_route, profiles, array(checks), hooks.solve, repair, initial_variants);
    if (hooks.observe_repair)
        hooks.observe_repair(repair_route, initial_variants != nullptr, policy,
                             result.best.value ? to_value(*result.best.value) : kNull);
    mark("physicalSearchAndValidation");
    const Value generation_value = variants.state();
    const Object& generation = fields(generation_value);
    const std::vector<RouteAttempt> no_attempts;
    hooks.record_counts(numerical_counts(result.attempts ? *result.attempts : no_attempts));
    for (const auto& [key, seconds] : fields(at(generation, "timings"))) put(timings, key, seconds);
    result.timings = object(std::move(timings));
    const bool has_best = result.best.value.has_value();
    const bool complete = scope.purpose == "complete";
    if (has_best && complete) hooks.accepted();
    result.work = hooks.work_summary();
    NodeFeasibility feasibility = outcome(result, identity, policy);
    result.solve_scope = scope;
    result.solve_identity = identity;
    result.solve_policy = policy;
    result.objective_mode = "configured";
    result.node_feasibility = std::move(feasibility);
    result.full_scene_validated = has_best && complete;
    result.reachability = object({{"excludedSolids", at(generation, "exclusions")},
                                  {"interactionGroups", integer_value(static_cast<std::int64_t>(
                                                            items(at(generation, "items")).size()))}});
    if (has_best) result.best.value->validation_scope = scope;
    return result;
}

}  // namespace pkc
