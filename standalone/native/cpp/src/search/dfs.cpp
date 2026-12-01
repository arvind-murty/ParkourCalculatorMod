// The decision check, arrival commits, candidate keys and prefix retention.
#include "pkc/search/dfs.hpp"

#include <algorithm>
#include <chrono>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

#include "../schema.hpp"
#include "../value_ops.hpp"
#include "pkc/canonical.hpp"
#include "pkc/constraints/variants.hpp"
#include "pkc/program.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/feasibility.hpp"
#include "pkc/search/repair.hpp"

namespace pkc {
namespace {

double monotonic() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

const Value& get_or(const Object& object, const char* key, const Value& fallback) {
    const Value* found = get(object, key);
    return found ? *found : fallback;
}

// The (mode, t1, t2, op, cmp, rhs) commit_arrival compares rows by; numbers by value.
using RowKey = std::tuple<std::string, std::optional<std::int64_t>, std::optional<std::int64_t>,
                          std::optional<std::string>, std::string, double>;
RowKey row_key(const ConstraintRow& row) { return {row.mode, row.t1, row.t2, row.op, row.cmp, row.rhs.value}; }

Value nullable_value(const std::optional<Nullable<std::string>>& node) {
    return node && node->value ? text(*node->value) : Value{nullptr};
}

// The program's prefix retained up to a best candidate with these plan walls and facings. Rows are identified by their
// canonical JSON, which tells integers from reals and keeps -0.0.
Program retain_prefix(const Program& program, const std::vector<ConstraintRow>& walls, const Value& yaw) {
    Program result = program;
    result.repair_state.reset();
    result.prefix_chain.reset();
    std::vector<ConstraintRow>& retained = result.profile.position_constraints;
    std::vector<std::string> identities;
    for (const auto& r : retained) identities.push_back(canonical_json(to_value(r)));
    for (const ConstraintRow& row : walls) {
        if (row.mode == "F") fail("Checkpoint retention must not fix a facing");
        if (row.name.value_or("").rfind("checkpoint_probe:", 0) == 0) continue;
        const ConstraintRow chosen{row.cmp, row.mode, row.name, row.rhs, row.t1, row.t2, row.op};
        std::string identity = canonical_json(to_value(chosen));
        if (std::find(identities.begin(), identities.end(), identity) == identities.end()) {
            retained.push_back(chosen);
            identities.push_back(std::move(identity));
        }
    }
    result.guide_seed_yaw = nums(yaw);
    return result;
}

// The tick a row of `event` applies at.
Num row_tick(const PlanEvent& event, const ConstraintRow& row) {
    const bool run = row.phase.value_or("departure") == "run";
    return add(whole(run ? event.landed : event.jump), whole(row.offset.value()));
}

}  // namespace

std::string candidate_key(const Program& program) {
    Program physical = program;
    physical.repair_state.reset();
    return digest(text(program_search_key(physical)));
}

Program commit_arrival(const Program& program, const RouteBest& best, const Program* source_program,
                       bool keep_region_choices) {
    const Program& source = source_program ? *source_program : program;
    const std::int64_t n = program.profile.duration;
    const std::vector<ConstraintRow>& source_rows = source.profile.position_constraints;
    const std::vector<std::int64_t> source_owners =
        source.profile.constraint_owners.value_or(std::vector<std::int64_t>(source_rows.size(), 0));
    const std::int64_t committed = source.committed_through.value_or(0);
    std::vector<RowKey> dropped;
    for (std::size_t i = 0; i < source_rows.size() && i < source_owners.size(); ++i)
        if (source_owners[i] > n && committed < source_owners[i]) dropped.push_back(row_key(source_rows[i]));
    std::vector<ConstraintRow> walls;
    for (const ConstraintRow& row : best.plan.walls)
        if (*row.t1 <= n && (!row.t2 || *row.t2 <= n) &&
            std::find(dropped.begin(), dropped.end(), row_key(row)) == dropped.end())
            walls.push_back(row);
    Program result = retain_prefix(program, walls, numbers(best.candidate.yaw));
    Profile& profile = result.profile;
    const std::size_t old_rows = program.profile.position_constraints.size();
    std::vector<std::int64_t> owners =
        program.profile.constraint_owners.value_or(std::vector<std::int64_t>(old_rows, 0));
    owners.insert(owners.end(), profile.position_constraints.size() - old_rows, 0);
    profile.constraint_owners = std::move(owners);
    std::vector<Num>& yaw = *result.guide_seed_yaw;
    yaw.resize(std::min<std::size_t>(n, yaw.size()));
    if (!keep_region_choices) {
        // The solved rectangle's rows are in the plan's walls, now retained position constraints.
        std::vector<RegionChoice> open;
        for (const RegionChoice& c : profile.region_choices.value_or(std::vector<RegionChoice>{}))
            if (c.offset > n) open.push_back(c);
        profile.region_choices.reset();
        if (!open.empty()) profile.region_choices = std::move(open);
    }
    return result;
}

NodeEvaluation evaluate_node(const Scene& scene, Program program, const NodeHooks& hooks, const NodeOptions& options) {
    const std::string identity = program.notes.decision_node.value().value.value();
    const std::int64_t depth = program.notes.decision_depth.value();
    // A forward side variant reports whether its keep-outside row is tight (sideOutcome); an unsolved one is.
    const std::optional<Value> side_variant = program.notes.side_variant;  // a copy: `program` is edited below
    const bool forward =
        side_variant && is_truthy(*side_variant) && is_truthy(get_or_null(fields(*side_variant), "forward"));
    auto unchanged = [&](const char* status) { return NodeEvaluation{status, program, {}, std::nullopt, true}; };
    if (!solve_due(program.notes, options.solve_interval)) {
        NodeEvaluation untested = unchanged("untested");
        if (forward) untested.side_outcome = "tight";
        return untested;
    }
    if (is_truthy(options.saved)) {
        const Object& saved = fields(options.saved);
        const Value& status = get_or_null(saved, "status");
        if (json_equal(status, text("oracle_rejected"))) return unchanged("oracle_rejected");
        if (json_equal(status, text("feasible"))) {  // the saved program carries physical rows and a free-yaw seed
            NodeEvaluation out{"feasible", program_from_value(at(saved, "program")), {}, std::nullopt, false};
            if (const Value* alternatives = get(saved, "alternatives"))
                for (const Value& p : items(*alternatives)) out.alternatives.push_back(program_from_value(p));
            if (forward) out.side_outcome = as_text(at(saved, "sideOutcome"));
            return out;
        }
        const Value& repair = get_or_null(saved, "repairState");
        if (!is_null(repair)) {
            program.repair_state = repair;
            hooks.assign(repair);
        }
    }
    // Climb every side family and keep the best, as at a group end: families are compared here.
    const Value policy = policy_spec(object({{"purpose", text("node")}, {"stopOnFeasible", boolean(false)},
                                             {"rankEqualCost", boolean(true)}, {"oracleRejection", boolean(true)},
                                             {"numerical", text(options.numerical)}}),
                                     true);
    const double t = monotonic();
    const std::shared_ptr<const Preparation> prepared = hooks.prepare(program);
    const double prepared_at = monotonic();
    hooks.begin();
    std::function<void(const Value&)> on_progress;
    if (hooks.progress)
        on_progress = [&](const Value& repair) {
            program.repair_state = repair;
            hooks.progress(repair);
        };
    SolveResult result;
    if (hooks.solve_override && prepared) {
        result = hooks.solve_override(program);
    } else if (NodeSolve solve = hooks.begin_solve(); !prepared) {
        result.status = "unknown";
        result.termination = "vertical_schedule";
        result.attempts = Array{};
        result.contact_attempts = Array{};
        result.work = object({{"solverCalls", integer_value(0)}});
        result.full_scene_validated = false;
    } else {
        Route route = prepared->route;
        if (!is_null(solve.objective)) {
            route.objective = {"X", "MAX"};
            route.guide_objective = solve.objective;
        }
        EvaluateHooks evaluate = solve.hooks;
        evaluate.on_progress = on_progress;
        EvaluateOptions eo;
        eo.seconds = solve.seconds;
        eo.candidate_seconds = options.candidate_seconds;
        eo.policy = policy;
        eo.adapter_identity = solve.adapter_identity;
        eo.node_query = true;
        eo.climb_families = true;
        eo.timings = {{"programCompilation", real(prepared_at - t)}};
        result = evaluate_prepared(scene, to_value(program), route, array(prepared->profiles), prepared->vertical,
                                   evaluate, eo);
    }
    const Value result_repair = result.repair_state.value_or(Value{nullptr});
    if (!hooks.progress && !is_null(result_repair)) {
        // Nothing saves progress, so the repair published nothing: leave its final state where progress would.
        program.repair_state = result_repair;
        hooks.settle(result_repair);
    }
    const std::optional<RouteBest>& best = result.best.value;
    Object query = result.node_feasibility
                       ? fields(*result.node_feasibility)
                       : Object{{"status", text(best ? "feasible" : "suspended")}, {"model", text(identity)}};
    const Value repair_value = is_truthy(result_repair) ? result_repair : object({});
    const Object& repair = fields(repair_value);
    const Value& generation = get_or_null(repair, "constraintGeneration");
    const Value* exhausted = is_truthy(generation) ? get(fields(generation), "exhausted") : nullptr;
    if (json_equal(at(query, "status"), text("feasible")) &&
        (is_truthy(get_or_null(repair, "pending")) || is_truthy(get_or_null(repair, "inFlight")) ||
         is_truthy(get_or_null(repair, "repairSources")) ||
         (exhausted && std::holds_alternative<bool>(exhausted->data) && !std::get<bool>(exhausted->data))))
        // An interrupted climb has a best but has not decided the node: resume it exactly first.
        put(query, "status", text("suspended"));
    const std::string status = as_text(at(query, "status"));
    hooks.observe(get_or_null(query, "model"), status, monotonic() - t, result.work.value_or(Value{nullptr}));
    std::vector<Program> alternatives;
    bool input_program = true;
    Value record_repair;
    std::optional<std::string> side_outcome;
    if (status == "feasible") {
        if (forward) {  // the side outcome: within kSideSlack of binding is tight
            const Object& row = fields(at(fields(*side_variant), "row"));
            const auto& positions = best->candidate.positions;
            const double value = positions.at(as_int(at(row, "t1"))).at(as_text(at(row, "mode")) == "X" ? 0 : 1).value;
            const double rhs = num(at(row, "rhs")).value;
            const double slack = as_text(at(row, "cmp")) == "LE" ? rhs - value : value - rhs;
            side_outcome = slack <= kSideSlack ? "tight" : "slack";
        }
        const std::int64_t duration = program.profile.duration;
        const std::int64_t settled = std::max(settled_through(fields(to_value(program.profile)), duration),
                                              program.settled_through.value_or(0));
        const Program source = program;
        auto branch_program = [&](const RouteBest& chosen) {
            // Retain selected physical walls; never endpoint/velocity/yaw equalities. A decision check makes an
            // intermediate choice for this branch: the exact rows of every stretch settled (closed) at the node stay,
            // so later checks never re-decide them; the open stretch's rows go.
            RouteBest witness = chosen;
            const std::vector<PlanEvent>& events = witness.plan.events;
            std::vector<std::tuple<std::string, double, std::string, double>> unsettled;
            for (const ConstraintRow& row : witness.alternative_rows.value_or(std::vector<ConstraintRow>{})) {
                const std::int64_t leg = row.leg.value();
                if (leg >= static_cast<std::int64_t>(events.size())) continue;
                const Num tick = row_tick(events[leg], row);
                if (tick.value >= settled) unsettled.emplace_back(row.mode, tick.value, row.cmp, row.rhs.value);
            }
            std::vector<ConstraintRow> walls;
            for (const ConstraintRow& wall : witness.plan.walls) {
                const std::tuple<std::string, double, std::string, double> key{
                    wall.mode, static_cast<double>(wall.t1.value()), wall.cmp, wall.rhs.value};
                if (std::find(unsettled.begin(), unsettled.end(), key) == unsettled.end()) walls.push_back(wall);
            }
            witness.plan.walls = std::move(walls);
            Program kept = commit_arrival(source, witness, nullptr, true);
            if (kept.profile.region_choices) {
                std::vector<RegionChoice> regions;
                for (const RegionChoice& c : *kept.profile.region_choices)
                    if (c.offset >= settled) regions.push_back(c);
                kept.profile.region_choices.reset();
                if (!regions.empty()) kept.profile.region_choices = std::move(regions);
            }
            kept.settled_through = settled;
            kept.notes.decision_node = program.notes.decision_node;
            kept.notes.decision_parent = program.notes.decision_parent;
            kept.notes.decision_depth = program.notes.decision_depth;
            kept.notes.priority_turnaround = program.notes.priority_turnaround;
            kept.notes.restored_run = program.notes.restored_run;
            kept.notes.last_solved_depth = depth;
            const std::array<Num, 2>& point = chosen.candidate.positions.back();
            const std::array<Num, 2>& velocity = chosen.candidate.velocity.back();
            kept.notes.decision_point = std::vector<Num>{point[0], point[1]};
            kept.notes.decision_velocity = std::vector<Num>{velocity[0], velocity[1]};
            kept.notes.decision_point_tick = duration;
            kept.notes.decision_point_source = "validated_node";
            kept.notes.decision_turnaround = is_truthy(
                at(fields(classify(options.guide_plan, options.span, point[0].value, point[1].value)), "isTurnaround"));
            return kept;
        };
        const Program updated = branch_program(*best);
        // Other branch choices and close switch timings wait, best first, until this branch dies.
        record_repair = result.repair_state.value_or(object({}));
        const Object& held_repair = fields(record_repair);
        std::vector<std::string> known{candidate_key(updated)};
        const Value objective = at(fields(best->route.value()), "objective");
        std::vector<AcceptedVariant> accepted;
        if (const Value* listed = get(held_repair, "acceptedVariants"))
            for (const Value& v : items(*listed)) accepted.push_back(accepted_variant_from_value(v));
        const Value& incumbent_value = get_or_null(held_repair, "incumbent");
        const std::optional<RepairBranch> incumbent =
            is_truthy(incumbent_value) ? std::optional<RepairBranch>(repair_branch_from_value(incumbent_value))
                                       : std::nullopt;
        for (const AcceptedVariant& variant : node_alternatives(accepted, incumbent, objective)) {
            Program held = branch_program(variant.best);
            std::string key = candidate_key(held);
            if (std::find(known.begin(), known.end(), key) != known.end()) continue;
            known.push_back(std::move(key));
            held.notes.decision_node = Nullable<std::string>{digest(array(
                {text(identity), text("alternative"), integer_value(static_cast<std::int64_t>(alternatives.size()))}))};
            held.notes.alternative_of = identity;
            alternatives.push_back(std::move(held));
        }
        Array positions;
        for (const auto& p : best->candidate.positions) positions.push_back(array({value(p[0]), value(p[1])}));
        hooks.replay(array(std::move(positions)), get_or_null(query, "model"));
        program = updated;
        input_program = false;
    } else if (!is_null(result_repair)) {
        program.repair_state = result_repair;
        hooks.assign(result_repair);
    }
    Value recovery{nullptr};
    const std::optional<Value>& restored = program.notes.restored_run;
    if (restored && is_truthy(*restored) && json_equal(get_or_null(fields(*restored), "frame"), options.frame) &&
        (status == "oracle_rejected" || status == "exhausted"))
        recovery = object({{"reason", text("restored_internal_preparation_failed")}, {"candidate", text(identity)},
                           {"model", get_or_null(query, "model")}});
    const Value parent = nullable_value(program.notes.decision_parent);
    Object record{{"status", text(status)},
                  {"parent", parent},
                  {"query", object(query)},
                  {"depth", integer_value(depth)},
                  {"lastSolvedDepth", integer_value(program.notes.last_solved_depth.value_or(0))},
                  {"program", to_value(program)}};
    if (!alternatives.empty()) {
        Array listed;
        for (const Program& a : alternatives) listed.push_back(to_value(a));
        record.emplace_back("alternatives", array(std::move(listed)));
    }
    // The committed program drops its repair; the solve report reads the node's alternatives from it.
    if (status == "feasible") record.emplace_back("repairState", record_repair);
    if (side_outcome) record.emplace_back("sideOutcome", text(*side_outcome));
    hooks.store(identity, object(std::move(record)),
                object(with(with(query, "parent", parent), "depth", integer_value(depth))), recovery);
    return NodeEvaluation{status, std::move(program), std::move(alternatives), side_outcome, input_program};
}

}  // namespace pkc
