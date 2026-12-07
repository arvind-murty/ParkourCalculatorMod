// The decision check, arrival commits and prefix retention.
#include "pkc/search/dfs.hpp"

#include <algorithm>
#include <chrono>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

#include "../schema.hpp"
#include "result_records.hpp"
#include "../value_ops.hpp"
#include "pkc/canonical.hpp"
#include "pkc/constraints/variants.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/feasibility.hpp"
#include "pkc/search/repair.hpp"

namespace pkc {
namespace {

double monotonic() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// The (mode, t1, t2, op, cmp, rhs) commit_arrival compares rows by; numbers by value.
using RowKey = std::tuple<ConstraintMode, std::optional<std::int64_t>, std::optional<std::int64_t>,
                          std::optional<RowOperation>, Comparison, double>;
RowKey row_key(const ConstraintRow& row) { return {row.mode, row.t1, row.t2, row.op, row.cmp, row.rhs}; }

// The program's prefix retained up to a best candidate with these plan walls and facings, each wall kept once.
// Every other wall is compiled again from the program itself.
Program retain_prefix(const Program& program, const std::vector<ConstraintRow>& walls, const std::vector<double>& yaw) {
    Program result = program;
    result.repair_state.reset();
    result.prefix_chain.reset();
    std::vector<ConstraintRow>& retained = result.profile.position_constraints;
    for (const ConstraintRow& row : walls) {
        if (row.mode == ConstraintMode::facing) fail("Checkpoint retention must not fix a facing");
        if (row.name.value_or("").rfind("checkpoint_probe:", 0) == 0) continue;
        const ConstraintRow chosen{row.cmp, row.mode, row.name, row.rhs, row.t1, row.t2, row.op};
        if (std::find(retained.begin(), retained.end(), chosen) == retained.end()) retained.push_back(chosen);
    }
    result.guide_seed_yaw = yaw;
    return result;
}

}  // namespace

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
    // Only the walls the repair chose (its route's own constraints) are retained, matched with their names.
    const auto chosen = [](const ConstraintRow& r) {
        return ConstraintRow{r.cmp, r.mode, r.name, r.rhs, r.t1, r.t2, r.op};
    };
    std::vector<ConstraintRow> repaired;
    for (const ConstraintRow& row : route_constraint_walls(best.route.value())) repaired.push_back(chosen(row));
    std::vector<ConstraintRow> walls;
    for (const ConstraintRow& row : best.plan.walls)
        if (*row.t1 <= n && (!row.t2 || *row.t2 <= n) &&
            std::find(dropped.begin(), dropped.end(), row_key(row)) == dropped.end() &&
            std::find(repaired.begin(), repaired.end(), chosen(row)) != repaired.end())
            walls.push_back(row);
    Program result = retain_prefix(program, walls, best.candidate.yaw);
    Profile& profile = result.profile;
    const std::size_t old_rows = program.profile.position_constraints.size();
    std::vector<std::int64_t> owners =
        program.profile.constraint_owners.value_or(std::vector<std::int64_t>(old_rows, 0));
    owners.insert(owners.end(), profile.position_constraints.size() - old_rows, 0);
    profile.constraint_owners = std::move(owners);
    std::vector<double>& yaw = *result.guide_seed_yaw;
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

std::int64_t settled_after(const RouteBest& witness, std::int64_t settled) {
    if (witness.geometry_check && witness.geometry_check->deferred_from)
        return std::min(settled, *witness.geometry_check->deferred_from);
    return settled;
}

NodeEvaluation evaluate_node(const Scene& scene, Program program, const NodeHooks& hooks, const NodeOptions& options) {
    const std::string identity = program.notes.decision_node.value().value();
    const std::int64_t depth = program.notes.decision_depth.value();
    // A forward side variant reports whether its keep-outside row is tight (sideOutcome); an unsolved one is.
    const std::optional<SideVariant> side_variant = program.notes.side_variant;  // a copy: `program` is edited below
    const bool forward = side_variant && side_variant->forward;
    auto unchanged = [&](NodeStatus status) {
        return NodeEvaluation{status, program, {}, std::nullopt, true, std::nullopt};
    };
    if (!solve_due(program.notes, options.solve_interval)) {
        NodeEvaluation untested = unchanged(NodeStatus::untested);
        if (forward) untested.side_outcome = SideOutcome::tight;
        return untested;
    }
    if (const std::optional<NodeEntry>& saved = options.saved) {
        if (saved->status == NodeStatus::oracle_rejected) return unchanged(NodeStatus::oracle_rejected);
        if (saved->status == NodeStatus::feasible) {  // the saved program carries physical rows and a free-yaw seed
            NodeEvaluation out{NodeStatus::feasible, saved->program.value(),
                               saved->alternatives.value_or(std::vector<Program>{}), std::nullopt, false,
                               std::nullopt};
            if (forward) out.side_outcome = saved->side_outcome.value();
            return out;
        }
        if (saved->repair_state) {
            program.repair_state = saved->repair_state;
            hooks.assign(program.repair_state);
        }
    }
    // Climb every side family and keep the best, as at a group end: families are compared here.
    const SolvePolicy policy{1, PolicyPurpose::node, false, true, true, options.numerical};
    const double t = monotonic();
    const std::shared_ptr<const Preparation> prepared = hooks.prepare(program);
    const double prepared_at = monotonic();
    hooks.begin();
    std::function<void(const NodeHooks::Repair&)> on_progress;
    if (hooks.progress)
        on_progress = [&](const NodeHooks::Repair& repair) {
            program.repair_state = repair;
            hooks.progress(repair);
        };
    SolveResult result;
    std::optional<Objective> solved_objective;
    if (hooks.solve_override && prepared) {
        result = hooks.solve_override(program);
    } else if (NodeSolve solve = hooks.begin_solve(); !prepared) {
        result.status = NumericalStatus::unknown;
        result.termination = Termination::vertical_schedule;
        result.attempts.emplace();
        result.contact_attempts.emplace();
        result.work.emplace().counts["solverCalls"] = 0;
    } else {
        Route route = prepared->route;
        if (solve.objective) {
            route.objective = {Axis::x, ObjectiveSense::maximize, std::nullopt};
            route.guide_objective = solve.objective;
        }
        if (solve.guide_point) route.guide_point = solve.guide_point;
        if (solve.next_anchors) route.next_anchors = solve.next_anchors;
        solved_objective = route.guide_objective.value_or(route.objective);
        EvaluateHooks evaluate = solve.hooks;
        evaluate.on_progress = on_progress;
        EvaluateOptions eo;
        eo.seconds = solve.seconds;
        eo.candidate_seconds = options.candidate_seconds;
        eo.policy = policy;
        eo.adapter_identity = solve.adapter_identity;
        eo.node_query = true;
        eo.climb_families = true;
        eo.timings["programCompilation"] = prepared_at - t;
        result = evaluate_prepared(scene, program, route, prepared->profile, prepared->vertical, evaluate, eo);
    }
    const NodeHooks::Repair result_repair = result.repair_state;
    if (!hooks.progress && result_repair) {
        // Nothing saves progress, so the repair published nothing: leave its final state where progress would.
        program.repair_state = result_repair;
        hooks.settle(result_repair);
    }
    const std::optional<RouteBest>& best = result.best;
    NodeFeasibility query =
        result.node_feasibility
            ? *result.node_feasibility
            : NodeFeasibility{{}, best ? NodeStatus::feasible : NodeStatus::suspended, identity, {}, {}, {}};
    const RepairState no_repair;
    const RepairState& repair = result_repair ? *result_repair : no_repair;
    const std::shared_ptr<const ConstraintVariants::State>& generation = repair.constraint_generation;
    if (query.status == NodeStatus::feasible &&
        (!repair.pending.empty() || repair.in_flight || repair.node || repair.expansion_due ||
         (generation && !generation->exhausted)))
        // An interrupted climb has a best but has not decided the node: resume it exactly first.
        query.status = NodeStatus::suspended;
    const NodeStatus status = query.status;
    hooks.observe(query.model, status, monotonic() - t, result.work);
    std::vector<Program> alternatives;
    bool input_program = true;
    NodeHooks::Repair record_repair;
    std::optional<SideOutcome> side_outcome;
    if (status == NodeStatus::feasible) {
        if (forward) {  // the side outcome: within kSideSlack of binding is tight
            const ConstraintRow& row = side_variant->row;
            const auto& positions = best->candidate.positions;
            const double value =
                positions.at(static_cast<std::size_t>(*row.t1)).at(row.mode == ConstraintMode::x ? 0 : 1);
            const double rhs = row.rhs;
            const double slack = row.cmp == Comparison::less_equal ? rhs - value : value - rhs;
            side_outcome = slack <= kSideSlack ? SideOutcome::tight : SideOutcome::slack;
        }
        const std::int64_t duration = program.profile.duration;
        const std::int64_t settled = std::max(settled_through(variant_profile(program.profile), duration),
                                              program.settled_through.value_or(0));
        const Program source = program;
        auto branch_program = [&](const RouteBest& chosen) {
            // Retain selected physical walls; never endpoint/velocity/yaw equalities. A decision check makes an
            // intermediate choice for this branch: the exact rows of every stretch settled (closed) at the node stay,
            // so later checks never re-decide them; the open stretch's rows go.
            RouteBest witness = chosen;
            const std::int64_t open = settled_after(chosen, settled);
            std::vector<std::tuple<ConstraintMode, std::int64_t, Comparison, double>> unsettled;
            for (const ConstraintRow& row : witness.alternative_rows.value_or(std::vector<ConstraintRow>{}))
                if (row.t1.value() >= open) unsettled.emplace_back(row.mode, *row.t1, row.cmp, row.rhs);
            std::vector<ConstraintRow> walls;
            for (const ConstraintRow& wall : witness.plan.walls) {
                const std::tuple<ConstraintMode, std::int64_t, Comparison, double> key{wall.mode, wall.t1.value(),
                                                                                      wall.cmp, wall.rhs};
                if (std::find(unsettled.begin(), unsettled.end(), key) == unsettled.end()) walls.push_back(wall);
            }
            witness.plan.walls = std::move(walls);
            Program kept = commit_arrival(source, witness, nullptr, true);
            if (kept.profile.region_choices) {
                std::vector<RegionChoice> regions;
                for (const RegionChoice& c : *kept.profile.region_choices)
                    if (c.offset >= open) regions.push_back(c);
                kept.profile.region_choices.reset();
                if (!regions.empty()) kept.profile.region_choices = std::move(regions);
            }
            kept.settled_through = open;
            kept.notes.decision_node = program.notes.decision_node;
            kept.notes.decision_parent = program.notes.decision_parent;
            kept.notes.decision_depth = program.notes.decision_depth;
            kept.notes.priority_turnaround = program.notes.priority_turnaround;
            kept.notes.restored_run = program.notes.restored_run;
            kept.notes.last_solved_depth = depth;
            const std::array<double, 2>& point = chosen.candidate.positions.back();
            const std::array<double, 2>& velocity = chosen.candidate.velocity.back();
            // Contract: docs/design/ANCHOR_POLICY_DECISIONS.md#decision-point-and-velocity
            kept.notes.decision_point = std::vector<double>{point[0], point[1]};
            kept.notes.decision_velocity = std::vector<double>{velocity[0], velocity[1]};
            kept.notes.decision_point_tick = duration;
            kept.notes.decision_point_source = "validated_node";
            kept.notes.decision_turnaround =
                classify(options.guide_plan, options.span, point[0], point[1]).is_turnaround;
            return kept;
        };
        const Program updated = branch_program(*best);
        // Other branch choices and close switch timings wait, best first, until this branch dies.
        record_repair = result.repair_state;
        std::vector<std::string> known{candidate_key(updated)};
        const Route& solved = best->route.value();
        const ObjectiveSense sense = solved.guide_objective.value_or(solved.objective).sense;
        for (const AcceptedVariant& variant :
             node_alternatives(repair.accepted_variants, repair.incumbent, sense)) {
            Program held = branch_program(variant.best);
            std::string key = candidate_key(held);
            if (std::find(known.begin(), known.end(), key) != known.end()) continue;
            known.push_back(std::move(key));
            held.notes.decision_node = std::optional<std::string>{digest(array(
                {text(identity), text("alternative"), integer_value(static_cast<std::int64_t>(alternatives.size()))}))};
            held.notes.alternative_of = identity;
            alternatives.push_back(std::move(held));
        }
        // The repair's reserved hit points wait last, until this branch and every alternative died: this node's
        // solve resumes with the clean points cleared and expands them.
        if (record_repair && holds_reserves(*record_repair)) {
            Program reserve = source;
            reserve.repair_state = std::make_shared<const RepairState>(released_reserves(*record_repair));
            reserve.notes.decision_node =
                std::optional<std::string>{digest(array({text(identity), text("repairReserve")}))};
            reserve.notes.alternative_of = identity;
            alternatives.push_back(std::move(reserve));
        }
        hooks.replay(best->candidate.positions, query.model);
        program = updated;
        input_program = false;
    } else if (result_repair) {
        program.repair_state = result_repair;
        hooks.assign(result_repair);
    }
    std::optional<Recovery> recovery;
    if (program.notes.restored_run && program.notes.restored_run->frame == options.frame &&
        (status == NodeStatus::oracle_rejected || status == NodeStatus::exhausted))
        recovery = Recovery{RecoveryReason::restored_internal_preparation_failed, identity, query.model, {}, {}};
    const std::optional<std::string> parent = program.notes.decision_parent.value_or(std::optional<std::string>{});
    NodeEntry record{status, parent, nullptr, query, depth, program.notes.last_solved_depth.value_or(0), program,
                     std::nullopt, side_outcome};
    if (!alternatives.empty()) record.alternatives = alternatives;
    // The committed program drops its repair; the solve report reads the node's alternatives from it.
    if (status == NodeStatus::feasible && record_repair)
        record.repair_state = record_repair;
    hooks.store(identity, record, NodeResult{parent, depth, std::nullopt, query}, recovery);
    std::optional<NodeSolveObjective> solved;
    if (solved_objective)
        solved = NodeSolveObjective{*solved_objective, status == NodeStatus::feasible
                                                           ? std::optional<double>{best->candidate.objective}
                                                           : std::nullopt};
    return NodeEvaluation{status, std::move(program), std::move(alternatives), side_outcome, input_program, solved};
}

}  // namespace pkc
