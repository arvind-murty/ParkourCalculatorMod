// The decision check, arrival commits and prefix retention.
#include "pkc/search/dfs.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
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

// The program's prefix retained up to a best candidate with these plan walls and facings, each wall kept once, as a
// repair row (a wall already in the program keeps its own part). Every other wall is compiled again from the program.
Program retain_prefix(const Program& program, const std::vector<ConstraintRow>& walls, const std::vector<double>& yaw) {
    Program result = program;
    result.repair_state.reset();
    // The copy gains rows at its own ticks, so its children cannot resume the source's chains.
    result.children_chain.reset();
    std::vector<ConstraintRow>& retained = result.profile.position_constraints;
    // It only adds rows and keeps the existing rows' owners, so its own resume point still holds when every added row
    // ends after it (a row hashes at its last tick, as the chain slots it); a row before it needs the chains from 0.
    bool after_resume = true;
    for (const ConstraintRow& row : walls) {
        if (row.mode == ConstraintMode::facing) fail("Checkpoint retention must not fix a facing");
        if (row.name.value_or("").rfind("checkpoint_probe:", 0) == 0) continue;
        ConstraintRow chosen{row.cmp, row.mode, row.name, row.rhs, row.t1, row.t2, row.op};
        chosen.part = RowPart::repair;
        if (std::find(retained.begin(), retained.end(), chosen) != retained.end()) continue;
        retained.push_back(chosen);
        const std::int64_t last = !chosen.t2 || *chosen.t2 < *chosen.t1 ? *chosen.t1 : *chosen.t2;
        if (result.prefix_chain && std::min(last, program.profile.duration) <= result.prefix_chain->tick)
            after_resume = false;
    }
    if (!after_resume) result.prefix_chain.reset();
    result.guide_seed_yaw = yaw;
    return result;
}

}  // namespace

Program commit_arrival(const Program& program, const RouteBest& best, const Program* source_program) {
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
    if (best.turned) {  // the faces the kept corners turn onto, for every later repair
        std::vector<TurnedSide> turned = result.turned.value_or(std::vector<TurnedSide>{});
        for (const TurnedSide& side : *best.turned)
            if (std::find(turned.begin(), turned.end(), side) == turned.end()) turned.push_back(side);
        result.turned = std::move(turned);
    }
    // A side-face clip the witness's scene check deferred (only side clips defer): the replay stopped there and the
    // next movement re-solves it, so its stepping sides read the hit, not the unclipped end state.
    const std::optional<SceneCheck>& check = best.geometry_check;
    result.notes.deferred_side.reset();
    if (check && check->feasible && check->deferred) result.notes.deferred_side = check->face;
    std::vector<double>& yaw = *result.guide_seed_yaw;
    yaw.resize(std::min<std::size_t>(n, yaw.size()));
    return result;
}

std::optional<double> last_move(const Program& program, const Candidate& solved) {
    if (!program.notes.decision_point_tick) return std::nullopt;
    const std::array<double, 2>& from = solved.positions.at(static_cast<std::size_t>(*program.notes.decision_point_tick));
    const std::array<double, 2>& to = solved.positions.at(static_cast<std::size_t>(program.profile.duration));
    return std::hypot(to[0] - from[0], to[1] - from[1]);
}

NodeEvaluation evaluate_node(const Scene& scene, Program program, const NodeHooks& hooks, const NodeOptions& options) {
    const std::string identity = program.notes.decision_node.value().value();
    const std::int64_t depth = program.notes.decision_depth.value();
    // A forward side variant reports whether any of its crossings' keep-outside rows is tight (sideOutcome); an
    // unsolved one is.
    const std::optional<SideVariant> side_variant = program.notes.side_variant;  // a copy: `program` is edited below
    const bool forward = side_variant && side_variant->forward;
    auto unchanged = [&](NodeStatus status) {
        return NodeEvaluation{status, program, std::nullopt, true, std::nullopt};
    };
    if (!solve_due(program.notes, options.solve_interval)) {
        NodeEvaluation untested = unchanged(NodeStatus::untested);
        if (forward) untested.side_outcome = SideOutcome::tight;
        return untested;
    }
    if (const std::optional<NodeEntry>& saved = options.saved) {
        if (saved->status == NodeStatus::oracle_rejected) return unchanged(NodeStatus::oracle_rejected);
        if (saved->status == NodeStatus::feasible) {  // the saved program carries physical rows and a free-yaw seed
            NodeEvaluation out{NodeStatus::feasible, saved->program.value(), std::nullopt, false, std::nullopt,
                               saved->siblings.value_or(std::vector<Program>{})};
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
    std::optional<bool> aims_past_turn;
    // Every program prepares (its vertical schedule is its own trace, gate_prepare), so a missing one is a bug.
    if (!prepared) fail("A node solve needs its program's preparation");
    if (hooks.solve_override) {
        result = hooks.solve_override(program);
    } else {
        NodeSolve solve = hooks.begin_solve();
        Route route = prepared->route;
        if (solve.objective) {
            route.objective = {Axis::x, ObjectiveSense::maximize, std::nullopt};
            route.guide_objective = solve.objective;
        }
        solved_objective = route.guide_objective.value_or(route.objective);
        aims_past_turn = solve.aims_past_turn;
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
        result = evaluate_prepared(scene, program, route, prepared->vertical, evaluate, eo);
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
    std::vector<Program> siblings;
    bool input_program = true;
    NodeHooks::Repair record_repair;
    std::optional<SideOutcome> side_outcome;
    if (status == NodeStatus::feasible) {
        if (forward) {  // the side outcome: any crossing's row within kSideSlack of binding is tight
            const std::vector<SideCrossing>& crossings = side_variant->crossings;
            side_outcome = std::any_of(crossings.begin(), crossings.end(),
                                       [&](const SideCrossing& c) {
                                           return row_slack(c.row, best->candidate.positions) <= kSideSlack;
                                       })
                               ? SideOutcome::tight
                               : SideOutcome::slack;
        }
        const Program source = program;
        auto branch_program = [&](const RouteBest& chosen) {
            // Retain selected physical walls; never endpoint/velocity/yaw equalities. The node keeps every row its
            // repair chose, as an arrival does; a deferred clip has none.
            Program kept = commit_arrival(source, chosen, nullptr);
            kept.notes.decision_node = program.notes.decision_node;
            kept.notes.decision_parent = program.notes.decision_parent;
            kept.notes.decision_depth = program.notes.decision_depth;
            kept.notes.priority_turnaround = program.notes.priority_turnaround;
            kept.notes.restored_run = program.notes.restored_run;
            kept.notes.held_hops = program.notes.held_hops;
            kept.notes.last_solved_depth = depth;
            const std::array<double, 2>& point = chosen.candidate.positions.back();
            const std::array<double, 2>& velocity = chosen.candidate.velocity.back();
            // Contract: docs/design/ANCHOR_POLICY_DECISIONS.md#decision-point-and-velocity
            kept.notes.decision_point = std::vector<double>{point[0], point[1]};
            kept.notes.decision_velocity = std::vector<double>{velocity[0], velocity[1]};
            kept.notes.aims_past_turn = aims_past_turn;
            kept.notes.last_move = last_move(source, chosen.candidate);
            kept.notes.decision_point_tick = source.profile.duration;
            kept.notes.decision_point_source = "validated_node";
            kept.notes.decision_turnaround =
                classify(options.guide_plan, options.span, point[0], point[1]).is_turnaround;
            return kept;
        };
        const Program updated = branch_program(*best);
        // The repair's other top points are queued beside this branch (user, 2026-12-07).
        record_repair = result.repair_state;
        std::vector<std::string> known{program_key(updated)};
        const Route& solved = best->route.value();
        const ObjectiveSense sense = solved.guide_objective.value_or(solved.objective).sense;
        for (const AcceptedVariant& variant : node_alternatives(repair, sense)) {
            Program other = branch_program(variant.best);
            std::string key = program_key(other);
            if (std::find(known.begin(), known.end(), key) != known.end()) continue;
            known.push_back(std::move(key));
            const auto index = static_cast<std::int64_t>(siblings.size());
            other.notes.decision_node = std::optional<std::string>{
                digest(array({text(identity), text("alternative"), integer_value(index)}))};
            other.notes.alternative_of = identity;
            siblings.push_back(std::move(other));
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
                     side_outcome};
    if (!siblings.empty()) record.siblings = siblings;
    // The committed program drops its repair; the solve report reads the node's siblings from it.
    if (status == NodeStatus::feasible && record_repair)
        record.repair_state = record_repair;
    hooks.store(identity, record, NodeResult{parent, depth, std::nullopt, query}, recovery);
    std::optional<NodeSolveObjective> solved;
    if (solved_objective)
        solved = NodeSolveObjective{*solved_objective, status == NodeStatus::feasible
                                                           ? std::optional<double>{best->candidate.objective}
                                                           : std::nullopt};
    return NodeEvaluation{status, std::move(program), side_outcome, input_program, solved, std::move(siblings)};
}

}  // namespace pkc
