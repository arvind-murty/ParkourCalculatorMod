// Solve policies, node identity, meaningful choices, solve outcomes and when a solve is due.
#include "pkc/search/feasibility.hpp"

#include <algorithm>
#include <set>

#include "pkc/canonical.hpp"
#include "pkc/search/repair.hpp"
#include "../schema.hpp"
#include "result_records.hpp"
#include "../value_ops.hpp"

namespace pkc {

std::string node_identity(const Program& program, const std::optional<DecisionPolicy>& context) {
    // Repair cursors, warm yaws, observations and mutable queue state do not identify a physical node.
    Program physical = program;
    physical.repair_state.reset();
    return digest(object({{"version", integer_value(1)},
                          {"program", text(program_search_key(physical))},
                          {"context", decision_policy_key(context)}}));
}

bool meaningful_choice(const MovementChoice& choice) {
    const Profile& p = choice.profile;
    if (std::find(p.jump.begin(), p.jump.end(), true) != p.jump.end() || !p.case_events.empty()) return true;
    return std::any_of(p.contact_events.begin(), p.contact_events.end(),
                       [&](const ContactEvent& e) { return e.axis != "Y" || !p.grounded.at(e.offset); });
}

SolvePolicy policy_spec(const Value& value, bool first_witness) {
    Object defaults{{"version", integer_value(1)}, {"purpose", text(first_witness ? "anchor" : "terminal")},
                    {"stopOnFeasible", boolean(first_witness)}, {"rankEqualCost", boolean(!first_witness)},
                    {"oracleRejection", boolean(false)}, {"numerical", text("ipopt")}};
    if (!is_null(value)) {
        for (const auto& [key, unused] : fields(value))
            if (!get(defaults, key)) fail("Unknown solve policy field");
        for (const auto& [key, field] : fields(value)) put(defaults, key, field);
    }
    auto one_of = [&](const char* key, std::initializer_list<const char*> names) {
        return std::any_of(names.begin(), names.end(), [&](const char* n) { return json_equal(at(defaults, key), text(n)); });
    };
    if (!json_equal(at(defaults, "version"), integer_value(1)) || !one_of("purpose", {"node", "anchor", "terminal"}) ||
        !one_of("numerical", {"ipopt", "relaxed", "relaxed_pipeline", "full_strength"}))
        fail("Unsupported solve policy");
    for (const char* key : {"stopOnFeasible", "rankEqualCost", "oracleRejection"})
        if (!std::holds_alternative<bool>(at(defaults, key).data)) fail("Solve policy flags must be boolean");
    if (json_equal(at(defaults, "purpose"), text("terminal")) && std::get<bool>(at(defaults, "stopOnFeasible").data))
        fail("Terminal optimization cannot stop at the first feasible seed");
    return codec::from_value<SolvePolicy>(object(std::move(defaults)), "solve policy");
}

bool solve_due(const SearchNotes& notes, std::int64_t interval) {
    return notes.decision_depth.value_or(0) - notes.last_solved_depth.value_or(0) >= interval;
}

NodeFeasibility outcome(const SolveResult& result, const std::string& model, const SolvePolicy& policy) {
    const RepairState empty;
    const RepairState& repair = result.repair_state ? *result.repair_state : empty;
    const std::vector<CompletedBranch>& complete = repair.completed;
    const std::shared_ptr<const ConstraintVariants::State>& generation = repair.constraint_generation;
    // An unresolved branch is infeasible: logged in repairState, never retried (user, 2026-11-23).
    std::set<std::string> unresolved;
    for (const RepairBranch& branch : repair.unresolved)
        unresolved.insert(branch_key(branch.rows, branch.passages, branch.hits));
    const bool settled = repair.pending.empty() && repair.repair_sources.empty() && !repair.in_flight.value;
    const bool generated = !generation || generation->exhausted;
    auto rejected = [](const CompletedBranch& c) {
        return c.oracle_rejected.value_or(false) || c.proven.value_or(false);
    };
    std::string status;
    if (result.best.value) {
        status = "feasible";
    } else if (result.status == "error") {
        status = "error";
    } else if (policy.oracle_rejection && (!complete.empty() || !unresolved.empty()) && settled &&
               generated && std::all_of(complete.begin(), complete.end(), [&](const CompletedBranch& c) {
                   return rejected(c) || unresolved.count(c.branch);
               })) {
        status = "oracle_rejected";
    } else if ((!complete.empty() || !unresolved.empty() ||
                (generation && generation->exhausted)) &&
               settled && generated) {
        // Exhausting repair/physical alternatives is a backtrack, not a numerical infeasibility label for this node or
        // its ancestors. A fully screened-out generator can exhaust before emitting any solve.
        status = "exhausted";
    } else {
        status = "suspended";
    }
    std::vector<std::string> alternatives;
    for (const CompletedBranch& c : complete)
        if (rejected(c)) alternatives.push_back(c.branch);
    return {1, status, model, policy, result.termination, std::move(alternatives)};
}

}  // namespace pkc
