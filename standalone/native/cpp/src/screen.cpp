// The gate's model analysis and the interaction queries on its envelopes.
#include "pkc/screen.hpp"

#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "pkc/canonical.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/numerics/builders.hpp"
#include "pkc/scene/geometry.hpp"
#include "envelope_records.hpp"
#include "numerics/records.hpp"
#include "screen_records.hpp"
#include "value_ops.hpp"

namespace pkc {

Model analysis_model(const Preparation& prepared, const Coefficients& coefficients) {
    const Plan& plan = prepared.plan;
    Model model = plan_model(plan, coefficients, prepared.route.initial);
    model.vertical = prepared.vertical.vertical;
    model.ladder_ticks = plan.ladder_ticks.value_or(std::vector<bool>(plan.ticks + 1, false));
    return model;
}

GateAnalysis analyze_prepared(const Preparation& prepared, const Coefficients& coefficients,
                              std::optional<std::int64_t> parent_ticks, std::string key) {
    GateAnalysis analysis{std::move(key), {}, coefficients, prepared.vertical.y};
    Model model = analysis_model(prepared, coefficients);
    analysis.envelopes = reachable_envelopes(model, analysis.y, parent_ticks);
    analysis.envelopes.model = std::move(model);
    return analysis;
}

std::string interaction_proof_id(const InteractionQuery& query, const std::string& context) {
    return digest(object({{"policy", integer_value(kProofPolicy)},
                          {"context", text(context)},
                          {"request", codec::encode(query)}}));
}

InteractionProof query_interaction(const InteractionQuery& query, const Envelopes& envelopes,
                                   const std::string& context) {
    for (const InteractionWindow& w : query.windows)
        if (w.tick < 0 || w.phase == MovementPhase::state)
            throw std::invalid_argument("Interaction windows require nonnegative ticks and Y/X/Z phases");
    InteractionProof proof;
    proof.policy = kProofPolicy;
    proof.context = context;
    proof.role = query.role;
    proof.interior = query.interior.value_or(query.role == InteractionRole::unwanted_contact);
    proof.owner = {query.owner};
    InteractionStatus status = InteractionStatus::unknown;
    InteractionReason reason = InteractionReason::unknown_motion_family;
    if (!query.windows.empty()) {
        const Box expanded = query.region ? *query.region : expanded_box(query.box.value());
        bool all = true;
        for (const InteractionWindow& w : query.windows) {
            ReachVerdict checked;
            checked.reason = ProofReason::window_outside_context;
            if (w.tick < static_cast<std::int64_t>(envelopes.phases.size()))
                checked = interaction_reachability(envelopes,
                                                   phase_alternatives(w.tick, expanded, {w.phase}, proof.interior));
            checked.tick = w.tick;
            checked.phase = w.phase;
            all = all && checked.ruled_out;
            proof.phases.push_back(std::move(checked));
        }
        status = all ? InteractionStatus::absent : InteractionStatus::not_ruled_out;
        reason = all ? InteractionReason::all_scoped_phases_excluded : InteractionReason::interaction_retained;
    }
    proof.ruled_out = status == InteractionStatus::absent;
    proof.status = status;
    proof.reason = reason;
    return proof;
}

}  // namespace pkc
