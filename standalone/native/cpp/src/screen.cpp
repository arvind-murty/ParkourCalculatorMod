// The gate's model analysis and required-contact proof, with the interaction queries for the single-region
// alternatives it asks. Proofs keep integer and real kinds (canonical digests tell 1 from 1.0), which reach their digests.
#include "pkc/screen.hpp"

#include <algorithm>
#include <array>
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
namespace {

Value box_value(const Box& box) {
    Array out;
    for (const Num& n : box) out.push_back(value(n));
    return array(std::move(out));
}

}  // namespace

Model analysis_model(const Preparation& prepared, const Coefficients& coefficients, bool open_terminal) {
    const Plan& plan = prepared.plan;
    Model model = plan_model(prepared.route, plan, coefficients, prepared.route.initial);
    if (open_terminal)
        model.walls.erase(std::remove_if(model.walls.begin(), model.walls.end(),
                                         [](const ConstraintRow& row) {
                                             return row.name && row.name->rfind("landing:1:", 0) == 0;
                                         }),
                          model.walls.end());
    model.vertical = prepared.vertical.vertical;
    model.ladder_ticks = plan.ladder_ticks.value_or(std::vector<bool>(plan.ticks + 1, false));
    return model;
}

GateAnalysis analyze_prepared(const Preparation& prepared, const Coefficients& coefficients, bool open_terminal,
                              std::optional<std::int64_t> parent_ticks, std::string key) {
    GateAnalysis analysis{std::move(key), analysis_model(prepared, coefficients, open_terminal), {}, coefficients,
                          prepared.vertical.y};
    analysis.envelopes = reachable_envelopes(analysis.model, analysis.y, parent_ticks);
    analysis.envelopes.model_key = digest(codec::encode(coefficients));
    return analysis;
}

InteractionProof query_interaction(const InteractionQuery& query, const Envelopes& envelopes,
                                   const std::string& context) {
    if (query.role != "required_contact" && query.role != "unwanted_contact" && query.role != "approach_prerequisite")
        throw std::invalid_argument("Unknown interaction role");
    for (const InteractionWindow& w : query.windows)
        if (w.tick < 0 || (w.phase != "Y" && w.phase != "X" && w.phase != "Z"))
            throw std::invalid_argument("Interaction windows require nonnegative ticks and Y/X/Z phases");
    InteractionProof proof;
    proof.policy = kProofPolicy;
    proof.context = context;
    proof.id = digest(object({{"policy", integer_value(kProofPolicy)},
                              {"context", text(proof.context)},
                              {"request", codec::encode(query)}}));
    proof.role = query.role;
    proof.interior = query.interior.value_or(query.role == "unwanted_contact");
    proof.owner = {query.owner};
    std::string status = "unknown", reason = "unknown_motion_family";
    if (!query.windows.empty()) {
        const Box expanded = expanded_box(query.box);
        bool all = true;
        for (const InteractionWindow& w : query.windows) {
            ReachVerdict checked{false, "window_outside_context"};
            if (w.tick < static_cast<std::int64_t>(envelopes.phases.size()))
                checked = interaction_reachability(envelopes,
                                                   phase_alternatives(w.tick, expanded, {w.phase}, proof.interior));
            checked.tick = w.tick;
            checked.phase = w.phase;
            all = all && checked.ruled_out;
            proof.phases.push_back(std::move(checked));
        }
        status = all ? "absent" : "not_ruled_out";
        reason = all ? "all_scoped_phases_excluded" : "interaction_retained";
    }
    proof.ruled_out = status == "absent";
    proof.status = status;
    proof.reason = reason;
    return proof;
}

Value required_proof(const GateAnalysis& analysis, const Program& program) {
    if (const std::optional<ReachContradiction>& contradiction = analysis.envelopes.contradiction.value)
        return object({{"reason", text("required_interaction_unreachable")},
                       {"input", integer_value(contradiction->state)},
                       {"proof", codec::encode(contradiction_verdict(*contradiction))}});
    auto check = [&](const std::vector<Box>& boxes, std::int64_t tick) -> Value {
        std::optional<InteractionProof> first;
        for (const Box& box : boxes) {
            const InteractionQuery query{box, "required_contact", false, std::nullopt,
                                         {{tick, "Y"}, {tick, "X"}, {tick, "Z"}}};
            InteractionProof proof = query_interaction(query, analysis.envelopes, analysis.key);
            if (proof.status != "absent") return kNull;
            if (!first) first = std::move(proof);
        }
        Array listed;
        for (const Box& box : boxes) listed.push_back(box_value(box));
        return object({{"reason", text("required_interaction_unreachable")}, {"input", integer_value(tick)},
                       {"boxes", array(std::move(listed))}, {"proof", first ? codec::encode(*first) : kNull}});
    };
    for (const auto& event : program.profile.contact_events) {
        if (!event.boxes) continue;
        Value proof = check(*event.boxes, event.offset);
        if (!is_null(proof)) return proof;
    }
    for (const auto& event : program.profile.case_events) {
        Value proof = check(event.boxes, event.input);
        if (!is_null(proof)) return proof;
    }
    return kNull;
}

}  // namespace pkc
