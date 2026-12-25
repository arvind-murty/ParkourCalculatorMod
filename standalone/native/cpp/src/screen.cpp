// The gate's model analysis and required-contact proof, with the interaction queries for the single-region
// alternatives it asks.
#include "pkc/screen.hpp"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "pkc/canonical.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/movement/contact_combinations.hpp"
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

std::optional<ProgramProof> required_proof(const GateAnalysis& analysis, const Program& program,
                                           const SceneGeometry& geometry) {
    if (const std::optional<ReachContradiction>& contradiction = analysis.envelopes.contradiction) {
        ProgramProof out;
        out.reason = ProofReason::required_interaction_unreachable;
        out.input = contradiction->state;
        out.proof = contradiction_verdict(*contradiction);
        return out;
    }
    // An event's face by its cover rectangles holding the program's `rectangle` there (every one without it), or,
    // without a face of the table (ladder geometry), its boxes.
    auto check = [&](const std::optional<std::string>& name, const std::vector<Box>& boxes, std::int64_t tick,
                     const std::optional<Region>& rectangle) -> std::optional<ProgramProof> {
        const std::vector<InteractionWindow> windows{
            {tick, MovementPhase::y}, {tick, MovementPhase::x}, {tick, MovementPhase::z}};
        std::vector<InteractionQuery> queries;
        ProgramProof out;
        out.reason = ProofReason::required_interaction_unreachable;
        out.input = tick;
        if (const Face* face = name ? geometry.find_face(*name) : nullptr) {
            for (std::size_t k = 0; k < face->cover.size(); ++k) {
                const Rect& c = face->cover[k];
                if (rectangle && !(c[0] <= (*rectangle)[0] && c[1] <= (*rectangle)[1] && (*rectangle)[2] <= c[2] &&
                                   (*rectangle)[3] <= c[3]))
                    continue;
                queries.push_back({std::nullopt, face->name, c, contact_region(*face, k),
                                   InteractionRole::required_contact, false, std::nullopt, windows});
            }
            // Each rectangle is a cover rectangle less the solver clearance, so one holds it.
            if (queries.empty())
                throw std::invalid_argument("A program's rectangle lies in no cover rectangle of " + face->name);
            out.face = face->name;
        } else {
            for (const Box& box : boxes)
                queries.push_back({box, std::nullopt, std::nullopt, std::nullopt, InteractionRole::required_contact,
                                   false, std::nullopt, windows});
            out.boxes = boxes;
        }
        for (const InteractionQuery& query : queries) {
            InteractionProof proof = query_interaction(query, analysis.envelopes, analysis.key);
            if (proof.status != InteractionStatus::absent) return std::nullopt;
            if (!out.proof) out.proof = std::move(proof);
        }
        return out;
    };
    const Profile& profile = program.profile;
    for (const auto& event : profile.contact_events) {
        if (!event.boxes && !(event.face && geometry.find_face(*event.face))) continue;
        const std::optional<Region> rectangle =
            contact_rectangle(profile.position_constraints, profile.case_events, event);
        if (auto proof = check(event.face, event.boxes.value_or(std::vector<Box>{}), event.offset, rectangle))
            return proof;
    }
    for (const auto& event : profile.case_events) {
        if (!(event.face && geometry.find_face(*event.face))) continue;
        // A case's position after on its own face (a top or a grind's underside); a corner's has no rectangle.
        const Stepping s = stepping(event);
        std::optional<Region> rectangle;
        if (s.after != After::corner && s.face == event.face)
            rectangle = named_rectangle(profile.position_constraints, s.state, region_rows(s.after));
        if (auto proof = check(event.face, {}, event.input, rectangle)) return proof;
    }
    return std::nullopt;
}

}  // namespace pkc
