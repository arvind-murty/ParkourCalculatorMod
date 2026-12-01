// The gate's model analysis and required-contact proof, with the interaction queries for the single-region
// alternatives it asks. Proofs keep integer and real kinds (canonical digests tell 1 from 1.0), which reach their digests.
#include "pkc/screen.hpp"


#include <algorithm>
#include <array>
#include <string>
#include <utility>
#include <vector>

#include "pkc/canonical.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/scene/geometry.hpp"
#include "numerics/records.hpp"
#include "value_ops.hpp"

namespace pkc {
namespace {

Value box_value(const Box& box) {
    Array out;
    for (const Num& n : box) out.push_back(value(n));
    return array(std::move(out));
}

// The check of one non-interior region, as query_interaction asks it.
Value region_check(const Envelopes& envelopes, const std::array<Num, 6>& box, std::int64_t tick, const char* phase) {
    return interaction_reachability(envelopes, phase_alternatives(tick, box, {phase}, false));
}

// query_interaction for a required_contact request on one box at one tick.
Value required_contact(const Envelopes& envelopes, const std::string& context_key, const Box& box, std::int64_t tick) {
    const char* phases[3] = {"Y", "X", "Z"};
    Array windows;
    for (const char* p : phases) windows.push_back(object({{"tick", integer_value(tick)}, {"phase", text(p)}}));
    Value request = object({{"box", box_value(box)}, {"role", text("required_contact")},
                            {"windows", array(windows)}, {"interior", boolean(false)}});
    std::string id = digest(object({{"policy", integer_value(kProofPolicy)}, {"context", text(context_key)},
                                    {"request", request}}));
    std::size_t count = envelopes.phases.size();
    auto expanded = expanded_box(box);
    Array checked_phases;
    bool absent = true;
    for (int k = 0; k < 3; ++k) {
        Object entry;
        if (tick >= static_cast<std::int64_t>(count)) {
            entry = {{"tick", integer_value(tick)}, {"phase", text(phases[k])}, {"ruledOut", boolean(false)},
                     {"reason", text("window_outside_context")}};
        } else {
            entry = fields(region_check(envelopes, expanded, tick, phases[k]));  // the check extended by the window
            put(entry, "tick", integer_value(tick));
            put(entry, "phase", text(phases[k]));
        }
        absent = absent && std::get<bool>(at(entry, "ruledOut").data);
        checked_phases.push_back(object(std::move(entry)));
    }
    return object({{"policy", integer_value(kProofPolicy)}, {"id", text(id)}, {"context", text(context_key)},
                   {"role", text("required_contact")}, {"ruledOut", boolean(absent)},
                   {"status", text(absent ? "absent" : "not_ruled_out")},
                   {"reason", text(absent ? "all_scoped_phases_excluded" : "interaction_retained")},
                   {"phases", array(std::move(checked_phases))}, {"owner", kNull}, {"interior", boolean(false)},
                   {"invalidation", text("exact_context_only")}});
}

}  // namespace

Model analysis_model(const Preparation& prepared, const Coefficients& coefficients, bool open_terminal) {
    const Route& route = prepared.route;
    const Plan& plan = prepared.plan;
    Model model;
    model.magnitude = coefficients.magnitude;
    model.friction = coefficients.friction;
    model.base = coefficients.base;
    model.movement = coefficients.movement;
    model.label = coefficients.label;
    model.vertical = prepared.vertical.vertical;
    model.ticks = plan.ticks;
    for (const auto& row : plan.walls) {
        bool landing = row.name && row.name->rfind("landing:1:", 0) == 0;
        if (!open_terminal || !landing) model.walls.push_back(row);
    }
    model.contacts = codec::from_value<std::vector<HorizontalContact>>(array(plan.contacts), "plan.contacts");
    model.position = {route.initial.position[0], route.initial.position[2]};
    model.velocity = {route.initial.velocity[0], route.initial.velocity[2]};
    model.threshold = route.physics_threshold.value_or(flt(.005));
    model.ladder_ticks = plan.ladder_ticks.value_or(std::vector<bool>(plan.ticks + 1, false));
    return model;
}

GateAnalysis analyze_prepared(const Preparation& prepared, const Coefficients& coefficients, bool open_terminal,
                              std::optional<std::int64_t> parent_ticks, std::string key) {
    GateAnalysis analysis{std::move(key), analysis_model(prepared, coefficients, open_terminal), {}, coefficients,
                          numbers(prepared.vertical.y)};
    analysis.envelopes = reachable_envelopes(analysis.model, analysis.y, parent_ticks);
    analysis.envelopes.model_key = digest(codec::encode(coefficients));
    return analysis;
}

Value required_proof(const GateAnalysis& analysis, const Program& program) {
    const Value& contradiction = analysis.envelopes.contradiction;
    if (is_truthy(contradiction)) {
        Object proof = {{"ruledOut", boolean(true)}};
        for (const auto& field : fields(contradiction)) proof.push_back(field);
        return object({{"reason", text("required_interaction_unreachable")},
                       {"input", get_or_null(fields(contradiction), "state")},
                       {"proof", object(std::move(proof))}});
    }
    auto check = [&](const std::vector<Box>& boxes, std::int64_t tick) -> Value {
        Value first = kNull;
        for (const Box& box : boxes) {
            Value proof = required_contact(analysis.envelopes, analysis.key, box, tick);
            if (is_null(first)) first = proof;
            if (std::get<std::string>(at(fields(proof), "status").data) != "absent") return kNull;
        }
        Array listed;
        for (const Box& box : boxes) listed.push_back(box_value(box));
        return object({{"reason", text("required_interaction_unreachable")}, {"input", integer_value(tick)},
                       {"boxes", array(std::move(listed))}, {"proof", first}});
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
