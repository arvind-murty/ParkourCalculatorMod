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
#include "value_ops.hpp"

namespace pkc {
namespace {

Value box_value(const Box& box) {
    Array out;
    for (const Num& n : box) out.push_back(value(n));
    return array(std::move(out));
}

// interaction_reachability(envelopes, {alternatives: [{regions: [region]}]}) for one
// non-interior region, as query_interaction asks it.
Value region_check(const Value& envelopes, const std::array<Num, 6>& box, std::int64_t tick, const char* phase) {
    Array bounds;
    for (const Num& n : box) bounds.push_back(value(n));
    Value region = object({{"tick", integer_value(tick)}, {"phase", text(phase)}, {"bounds", array(std::move(bounds))},
                           {"interior", boolean(false)}});
    return interaction_reachability(envelopes, object({{"alternatives", array({object({{"regions", array({region})}})})}}));
}

// The contact a required check asks for: what it names (digested into the proof's id) and its player-space region.
struct Target {
    Object named;
    std::array<Num, 6> region;
};

// query_interaction for a required_contact request on one target at one tick.
Value required_contact(const Value& envelopes_value, const std::string& context_key, const Target& target,
                       std::int64_t tick) {
    const Object& envelopes = fields(envelopes_value);
    const char* phases[3] = {"Y", "X", "Z"};
    Array windows;
    for (const char* p : phases) windows.push_back(object({{"tick", integer_value(tick)}, {"phase", text(p)}}));
    Object named = target.named;
    named.emplace_back("role", text("required_contact"));
    named.emplace_back("windows", array(windows));
    named.emplace_back("interior", boolean(false));
    std::string id = digest(object({{"policy", integer_value(kProofPolicy)}, {"context", text(context_key)},
                                    {"request", object(std::move(named))}}));
    std::size_t count = items(at(envelopes, "phases")).size();
    const auto& expanded = target.region;
    Array checked_phases;
    bool absent = true;
    for (int k = 0; k < 3; ++k) {
        Object entry;
        if (tick >= static_cast<std::int64_t>(count)) {
            entry = {{"tick", integer_value(tick)}, {"phase", text(phases[k])}, {"ruledOut", boolean(false)},
                     {"reason", text("window_outside_context")}};
        } else {
            entry = fields(region_check(envelopes_value, expanded, tick, phases[k]));  // the check extended by the window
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

Value coefficient_request(const Value& prepared) {
    const Object& route = fields(at(fields(prepared), "route"));
    const Object& plan = fields(at(fields(prepared), "plan"));
    Object message = {{"grounded", at(plan, "grounded")}, {"jump", at(plan, "jump")}, {"inputs", at(route, "inputs")}};
    if (is_truthy(get_or_null(route, "sharedMovement"))) {
        message.emplace_back("sharedMovement", boolean(true));
        const Value* contacts = get(plan, "sceneContacts");
        message.emplace_back("contacts", contacts ? *contacts : array({}));
        for (const char* key : {"sneak", "ladderTicks", "vertical"})
            if (const Value* v = get(plan, key)) message.emplace_back(key, *v);
    }
    return object(std::move(message));
}

Value analysis_model(const Value& prepared, const Value& coefficient) {
    const Object& result = fields(prepared);
    const Object& route = fields(at(result, "route"));
    const Object& plan = fields(at(result, "plan"));
    const Object& vertical = fields(at(result, "vertical"));
    const Object& initial = fields(at(route, "initial"));
    auto horizontal = [&](const char* field) {
        const Array& v = items(at(initial, field));
        return array({v.at(0), v.at(2)});
    };
    std::int64_t ticks = std::get<std::int64_t>(at(plan, "ticks").data);
    Value ladder;
    if (const Value* listed = get(plan, "ladderTicks")) {
        ladder = *listed;
    } else {
        Array flags(ticks + 1, boolean(false));
        ladder = array(std::move(flags));
    }
    Object model = fields(coefficient);  // the coefficients extended by ticks and the rest
    put(model, "ticks", integer_value(ticks));
    put(model, "walls", at(plan, "walls"));
    put(model, "contacts", at(plan, "contacts"));
    put(model, "position", horizontal("position"));
    put(model, "velocity", horizontal("velocity"));
    const Value* threshold = get(route, "physicsThreshold");
    put(model, "threshold", threshold ? *threshold : real(.005));
    put(model, "vertical", at(vertical, "vertical"));
    put(model, "ladderTicks", ladder);
    return object(std::move(model));
}

GateAnalysis analyze_prepared(const Value& prepared, const Value& coefficient,
                              std::optional<std::int64_t> parent_ticks, std::string key) {
    GateAnalysis analysis{std::move(key), analysis_model(prepared, coefficient), kNull, coefficient,
                          at(fields(at(fields(prepared), "vertical")), "y")};
    Object envelopes = fields(reachable_envelopes(analysis.model, analysis.y, parent_ticks));
    envelopes.emplace_back("modelKey", text(digest(coefficient)));
    analysis.envelopes = object(std::move(envelopes));
    return analysis;
}

Value required_proof(const GateAnalysis& analysis, const Program& program, const SceneGeometry& geometry) {
    const Object& envelopes = fields(analysis.envelopes);
    const Value& contradiction = get_or_null(envelopes, "contradiction");
    if (is_truthy(contradiction)) {
        Object proof = {{"ruledOut", boolean(true)}};
        for (const auto& field : fields(contradiction)) proof.push_back(field);
        return object({{"reason", text("required_interaction_unreachable")},
                       {"input", get_or_null(fields(contradiction), "state")},
                       {"proof", object(std::move(proof))}});
    }
    // An event's face by its cover rectangles, or, without one of the table (ladder geometry), its boxes.
    auto check = [&](const std::optional<std::string>& name, const std::vector<Box>& boxes, std::int64_t tick) -> Value {
        std::vector<Target> targets;
        Object named;  // the proof's statement of what was unreachable
        if (const Face* face = name ? geometry.find_face(*name) : nullptr) {
            for (std::size_t k = 0; k < face->cover.size(); ++k)
                targets.push_back({{{"face", text(face->name)}, {"rectangle", face->cover[k]}}, contact_region(*face, k)});
            named.emplace_back("face", text(face->name));
        } else {
            Array listed;
            for (const Box& box : boxes) {
                targets.push_back({{{"box", box_value(box)}}, expanded_box(box)});
                listed.push_back(box_value(box));
            }
            named.emplace_back("boxes", array(std::move(listed)));
        }
        Value first = kNull;
        for (const Target& target : targets) {
            Value proof = required_contact(analysis.envelopes, analysis.key, target, tick);
            if (is_null(first)) first = proof;
            if (std::get<std::string>(at(fields(proof), "status").data) != "absent") return kNull;
        }
        Object out{{"reason", text("required_interaction_unreachable")}, {"input", integer_value(tick)}};
        for (auto& field : named) out.push_back(std::move(field));
        out.emplace_back("proof", first);
        return object(std::move(out));
    };
    for (const auto& event : program.profile.contact_events) {
        if (!event.boxes && !(event.face && geometry.find_face(*event.face))) continue;
        Value proof = check(event.face, event.boxes.value_or(std::vector<Box>{}), event.offset);
        if (!is_null(proof)) return proof;
    }
    for (const auto& event : program.profile.case_events) {
        if (!(event.face && geometry.find_face(*event.face))) continue;
        Value proof = check(event.face, {}, event.input);
        if (!is_null(proof)) return proof;
    }
    return kNull;
}

}  // namespace pkc
