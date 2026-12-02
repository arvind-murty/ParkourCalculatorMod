// Goal specs and keys, landing checks and landing prefixes.
#include "pkc/search/goals.hpp"

#include <cmath>
#include <set>

#include "../schema.hpp"
#include "pkc/canonical.hpp"

namespace pkc {

Value goal_spec(const Value& scene, const Value& spec_value) {
    // The input names a scene block (the scene's goal block without a spec); the task is a landing on its top face.
    const Value spec = is_truthy(spec_value)
                           ? spec_value
                           : object({{"kind", text("landing")}, {"block", at(fields(scene), "goalBlock")}});
    const Object& s = fields(spec);
    const Value* kind = get(s, "kind");
    if (!kind || !json_equal(*kind, text("landing"))) fail("A task goal is a landing on a scene block");
    for (const auto& [k, v] : s)
        if (k != "kind" && k != "block") fail("Landing comparison requires a scene block");
    const auto* block = std::get_if<std::string>(&get_or_null(s, "block").data);
    if (!block) fail("Landing comparison requires a scene block");
    return object({{"kind", text("landing")}, {"face", text(scene_geometry(scene).block_top(*block).name)}});
}

std::string goal_key(const Value& scene, const Value& spec, const Value& corridor) {
    return dumps(object({{"goal", spec}, {"route", corridor}, {"initial", at(fields(scene), "initial")}}), true, false);
}

bool landing_satisfied(const Value& plane, const Value& vertical_value) {
    const Object& vertical = fields(vertical_value);
    return is_truthy(items(at(vertical, "onGround")).back()) &&
           std::fabs(num(items(at(vertical, "y")).back()).value - num(plane).value) <= 1e-7;
}

std::vector<LandingPrefix> landing_prefixes(const Program& program, const Face& goal, bool reuse_full) {
    const double top = num(goal.plane).value;
    const Profile& p = program.profile;
    const bool supported = program.terminal_support.value && *program.terminal_support.value == goal.name;
    // Ticks where a downward contact or a step or blip onto the goal face ends.
    auto onto = [&](const CaseEvent& e) {
        return e.face == goal.name && (e.movement_case == "normal_step" || e.movement_case == "blip");
    };
    std::set<std::int64_t> times;
    for (const auto& e : p.contact_events)
        if (e.face == goal.name && e.axis == "Y" && e.direction == -1) times.insert(e.offset + 1);
    for (const auto& e : p.case_events)
        if (onto(e)) times.insert(e.input + 1);
    if (supported) times.insert(p.duration);
    std::vector<LandingPrefix> out;
    for (auto tick : times) {
        if (!(0 < tick && tick <= p.duration) || !p.grounded[tick] || std::fabs(p.position[tick].value - top) > 1e-7) continue;
        const bool reused = reuse_full && tick == p.duration && supported;
        LandingPrefix candidate{reused ? program : truncate_program(program, tick), reused};
        candidate.program.terminal_support.value = goal.name;
        bool step = false, landing = false;
        for (const auto& e : p.contact_events)
            if (e.face == goal.name && e.offset == tick - 1 && e.axis == "Y" && e.direction == -1) landing = true;
        for (const auto& e : p.case_events)
            if (onto(e) && e.input == tick - 1) step = true;
        if (step) {
            candidate.program.profile.landing_phase = "post";
        } else if (landing) {
            candidate.program.profile.landing_phase = "pre";
        }
        out.push_back(std::move(candidate));
    }
    return out;
}

}  // namespace pkc
