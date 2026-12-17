// Goal specs and keys, landing checks and landing prefixes.
#include "pkc/search/goals.hpp"

#include <algorithm>
#include <cmath>
#include <set>

#include "../schema.hpp"
#include "anchors/adapter_records.hpp"
#include "pkc/canonical.hpp"

namespace pkc {

FaceGoal goal_spec(const Scene& scene, const Value& spec_value) {
    // The input names a scene block (the scene's goal block without a spec); the task is a landing on its top face.
    const Value spec = is_truthy(spec_value) ? spec_value
                                             : object({{"kind", text("landing")}, {"block", text(scene.goal_block)}});
    const Object& s = fields(spec);
    const Value* kind = get(s, "kind");
    if (!kind || !json_equal(*kind, text("landing"))) fail("A task goal is a landing on a scene block");
    for (const auto& [k, v] : s)
        if (k != "kind" && k != "block") fail("Landing comparison requires a scene block");
    const auto* block = std::get_if<std::string>(&get_or_null(s, "block").data);
    if (!block) fail("Landing comparison requires a scene block");
    return {GoalKind::landing, scene_geometry(scene).block_top(*block).name};
}

std::string goal_key(const Scene& scene, const FaceGoal& goal, const EventCorridor& corridor) {
    return digest(object({{"goal", object({{"kind", codec::encode(goal.kind)}, {"face", text(goal.face)}})},
                          {"route", codec::encode(corridor)},
                          {"initial", to_value(scene.initial)}}));
}

namespace {

// Whether a blip-up onto the goal face ends at state `tick`: grounded there above the goal's top.
bool blip_up_onto(const Profile& p, const std::string& goal, std::int64_t tick) {
    return std::any_of(p.case_events.begin(), p.case_events.end(), [&](const CaseEvent& e) {
        return e.movement_case == MovementCase::blip_up && e.face == goal && e.input + 1 == tick;
    });
}

}  // namespace

bool landing_satisfied(const Face& goal, const Program& program, const VerticalCheck& vertical) {
    return vertical.on_ground.back() && (std::fabs(vertical.y.back() - goal.plane) <= 1e-7 ||
                                         blip_up_onto(program.profile, goal.name, program.profile.duration));
}

std::vector<LandingPrefix> landing_prefixes(const Program& program, const Face& goal, bool reuse_full) {
    const double top = goal.plane;
    const Profile& p = program.profile;
    const bool supported = program.terminal_support && *program.terminal_support == goal.name;
    // Ticks where a downward contact or a step, blip or blip-up onto the goal face ends.
    auto onto = [&](const CaseEvent& e) {
        return e.face == goal.name && (e.movement_case == MovementCase::normal_step ||
                                       e.movement_case == MovementCase::blip || e.movement_case == MovementCase::blip_up);
    };
    std::set<std::int64_t> times;
    for (const auto& e : p.contact_events)
        if (e.face == goal.name && e.axis == Axis::y && e.direction == -1) times.insert(e.offset + 1);
    for (const auto& e : p.case_events)
        if (onto(e)) times.insert(e.input + 1);
    if (supported) times.insert(p.duration);
    std::vector<LandingPrefix> out;
    for (auto tick : times) {
        if (!(0 < tick && tick <= p.duration) || !p.grounded[tick] ||
            (std::fabs(p.position[tick] - top) > 1e-7 && !blip_up_onto(p, goal.name, tick)))
            continue;
        const bool reused = reuse_full && tick == p.duration && supported;
        LandingPrefix candidate{reused ? program : truncate_program(program, tick), reused};
        candidate.program.terminal_support = goal.name;
        bool step = false, landing = false;
        for (const auto& e : p.contact_events)
            if (e.face == goal.name && e.offset == tick - 1 && e.axis == Axis::y && e.direction == -1) landing = true;
        for (const auto& e : p.case_events)
            if (onto(e) && e.input == tick - 1) step = true;
        if (step) {
            candidate.program.profile.landing_phase = LandingPhase::post;
        } else if (landing) {
            candidate.program.profile.landing_phase = LandingPhase::pre;
        }
        out.push_back(std::move(candidate));
    }
    return out;
}

Program leg_start(Program arrival) {
    const Profile& p = arrival.profile;
    if (arrival.terminal_support && blip_up_onto(p, *arrival.terminal_support, p.duration))
        arrival.terminal_support.reset();
    return arrival;
}

}  // namespace pkc
