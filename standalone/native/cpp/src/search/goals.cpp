// Goal specs and keys, landing checks and goal arrivals.
#include "pkc/search/goals.hpp"

#include <algorithm>
#include <cmath>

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

// Whether a blip-up or step over onto the goal face ends at state `tick`: grounded there above the goal's top.
bool ends_above(const Profile& p, const std::string& goal, std::int64_t tick) {
    return std::any_of(p.case_events.begin(), p.case_events.end(), [&](const CaseEvent& e) {
        return (e.movement_case == MovementCase::blip_up || e.movement_case == MovementCase::step_over) &&
               e.face == goal && e.input + 1 == tick;
    });
}

}  // namespace

bool landing_satisfied(const Face& goal, const Program& program, const VerticalCheck& vertical) {
    return vertical.on_ground.back() && (std::fabs(vertical.y.back() - goal.plane) <= 1e-7 ||
                                         ends_above(program.profile, goal.name, program.profile.duration));
}

bool goal_arrival(const Program& program, const Face& goal) {
    const Profile& p = program.profile;
    const std::int64_t end = p.duration;
    if (end <= 0 || !p.grounded[end] ||
        (std::fabs(p.position[end] - goal.plane) > 1e-7 && !ends_above(p, goal.name, end)))
        return false;
    if (program.terminal_support == goal.name) return true;
    for (const auto& e : p.contact_events)
        if (e.face == goal.name && e.axis == Axis::y && e.direction == -1 && e.offset + 1 == end) return true;
    return std::any_of(p.case_events.begin(), p.case_events.end(), [&](const CaseEvent& e) {
        return e.face == goal.name && e.input + 1 == end &&
               (e.movement_case == MovementCase::normal_step || e.movement_case == MovementCase::blip ||
                e.movement_case == MovementCase::blip_up || e.movement_case == MovementCase::step_over);
    });
}

Program leg_start(Program arrival) {
    const Profile& p = arrival.profile;
    if (arrival.terminal_support && ends_above(p, *arrival.terminal_support, p.duration))
        arrival.terminal_support.reset();
    return arrival;
}

}  // namespace pkc
