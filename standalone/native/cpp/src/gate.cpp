// The interaction gate's preparation build. Values that reach the output keep integer and real kinds (canonical digests tell 1 from 1.0),
// so arithmetic on them uses Num.
#include "pkc/gate.hpp"
#include "gate_internal.hpp"

#include "pkc/scene/route.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/ladder/events.hpp"
#include "pkc/validation/vertical.hpp"
#include "codec.hpp"
#include "scene/records.hpp"
#include "schema.hpp"

namespace pkc {
namespace {

// The program's one leg, from the start support to the goal support.
LegProfile leg_profile(const Scene& scene, const Program& program) {
    return {program.profile, scene.start_block + "@0", scene.goal_block + "@1", "movement"};
}

}  // namespace

Route compile_program(const Scene& scene, const Program& program, bool require_complete) {
    if (!program.profile.duration) fail("An empty prefix is not a complete movement route");
    const std::string& goal = scene.goal_block;
    if (require_complete && (!program.profile.grounded.back() || !program.terminal_support.value ||
                             *program.terminal_support.value != goal))
        fail("An open prefix is not a completed goal route");
    if (!program.ladder_events.empty())
        throw Unsupported("a ladder program is not supported (deprecated; see "
                          "docs/design/ROUTE_EVENT_EVALUATION.md)");
    Route route;
    std::size_t index = 0;
    for (const std::string* id : {&scene.start_block, &goal}) {
        const Support& found = support_named(scene, *id);
        RouteBlock block;
        block.id = *id + "@" + std::to_string(index++);
        block.bounds = found.bounds;
        block.top = found.top;
        route.blocks.push_back(std::move(block));
    }
    route.initial = scene.initial;
    route.inputs = scene.inputs;
    route.objective = scene.objective;
    route.airtimes = {program.profile.duration};
    route.kinds = {"movement"};
    route.landing_phases = {program.profile.landing_phase};
    route.contact_entries.resize(1);
    route.walk_off_exits.resize(1);
    route.run_bounds = {{{0, 0}}};
    route.profile_derivation = ProfileDerivation{"selected_height_profiles", false, "pkc/vertical", false};
    route.shared_movement = true;
    route.vertical_profiles = std::vector<LegProfile>{leg_profile(scene, program)};
    route.contact_events = program.profile.contact_events;
    for (ContactEvent& event : route.contact_events) event.leg = 0;
    if (!require_complete) route.terminal_support_required = false;
    route.physics_threshold = program.threshold;
    route.warm_yaw = program.guide_seed_yaw;
    if (program.profile.duration < 1 || program.profile.duration > 200)
        fail("airtime is out of range");
    if (program.profile.landing_phase != "pre" && program.profile.landing_phase != "post")
        fail("Landing phases must be pre or post");
    if (program.threshold && program.threshold->value < 0) fail("physicsThreshold must be nonnegative");
    validate_route_start(route);
    validate_contact_events(route.contact_events, route.airtimes, true);
    route.movement_units = route_movement_units(route);
    return route;
}

std::optional<Preparation> gate_prepare(const Scene& scene, const Program& program, bool require_complete) {
    Route route = compile_program(scene, program, require_complete);
    std::vector<LegProfile> profiles = *route.vertical_profiles;
    Plan plan = schedule(route, {0});
    VerticalCheck vertical = validate_vertical_schedule(route, profiles, plan);
    if (!vertical.feasible) return std::nullopt;
    plan.vertical = with_reference(vertical);
    return Preparation{"", std::move(route), std::move(profiles), std::move(plan), std::move(vertical)};
}

Value to_value(const Preparation& p) {
    Object out;
    if (!p.key.empty()) out.emplace_back("key", text(p.key));
    out.emplace_back("route", to_value(p.route));
    out.emplace_back("profiles", codec::encode(p.profiles));
    out.emplace_back("plan", to_value(p.plan));
    out.emplace_back("vertical", to_value(p.vertical));
    return object(std::move(out));
}

}  // namespace pkc
