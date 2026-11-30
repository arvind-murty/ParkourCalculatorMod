// The interaction gate's preparation build. Values that reach the output keep integer and real kinds (canonical digests tell 1 from 1.0),
// so arithmetic on them uses Num.
#include "pkc/gate.hpp"
#include "gate_internal.hpp"

#include "pkc/scene/route.hpp"
#include "pkc/validation/vertical.hpp"
#include "codec.hpp"
#include "schema.hpp"

namespace pkc {

Value compile_program(const Scene& scene, const Program& program, bool require_complete) {
    if (!program.profile.duration) fail("An empty prefix is not a complete movement route");
    const std::string& goal = scene.goal_block;
    if (require_complete && (!program.profile.grounded.back() || !program.terminal_support.value ||
                             *program.terminal_support.value != goal))
        fail("An open prefix is not a completed goal route");
    if (!program.ladder_events.empty())
        throw Unsupported("a ladder program is not supported (deprecated; see "
                          "docs/design/ROUTE_EVENT_EVALUATION.md)");
    // the one-leg route from the start support to the goal support
    Array blocks;
    std::size_t index = 0;
    for (const std::string* id : {&scene.start_block, &goal}) {
        const Support& found = support_named(scene, *id);
        blocks.push_back(object({{"id", text(*id + "@" + std::to_string(index++))},
                                 {"bounds", codec::encode(found.bounds)},
                                 {"top", value(found.top)}}));
    }
    Object profile = fields(to_value(program.profile));
    put(profile, "sourceBlock", at(fields(blocks[0]), "id"));
    put(profile, "targetBlock", at(fields(blocks[1]), "id"));
    put(profile, "profileKind", text("movement"));
    Object route = {{"version", integer_value(1)},
                    {"initial", to_value(scene.initial)},
                    {"blocks", array(blocks)},
                    {"inputs", to_value(scene.inputs)},
                    {"objective", to_value(scene.objective)},
                    {"airtimes", array({integer_value(program.profile.duration)})},
                    {"kinds", array({text("movement")})},
                    {"landingPhases", array({text(program.profile.landing_phase)})},
                    {"contactEntries", array({kNull})},
                    {"walkOffExits", array({kNull})},
                    {"maxTotalRunTicks", integer_value(scene.max_total_run_ticks)},
                    {"runBounds", array({array({integer_value(0), integer_value(scene.max_run_ticks_per_jump)})})}};
    route = fields(to_value(prepare_route(object(std::move(route)))));
    put(route, "profileDerivation",
        object({{"kind", text("selected_height_profiles")}, {"suppliedAirtimes", boolean(false)},
                {"verticalModel", text("parkour_solver.physics.vertical")}, {"solidSideFaces", boolean(false)}}));
    put(route, "sharedMovement", boolean(true));
    put(route, "ceilingEvents", array({}));
    put(route, "verticalProfiles", array({object(profile)}));
    put(route, "ladderEvents", array({}));
    Array contact_events;
    for (const auto& event : items(at(profile, "contactEvents")))
        contact_events.push_back(object(with(fields(event), "leg", integer_value(0))));
    put(route, "contactEvents", array(std::move(contact_events)));
    // compile_program's edits to the compiled route
    put(route, "maxTotalRunTicks", integer_value(0));
    put(route, "runBounds", array({array({integer_value(0), integer_value(0)})}));
    if (!require_complete) put(route, "terminalSupportRequired", boolean(false));
    if (program.threshold) put(route, "physicsThreshold", value(*program.threshold));
    if (program.guide_seed_yaw) {
        Array yaw;
        for (const auto& v : *program.guide_seed_yaw) yaw.push_back(value(v));
        put(route, "warmYaw", array(std::move(yaw)));
    }
    return object({{"status", text("derived")},
                   {"route", object(std::move(route))},
                   {"profiles", array({object(std::move(profile))})}});
}

std::optional<Preparation> gate_prepare(const Scene& scene, const Program& program, bool require_complete) {
    const Value compiled_value = compile_program(scene, program, require_complete);
    const Object& compiled = fields(compiled_value);
    Object profile = fields(items(at(compiled, "profiles")).at(0));
    // InteractionGate.prepare's build
    const Route route = prepare_route(at(compiled, "route"));
    Object plan = fields(schedule(route, {0}));
    Object vertical = fields(validate_vertical_schedule(route, array({object(profile)}), object(plan)));
    if (!std::get<bool>(at(vertical, "feasible").data)) return std::nullopt;
    Object plan_vertical = fields(at(vertical, "vertical"));
    put(plan_vertical, "referencePosition", at(vertical, "y"));
    put(plan_vertical, "referenceVelocity", at(vertical, "vy"));
    put(plan, "vertical", object(std::move(plan_vertical)));
    return Preparation{"", route, {object(std::move(profile))}, object(std::move(plan)), object(std::move(vertical))};
}

Value to_value(const Preparation& p) {
    Object out;
    if (!p.key.empty()) out.emplace_back("key", text(p.key));
    out.emplace_back("route", to_value(p.route));
    out.emplace_back("profiles", array(p.profiles));
    out.emplace_back("plan", p.plan);
    out.emplace_back("vertical", p.vertical);
    return object(std::move(out));
}

}  // namespace pkc
