// The interaction gate's preparation build.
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

// The bounding rectangle [minX, maxX, minZ, maxZ] of a top face's cover (tangent rectangles [x0, z0, x1, z1]).
Region cover_bounds(const Face& face) {
    Region out{};
    bool first = true;
    for (const Rect& c : face.cover) {
        if (first || c[0] < out[0]) out[0] = c[0];
        if (first || c[1] < out[2]) out[2] = c[1];
        if (first || c[2] > out[1]) out[1] = c[2];
        if (first || c[3] > out[3]) out[3] = c[3];
        first = false;
    }
    return out;
}

}  // namespace

Route compile_program(const Scene& scene, const SceneGeometry& geometry, const Program& program,
                      bool require_complete) {
    if (!program.profile.duration) fail("An empty prefix is not a complete movement route");
    const Face &start = geometry.start_face(scene), &goal = geometry.goal_face(scene);
    if (require_complete && (!program.profile.grounded.back() || !program.terminal_support ||
                             *program.terminal_support != goal.name))
        fail("An open prefix is not a completed goal route");
    if (!program.ladder_events.empty())
        throw Unsupported("a ladder program is not supported (deprecated; see "
                          "docs/design/ROUTE_EVENT_EVALUATION.md)");
    // The route of the program from the start face to the goal face. Faces are player space, so the route takes each
    // one's cover bounds as its centre region (the compiler does not widen it again). They give only the fixed initial
    // position's start rows and the solver's initial facing guess; landings are bounded by the program's own rows.
    Route route;
    std::size_t index = 0;
    for (const Face* face : {&start, &goal}) {
        RouteFace entry;
        entry.id = face->name + "@" + std::to_string(index++);
        entry.center_bounds = cover_bounds(*face);
        entry.top = face->plane;
        route.faces.push_back(std::move(entry));
    }
    route.initial = scene.initial;
    route.inputs = scene.inputs;
    route.objective = scene.objective;
    route.profile = RouteProfile{program.profile, route.faces[0].id, route.faces[1].id};
    route.profile_derivation =
        ProfileDerivation{DerivationKind::selected_height_profiles, false, "pkc/vertical", false};
    route.shared_movement = true;
    route.contact_events = program.profile.contact_events;
    if (!require_complete) route.terminal_support_required = false;
    route.physics_threshold = program.threshold;
    route.warm_yaw = program.guide_seed_yaw;
    if (program.profile.duration < 1 || program.profile.duration > kMaxInputs) fail("duration is out of range");
    if (program.threshold && *program.threshold < 0) fail("physicsThreshold must be nonnegative");
    validate_route_start(route);
    validate_contact_events(route.contact_events, program.profile.duration, true);
    route.movement_units = route_movement_units(route);
    return route;
}

Preparation gate_prepare(const Scene& scene, const SceneGeometry& geometry, const Program& program,
                         bool require_complete) {
    Route route = compile_program(scene, geometry, program, require_complete);
    Plan plan = schedule(route);
    // The program's own trace holds its vertical schedule (one simulation per move, joined by composition), so the
    // setup is read from it, not replayed; the final route's check replays it.
    VerticalCheck vertical = scheduled_vertical(route, route.profile.profile, plan);
    plan.vertical = with_reference(vertical);
    RouteProfile profile = route.profile;
    return Preparation{"", std::move(route), std::move(profile), std::move(plan), std::move(vertical)};
}

Value to_value(const Preparation& p) {
    Object out;
    if (!p.key.empty()) out.emplace_back("key", text(p.key));
    out.emplace_back("route", to_value(p.route));
    out.emplace_back("profile", codec::encode(p.profile));
    out.emplace_back("plan", to_value(p.plan));
    out.emplace_back("vertical", to_value(p.vertical));
    return object(std::move(out));
}

}  // namespace pkc
