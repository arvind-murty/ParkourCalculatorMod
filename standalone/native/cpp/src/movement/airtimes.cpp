#include "pkc/movement/airtimes.hpp"

#include <cmath>
#include <map>
#include <set>
#include <tuple>

#include "pkc/movement/cases.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

// Whether two sets of horizontal rectangles [x0, z0, x1, z1] meet.
bool meet(const std::vector<Rect>& a, const std::vector<Rect>& b) {
    for (const Rect& p : a)
        for (const Rect& q : b)
            if (p[0] <= q[2] && q[0] <= p[2] && p[1] <= q[3] && q[1] <= p[3]) return true;
    return false;
}

}  // namespace

std::vector<LaunchJump> launch_jumps(InteractionGate& gate, const std::optional<std::string>& launch, double top) {
    if (!launch) return {};
    const Scene& scene = gate.scene();
    const SceneGeometry& geometry = gate.geometry();
    const FaceTable& kinds = geometry.reachable(launch);
    std::map<std::string, double> tops;  // every top face's plane
    for (const Face& face : geometry.faces(1, 1)) tops.emplace(face.name, face.plane);
    // Production inputs carry no inertia threshold.
    const double threshold = 0.;
    auto rest = [](double y) { return ScalarState{true, y, false, -kGravity * kYDrag}; };
    // The tick after a trace's first descent through height u: its landing on u.
    auto landing = [](const Trace& trace, double u) -> std::optional<std::int64_t> {
        if (auto t = first_descent(trace, u)) return *t + 1;
        return std::nullopt;
    };
    // Ticks a jump with `contact` at input 0 takes to land on height u.
    auto case_airtime = [&](VerticalContact contact, double u) -> std::optional<std::int64_t> {
        contact.state = 1;
        contact.direction = -1;
        contact.plane = top;
        std::vector<std::optional<double>> jump(200);
        jump[0] = kJumpVelocity;
        TraceOptions options;
        options.target_top = u;
        options.min_landing_state = 2;
        options.stop_on_landing = true;
        const Trace t = trace_ladder_schedule(rest(top), std::vector<bool>(201, false), std::vector<bool>(200, false),
                                              std::vector<bool>(200, false), jump, {contact}, threshold, options);
        if (t.status == TraceStatus::invalid || !t.on_ground.back() || std::fabs(t.position.back() - u) > 1e-8)
            return std::nullopt;
        return t.ticks;
    };
    const Face& from = geometry.face(*launch);
    // (kind, via, face) -> the fastest airtime, kept only within the face table's reach at that airtime.
    std::map<std::tuple<JumpKind, std::optional<std::string>, std::string>, std::int64_t> found;
    auto add = [&](JumpKind kind, const std::optional<std::string>& via, const std::string& face,
                   std::optional<std::int64_t> airtime) {
        const Takeoff takeoff = kind == JumpKind::walk_off ? Takeoff::walk_off : Takeoff::jump;
        if (!airtime || !within_reach(from, geometry.face(face), takeoff, *airtime)) return;
        const auto [it, inserted] = found.emplace(std::make_tuple(kind, via, face), *airtime);
        if (!inserted && *airtime < it->second) it->second = *airtime;
    };
    const Trace trace = replay(rest(top), 200, true, {}, {}, threshold);
    for (const std::string& face : kinds.landing) add(JumpKind::jump, std::nullopt, face, landing(trace, tops.at(face)));
    // A walk-off input starts grounded but off the launch top (the run tick before it carried the player past the
    // edge), so its Y phase already falls: the no-jump replay's first input.
    const Trace fall = replay(rest(top), 200, false, {}, {}, threshold);
    for (const std::string& face : kinds.walk_off)
        if (face != *launch) add(JumpKind::walk_off, std::nullopt, face, landing(fall, tops.at(face)));
    const std::vector<const Face*> undersides =
        scene.ceiling_hits.value_or(true) ? geometry.contact_faces(1, -1) : std::vector<const Face*>{};
    for (const Face* underside : undersides) {
        if (!kinds.ceiling.count(underside->name)) continue;
        const double plane = underside->plane;
        // The jump meets the underside on its hit input (a grind's is the jump input), within reach then.
        const std::optional<std::int64_t> hit = first_rise(trace, plane);
        if (!hit || !within_reach(from, *underside, Takeoff::jump, *hit + 1)) continue;
        VerticalContact contact;
        contact.state = *hit + 1;
        contact.plane = plane;
        contact.direction = 1;
        const Trace bounced = replay(rest(top), 200, true, {contact}, {}, threshold);
        for (const std::string& face : kinds.landing)
            add(JumpKind::ceiling, underside->name, face, landing(bounced, tops.at(face)));
        const double clearance = plane - top;
        if (0 <= clearance && clearance < f32(.42))
            for (const std::string& face : kinds.landing) {
                VerticalContact grind;
                grind.movement_case = MovementCase::grind;
                grind.clearance = clearance;
                const std::optional<std::int64_t> airtime = case_airtime(grind, tops.at(face));
                // Two inputs land on the jump tick itself (J = L), so only on a face under J: under the underside.
                if (airtime == 2 && !meet(geometry.face(face).regions, underside->cover)) continue;
                add(JumpKind::grind, underside->name, face, airtime);
            }
    }
    // Slab boosts rise from the launch onto its step neighbours. A corner jump cancel passes a convex corner of one and
    // ends in the air at its jump tick at the take-off height; like a grind, it lands on any landing face its fall
    // reaches, and in two inputs only on one under its jump tick, past the corner.
    GenerationContext context;
    context.gate = &gate;
    for (const Face* neighbour : from.step_neighbours) {
        const double rise = neighbour->plane - top;
        if (!(f32(.42) < rise && rise <= f32(.6))) continue;
        add(JumpKind::slab_boost, neighbour->name, neighbour->name, 2);
        bool cornered = false;
        std::set<std::string> past;  // the faces meeting the jump tick's position past a corner
        for (std::int64_t xdir : {-1, 1})
            for (std::int64_t zdir : {-1, 1})
                for (const Corner& corner : convex_corners(*neighbour, xdir, zdir, top)) {
                    cornered = true;
                    for (const Face* f : corner_ledge_faces(context, corner, xdir, top)) past.insert(f->name);
                }
        if (!cornered) continue;
        for (const std::string& face : kinds.landing) {
            VerticalContact cancel;
            cancel.movement_case = MovementCase::corner_jump_cancel;
            cancel.higher_height = neighbour->plane;
            const std::optional<std::int64_t> airtime = case_airtime(cancel, tops.at(face));
            if (airtime == 2 && !past.count(face)) continue;
            add(JumpKind::corner_jump_cancel, neighbour->name, face, airtime);
        }
    }
    std::vector<LaunchJump> out;
    for (const auto& [key, airtime] : found)
        out.push_back(LaunchJump{std::get<0>(key), std::get<1>(key), std::get<2>(key), airtime});
    return out;
}

}  // namespace pkc
