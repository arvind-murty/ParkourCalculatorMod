#include "pkc/movement/airtimes.hpp"

#include <cmath>
#include <map>
#include <tuple>

#include "pkc/movement/cases.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/vertical.hpp"

namespace pkc {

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
    // (kind, via, face) -> the fastest airtime.
    std::map<std::tuple<JumpKind, std::optional<std::string>, std::string>, std::int64_t> found;
    auto add = [&](JumpKind kind, const std::optional<std::string>& via, const std::string& face,
                   std::optional<std::int64_t> airtime) {
        if (!airtime) return;
        const auto [it, inserted] = found.emplace(std::make_tuple(kind, via, face), *airtime);
        if (!inserted && *airtime < it->second) it->second = *airtime;
    };
    const Trace trace = replay(rest(top), 200, true, {}, {}, threshold);
    for (const std::string& face : kinds.landing) add(JumpKind::jump, std::nullopt, face, landing(trace, tops.at(face)));
    const std::vector<const Face*> undersides =
        scene.ceiling_hits.value_or(true) ? geometry.contact_faces(1, -1) : std::vector<const Face*>{};
    for (const Face* underside : undersides) {
        if (!kinds.ceiling.count(underside->name)) continue;
        const double plane = underside->plane;
        std::optional<std::int64_t> hit;
        for (std::size_t h = 0; h < trace.movement.size(); ++h)
            if (trace.movement[h] > 0 && trace.position[h] <= plane && plane < trace.position[h + 1]) {
                hit = static_cast<std::int64_t>(h);
                break;
            }
        if (hit) {
            VerticalContact contact;
            contact.state = *hit + 1;
            contact.plane = plane;
            contact.direction = 1;
            const Trace bounced = replay(rest(top), 200, true, {contact}, {}, threshold);
            for (const std::string& face : kinds.landing)
                add(JumpKind::ceiling, underside->name, face, landing(bounced, tops.at(face)));
        }
        const double clearance = plane - top;
        if (0 <= clearance && clearance < f32(.42))
            for (const std::string& face : kinds.landing) {
                VerticalContact grind;
                grind.movement_case = MovementCase::grind;
                grind.clearance = clearance;
                add(JumpKind::grind, underside->name, face, case_airtime(grind, tops.at(face)));
            }
    }
    // Slab boosts rise from the launch onto its step neighbours; a corner jump cancel passes a convex corner of one
    // onto a ledge at or below the feet.
    GenerationContext context;
    context.gate = &gate;
    for (const Face* neighbour : geometry.face(*launch).step_neighbours) {
        const double rise = neighbour->plane - top;
        if (!(f32(.42) < rise && rise <= f32(.6))) continue;
        add(JumpKind::slab_boost, neighbour->name, neighbour->name, 2);
        for (std::int64_t xdir : {-1, 1})
            for (std::int64_t zdir : {-1, 1})
                for (const Corner& corner : convex_corners(*neighbour, xdir, zdir, top))
                    for (const Face* ledge : corner_ledge_faces(context, corner, xdir, top)) {
                        VerticalContact cancel;
                        cancel.movement_case = MovementCase::corner_jump_cancel;
                        cancel.higher_height = neighbour->plane;
                        add(JumpKind::corner_jump_cancel, neighbour->name, ledge->name,
                            case_airtime(cancel, ledge->plane));
                    }
    }
    std::vector<LaunchJump> out;
    for (const auto& [key, airtime] : found)
        out.push_back(LaunchJump{std::get<0>(key), std::get<1>(key), std::get<2>(key), airtime});
    return out;
}

}  // namespace pkc
