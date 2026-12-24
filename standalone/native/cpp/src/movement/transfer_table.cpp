#include "pkc/movement/transfer_table.hpp"

#include <cmath>
#include <map>
#include <utility>

#include "pkc/movement/cases.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/vertical.hpp"

namespace pkc {

TransferTable transfer_table(InteractionGate& gate, const Launch& launch) {
    const double top = launch.feet;
    const Scene& scene = gate.scene();
    const SceneGeometry& geometry = gate.geometry();
    const FaceTable& kinds = geometry.reachable(launch);
    std::map<std::string, double> tops;  // every top face's plane
    for (const Face& face : geometry.faces(1, 1)) tops.emplace(face.name, face.plane);
    const double threshold = kVerticalThreshold;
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
    const Face& from = geometry.face(launch.face);
    // The fastest airtime onto each face, kept only within the face table's reach at that airtime.
    auto fastest = [&](std::map<std::string, std::int64_t>& onto, Takeoff takeoff, const std::string& face,
                       std::optional<std::int64_t> airtime) {
        if (!airtime || !within_reach(from, geometry.face(face), takeoff, *airtime)) return;
        const auto [it, inserted] = onto.emplace(face, *airtime);
        if (!inserted && *airtime < it->second) it->second = *airtime;
    };
    // (start kind, via) -> each landing face's fastest airtime.
    std::map<std::pair<StartKind, std::optional<std::string>>, std::map<std::string, std::int64_t>> starts;
    auto add = [&](StartKind kind, const std::optional<std::string>& via, const std::string& face,
                   std::optional<std::int64_t> airtime) {
        fastest(starts[{kind, via}], kind == StartKind::walk_off ? Takeoff::walk_off : Takeoff::jump, face, airtime);
    };
    std::map<std::string, std::int64_t> slab_boosts;  // the ground moves' target faces
    const Trace trace = replay(rest(top), 200, true, {}, {}, threshold);
    for (const std::string& face : kinds.landing)
        add(StartKind::jump, std::nullopt, face, landing(trace, tops.at(face)));
    // A walk-off input starts grounded but off the launch top (the run tick before it carried the player past the
    // edge), so its Y phase already falls: the no-jump replay's first input. From a pretend face the player falls onto
    // the face under it too.
    const Trace fall = replay(rest(top), 200, false, {}, {}, threshold);
    for (const std::string& face : kinds.walk_off)
        if (face != launch.face || !launch.supported)
            add(StartKind::walk_off, std::nullopt, face, landing(fall, tops.at(face)));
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
            add(StartKind::ceiling, underside->name, face, landing(bounced, tops.at(face)));
        const double clearance = plane - top;
        if (0 <= clearance && clearance < f32(.42))
            for (const std::string& face : kinds.landing) {
                VerticalContact grind;
                grind.movement_case = MovementCase::grind;
                grind.clearance = clearance;
                add(StartKind::grind, underside->name, face, case_airtime(grind, tops.at(face)));
            }
    }
    // Slab boosts rise from the launch onto its step neighbours. A corner jump cancel passes a convex corner of one and
    // ends in the air at its jump tick at the take-off height; like a grind, it lands on any landing face its fall
    // reaches. Whether J lies over a face that the two-input landings need (under the underside, past the corner) is
    // generation's to decide: the table keeps the formula's estimate.
    for (const Face* neighbour : from.step_neighbours) {
        const double rise = neighbour->plane - top;
        if (!(f32(.42) < rise && rise <= f32(.6))) continue;
        fastest(slab_boosts, Takeoff::jump, neighbour->name, 2);
        bool cornered = false;
        for (std::int64_t xdir : {-1, 1})
            for (std::int64_t zdir : {-1, 1}) cornered = cornered || !convex_corners(*neighbour, xdir, zdir, top).empty();
        if (!cornered) continue;
        for (const std::string& face : kinds.landing) {
            VerticalContact cancel;
            cancel.movement_case = MovementCase::corner_jump_cancel;
            cancel.higher_height = neighbour->plane;
            add(StartKind::corner_jump_cancel, neighbour->name, face, case_airtime(cancel, tops.at(face)));
        }
    }
    auto on_top = [&](const std::string& face) { return Launch{face, tops.at(face), true}; };
    TransferTable out;
    for (const auto& [key, onto] : starts) {
        if (onto.empty()) continue;
        AirborneStart& start = out.starts.emplace_back(AirborneStart{key.first, key.second, {}});
        for (const auto& [face, airtime] : onto)
            start.endings.push_back(FlightEnding{EndingKind::land, on_top(face), airtime});
    }
    for (const auto& [face, airtime] : slab_boosts)
        out.ground.push_back(GroundMove{GroundKind::slab_boost, on_top(face), airtime});
    return out;
}

}  // namespace pkc
