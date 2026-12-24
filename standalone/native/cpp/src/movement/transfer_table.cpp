#include "pkc/movement/transfer_table.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <tuple>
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
    // The trace of a jump with `contact` at input 0 through its landing on height u (its `ticks` the airtime); null
    // when it does not land there.
    auto case_trace = [&](VerticalContact contact, double u) -> std::shared_ptr<const Trace> {
        contact.state = 1;
        contact.direction = -1;
        contact.plane = top;
        std::vector<std::optional<double>> jump(200);
        jump[0] = kJumpVelocity;
        TraceOptions options;
        options.target_top = u;
        options.min_landing_state = 2;
        options.stop_on_landing = true;
        Trace t = trace_ladder_schedule(rest(top), std::vector<bool>(201, false), std::vector<bool>(200, false),
                                        std::vector<bool>(200, false), jump, {contact}, threshold, options);
        if (t.status == TraceStatus::invalid || !t.on_ground.back() || std::fabs(t.position.back() - u) > 1e-8)
            return nullptr;
        return std::make_shared<const Trace>(std::move(t));
    };
    const Face& from = geometry.face(launch.face);
    // A landing's airtime and the trace that found it, whose landing tick is airtime - 1.
    struct Landed {
        std::int64_t airtime;
        std::shared_ptr<const Trace> trace;
    };
    // (start kind, via) -> each landing face's fastest landing, kept only within the face table's reach at its airtime.
    std::map<std::pair<StartKind, std::optional<std::string>>, std::map<std::string, Landed>> starts;
    auto add = [&](StartKind kind, const std::optional<std::string>& via, const std::string& face,
                   const std::shared_ptr<const Trace>& trace, std::optional<std::int64_t> airtime) {
        const Takeoff takeoff = kind == StartKind::walk_off ? Takeoff::walk_off : Takeoff::jump;
        if (!airtime || !within_reach(from, geometry.face(face), takeoff, *airtime)) return;
        const auto [it, inserted] = starts[{kind, via}].emplace(face, Landed{*airtime, trace});
        if (!inserted && *airtime < it->second.airtime) it->second = Landed{*airtime, trace};
    };
    auto add_case = [&](StartKind kind, const std::string& via, const std::string& face, const VerticalContact& c) {
        if (std::shared_ptr<const Trace> t = case_trace(c, tops.at(face))) add(kind, via, face, t, t->ticks);
    };
    std::vector<GroundMove> ground;
    const auto trace = std::make_shared<const Trace>(replay(rest(top), 200, true, {}, {}, threshold));
    for (const std::string& face : kinds.landing)
        add(StartKind::jump, std::nullopt, face, trace, landing(*trace, tops.at(face)));
    // A walk-off input starts grounded but off the launch top (the run tick before it carried the player past the
    // edge), so its Y phase already falls: the no-jump replay's first input. From a pretend face the player falls onto
    // the face under it too.
    const auto fall = std::make_shared<const Trace>(replay(rest(top), 200, false, {}, {}, threshold));
    for (const std::string& face : kinds.walk_off)
        if (face != launch.face || !launch.supported)
            add(StartKind::walk_off, std::nullopt, face, fall, landing(*fall, tops.at(face)));
    const std::vector<const Face*> undersides =
        scene.ceiling_hits.value_or(true) ? geometry.contact_faces(1, -1) : std::vector<const Face*>{};
    for (const Face* underside : undersides) {
        if (!kinds.ceiling.count(underside->name)) continue;
        const double plane = underside->plane;
        // The jump meets the underside on its hit input (a grind's is the jump input), within reach then.
        const std::optional<std::int64_t> hit = first_rise(*trace, plane);
        if (!hit || !within_reach(from, *underside, Takeoff::jump, *hit + 1)) continue;
        VerticalContact contact;
        contact.state = *hit + 1;
        contact.plane = plane;
        contact.direction = 1;
        const auto bounced = std::make_shared<const Trace>(replay(rest(top), 200, true, {contact}, {}, threshold));
        for (const std::string& face : kinds.landing)
            add(StartKind::ceiling, underside->name, face, bounced, landing(*bounced, tops.at(face)));
        const double clearance = plane - top;
        if (0 <= clearance && clearance < f32(.42))
            for (const std::string& face : kinds.landing) {
                VerticalContact grind;
                grind.movement_case = MovementCase::grind;
                grind.clearance = clearance;
                add_case(StartKind::grind, underside->name, face, grind);
            }
    }
    auto on_top = [&](const std::string& face) { return Launch{face, tops.at(face), true}; };
    auto cornered = [](const Face& face, double y) {
        for (std::int64_t xdir : {-1, 1})
            for (std::int64_t zdir : {-1, 1})
                if (!convex_corners(face, xdir, zdir, y).empty()) return true;
        return false;
    };
    // Ground steps rise from the launch face (or a pretend face over it) onto its step neighbours: a normal step by at
    // most 0.6, a slab boost by more than 0.42 too. A corner jump cancel passes a convex corner of one and ends in the
    // air at its jump tick at the take-off height; like a grind, it lands on any landing face its fall reaches. Whether
    // J lies over a face that the two-input landings need (under the underside, past the corner) is generation's to
    // decide: the table keeps the formula's estimate.
    for (const Face* neighbour : from.step_neighbours) {
        const double rise = neighbour->plane - top;
        if (!(0 < rise && rise <= f32(.6))) continue;
        ground.push_back(GroundMove{GroundKind::step, on_top(neighbour->name), 1});
        if (!(f32(.42) < rise)) continue;
        if (within_reach(from, *neighbour, Takeoff::jump, 2))
            ground.push_back(GroundMove{GroundKind::slab_boost, on_top(neighbour->name), 2});
        if (!cornered(*neighbour, top)) continue;
        for (const std::string& face : kinds.landing) {
            VerticalContact cancel;
            cancel.movement_case = MovementCase::corner_jump_cancel;
            cancel.higher_height = neighbour->plane;
            add_case(StartKind::corner_jump_cancel, neighbour->name, face, cancel);
        }
    }
    // A blip-family ending from each landing on a lower face A: on its landing tick L (on the trace that found the
    // landing) the player steps onto, or past a corner of, each step neighbour N of A above it, wherever the case's own
    // vertical rule holds at L (vertical_step, as the replay applies it there). The landing's reach is its reach.
    auto blips = [&](const std::string& lower_name, const Landed& landed, std::vector<FlightEnding>& endings) {
        const Face& lower = geometry.face(lower_name);
        const Trace& t = *landed.trace;
        const std::int64_t L = landed.airtime - 1;
        const double y = t.position.at(static_cast<std::size_t>(L));
        for (const Face* higher : lower.step_neighbours) {
            if (higher->plane <= lower.plane) continue;
            const bool has_corner = cornered(*higher, y);
            for (const auto& [c, kind] : {std::pair{MovementCase::blip, EndingKind::blip},
                                          {MovementCase::blip_up, EndingKind::blip_up},
                                          {MovementCase::corner_blip, EndingKind::corner_blip},
                                          {MovementCase::corner_blip_up, EndingKind::corner_blip_up}}) {
                if ((c == MovementCase::corner_blip || c == MovementCase::corner_blip_up) && !has_corner) continue;
                VerticalContact contact;
                contact.movement_case = c;
                contact.plane = c == MovementCase::blip ? higher->plane : y;
                contact.lower_height = lower.plane;
                contact.higher_height = higher->plane;
                contact.state = L + 1;
                contact.direction = -1;
                const auto n = static_cast<std::size_t>(L + 1);
                const StepResult step = vertical_step(vertical_rows({contact}), std::vector<std::optional<double>>(n),
                                                      std::vector<bool>(n, false), threshold, L, y,
                                                      t.velocity.at(n - 1), false, t.on_ground.at(n - 1), 0, nullptr);
                if (step.failed) continue;
                const Launch target = c == MovementCase::blip
                                          ? on_top(higher->name)
                                          : retained_launch(c, higher->name, lower.name, y).value();
                endings.push_back(FlightEnding{kind, lower.name, higher->name, target, landed.airtime});
            }
        }
    };
    TransferTable out;
    for (const auto& [key, onto] : starts) {
        if (onto.empty()) continue;
        AirborneStart& start = out.starts.emplace_back(AirborneStart{key.first, key.second, {}});
        for (const auto& [face, landed] : onto) {
            start.endings.push_back(FlightEnding{EndingKind::land, std::nullopt, std::nullopt, on_top(face),
                                                 landed.airtime});
            blips(face, landed, start.endings);
        }
        std::sort(start.endings.begin(), start.endings.end(), [](const FlightEnding& a, const FlightEnding& b) {
            return std::tie(a.kind, a.via, a.higher, a.target) < std::tie(b.kind, b.via, b.higher, b.target);
        });
    }
    std::sort(ground.begin(), ground.end(), [](const GroundMove& a, const GroundMove& b) {
        return std::tie(a.kind, a.target) < std::tie(b.kind, b.target);
    });
    out.ground = std::move(ground);
    return out;
}

}  // namespace pkc
