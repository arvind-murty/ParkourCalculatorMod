#include "transfer_outline.hpp"

#include <cmath>
#include <string>

#include "pkc/movement/cases.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

constexpr std::int64_t kLongest = 200;  // inputs of a trace

}  // namespace

const TransferTraces::Shared& TransferTraces::bounced(double feet, const VerticalContact& ceiling) {
    Shared& out = bounced_[{feet, ceiling.plane}];
    if (!out)
        out = std::make_shared<const Trace>(replay(rest_state(feet), kLongest, true, {ceiling}, {}, kVerticalThreshold));
    return out;
}

const TransferTraces::Shared& TransferTraces::cased(double feet, const VerticalContact& start, double onto) {
    const auto [known, fresh] = cased_.try_emplace(
        std::make_tuple(feet, static_cast<int>(start.movement_case.value()), start.clearance.value_or(-1.), start.higher_height.value_or(-1.), onto));
    if (!fresh) return known->second;
    const auto n = static_cast<std::size_t>(kLongest);
    std::vector<std::optional<double>> jump(n);
    jump[0] = kJumpVelocity;
    TraceOptions options;
    options.target_top = onto;
    options.min_landing_state = 2;
    options.stop_on_landing = true;
    Trace t = trace_ladder_schedule(rest_state(feet), std::vector<bool>(n + 1, false), std::vector<bool>(n, false),
                                    std::vector<bool>(n, false), jump, {start}, kVerticalThreshold, options);
    if (t.status != TraceStatus::invalid && t.on_ground.back() && std::fabs(t.position.back() - onto) <= 1e-8)
        known->second = std::make_shared<const Trace>(std::move(t));
    return known->second;
}

const TransferTraces::Shared& TransferTraces::boosted(double feet, const VerticalContact& start) {
    Shared& out = boosted_[{feet, start.plane}];
    if (!out)
        out = std::make_shared<const Trace>(
            replay(rest_state(feet), 2, true, {start, VerticalContact{2, -1, start.plane}}, {}, kVerticalThreshold));
    return out;
}

bool TransferTraces::blips(const Trace& trace, std::int64_t landing, const VerticalContact& contact) {
    const auto n = static_cast<std::size_t>(landing + 1);
    const double y = trace.position.at(n - 1), velocity = trace.velocity.at(n - 1);
    const bool grounded = trace.on_ground.at(n - 1);
    const auto [known, fresh] =
        blips_.try_emplace(std::make_tuple(y, velocity, grounded, static_cast<int>(contact.movement_case.value()),
                                           contact.lower_height.value(), contact.higher_height.value()));
    if (fresh)
        known->second = !vertical_step(vertical_rows({contact}), std::vector<std::optional<double>>(n),
                                       std::vector<bool>(n, false), kVerticalThreshold, landing, y, velocity, false,
                                       grounded, 0, nullptr).failed;
    return known->second;
}

NearFaces near_faces(const Scene& scene, const SceneGeometry& geometry, const Launch& launch) {
    const FaceTable& kinds = geometry.reachable(launch);
    const Face& from = geometry.face(launch.face);
    NearFaces out;
    for (const std::string& name : kinds.landing) out.landing.push_back(&geometry.face(name));
    for (const std::string& name : kinds.walk_off) out.walk_off.push_back(&geometry.face(name));
    if (scene.ceiling_hits.value_or(true))
        for (const Face* underside : geometry.contact_faces(1, -1))
            if (kinds.ceiling.count(underside->name)) out.ceiling.push_back(underside);
    out.within = [&from](const Face& face, Takeoff takeoff, std::int64_t airtime) { return within_reach(from, face, takeoff, airtime); };
    out.cornered = [](const Face& face, double y) {
        for (std::int64_t x : {-1, 1})
            for (std::int64_t z : {-1, 1})
                if (!convex_corners(face, x, z, y).empty()) return true;
        return false;
    };
    return out;
}

VerticalContact case_contact(MovementCase movement_case, double feet) {
    VerticalContact out;
    out.movement_case = movement_case;
    out.state = 1;
    out.direction = -1;
    out.plane = feet;
    return out;
}

TransferOutline outline_transfers(const SceneGeometry& geometry, const Launch& launch, const NearFaces& near, TransferTraces& traces) {
    using Shared = TransferTraces::Shared;
    const double top = launch.feet;
    const Face& from = geometry.face(launch.face);
    TransferOutline out;
    // The start's landings among `faces` by one trace, each on the tick after its first descent through the face's height.
    const auto land = [&](StartOutline& start, const std::vector<const Face*>& faces, const Shared& trace) {
        const Takeoff takeoff = start.kind == StartKind::walk_off ? Takeoff::walk_off : Takeoff::jump;
        std::map<double, std::optional<std::int64_t>> descents;  // by height
        for (const Face* face : faces) {
            const auto [descent, fresh] = descents.try_emplace(face->plane);
            if (fresh) descent->second = first_descent(*trace, face->plane);
            if (descent->second && near.within(*face, takeoff, *descent->second + 1))
                start.landings.push_back({face, {*descent->second + 1, trace}});
        }
    };
    const auto add_case = [&](StartKind kind, const Face* via, const VerticalContact& contact) {
        StartOutline start{kind, via, std::nullopt, {contact}, {}};
        for (const Face* face : near.landing)
            if (const Shared& trace = traces.cased(top, contact, face->plane); trace && near.within(*face, Takeoff::jump, trace->ticks))
                start.landings.push_back({face, {trace->ticks, trace}});
        out.starts.push_back(std::move(start));
    };

    const Shared& jump = geometry.free_trace(top, true);
    StartOutline plain;
    land(plain, near.landing, jump);
    out.starts.push_back(std::move(plain));
    // A walk-off input starts grounded but off the launch top (the run tick before it carried the player past the edge), so
    // its Y phase already falls: the no-jump replay's first input. From a pretend face the player falls onto the face under
    // it too.
    std::vector<const Face*> below;
    for (const Face* face : near.walk_off)
        if (face != &from || !launch.supported) below.push_back(face);
    StartOutline walk_off{StartKind::walk_off, nullptr, std::nullopt, {}, {}};
    land(walk_off, below, geometry.free_trace(top, false));
    out.starts.push_back(std::move(walk_off));

    for (const Face* underside : near.ceiling) {
        // The jump meets the underside on its hit input, within reach then.
        const std::optional<std::int64_t> hit = first_rise(*jump, underside->plane);
        if (hit && near.within(*underside, Takeoff::jump, *hit + 1)) {
            VerticalContact contact;
            contact.state = *hit + 1;
            contact.plane = underside->plane;
            contact.direction = 1;
            StartOutline ceiling{StartKind::ceiling, underside, hit, {contact}, {}};
            land(ceiling, near.landing, traces.bounced(top, contact));
            out.starts.push_back(std::move(ceiling));
        }
        const double clearance = underside->plane - top;
        if (!(0 <= clearance && clearance < f32(.42)) || !near.within(*underside, Takeoff::jump, kGrindAirtime)) continue;
        VerticalContact grind = case_contact(MovementCase::grind, top);
        grind.clearance = clearance;
        add_case(StartKind::grind, underside, grind);
    }
    // Ground steps rise from the launch face (or a pretend face over it) onto its step neighbours: a normal step by at
    // most 0.6, a slab boost by more than 0.42 too. A level step and a step over do not rise; they start off the launch
    // face too, by a way off it: from over the launch the player only walks on. A corner jump cancel passes a convex
    // corner of one and ends in the air at its jump tick at the take-off height; like a grind, it lands on any landing
    // face its fall reaches.
    for (const Face* neighbour : from.step_neighbours) {
        const double rise = neighbour->plane - top;
        if (rise <= 0 && launch.supported)  // a neighbour is lower by less than kRestFall
            out.ground.push_back({rise == 0 ? GroundKind::level_step : GroundKind::step_over, neighbour});
        if (!(0 < rise && rise <= f32(.6))) continue;
        out.ground.push_back({GroundKind::step, neighbour});
        if (!(f32(.42) < rise)) continue;
        if (near.within(*neighbour, Takeoff::jump, 2)) {
            out.ground.push_back({GroundKind::slab_boost, neighbour});
            // Its landing tick on the neighbour can step up again: an airborne start with that one landing, for its
            // blip-family endings.
            VerticalContact boost = case_contact(MovementCase::slab_boost, top);
            boost.plane = neighbour->plane;
            out.starts.push_back({StartKind::slab_boost, neighbour, std::nullopt, {boost}, {{neighbour, {2, traces.boosted(top, boost)}}}});
        }
        if (!near.cornered(*neighbour, top)) continue;
        VerticalContact cancel = case_contact(MovementCase::corner_jump_cancel, top);
        cancel.higher_height = neighbour->plane;
        add_case(StartKind::corner_jump_cancel, neighbour, cancel);
    }
    return out;
}

TopsAbove tops_above(const Face& lower) {
    TopsAbove out;
    for (const Face* face : lower.step_neighbours)
        if (face->plane > lower.plane) out[face->plane].push_back(face);
    return out;
}

std::vector<BlipOutline> outline_blips(const Face& lower, const TopsAbove& above, const Landed& landed, TransferTraces& traces) {
    const std::int64_t landing = landed.airtime - 1;
    const double y = landed.trace->position.at(static_cast<std::size_t>(landing));
    std::vector<BlipOutline> out;
    for (const auto& [plane, higher] : above)
        for (const auto& [movement_case, kind] : {std::pair{MovementCase::blip, EndingKind::blip},
                                                  {MovementCase::blip_up, EndingKind::blip_up},
                                                  {MovementCase::corner_blip, EndingKind::corner_blip},
                                                  {MovementCase::corner_blip_up, EndingKind::corner_blip_up}}) {
            VerticalContact contact = case_contact(movement_case, y);
            if (movement_case == MovementCase::blip) contact.plane = plane;
            contact.lower_height = lower.plane;
            contact.higher_height = plane;
            contact.state = landing + 1;
            if (!traces.blips(*landed.trace, landing, contact)) continue;
            const std::optional<Launch> pretend = retained_launch(movement_case, "higher", "lower", y);
            out.push_back({kind, contact, &higher, !pretend || pretend->face == "higher", !pretend, contact.plane});
        }
    return out;
}

}  // namespace pkc
