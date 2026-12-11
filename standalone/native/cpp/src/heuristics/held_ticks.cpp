#include "pkc/heuristics/held_ticks.hpp"

#include <algorithm>
#include <cmath>

#include "../envelopes_internal.hpp"
#include "pkc/heuristics/takeoff.hpp"
#include "pkc/vertical.hpp"

namespace pkc {

NaturalFit natural_fit(const std::vector<double>& point, const std::vector<double>& velocity,
                       const std::vector<Region>& held, const std::vector<NumBox>& anchor_set,
                       const std::vector<double>& magnitudes, const std::vector<double>& frictions) {
    // Flat boxes at y 0: the fit is horizontal.
    std::vector<NumBox> faces, target;
    for (const Region& r : held) faces.push_back({r[0], 0., r[1], r[2], 0., r[3]});
    for (const NumBox& b : anchor_set) target.push_back({b[0], 0., b[2], b[3], 0., b[5]});
    const std::array<double, 3> q = nearest(nearest_set(faces, target), {point[0], 0., point[1]});
    const std::array<double, 3> g = nearest(target, q);
    NaturalFit out;
    out.q = {q[0], q[2]};
    out.g = {g[0], g[2]};
    out.room = std::hypot(q[0] - point[0], q[2] - point[1]);
    const double dx = g[0] - point[0], dz = g[2] - point[1], length = std::hypot(dx, dz);
    const double speed = length > 0. ? (velocity[0] * dx + velocity[1] * dz) / length : 0.;
    out.travel = travel_radii(speed, magnitudes, frictions, 0.).back();
    out.fits = out.room > kSameFaceFitFactor * out.travel;
    return out;
}

HeldSet held_set(const SceneGeometry& geometry, const std::string& take_off, const AirtimeTable& airtimes,
                 const std::vector<MovementType>& types) {
    auto enabled = [&](MovementType type) { return std::find(types.begin(), types.end(), type) != types.end(); };
    auto searched = [&](JumpKind kind) {
        switch (kind) {
        case JumpKind::jump: return enabled(MovementType::normal);
        case JumpKind::ceiling:
        case JumpKind::grind: return enabled(MovementType::ceiling);
        case JumpKind::slab_boost:
        case JumpKind::corner_jump_cancel: return enabled(MovementType::stepping);
        }
        return false;
    };
    // The searched jumps from `from` that reach the face they land on.
    auto jumps_from = [&](const Face& from) {
        std::vector<HeldJump> out;
        for (const LaunchJump& jump : airtimes(from))
            if (searched(jump.kind) && flight_reaches(from, geometry.face(jump.face), jump.airtime))
                out.push_back({from.name, jump.kind, jump.via, jump.face, jump.airtime});
        return out;
    };
    // A step rises at most a step's height onto a step neighbour, as the faster take-off search's step-ups do.
    auto steps_up = [&](const Face& from, const Face& onto) {
        const double rise = onto.plane - from.plane;
        return enabled(MovementType::stepping) && 0 < rise && rise <= kStepHeight &&
               std::find(from.step_neighbours.begin(), from.step_neighbours.end(), &onto) != from.step_neighbours.end();
    };
    auto joins = [&](const Face& from, const Face& onto) {
        if (steps_up(from, onto)) return true;
        for (const HeldJump& jump : jumps_from(from))
            if (jump.to == onto.name && jump.airtime <= kJoinAirtime) return true;
        return false;
    };
    // A face one flight or step from the other, so only those tables are read.
    auto near = [&](const Face& from, const Face& onto) {
        return geometry.reachable(from.name).landing.count(onto.name) > 0 ||
               std::find(from.step_neighbours.begin(), from.step_neighbours.end(), &onto) != from.step_neighbours.end();
    };
    const Face& own = geometry.face(take_off);
    HeldSet out;
    out.faces.push_back(take_off);
    for (const Face* face : geometry.contact_faces(1, 1))
        if (face != &own && ((near(own, *face) && joins(own, *face)) || (near(*face, own) && joins(*face, own))))
            out.faces.push_back(face->name);
    for (const std::string& name : out.faces)
        for (HeldJump& jump : jumps_from(geometry.face(name)))
            if (std::find(out.faces.begin(), out.faces.end(), jump.to) != out.faces.end())
                out.jumps.push_back(std::move(jump));
    return out;
}

StratTicks strat_ticks(std::int64_t run_ticks, const std::vector<std::int64_t>& airtimes) {
    StratTicks out;
    out.grounded.assign(static_cast<std::size_t>(run_ticks), true);
    out.jump.assign(static_cast<std::size_t>(run_ticks), false);
    for (std::int64_t airtime : airtimes)
        for (std::int64_t t = 0; t < airtime; ++t) {
            out.grounded.push_back(t == 0);
            out.jump.push_back(t == 0);
        }
    return out;
}

}  // namespace pkc
