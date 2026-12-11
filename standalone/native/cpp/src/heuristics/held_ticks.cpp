#include "pkc/heuristics/held_ticks.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <tuple>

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

namespace {

Strat strat(std::int64_t run_ticks, std::vector<HeldJump> jumps) {
    Strat out;
    out.run_ticks = run_ticks;
    out.length = run_ticks;
    for (const HeldJump& jump : jumps) out.length += jump.airtime;
    out.jumps = std::move(jumps);
    return out;
}

// The solve order: length, run ticks, then each jump's airtime, kind, underside or step face, and landing face in turn.
bool solved_before(const Strat& a, const Strat& b) {
    if (a.length != b.length) return a.length < b.length;
    if (a.run_ticks != b.run_ticks) return a.run_ticks < b.run_ticks;
    auto key = [](const HeldJump& j) { return std::make_tuple(j.airtime, j.kind, j.via, j.to); };
    return std::lexicographical_compare(a.jumps.begin(), a.jumps.end(), b.jumps.begin(), b.jumps.end(),
                                        [&](const HeldJump& x, const HeldJump& y) { return key(x) < key(y); });
}

}  // namespace

std::vector<Strat> strat_list(const std::string& root_face, const HeldSet& held,
                              const std::function<bool(const Strat&)>& fits, std::int64_t horizon) {
    // The first chain in solve order among the shortest of exactly k jumps from the root's face, fitting or not.
    std::map<std::size_t, std::optional<Strat>> shortest_cache;
    auto shortest = [&](std::size_t k) -> const std::optional<Strat>& {
        const auto cached = shortest_cache.find(k);
        if (cached != shortest_cache.end()) return cached->second;
        std::map<std::string, Strat> best{{root_face, strat(0, {})}};  // per landing face, its first shortest chain
        for (std::size_t i = 0; i < k && !best.empty(); ++i) {
            std::map<std::string, Strat> next;
            for (const auto& [face, chain] : best)
                for (const HeldJump& jump : held.jumps) {
                    if (jump.from != face) continue;
                    std::vector<HeldJump> longer = chain.jumps;
                    longer.push_back(jump);
                    Strat candidate = strat(0, std::move(longer));
                    if (candidate.length > horizon) continue;
                    const auto [it, inserted] = next.emplace(jump.to, candidate);
                    if (!inserted && solved_before(candidate, it->second)) it->second = std::move(candidate);
                }
            best = std::move(next);
        }
        std::optional<Strat> first;
        for (auto& [_, chain] : best)
            if (!first || solved_before(chain, *first)) first = chain;
        return shortest_cache.emplace(k, std::move(first)).first->second;
    };
    std::vector<Strat> out;
    // The fitting chains, each extended only while it fits.
    std::vector<HeldJump> chain;
    std::function<void(const std::string&, std::int64_t)> extend = [&](const std::string& face, std::int64_t length) {
        for (const HeldJump& jump : held.jumps) {
            if (jump.from != face || length + jump.airtime > horizon) continue;
            chain.push_back(jump);
            Strat found = strat(0, chain);
            found.fits = fits(found);
            if (found.fits) {
                out.push_back(found);
                extend(jump.to, found.length);
            }
            chain.pop_back();
        }
    };
    extend(root_face, 0);
    // Run ticks before no jumps and before each fitting chain, while shorter than the shortest chain of one more jump.
    std::vector<Strat> chains{strat(0, {})};
    chains.insert(chains.end(), out.begin(), out.end());
    for (const Strat& base : chains) {
        const std::optional<Strat>& cap = shortest(base.jumps.size() + 1);
        for (std::int64_t run = 1; base.length + run <= horizon && (!cap || base.length + run < cap->length); ++run) {
            Strat found = strat(run, base.jumps);
            found.fits = fits(found);
            if (found.fits) out.push_back(std::move(found));
        }
    }
    std::size_t most = 0;
    for (const Strat& s : out) most = std::max(most, s.jumps.size());
    if (const std::optional<Strat>& one_more = shortest(most + 1)) {
        Strat found = *one_more;
        found.fits = fits(found);
        found.end = !found.fits;
        out.push_back(std::move(found));
    }
    std::stable_sort(out.begin(), out.end(), solved_before);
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
