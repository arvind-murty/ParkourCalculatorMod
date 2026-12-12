#include "pkc/heuristics/held_ticks.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <tuple>

#include "../envelopes_internal.hpp"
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
    out.fits = out.room > kNaturalFitFactor * out.travel;
    return out;
}

HeldSet held_set(const SceneGeometry& geometry, const std::string& take_off, const std::string& anchor,
                 const AirtimeTable& airtimes, const std::vector<MovementType>& types) {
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
        if (face != &own && face->name != anchor &&
            ((near(own, *face) && joins(own, *face)) || (near(*face, own) && joins(*face, own))))
            out.faces.push_back(face->name);
    for (const std::string& name : out.faces)
        for (HeldJump& jump : jumps_from(geometry.face(name)))
            if (std::find(out.faces.begin(), out.faces.end(), jump.to) != out.faces.end())
                out.jumps.push_back(std::move(jump));
    for (const std::string& from : out.faces)
        for (const std::string& onto : out.faces)
            if (steps_up(geometry.face(from), geometry.face(onto))) out.steps.emplace_back(from, onto);
    return out;
}

namespace {

Strat strat(std::int64_t run_ticks, std::vector<HeldJump> jumps, std::vector<std::string> steps = {}) {
    Strat out;
    out.run_ticks = run_ticks;
    out.steps = std::move(steps);
    out.length = run_ticks;
    for (const HeldJump& jump : jumps) out.length += jump.airtime;
    out.jumps = std::move(jumps);
    return out;
}

// The solve order: length, run ticks, the faces stepped onto, then each jump's airtime, kind, underside or step face,
// and landing face in turn.
bool solved_before(const Strat& a, const Strat& b) {
    if (a.length != b.length) return a.length < b.length;
    if (a.run_ticks != b.run_ticks) return a.run_ticks < b.run_ticks;
    if (a.steps != b.steps) return a.steps < b.steps;
    auto key = [](const HeldJump& j) { return std::make_tuple(j.airtime, j.kind, j.via, j.to); };
    return std::lexicographical_compare(a.jumps.begin(), a.jumps.end(), b.jumps.begin(), b.jumps.end(),
                                        [&](const HeldJump& x, const HeldJump& y) { return key(x) < key(y); });
}

// The shortest chains and step paths of a held set from its root's face, within a horizon.
class Chains {
public:
    Chains(const std::string& root_face, const HeldSet& held, std::int64_t horizon)
        : root_(root_face), held_(held), horizon_(horizon) {
        // The step paths from the root's face, the empty one first: each step goes up onto a held face, so none
        // repeats.
        for (std::size_t i = 0; i < paths_.size(); ++i) {
            const std::string last = end_face(paths_[i]);
            for (const auto& [from, onto] : held.steps)
                if (from == last) {
                    std::vector<std::string> longer = paths_[i];
                    longer.push_back(onto);
                    paths_.push_back(std::move(longer));
                }
        }
    }

    const std::vector<std::vector<std::string>>& paths() const { return paths_; }
    std::string end_face(const std::vector<std::string>& path) const { return path.empty() ? root_ : path.back(); }

    // The first chain in solve order among the shortest of exactly k jumps from `from`, fitting or not.
    const std::optional<Strat>& shortest(const std::string& from, std::size_t k) {
        const auto cached = shortest_.find({from, k});
        if (cached != shortest_.end()) return cached->second;
        std::map<std::string, Strat> best{{from, strat(0, {})}};  // per landing face, its first shortest chain
        for (std::size_t i = 0; i < k && !best.empty(); ++i) {
            std::map<std::string, Strat> next;
            for (const auto& [face, chain] : best)
                for (const HeldJump& jump : held_.jumps) {
                    if (jump.from != face) continue;
                    std::vector<HeldJump> longer = chain.jumps;
                    longer.push_back(jump);
                    Strat candidate = strat(0, std::move(longer));
                    if (candidate.length > horizon_) continue;
                    const auto [it, inserted] = next.emplace(jump.to, candidate);
                    if (!inserted && solved_before(candidate, it->second)) it->second = std::move(candidate);
                }
            best = std::move(next);
        }
        std::optional<Strat> first;
        for (auto& [_, chain] : best)
            if (!first || solved_before(chain, *first)) first = chain;
        return shortest_.emplace(std::make_pair(from, k), std::move(first)).first->second;
    }

    // The run-tick cap of a strat with k - 1 jumps: the length of the shortest strat of k jumps on any path (its
    // steps' run ticks, then the shortest chain from there).
    std::optional<std::int64_t> shortest_strat(std::size_t k) {
        std::optional<std::int64_t> out;
        for (const std::vector<std::string>& path : paths_)
            if (const std::optional<Strat>& chain = shortest(end_face(path), k)) {
                const std::int64_t length = static_cast<std::int64_t>(path.size()) + chain->length;
                if (!out || length < *out) out = length;
            }
        return out;
    }

private:
    std::string root_;
    const HeldSet& held_;
    std::int64_t horizon_;
    std::vector<std::vector<std::string>> paths_{{}};
    std::map<std::pair<std::string, std::size_t>, std::optional<Strat>> shortest_;
};

}  // namespace

StratExtensions strat_extensions(const HeldSet& held, const Strat& prefix, const std::string& face,
                                 const MoveFits& fits, std::int64_t horizon) {
    StratExtensions out;
    if (!prefix.jumps.empty()) {
        // A later move: one jump, no run ticks.
        for (const HeldJump& jump : held.jumps) {
            if (jump.from != face) continue;
            std::vector<HeldJump> jumps = prefix.jumps;
            jumps.push_back(jump);
            Strat found = strat(prefix.run_ticks, std::move(jumps), prefix.steps);
            if (found.length > horizon) continue;
            found.fits = fits(0, jump);
            if (found.fits) {
                out.fitting.push_back(std::move(found));
            } else if (prefix.run_ticks == 0) {
                out.unfit.push_back(std::move(found));
            }
        }
    } else {
        // The first move from the root: run ticks along each step path (at least the steps' own), then no jump or
        // one jump. A jump that does not fit with the fewest run ticks takes no more; run ticks stay below the cap.
        Chains chains(face, held, horizon);
        for (const std::vector<std::string>& path : chains.paths()) {
            const auto steps = static_cast<std::int64_t>(path.size());
            auto grow = [&](const std::optional<HeldJump>& jump) {
                const std::int64_t airtime = jump ? jump->airtime : 0;
                const std::optional<std::int64_t> cap = chains.shortest_strat(jump ? 2 : 1);
                const std::int64_t first = jump || steps > 0 ? steps : 1;
                for (std::int64_t run = first; airtime + run <= horizon; ++run) {
                    if (run > 0 && cap && airtime + run >= *cap) break;
                    Strat found = strat(run, jump ? std::vector<HeldJump>{*jump} : std::vector<HeldJump>{}, path);
                    found.fits = fits(run, jump);
                    if (found.fits) {
                        out.fitting.push_back(std::move(found));
                    } else if (jump && run == first) {
                        if (run == 0) out.unfit.push_back(std::move(found));
                        break;
                    }
                }
            };
            grow(std::nullopt);
            for (const HeldJump& jump : held.jumps)
                if (jump.from == chains.end_face(path)) grow(jump);
        }
    }
    std::stable_sort(out.fitting.begin(), out.fitting.end(), solved_before);
    std::stable_sort(out.unfit.begin(), out.unfit.end(), solved_before);
    return out;
}

std::vector<Strat> strat_list(const std::string& root_face, const HeldSet& held,
                              const std::function<bool(const Strat&)>& fits, std::int64_t horizon) {
    Chains chains(root_face, held, horizon);
    auto shortest = [&](const std::string& from, std::size_t k) -> const std::optional<Strat>& {
        return chains.shortest(from, k);
    };
    const std::vector<std::vector<std::string>>& paths = chains.paths();
    auto end_face = [&](const std::vector<std::string>& path) { return chains.end_face(path); };
    auto shortest_strat = [&](std::size_t k) { return chains.shortest_strat(k); };
    std::vector<Strat> out;
    for (const std::vector<std::string>& path : paths) {
        const auto steps = static_cast<std::int64_t>(path.size());
        // The fitting chains from the path's end with its steps as run ticks, each extended only while it fits.
        std::vector<Strat> chains{strat(steps, {}, path)};
        std::vector<HeldJump> chain;
        std::function<void(const std::string&, std::int64_t)> extend = [&](const std::string& face, std::int64_t length) {
            for (const HeldJump& jump : held.jumps) {
                if (jump.from != face || length + jump.airtime > horizon) continue;
                chain.push_back(jump);
                Strat found = strat(steps, chain, path);
                found.fits = fits(found);
                if (found.fits) {
                    chains.push_back(found);
                    extend(jump.to, found.length);
                }
                chain.pop_back();
            }
        };
        extend(end_face(path), steps);
        // A chain with no run ticks is a strat as it is. Run ticks (the steps' first) before no jumps and before each
        // fitting chain, while shorter than the shortest strat of one more jump.
        for (const Strat& base : chains) {
            if (steps == 0 && !base.jumps.empty()) out.push_back(base);
            const std::optional<std::int64_t> cap = shortest_strat(base.jumps.size() + 1);
            const std::int64_t airtime = base.length - steps;
            for (std::int64_t run = steps == 0 ? 1 : steps;
                 airtime + run <= horizon && (!cap || airtime + run < *cap); ++run) {
                Strat found = strat(run, base.jumps, path);
                found.fits = fits(found);
                if (found.fits) out.push_back(std::move(found));
            }
        }
    }
    std::size_t most = 0;
    for (const Strat& s : out) most = std::max(most, s.jumps.size());
    if (const std::optional<Strat>& one_more = shortest(root_face, most + 1)) {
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
