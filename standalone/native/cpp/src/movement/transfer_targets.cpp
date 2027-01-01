#include "pkc/movement/transfer_targets.hpp"

#include <algorithm>
#include <tuple>
#include <utility>
#include <vector>

#include "pkc/movement/cases.hpp"
#include "pkc/movement/normal.hpp"
#include "transfer_outline.hpp"
#include "transfer_variants.hpp"
#include "travel.hpp"

namespace pkc {
namespace {

// Where the variants of a start or an ending hold the player: only that decides whether two of them pair (transfer_table's
// `paired`), not their rows.
using Options = std::vector<HeldRegions>;

Options options_of(const std::vector<JudgedVariant>& variants) {
    Options out = held_by(variants);
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

HeldRegions later(HeldRegions held, std::int64_t ticks) {
    for (auto& [state, region] : held) state += ticks;
    return held;
}

const Reach kAnyReach;

}  // namespace

// Large faces have hundreds of rectangles and are asked at every height over them, so everything by rectangle is made once.
// States count from the first input, or from the landing tick for a blip's ending.
struct TransferTargets::Known {
    // From a launch face to every other: the rounded rule measures to a face's cover, the exact one to its rectangles.
    struct Distances {
        std::map<const Face*, std::pair<double, double>> to;  // cover, rectangles
    };

    const Scene& scene;
    const SceneGeometry& geometry;
    const std::vector<const Face*> undersides;
    TransferTraces traces;

    explicit Known(const Scene& of)
        : scene(of), geometry(scene_geometry(of)),
          undersides(of.ceiling_hits.value_or(true) ? geometry.contact_faces(1, -1) : std::vector<const Face*>{}) {}

    const Distances& distances(const Face& from) {
        const auto [known, fresh] = distances_.try_emplace(&from);
        if (fresh)
            for (const std::vector<const Face*>* faces : {&geometry.contact_faces(1, 1), &undersides})
                for (const Face* face : *faces)
                    known->second.to.emplace(face, std::pair{gap(from.regions, face->cover), gap(from.regions, face->regions)});
        return known->second;
    }
    const TopsAbove& above(const Face& lower) {
        const auto [known, fresh] = above_.try_emplace(&lower);
        if (fresh) known->second = tops_above(lower);
        return known->second;
    }
    double same_sides(const Face& face, double y) { return sides_.try_emplace(&face, face).first->second.same_as(y); }

    // Each rectangle, for a landing or a ceiling hit.
    const Options& rectangles(const Face& face) {
        const auto [known, fresh] = rectangles_.try_emplace(&face);
        if (fresh) known->second = options_of(contact_rectangles(face, 0, kAnyReach));
        return known->second;
    }
    const Options& ways_in(const Face& face, double y) {
        const auto [known, fresh] = ways_in_.try_emplace({&face, same_sides(face, y)});
        if (fresh) known->second = options_of(entered(face, y, 0, "", After::top, kAnyReach));
        return known->second;
    }
    // For a step and a slab boost, which any block's side starts, also that of a lower one that covers the top's (transfer_table's
    // `step_variants`): by edge, whatever the feet's height.
    const Options& steps_onto(const Face& face) {
        const auto [known, fresh] = steps_onto_.try_emplace(&face);
        if (fresh) known->second = options_of(entered_by_edge(face, std::nullopt, 0, "", kAnyReach));
        return known->second;
    }
    const Options& corners(const Face& face, double y) {
        const auto [known, fresh] = corners_.try_emplace({&face, same_sides(face, y)});
        if (fresh) known->second = options_of(cornered_rows(face, y, 0));
        return known->second;
    }
    const Options& ways_off(const Face& face) {
        const auto [known, fresh] = ways_off_.try_emplace(&face);
        if (fresh) known->second = options_of(ways_off_launch(face, true));
        return known->second;
    }
    // Only those a player leaving with `fastest` can make: a large floor has far more rectangles than are near the higher face.
    // Counted from the first input their tick is a jump's own, the farthest of any.
    const Options& blip_ends(const Face& lower, const Face& higher, double y, bool corner, double fastest) {
        const auto [known, fresh] = blip_ends_.try_emplace(std::make_tuple(&lower, &higher, same_sides(higher, y), corner, fastest));
        if (fresh) {
            Options& ends = known->second;
            ends = options_of(off_landings(blip_landings(lower, 0, kAnyReach),
                                           corner ? cornered_rows(higher, y, 0) : entered(higher, y, 0, "", After::top, kAnyReach), kAnyReach));
            const Travel jumps(fastest, true);
            ends.erase(std::remove_if(ends.begin(), ends.end(), [&](const HeldRegions& held) { return !jumps.all_along(held); }), ends.end());
        }
        return known->second;
    }

private:
    std::map<const Face*, Distances> distances_;
    std::map<const Face*, TopsAbove> above_;
    std::map<const Face*, SideHeights> sides_;
    std::map<std::pair<const Face*, double>, Options> ways_in_, corners_;
    std::map<const Face*, Options> rectangles_, ways_off_, steps_onto_;
    std::map<std::tuple<const Face*, const Face*, double, bool, double>, Options> blip_ends_;
};

namespace {

// Where a transfer ends, before it needs a name.
struct End {
    const Face* face;
    double feet;
    bool supported;
    bool operator<(const End& o) const { return std::tie(face, feet, supported) < std::tie(o.face, o.feet, o.supported); }
};

}  // namespace

TransferTargets::TransferTargets(const Scene& scene) : known_(std::make_unique<Known>(scene)) {}
TransferTargets::~TransferTargets() = default;

std::map<Launch, std::int64_t> TransferTargets::of(const Launch& launch, double fastest) {
    Known& known = *known_;
    const Face& from = known.geometry.face(launch.face);
    const double top = launch.feet;
    const Travel jumps(fastest, true), walks(fastest, false);
    const Known::Distances& distances = known.distances(from);
    std::map<End, std::int64_t> found;
    const auto sooner = [&](const End& end, std::int64_t ticks) {
        const auto there = found.find(end);
        return there == found.end() || ticks < there->second;
    };
    const auto near_enough = [&](const Face& face, const Travel& travel, std::int64_t state) {
        return distances.to.at(&face).second <= travel.most(kBeforeStart, state);
    };

    // FaceTable's kinds by the distances known.
    NearFaces near;
    near.within = [&](const Face& face, Takeoff takeoff, std::int64_t airtime) {
        return distances.to.at(&face).first <= reach_radius(takeoff, airtime);
    };
    near.cornered = [&](const Face& face, double y) { return !known.corners(face, y).empty(); };
    const auto after_descent = [&](const Face& face, bool jumping) {  // a plain landing's airtime
        const std::optional<std::int64_t> t = first_descent(*known.geometry.free_trace(top, jumping), face.plane);
        return t ? std::optional<std::int64_t>(*t + 1) : t;
    };
    std::map<std::pair<double, bool>, std::optional<std::int64_t>> airtimes;  // by height and whether it jumps
    const auto lands = [&](const Face& face, bool jumping) {
        const auto [airtime, fresh] = airtimes.try_emplace({face.plane, jumping});
        if (fresh) airtime->second = after_descent(face, jumping);
        return airtime->second && near.within(face, jumping ? Takeoff::jump : Takeoff::walk_off, *airtime->second);
    };
    for (const Face* face : known.geometry.contact_faces(1, 1)) {
        if (face->plane <= top + jump_rise() && lands(*face, true)) near.landing.push_back(face);
        if (face->plane <= top && lands(*face, false)) near.walk_off.push_back(face);
    }
    for (const Face* underside : known.undersides)
        if (top <= underside->plane) near.ceiling.push_back(underside);

    const TransferOutline outline = outline_transfers(known.geometry, launch, near, known.traces);
    // The starts by ceilings, grinds or corners at one height take the same flights: one start, with the options of them all.
    std::vector<std::pair<const StartOutline*, Options>> starts;
    std::map<std::pair<StartKind, double>, std::size_t> alike;
    for (const StartOutline& start : outline.starts) {
        const Travel& travel = start.kind == StartKind::walk_off ? walks : jumps;
        Options options{{}};  // where the start holds the player
        if (start.kind == StartKind::walk_off && launch.supported) options = known.ways_off(from);
        if (start.kind == StartKind::ceiling) {
            if (!near_enough(*start.via, travel, start.hit.value())) continue;
            options = known.rectangles(*start.via);
            for (HeldRegions& held : options) held = later(std::move(held), start.hit.value());
        }
        if (start.kind == StartKind::grind) options = known.ways_in(*start.via, start.via->plane);
        if (start.kind == StartKind::slab_boost) options = known.steps_onto(*start.via);
        if (start.kind == StartKind::corner_jump_cancel) options = known.corners(*start.via, top);
        options.erase(std::remove_if(options.begin(), options.end(), [&](const HeldRegions& held) {
            return !travel.from_launch(from, held) || !travel.all_along(held);
        }), options.end());
        if (options.empty()) continue;
        if (start.via && start.kind != StartKind::slab_boost) {  // a boost lands on its own face only
            const auto [same, fresh] = alike.try_emplace({start.kind, start.via->plane}, starts.size());
            if (!fresh) {
                Options& all = starts[same->second].second;
                all.insert(all.end(), options.begin(), options.end());
                continue;
            }
        }
        starts.push_back({&start, std::move(options)});
    }
    for (const auto& [outlined, options_there] : starts) {
        const StartOutline& start = *outlined;
        const Options& options = options_there;  // a lambda can't take a structured binding
        const Travel& travel = start.kind == StartKind::walk_off ? walks : jumps;
        // Whether some option pairs with one of `ends`, whose states count from `state`.
        const auto reaches = [&](const Options& ends, std::int64_t state) {
            return std::any_of(ends.begin(), ends.end(), [&](const HeldRegions& any) {
                const HeldRegions end = later(any, state);
                return travel.from_launch(from, end) && std::any_of(options.begin(), options.end(), [&](const HeldRegions& held) {
                    return hold_together(held, end) && travel.all_along(held_by_both(held, end));
                });
            });
        };
        for (const auto& [face, landed] : start.landings) {
            const std::int64_t ticks = landed.airtime, landing = ticks - 1;
            if (!near_enough(*face, travel, landing)) continue;
            const End on{face, face->plane, true};
            if (start.kind != StartKind::slab_boost && sooner(on, ticks) &&  // a slab boost's landing is its ground move
                reaches(known.rectangles(*face), landing))
                found[on] = ticks;
            for (const BlipOutline& blip : outline_blips(*face, known.above(*face), landed, known.traces))
                for (const Face* higher : *blip.higher) {
                    const End end{blip.over_higher ? higher : face, blip.feet, blip.supported};
                    if (!sooner(end, ticks)) continue;
                    const bool corner = blip.kind == EndingKind::corner_blip || blip.kind == EndingKind::corner_blip_up;
                    const double y = landed.trace->position.at(static_cast<std::size_t>(landing));
                    if (reaches(known.blip_ends(*face, *higher, y, corner, fastest), landing)) found[end] = ticks;
                }
        }
    }
    for (const auto& [kind, onto] : outline.ground) {
        const bool boost = kind == GroundKind::slab_boost, over = kind == GroundKind::step_over;
        const Travel& travel = boost ? jumps : walks;
        const End end{onto, over ? top : onto->plane, !over};
        const std::int64_t ticks = boost ? 2 : 1;
        if (!sooner(end, ticks)) continue;
        // On its first input's state it is beside the face it steps onto, and off the launch too when it doesn't rise.
        const Options beside = kind == GroundKind::level_step || over ? known.ways_off(from) : Options{{}};
        const Options& in = over ? known.ways_in(*onto, top) : known.steps_onto(*onto);
        if (std::any_of(in.begin(), in.end(), [&](const HeldRegions& held) {
                return travel.from_launch(from, held) && std::any_of(beside.begin(), beside.end(), [&](const HeldRegions& way) {
                    return hold_together(way, held) && travel.all_along(held_by_both(way, held));
                });
            }))
            found[end] = ticks;
    }
    if (launch.supported) found[{&from, top, true}] = 1;  // its run tick

    std::map<Launch, std::int64_t> out;
    for (const auto& [end, ticks] : found) out.emplace(Launch{end.face->name, end.feet, end.supported}, ticks);
    return out;
}

}  // namespace pkc
