#include "pkc/movement/transfer_table.hpp"

#include <algorithm>
#include <map>
#include <memory>
#include <tuple>
#include <utility>

#include "../schema.hpp"
#include "pkc/movement/cases.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/vertical.hpp"
#include "transfer_outline.hpp"
#include "transfer_variants.hpp"

namespace pkc {
namespace {

std::vector<TransferVariant> listed(const std::vector<JudgedVariant>& variants) {
    return std::vector<TransferVariant>(variants.begin(), variants.end());
}

// An ending variant with the start variants it pairs with: those whose rows hold together with its own (`held`, the
// starts' held_by; no state where the joined rows bound no region) and are in reach with them, each in its landing group
// against its first rectangle (leave_class over the start's crossing, launched from `from`; side with no crossing). None
// when no start variant pairs with it: generation never completes it.
std::optional<EndingVariant> paired(const Face& from, const std::vector<JudgedVariant>& starts,
                                    const std::vector<HeldRegions>& held, const JudgedVariant& ending, const Reach& reach) {
    EndingVariant out{static_cast<const TransferVariant&>(ending), {}, {}, {}};
    const HeldRegions own = held_regions(ending.rows);
    if (!reach.from_launch(own)) return std::nullopt;
    for (std::size_t i = 0; i < starts.size(); ++i) {
        if (!hold_together(held[i], own) || !reach.all_along(held[i], own)) continue;
        const std::vector<SideBound>& crossed = starts[i].crossed;
        const LeaveClass c =
            crossed.empty() ? LeaveClass::side : leave_class(from, crossed, crossed, ending.first.value());
        (c == LeaveClass::forward ? out.forward : c == LeaveClass::side ? out.side : out.backward).push_back(i);
    }
    if (out.forward.empty() && out.side.empty() && out.backward.empty()) return std::nullopt;
    return out;
}

// The start's variants some ending variant pairs with, the indices renumbered; a start variant no ending lists is
// never completed.
void keep_paired(AirborneStart& start, const std::vector<JudgedVariant>& variants) {
    std::vector<bool> used(variants.size(), false);
    for (const FlightEnding& ending : start.endings)
        for (const EndingVariant& variant : ending.variants)
            for (const std::vector<std::size_t>* list : {&variant.forward, &variant.side, &variant.backward})
                for (std::size_t i : *list) used[i] = true;
    std::vector<std::size_t> renumbered(variants.size());
    start.variants.clear();
    for (std::size_t i = 0; i < variants.size(); ++i) {
        renumbered[i] = start.variants.size();
        if (used[i]) start.variants.push_back(variants[i]);
    }
    for (FlightEnding& ending : start.endings)
        for (EndingVariant& variant : ending.variants)
            for (std::vector<std::size_t>* list : {&variant.forward, &variant.side, &variant.backward})
                for (std::size_t& i : *list) i = renumbered[i];
}

class Builder {
public:
    // Within `limits` (null: everything), each airborne start given to `take`.
    Builder(const Scene& scene, const SceneGeometry& geometry, const Launch& launch, const TransferReach* limits)
        : geometry_(geometry), launch_(launch), top_(launch.feet), from_(geometry.face(launch.face)), jumps_{limits, true},
          walks_{limits, false}, outline_(outline_transfers(geometry, launch, near_faces(scene, geometry, launch), traces_)),
          ways_(limits ? ways_off_by_edge(from_, launch.supported) : ways_off_launch(from_, launch.supported)) {}

    TransferTable build(const std::function<void(AirborneStart&&)>& take) {
        TransferTable out;
        if (launch_.supported)
            if (const std::vector<JudgedVariant> steps = over_notches(from_); !steps.empty())
                if (GroundMove step = ground_move(GroundKind::level_step, from_, steps); !step.variants.empty())
                    out.run_step = std::move(step);
        std::map<std::pair<StartKind, std::string>, const StartOutline*> starts;  // by kind, then via
        for (const StartOutline& start : outline_.starts) starts[{start.kind, start.via ? start.via->name : ""}] = &start;
        for (const auto& [key, start] : starts)
            if (std::optional<AirborneStart> whole = airborne(*start)) take(std::move(*whole));
        for (const auto& [kind, onto] : outline_.ground) {
            const std::vector<JudgedVariant> variants = step_variants(kind, *onto);
            if (variants.empty()) continue;
            GroundMove move = ground_move(kind, *onto, variants);
            if (move.variants.empty()) continue;
            if (move.trace->status == TraceStatus::invalid)
                fail("A ground move does not simulate as the table found it: from " + launch_.face + " onto " +
                     move.target.face);
            out.ground.push_back(std::move(move));
        }
        std::sort(out.ground.begin(), out.ground.end(), [](const GroundMove& a, const GroundMove& b) {
            return std::tie(a.kind, a.target) < std::tie(b.kind, b.target);
        });
        // The run tick: no jump, back onto the supported launch's own top on the fall's first descent through it.
        if (launch_.supported)
            if (const std::optional<std::int64_t> t = first_descent(*geometry_.free_trace(top_, false), top_))
                out.run_tick = std::make_shared<const Trace>(replay(rest_state(top_), *t + 1, false,
                                                                    {VerticalContact{*t + 1, -1, top_}}, {}, kVerticalThreshold));
        return out;
    }

private:
    Launch on_top(const Face& face) const { return Launch{face.name, face.plane, true}; }

    // The ways onto `top` from beside it at the feet height `y`: asked from anywhere (a table within a reach) one per edge, and
    // then `own_side` says whether the move has to meet that edge's own side.
    static std::vector<JudgedVariant> onto_top(const Face& top, double y, std::int64_t state, const std::string& name, const Reach& reach,
                                               bool own_side = true) {
        if (!reach.limits) return entered(top, y, state, name, After::top, reach);
        return entered_by_edge(top, own_side ? std::optional<double>(y) : std::nullopt, state, name, reach);
    }

    // A step and a slab boost enter a top rectangle by a way into it on their first input and stand in it on the next
    // state; a level step and a step over leave the launch by a way off it too. Any block's side starts them, but for a step
    // over, which the replay knows by the side it meets (contact_mismatch).
    std::vector<JudgedVariant> step_variants(GroundKind kind, const Face& onto) const {
        const bool own_side = kind == GroundKind::step_over;
        if (kind == GroundKind::level_step || kind == GroundKind::step_over)
            return off_and_entered(ways_, onto_top(onto, top_, 0, "case:outside", walks_, own_side));
        return onto_top(onto, top_, 0, "case:outside", jumps_, own_side);
    }

    // A ground move onto `onto` with its contacts and trace: its case on the first input's state at the top's plane
    // (a normal step's one grounded input), and a slab boost's jump with its landing on the top the state after.
    GroundMove ground_move(GroundKind kind, const Face& onto, std::vector<JudgedVariant> variants) const {
        const bool boost = kind == GroundKind::slab_boost, over = kind == GroundKind::step_over;
        keep_in_reach(variants, boost ? jumps_ : walks_);
        GroundMove move{kind, on_top(onto), boost ? 2 : 1, listed(variants), {}, nullptr};
        VerticalContact contact = case_contact(over    ? MovementCase::step_over
                                               : boost ? MovementCase::slab_boost
                                                       : MovementCase::normal_step,
                                               top_);
        if (over) {  // it keeps the launch's height
            move.target = retained_launch(MovementCase::step_over, onto.name, std::nullopt, top_).value();
            contact.higher_height = onto.plane;
        } else {
            contact.plane = onto.plane;
        }
        move.vertical = {contact};
        if (boost) move.vertical.push_back(VerticalContact{2, -1, onto.plane});
        move.trace = std::make_shared<const Trace>(
            replay(rest_state(top_), move.airtime, boost, move.vertical, {}, kVerticalThreshold));
        return move;
    }

    // A start's own variants.
    std::vector<JudgedVariant> start_variants(const StartOutline& start) const {
        switch (start.kind) {
            case StartKind::jump: return {JudgedVariant{}};
            case StartKind::walk_off: return ways_;
            // Each rectangle of the underside, held on the hit's tick (no crossing).
            case StartKind::ceiling: return contact_rectangles(*start.via, start.hit.value(), jumps_);
            // Each way into each underside rectangle on the jump input, then that rectangle on the next state.
            case StartKind::grind: return entered(*start.via, start.via->plane, 0, "grind:outside", After::underside, jumps_);
            case StartKind::slab_boost: return step_variants(GroundKind::slab_boost, *start.via);
            // Each corner, crossed over the jump input and the next state.
            case StartKind::corner_jump_cancel: return cornered_rows(*start.via, top_, 0);
        }
        fail("Unknown start of a transfer");
    }

    // None when every combination contradicts or is out of reach, a grind's underside has no way in, a walk-off's face no
    // way off, or a slab boost has nothing to step onto: generation never builds it.
    std::optional<AirborneStart> airborne(const StartOutline& outline) {
        if (outline.landings.empty()) return std::nullopt;
        std::vector<JudgedVariant> variants = start_variants(outline);
        Reach reach = outline.kind == StartKind::walk_off ? walks_ : jumps_;
        keep_in_reach(variants, reach);
        if (variants.empty()) return std::nullopt;
        const std::vector<HeldRegions> held = held_by(variants);
        reach.starts = &held;
        AirborneStart start{outline.kind, std::nullopt, {}, {}, outline.hit, outline.vertical};
        if (outline.via) start.via = outline.via->name;
        for (const auto& [face, landed] : outline.landings) {
            // Each rectangle of the face, held on the landing tick, that some start variant pairs with.
            std::vector<EndingVariant> rectangles;
            for (const JudgedVariant& v : contact_rectangles(*face, landed.airtime - 1, reach))
                if (std::optional<EndingVariant> e = paired(from_, variants, held, v, reach))
                    rectangles.push_back(std::move(*e));
            if (!rectangles.empty() && outline.kind != StartKind::slab_boost)  // a slab boost's is its ground move
                start.endings.push_back(
                    FlightEnding{EndingKind::land, std::nullopt, std::nullopt, on_top(*face), landed.airtime,
                                 landed.trace->position.at(static_cast<std::size_t>(landed.airtime - 1)), rectangles,
                                 {VerticalContact{landed.airtime, -1, face->plane}}, nullptr});
            add_blips(*face, landed, variants, held, reach, start.endings);
        }
        if (start.endings.empty()) return std::nullopt;
        // Each whole move's trace, once: the start's contacts, then the ending's, from rest at the feet.
        for (FlightEnding& ending : start.endings) {
            std::vector<VerticalContact> contacts = start.vertical;
            contacts.insert(contacts.end(), ending.vertical.begin(), ending.vertical.end());
            ending.trace = std::make_shared<const Trace>(replay(rest_state(top_), ending.airtime,
                                                                start.kind != StartKind::walk_off, contacts, {},
                                                                kVerticalThreshold));
            if (ending.trace->status == TraceStatus::invalid)
                fail("A transfer's whole move does not simulate as the table found it: from " + launch_.face +
                     " onto " + ending.target.face);
        }
        keep_paired(start, variants);
        std::sort(start.endings.begin(), start.endings.end(), [](const FlightEnding& a, const FlightEnding& b) {
            return std::tie(a.kind, a.via, a.higher, a.target) < std::tie(b.kind, b.via, b.higher, b.target);
        });
        return start;
    }

    // The blip-family endings from the landing on a lower face. The landing's reach is its reach. Its variants: each
    // rectangle of the lower face held on the landing tick, then a way into each top rectangle of the higher one on that
    // tick and that rectangle on the grounded tick (a blip or blip-up), or a corner of the higher one crossed over both (the
    // corner cases). Each pairs with the start's variants (`starts`) whose rows hold with it, by landing group.
    void add_blips(const Face& lower, const Landed& landed, const std::vector<JudgedVariant>& starts,
                   const std::vector<HeldRegions>& start_held, const Reach& reach, std::vector<FlightEnding>& endings) {
        const std::int64_t landing = landed.airtime - 1;
        const double y = landed.trace->position.at(static_cast<std::size_t>(landing));
        const std::vector<JudgedVariant> landings = blip_landings(lower, landing, reach);
        if (landings.empty()) return;
        const TopsAbove above = tops_above(lower);
        for (const BlipOutline& blip : outline_blips(lower, above, landed, traces_))
            for (const Face* higher : *blip.higher) {
                const std::vector<JudgedVariant> onto =
                    blip.kind == EndingKind::blip      ? onto_top(*higher, y, landing, "blip:wall_avoid", reach)
                    : blip.kind == EndingKind::blip_up ? onto_top(*higher, y, landing, "blip_up:outside", reach)
                                                       : cornered_rows(*higher, y, landing);
                std::vector<EndingVariant> variants;
                for (const JudgedVariant& v : off_landings(landings, onto, reach))
                    if (std::optional<EndingVariant> e = paired(from_, starts, start_held, v, reach))
                        variants.push_back(std::move(*e));
                if (!variants.empty())
                    endings.push_back(FlightEnding{blip.kind, lower.name, higher->name,
                                                   Launch{(blip.over_higher ? *higher : lower).name, blip.feet, blip.supported},
                                                   landed.airtime, y, std::move(variants), {blip.contact}, nullptr});
            }
    }

    const SceneGeometry& geometry_;
    const Launch& launch_;
    const double top_;
    const Face& from_;
    const Reach jumps_, walks_;
    TransferTraces traces_;
    const TransferOutline outline_;
    const std::vector<JudgedVariant> ways_;  // off the launch
};

}  // namespace

TransferTable transfer_table(const Scene& scene, const SceneGeometry& geometry, const Launch& launch) {
    std::vector<AirborneStart> starts;
    TransferTable out =
        Builder(scene, geometry, launch, nullptr).build([&](AirborneStart&& start) { starts.push_back(std::move(start)); });
    out.starts = std::move(starts);
    return out;
}

TransferTable transfer_table(const Scene& scene, const SceneGeometry& geometry, const Launch& launch,
                             const TransferReach& reach, const std::function<void(const AirborneStart&)>& take) {
    return Builder(scene, geometry, launch, &reach).build(take);
}

StartClass start_class(StartKind kind) {
    return kind == StartKind::walk_off ? StartClass::walk_off : StartClass::jumping;
}

StartClass step_class(double rise) {
    if (rise == 0) return StartClass::walk_off;
    return rise <= kJumpVelocity ? StartClass::low_step : StartClass::step;
}

StartClass start_class(const GroundMove& move) {
    if (move.kind == GroundKind::slab_boost) return StartClass::jumping;
    return step_class(move.target.feet - move.trace->position.at(0));
}

}  // namespace pkc
