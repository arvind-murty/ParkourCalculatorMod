#include "pkc/movement/transfer_table.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <tuple>
#include <utility>

#include "../schema.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/movement/cases.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

using Rows = std::vector<ConstraintRow>;

Rows joined(Rows a, const Rows& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

// A variant as the table lists it and, while the table is built, what its landing groups are judged by: a start
// variant's crossing (the edges a walk-off crosses from its launch rectangle, or the one line a grind entry or corner
// jump cancel crosses, each moving in its direction; none for a start with no crossing) and an ending variant's first
// rectangle (the landing rectangle, a blip family's lower rectangle).
struct Variant : TransferVariant {
    std::vector<SideBound> crossed;
    std::optional<Region> first;
};

// A table's reach for the transfers that jump on their first input, or those that don't. No limits: all is in reach.
struct Reach {
    const TransferReach* limits;
    bool jumping;
    bool from_launch(const HeldRegions& held) const { return !limits || limits->from_launch(jumping, held); }
    bool all_along(const HeldRegions& a, const HeldRegions& b) const {
        return !limits || limits->all_along(jumping, held_by_both(a, b));
    }
};

std::vector<TransferVariant> listed(const std::vector<Variant>& variants) {
    return std::vector<TransferVariant>(variants.begin(), variants.end());
}

// Each variant once, in order, so generation makes no choice twice. Two launch rectangles leaving by one way
// write the same rows and stay two: generation takes one rectangle's.
std::vector<Variant> distinct(const std::vector<Variant>& all) {
    const auto before = [](const Variant* a, const Variant* b) {
        return std::tie(a->rows, a->launch) < std::tie(b->rows, b->launch);
    };
    std::set<const Variant*, decltype(before)> seen(before);
    std::vector<Variant> out;
    for (const Variant& v : all)
        if (seen.insert(&v).second) out.push_back(v);
    return out;
}

// Each variant's held_regions, its launch rectangle at kBeforeStart included, by index: a table pairs far more variants
// than it keeps, and most pairs contradict.
std::vector<HeldRegions> held_by(const std::vector<Variant>& variants) {
    std::vector<HeldRegions> out;
    for (const Variant& v : variants) {
        out.push_back(held_regions(v.rows));
        if (v.launch) out.back().push_back({kBeforeStart, *v.launch});
    }
    return out;
}

// Leaves out the variants that aren't in reach.
void keep_in_reach(std::vector<Variant>& variants, const Reach& reach) {
    if (!reach.limits) return;
    const std::vector<HeldRegions> held = held_by(variants);
    std::vector<Variant> out;
    for (std::size_t i = 0; i < variants.size(); ++i)
        if (reach.from_launch(held[i]) && reach.all_along(held[i], {})) out.push_back(std::move(variants[i]));
    variants = std::move(out);
}

// The rows holding the player on each rectangle of `face` in reach at `state`, as a landing's or ceiling hit's contact
// writes them (generation's finite rows at the contact's region tick).
std::vector<Variant> contact_rectangles(const Face& face, std::int64_t state, const Reach& reach) {
    std::vector<Variant> out;
    for (const Region& r : face.regions)
        if (reach.from_launch({{state, r}}))
            out.push_back(Variant{{with_part(finite_rows(1, r, state), RowPart::variant), r, 0, 0, std::nullopt,
                                   std::nullopt},
                                  {}, r});
    return distinct(out);
}

// Each way into each rectangle of `face` in reach (entries at feet height `y` on `state`, named `name`), then the
// rectangle's rows at the next state under `after`'s name (a case's position after), as the stepping and grind cases
// write them. Its crossing: the entry's edge, moving into the face; the rectangle is the one judged, the entry's rows its
// span.
std::vector<Variant> entered(const Face& face, double y, std::int64_t state, const std::string& name, After after,
                             const Reach& reach) {
    std::vector<Variant> out;
    for (const Region& r : face.regions) {
        if (!reach.from_launch({{state + 1, r}})) continue;
        const Rows rectangle = with_part(rectangle_rows(r, state + 1, region_rows(after)), RowPart::variant);
        for (const EdgeEntry& entry : entries(face, r, y, state, name))
            out.push_back(Variant{{joined(entry.rows, rectangle), r, 0, entry.rows.size(), std::nullopt, std::nullopt},
                                  {SideBound{entry.edge.axis == 0 ? Axis::x : Axis::z, -entry.edge.sign,
                                             entry.edge.coordinate}},
                                  std::nullopt});
    }
    return distinct(out);
}

// Each variant of `entries` (entered) with each way off the launch (`ways`, a walk-off's) on the same state, when the
// two hold together: the player is over neither face. The way in's rows stay first, so its span and judged rectangle do.
std::vector<Variant> off_and_entered(const std::vector<Variant>& ways, const std::vector<Variant>& entries) {
    const std::vector<HeldRegions> way_held = held_by(ways), entry_held = held_by(entries);
    std::vector<Variant> out;
    for (std::size_t e = 0; e < entries.size(); ++e)
        for (std::size_t w = 0; w < ways.size(); ++w) {
            if (!hold_together(entry_held[e], way_held[w])) continue;
            Variant both = entries[e];
            both.rows = joined(both.rows, ways[w].rows);
            out.push_back(std::move(both));
        }
    return distinct(out);
}

// The level steps within `face`: from one rectangle of it (`launch`) onto another over a notch or gap between them, a
// way off the face that both border by edges of their own, near enough for the two ticks. Out and back over one straight
// edge is none, though two overlapping rectangles share it: the player is back where they left.
std::vector<Variant> over_notches(const Face& face) {
    std::vector<Variant> out;
    if (face.regions.size() < 2) return out;
    for (const FaceSide& way : face.ways) {
        const std::vector<const Edge*> touched = touched_edges(face, way.region);
        const Rows outside = with_part(way_rows(way, 0, "case:outside"), RowPart::variant);
        const auto between = [&](const Region& left, const Region& onto) {
            for (const Edge* a : touched)
                for (const Edge* b : touched)
                    if (a != b && borders(*a, left, way.region) && borders(*b, onto, way.region)) return true;
            return false;
        };
        for (const Region& left : face.regions)
            for (const Region& onto : face.regions) {
                if (left == onto || gap({left}, {onto}) > 2 * reach_radius(Takeoff::walk_off, 1) ||
                    !between(left, onto))
                    continue;
                const Rows after = with_part(rectangle_rows(onto, 1, region_rows(After::top)), RowPart::variant);
                out.push_back(Variant{{joined(outside, after), onto, 0, outside.size(), way, left}, {}, std::nullopt});
            }
    }
    return distinct(out);
}

// Each convex corner of `face` at feet height `y`, over the four direction pairs, as corner_rows over `first` and the
// next state. Its crossing: the corner's X edge, moving in the corner's x direction (the Z edge is only passed); every
// row is its span.
std::vector<Variant> cornered_rows(const Face& face, double y, std::int64_t first) {
    std::vector<Variant> out;
    for (std::int64_t xdir : {-1, 1})
        for (std::int64_t zdir : {-1, 1})
            for (const Corner& corner : convex_corners(face, xdir, zdir, y)) {
                Rows rows = with_part(corner_rows(corner, first, first + 1, xdir), RowPart::variant);
                const std::size_t n = rows.size();
                out.push_back(Variant{{std::move(rows), std::nullopt, 0, n, std::nullopt, std::nullopt},
                                      {SideBound{Axis::x, xdir, corner.x.coordinate}}, std::nullopt});
            }
    return distinct(out);
}

// An ending variant with the start variants it pairs with: those whose rows hold together with its own (`held`, the
// starts' held_by; no state where the joined rows bound no region) and are in reach with them, each in its landing group
// against its first rectangle (leave_class over the start's crossing, launched from `from`; side with no crossing). None
// when no start variant pairs with it: generation never completes it.
std::optional<EndingVariant> paired(const Face& from, const std::vector<Variant>& starts,
                                    const std::vector<HeldRegions>& held, const Variant& ending, const Reach& reach) {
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
void keep_paired(AirborneStart& start, const std::vector<Variant>& variants) {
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

// The table within `limits` (null: everything), each airborne start given to `take`.
TransferTable build_table(const Scene& scene, const SceneGeometry& geometry, const Launch& launch,
                          const TransferReach* limits, const std::function<void(AirborneStart&&)>& take) {
    const Reach jumps{limits, true}, walks{limits, false};
    const double top = launch.feet;
    const FaceTable& kinds = geometry.reachable(launch);
    std::map<std::string, double> tops;  // every top face's plane
    for (const Face& face : geometry.faces(1, 1)) tops.emplace(face.name, face.plane);
    const double threshold = kVerticalThreshold;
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
        Trace t = trace_ladder_schedule(rest_state(top), std::vector<bool>(201, false),
                                        std::vector<bool>(200, false), std::vector<bool>(200, false), jump, {contact},
                                        threshold, options);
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
    // Each start's variants, by (kind, via).
    std::map<std::pair<StartKind, std::optional<std::string>>, std::vector<Variant>> start_variants;
    auto add =[&](StartKind kind, const std::optional<std::string>& via, const std::string& face,
                   const std::shared_ptr<const Trace>& trace, std::optional<std::int64_t> airtime) {
        const Takeoff takeoff = kind == StartKind::walk_off ? Takeoff::walk_off : Takeoff::jump;
        if (!airtime || !within_reach(from, geometry.face(face), takeoff, *airtime)) return;
        const auto [it, inserted] = starts[{kind, via}].emplace(face, Landed{*airtime, trace});
        if (!inserted && *airtime < it->second.airtime) it->second = Landed{*airtime, trace};
    };
    auto add_case = [&](StartKind kind, const std::string& via, const std::string& face, const VerticalContact& c) {
        if (std::shared_ptr<const Trace> t = case_trace(c, tops.at(face))) add(kind, via, face, t, t->ticks);
    };
    // Each start's own vertical contacts (AirborneStart::vertical), by (kind, via); a jump and a walk-off have none.
    std::map<std::pair<StartKind, std::optional<std::string>>, std::vector<VerticalContact>> start_contacts;
    // A case on the jump input's state at the take-off height (a grind's, a corner jump cancel's, a step's).
    auto case_start = [&](MovementCase c) {
        VerticalContact contact;
        contact.movement_case = c;
        contact.state = 1;
        contact.direction = -1;
        contact.plane = top;
        return contact;
    };
    std::vector<GroundMove> ground;
    const std::shared_ptr<const Trace>& trace = geometry.free_trace(top, true);
    for (const std::string& face : kinds.landing)
        add(StartKind::jump, std::nullopt, face, trace, landing(*trace, tops.at(face)));
    start_variants[{StartKind::jump, std::nullopt}] = {Variant{}};
    // A walk-off input starts grounded but off the launch top (the run tick before it carried the player past the
    // edge), so its Y phase already falls: the no-jump replay's first input. From a pretend face the player falls onto
    // the face under it too. From a supported launch it leaves a rectangle of the face by a way off the face that
    // rectangle borders (at the walk-off input's state, at any landing height), crossing only the edges between them:
    // the face edges the way touches (way_class's, never a bound cut back at a wall) on the rectangle's side, so on a
    // concave face one way is forward from one arm and backward from the other. A pretend face has no support to leave.
    const std::shared_ptr<const Trace>& fall = geometry.free_trace(top, false);
    std::vector<Variant>& ways = start_variants[{StartKind::walk_off, std::nullopt}];
    if (!launch.supported) ways = {Variant{}};
    else
        for (const Region& rectangle : from.regions)
            for (const FaceSide& way : from.ways) {
                std::vector<SideBound> crossed;
                for (const Edge* e : touched_edges(from, way.region))
                    if (borders(*e, rectangle, way.region))
                        crossed.push_back(SideBound{e->axis == 0 ? Axis::x : Axis::z, e->sign, e->coordinate});
                if (crossed.empty()) continue;
                ways.push_back(Variant{{with_part(way_rows(way, 0, "walk_off:" + from.name), RowPart::variant),
                                        std::nullopt, 0, 0, way, rectangle},
                                       std::move(crossed), std::nullopt});
            }
    ways = distinct(ways);
    for (const std::string& face : kinds.walk_off)
        if (face != launch.face || !launch.supported)
            add(StartKind::walk_off, std::nullopt, face, fall, landing(*fall, tops.at(face)));
    const std::vector<const Face*> undersides =
        scene.ceiling_hits.value_or(true) ? geometry.contact_faces(1, -1) : std::vector<const Face*>{};
    std::map<std::string, std::int64_t> hits;  // each underside's hit input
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
        start_contacts[{StartKind::ceiling, underside->name}] = {contact};
        const auto bounced =
            std::make_shared<const Trace>(replay(rest_state(top), 200, true, {contact}, {}, threshold));
        for (const std::string& face : kinds.landing)
            add(StartKind::ceiling, underside->name, face, bounced, landing(*bounced, tops.at(face)));
        // Each rectangle of the underside, held on the hit's tick (no crossing).
        start_variants[{StartKind::ceiling, underside->name}] = contact_rectangles(*underside, *hit, jumps);
        hits[underside->name] = *hit;
        const double clearance = plane - top;
        if (!(0 <= clearance && clearance < f32(.42))) continue;
        // Each way into each underside rectangle on the jump input, then that rectangle on the next state.
        start_variants[{StartKind::grind, underside->name}] =
            entered(*underside, plane, 0, "grind:outside", After::underside, jumps);
        VerticalContact grind = case_start(MovementCase::grind);
        grind.clearance = clearance;
        start_contacts[{StartKind::grind, underside->name}] = {grind};
        for (const std::string& face : kinds.landing) add_case(StartKind::grind, underside->name, face, grind);
    }
    auto on_top = [&](const std::string& face) { return Launch{face, tops.at(face), true}; };
    // A ground move onto `onto` with its contacts and trace: its case on the first input's state at the top's plane
    // (a normal step's one grounded input), and a slab boost's jump with its landing on the top the state after.
    auto ground_move = [&](GroundKind kind, const Face& onto, std::vector<Variant> variants) {
        const bool boost = kind == GroundKind::slab_boost, over = kind == GroundKind::step_over;
        keep_in_reach(variants, boost ? jumps : walks);
        GroundMove move{kind, on_top(onto.name), boost ? 2 : 1, listed(variants), {}, nullptr};
        VerticalContact contact = case_start(over    ? MovementCase::step_over
                                             : boost ? MovementCase::slab_boost
                                                     : MovementCase::normal_step);
        if (over) {  // it keeps the launch's height
            move.target = retained_launch(MovementCase::step_over, onto.name, std::nullopt, top).value();
            contact.higher_height = onto.plane;
        } else {
            contact.plane = onto.plane;
        }
        move.vertical = {contact};
        if (boost) move.vertical.push_back(VerticalContact{2, -1, onto.plane});
        move.trace = std::make_shared<const Trace>(
            replay(rest_state(top), move.airtime, boost, move.vertical, {}, threshold));
        return move;
    };
    auto cornered = [](const Face& face, double y) {
        for (std::int64_t xdir : {-1, 1})
            for (std::int64_t zdir : {-1, 1})
                if (!convex_corners(face, xdir, zdir, y).empty()) return true;
        return false;
    };
    // Ground steps rise from the launch face (or a pretend face over it) onto its step neighbours: a normal step by at
    // most 0.6, a slab boost by more than 0.42 too. A level step and a step over do not rise; they start off the launch
    // face too, by a way off it: from over the launch the player only walks on. A corner jump cancel passes a convex
    // corner of one and ends in the air at its jump tick at the take-off height; like a grind, it lands on any landing
    // face its fall reaches. A two-input landing pairs only with the variants whose rows hold with it on its landing
    // tick (under the underside, past the corner: `paired`).
    for (const Face* neighbour : from.step_neighbours) {
        const double rise = neighbour->plane - top;
        if (rise <= 0 && launch.supported) {  // a neighbour is lower by less than kRestFall
            const std::vector<Variant> steps =
                off_and_entered(ways, entered(*neighbour, top, 0, "case:outside", After::top, walks));
            if (!steps.empty())
                ground.push_back(
                    ground_move(rise == 0 ? GroundKind::level_step : GroundKind::step_over, *neighbour, steps));
        }
        if (!(0 < rise && rise <= f32(.6))) continue;
        // A step and a slab boost enter a top rectangle by a way into it on their first input and stand in it on the
        // next state.
        const std::vector<Variant> entries = entered(*neighbour, top, 0, "case:outside", After::top, jumps);
        if (!entries.empty()) ground.push_back(ground_move(GroundKind::step, *neighbour, entries));
        if (!(f32(.42) < rise)) continue;
        if (!entries.empty() && within_reach(from, *neighbour, Takeoff::jump, 2)) {
            ground.push_back(ground_move(GroundKind::slab_boost, *neighbour, entries));
            // Its landing tick on the neighbour can step up again: an airborne start with that one landing, for its
            // blip-family endings.
            const GroundMove& boost = ground.back();
            start_variants[{StartKind::slab_boost, neighbour->name}] = entries;
            start_contacts[{StartKind::slab_boost, neighbour->name}] = {boost.vertical.front()};
            add(StartKind::slab_boost, neighbour->name, neighbour->name, boost.trace, boost.airtime);
        }
        if (!cornered(*neighbour, top)) continue;
        // Each corner, crossed over the jump input and the next state.
        start_variants[{StartKind::corner_jump_cancel, neighbour->name}] = cornered_rows(*neighbour, top, 0);
        VerticalContact cancel = case_start(MovementCase::corner_jump_cancel);
        cancel.higher_height = neighbour->plane;
        start_contacts[{StartKind::corner_jump_cancel, neighbour->name}] = {cancel};
        for (const std::string& face : kinds.landing)
            add_case(StartKind::corner_jump_cancel, neighbour->name, face, cancel);
    }
    // A blip-family ending from each landing on a lower face A: on its landing tick L (on the trace that found the
    // landing) the player steps onto, or past a corner of, each step neighbour N of A above it, wherever the case's own
    // vertical rule holds at L (vertical_step, as the replay applies it there). The landing's reach is its reach.
    // Its variants: each rectangle of A held on L, then a way into each top rectangle of N on L and that rectangle on
    // the grounded tick (a blip or blip-up), or a corner of N crossed over L and the grounded tick (the corner cases).
    // Each pairs with the variants of `starts` (the airborne start's) whose rows hold with it, by landing group.
    auto blips = [&](const std::string& lower_name, const Landed& landed, const std::vector<Variant>& starts,
                     const std::vector<HeldRegions>& start_held, const Reach& reach,
                     std::vector<FlightEnding>& endings) {
        const Face& lower = geometry.face(lower_name);
        const Trace& t = *landed.trace;
        const std::int64_t L = landed.airtime - 1;
        const double y = t.position.at(static_cast<std::size_t>(L));
        std::vector<Variant> lowers;
        for (const Region& a : lower.regions)
            if (reach.from_launch({{L, a}}))
                lowers.push_back(Variant{{with_part(rectangle_rows(a, L, kLandingRows), RowPart::variant),
                                          std::nullopt, 0, 0, std::nullopt, std::nullopt},
                                         {}, a});
        if (lowers.empty()) return;
        const std::vector<HeldRegions> lower_held = held_by(lowers);
        // Each lower rectangle, then each of `onto` that holds with it (no start pairs with the others); its first
        // rectangle is the lower one, its judged rectangle and span `onto`'s (the span after the lower rectangle's rows).
        auto after_lower = [&](const std::vector<Variant>& onto) {
            const std::vector<HeldRegions> onto_held = held_by(onto);
            std::vector<Variant> out;
            for (std::size_t k = 0; k < lowers.size(); ++k)
                for (std::size_t j = 0; j < onto.size(); ++j) {
                    if (!hold_together(lower_held[k], onto_held[j]) || !reach.all_along(lower_held[k], onto_held[j]))
                        continue;
                    const Variant &lower_part = lowers[k], &v = onto[j];
                    const std::size_t n = lower_part.rows.size();
                    out.push_back(Variant{{joined(lower_part.rows, v.rows), v.judged, n + v.crossing_begin,
                                           n + v.crossing_end, std::nullopt, std::nullopt},
                                          {}, lower_part.first});
                }
            return out;  // each once, as `lowers` and `onto` have them
        };
        for (const Face* higher : lower.step_neighbours) {
            if (higher->plane <= lower.plane) continue;
            const bool has_corner = cornered(*higher, y);
            const std::vector<Variant> corners =
                has_corner ? after_lower(cornered_rows(*higher, y, L)) : std::vector<Variant>{};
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
                const auto onto_top = [&](const std::string& name) {
                    return after_lower(entered(*higher, y, L, name, After::top, reach));
                };
                const std::vector<Variant> variants = c == MovementCase::blip      ? onto_top("blip:wall_avoid")
                                                      : c == MovementCase::blip_up ? onto_top("blip_up:outside")
                                                                                   : corners;
                // No way into any top rectangle, or no start variant to pair with: generation builds none.
                std::vector<EndingVariant> listed;
                for (const Variant& v : variants)
                    if (std::optional<EndingVariant> e = paired(from, starts, start_held, v, reach))
                        listed.push_back(std::move(*e));
                if (listed.empty()) continue;
                const Launch target = c == MovementCase::blip
                                          ? on_top(higher->name)
                                          : retained_launch(c, higher->name, lower.name, y).value();
                endings.push_back(FlightEnding{kind, lower.name, higher->name, target, landed.airtime, y, listed,
                                               {contact}, nullptr});
            }
        }
    };
    TransferTable out;
    if (launch.supported)
        if (const std::vector<Variant> steps = over_notches(from); !steps.empty())
            if (GroundMove step = ground_move(GroundKind::level_step, from, steps); !step.variants.empty())
                out.run_step = std::move(step);
    for (const auto& [key, onto] : starts) {
        // A start with no variant (a grind under an underside with no way in, a walk-off off a face with no way off)
        // is one generation never builds.
        std::vector<Variant>& variants = start_variants.at(key);
        const Reach& reach = key.first == StartKind::walk_off ? walks : jumps;
        keep_in_reach(variants, reach);
        if (onto.empty() || variants.empty()) continue;
        const std::vector<HeldRegions> held = held_by(variants);
        AirborneStart start{key.first, key.second, {}, {}, std::nullopt, {}};
        if (key.first == StartKind::ceiling) start.hit = hits.at(*key.second);
        if (const auto c = start_contacts.find(key); c != start_contacts.end()) start.vertical = c->second;
        for (const auto& [face, landed] : onto) {
            // Each rectangle of the face, held on the landing tick, that some start variant pairs with.
            std::vector<EndingVariant> rectangles;
            for (const Variant& v : contact_rectangles(geometry.face(face), landed.airtime - 1, reach))
                if (std::optional<EndingVariant> e = paired(from, variants, held, v, reach))
                    rectangles.push_back(std::move(*e));
            if (!rectangles.empty() && key.first != StartKind::slab_boost)  // a slab boost's is its ground move
                start.endings.push_back(
                    FlightEnding{EndingKind::land, std::nullopt, std::nullopt, on_top(face), landed.airtime,
                                 landed.trace->position.at(static_cast<std::size_t>(landed.airtime - 1)), rectangles,
                                 {VerticalContact{landed.airtime, -1, tops.at(face)}}, nullptr});
            blips(face, landed, variants, held, reach, start.endings);
        }
        // Every combination contradicts or is out of reach, or a slab boost has nothing to step onto.
        if (start.endings.empty()) continue;
        // Each whole move's trace, once: the start's contacts, then the ending's, from rest at the feet.
        for (FlightEnding& ending : start.endings) {
            std::vector<VerticalContact> contacts = start.vertical;
            contacts.insert(contacts.end(), ending.vertical.begin(), ending.vertical.end());
            ending.trace = std::make_shared<const Trace>(replay(rest_state(top), ending.airtime,
                                                                start.kind != StartKind::walk_off, contacts, {},
                                                                threshold));
            if (ending.trace->status == TraceStatus::invalid)
                fail("A transfer's whole move does not simulate as the table found it: from " + launch.face +
                     " onto " + ending.target.face);
        }
        keep_paired(start, variants);
        std::sort(start.endings.begin(), start.endings.end(), [](const FlightEnding& a, const FlightEnding& b) {
            return std::tie(a.kind, a.via, a.higher, a.target) < std::tie(b.kind, b.via, b.higher, b.target);
        });
        take(std::move(start));
    }
    // A move with no variant in reach is none.
    ground.erase(std::remove_if(ground.begin(), ground.end(), [](const GroundMove& m) { return m.variants.empty(); }),
                 ground.end());
    std::sort(ground.begin(), ground.end(), [](const GroundMove& a, const GroundMove& b) {
        return std::tie(a.kind, a.target) < std::tie(b.kind, b.target);
    });
    for (const GroundMove& move : ground)
        if (move.trace->status == TraceStatus::invalid)
            fail("A ground move does not simulate as the table found it: from " + launch.face + " onto " +
                 move.target.face);
    out.ground = std::move(ground);
    // The run tick: no jump, back onto the supported launch's own top on the fall's first descent through it.
    if (launch.supported)
        if (const std::optional<std::int64_t> t = first_descent(*fall, top))
            out.run_tick = std::make_shared<const Trace>(
                replay(rest_state(top), *t + 1, false, {VerticalContact{*t + 1, -1, top}}, {}, threshold));
    return out;
}

}  // namespace

TransferTable transfer_table(const Scene& scene, const SceneGeometry& geometry, const Launch& launch) {
    std::vector<AirborneStart> starts;
    TransferTable out = build_table(scene, geometry, launch, nullptr,
                                    [&](AirborneStart&& start) { starts.push_back(std::move(start)); });
    out.starts = std::move(starts);
    return out;
}

TransferTable transfer_table(const Scene& scene, const SceneGeometry& geometry, const Launch& launch,
                             const TransferReach& reach, const std::function<void(const AirborneStart&)>& take) {
    return build_table(scene, geometry, launch, &reach, take);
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
