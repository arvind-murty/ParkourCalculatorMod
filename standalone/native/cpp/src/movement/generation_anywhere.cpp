// The moves off a launch from anywhere on it at any speed (choices_from_anywhere).
#include <algorithm>
#include <cstddef>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "../schema.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/movement/cases.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/transfer_table.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/vertical.hpp"
#include "whole_moves.hpp"

namespace pkc {
namespace {

using Rows = std::vector<ConstraintRow>;

struct From {
    const SceneGeometry& geometry;
    const Face& face;        // the launch's
    const ScalarState state;  // at rest on it
    const double fastest;
    const std::function<void()>& check;
};

// Two parts of a move that hold together (hold_together): where both hold the player.
HeldRegions both(HeldRegions held, const HeldRegions& more) {
    for (const auto& [state, r] : more) {
        const auto same = std::find_if(held.begin(), held.end(), [&](const auto& h) { return h.first == state; });
        if (same == held.end()) held.push_back({state, r});
        else same->second = within(same->second, r).value();
    }
    return held;
}

// How far a player gets at most on ordinary ground in one move, pushing as hard as they can straight ahead all along. The
// tick before the move starts over the launch face, at state -1.
class Travel {
public:
    static constexpr std::int64_t kBefore = -1;

    // Only the player's own start can be faster than kFastest; the tick before it moved at least as far as what it left.
    Travel(const From& from, bool jumps, std::int64_t ticks)
        : launch_(from.face), gone_{0., std::max(kMostOnGround, from.fastest)} {
        double tick = from.fastest + (jumps ? kJumpPush : kRunPush), keeps = kGroundKeeps;
        for (std::int64_t t = 0; t < ticks; ++t) {
            gone_.push_back(gone_.back() + tick);
            tick = tick * keeps + kAirPush;
            keeps = kAirKeeps;
        }
    }
    // Whether each held region is near enough to one rectangle of the launch face.
    bool from_launch(const HeldRegions& held) const {
        return std::any_of(launch_.regions.begin(), launch_.regions.end(), [&](const Region& r) {
            return std::all_of(held.begin(), held.end(),
                               [&](const auto& h) { return apart(r, h.second) <= most(kBefore, h.first); });
        });
    }
    // Whether each is near enough to every later one.
    bool all_along(const HeldRegions& held) const {
        for (const auto& [i, a] : held)
            for (const auto& [j, b] : held)
                if (i < j && apart(a, b) > most(i, j)) return false;
        return true;
    }

private:
    // What a tick's strongest push adds, and what a tick keeps of its movement.
    static constexpr double kJumpPush = .3274, kRunPush = .13, kAirPush = .026, kGroundKeeps = .54601, kAirKeeps = .91001;
    static constexpr double kSpare = .01;  // for the rounded limits and the rows' margins

    double most(std::int64_t i, std::int64_t j) const {
        return gone_.at(static_cast<std::size_t>(j - kBefore)) - gone_.at(static_cast<std::size_t>(i - kBefore)) + kSpare;
    }

    const Face& launch_;
    std::vector<double> gone_;  // from kBefore to each state
};

// A variant's rows taken apart once, so that moves are compared by numbers: a face's rectangles make far more
// combinations than moves.
struct Taken {
    std::size_t rest = 0;     // equal for variants that differ in nothing but their rectangles
    HeldRegions rectangles;   // where its rectangles hold the player (holds_rectangle)
};

// The moves of one start and ending, or one ground move, that differ in nothing but their rectangles as one: the first
// of them, its rectangles the box around all of theirs.
class Alike {
public:
    // `cases`: the start's or ground move's own, which name its rectangles.
    explicit Alike(const std::vector<CaseEvent>& cases) : cases_(cases) {}

    Taken take_apart(const Rows& rows) {
        Rows rest = rows, held;
        for (ConstraintRow& r : rest)
            if (holds_rectangle(cases_, r)) held.push_back(r), r.rhs = 0.;
        return {rests_.try_emplace(std::move(rest), rests_.size()).first->second, held_regions(held)};
    }
    // A move with a start's rows, then an ending's.
    void add(const Rows& start, const Taken& start_taken, const Rows& ending, const Taken& ending_taken) {
        HeldRegions held = both(start_taken.rectangles, ending_taken.rectangles);
        const auto [known, fresh] = index_.try_emplace({start_taken.rest, ending_taken.rest}, moves_.size());
        if (fresh) {
            moves_.push_back({&start, &ending, std::move(held)});
            return;
        }
        for (auto& [state, box] : moves_[known->second].box) box = bounding_region({box, at(held, state)->second});
    }
    // The rows of each move so far, in the order they were first made, and starts over.
    std::vector<Rows> made() {
        std::vector<Rows> out;
        for (Move& m : moves_) {
            Rows rows = *m.start;
            rows.insert(rows.end(), m.ending->begin(), m.ending->end());
            for (ConstraintRow& r : rows)
                if (holds_rectangle(cases_, r))
                    r.rhs = at(m.box, r.t1.value())->second[(r.mode == ConstraintMode::x ? 0 : 1) +
                                                             (r.cmp == Comparison::less_equal ? 2 : 0)];
            out.push_back(std::move(rows));
        }
        moves_.clear();
        index_.clear();
        return out;
    }

private:
    struct Move {
        const Rows *start, *ending;
        HeldRegions box;
    };
    static HeldRegions::iterator at(HeldRegions& held, std::int64_t state) {
        return std::find_if(held.begin(), held.end(), [&](const auto& h) { return h.first == state; });
    }

    const std::vector<CaseEvent>& cases_;
    std::map<Rows, std::size_t> rests_;
    std::map<std::pair<std::size_t, std::size_t>, std::size_t> index_;
    std::vector<Move> moves_;
};

void add_built(std::optional<MovementChoice> choice, std::vector<MovementChoice>& out) {
    if (!choice) fail("A transfer table's move does not build");
    out.push_back(std::move(*choice));
}

// The transfer table's transfers through the starts of `kinds` that end in a landing (`landings`), or in a blip-family
// case, each only with the rectangles a player gets between in time (Travel). A walk-off leaves from the rectangle its way
// borders; from each rectangle it is made by the ways forward and to the side in reach, and by a backward one only when
// there is none (the drop rule).
void add_flights(const From& from, const TransferTable& table, const std::set<StartKind>& kinds, bool landings,
                 std::vector<MovementChoice>& out) {
    for (const AirborneStart& start : table.starts) {
        if (!kinds.count(start.kind)) continue;
        const StartParts parts = start_parts(from.geometry, from.state.position, start);
        std::int64_t longest = 0;
        for (const FlightEnding& ending : start.endings) longest = std::max(longest, ending.airtime);
        const Travel travel(from, parts.jumping, longest);
        Alike alike(parts.cases);
        // By start variant: its rows, where they hold the player (a walk-off's rectangle too), whether that is in reach,
        // and which rectangle it leaves (one for every other start).
        std::vector<Taken> starts;
        std::vector<HeldRegions> start_held;
        std::vector<bool> near;
        std::vector<std::size_t> left;
        std::map<std::optional<Region>, std::size_t> rectangles;
        for (const TransferVariant& v : start.variants) {
            starts.push_back(alike.take_apart(v.rows));
            start_held.push_back(held_regions(v.rows));
            if (v.launch) start_held.back().push_back({Travel::kBefore, *v.launch});
            near.push_back(travel.from_launch(start_held.back()));
            left.push_back(rectangles.try_emplace(v.launch, rectangles.size()).first->second);
        }
        for (const FlightEnding& ending : start.endings) {
            if ((ending.kind == EndingKind::land) != landings) continue;
            from.check();
            for (const EndingVariant& variant : ending.variants) {
                const HeldRegions held = held_regions(variant.rows);
                if (!travel.from_launch(held)) continue;
                const Taken taken = alike.take_apart(variant.rows);
                std::vector<bool> ahead(rectangles.size(), false);
                const auto add = [&](std::size_t i) {
                    if (!near[i] || !travel.all_along(both(start_held[i], held))) return false;
                    alike.add(start.variants[i].rows, starts[i], variant.rows, taken);
                    return true;
                };
                for (const std::vector<std::size_t>* ways : {&variant.forward, &variant.side})
                    for (std::size_t i : *ways)
                        if (add(i)) ahead[left[i]] = true;
                for (std::size_t i : variant.backward)
                    if (!ahead[left[i]]) add(i);
            }
            for (Rows& rows : alike.made())
                if (landings) {
                    const Face& face = from.geometry.face(ending.target.face);
                    add_built(whole_move(from.state, parts, parts.land_type, ending,
                                         landing_parts(face, ending.airtime - 1, std::move(rows))), out);
                } else {
                    const CaseEvent event = flight_event(ending, from.geometry.face(ending.via.value()),
                                                         from.geometry.face(ending.higher.value()));
                    add_built(whole_move(from.state, parts, parts.blip_type, ending, flight_parts(event, std::move(rows))),
                              out);
                }
        }
    }
}

void add_ground(const From& from, const GroundMove& move, std::vector<MovementChoice>& out) {
    from.check();
    static const Rows kNone;
    const Face& face = from.geometry.face(move.target.face);
    const CaseEvent event = ground_event(move, face);
    const std::vector<CaseEvent> cases{event};
    Alike alike(cases);
    const Taken none = alike.take_apart(kNone);
    const Travel travel(from, move.kind == GroundKind::slab_boost, move.airtime);
    for (const TransferVariant& v : move.variants) {
        HeldRegions held = held_regions(v.rows);
        if (v.launch) held.push_back({Travel::kBefore, *v.launch});
        if (travel.from_launch(held) && travel.all_along(held)) alike.add(v.rows, alike.take_apart(v.rows), kNone, none);
    }
    for (Rows& rows : alike.made())
        add_built(traced_choice(MovementType::stepping, from.state, move.trace,
                                ground_parts(move, face, event, std::move(rows))), out);
}

}  // namespace

std::vector<MovementChoice> choices_from_anywhere(const Scene& scene, const Launch& launch, double fastest,
                                                  const std::function<void()>& check) {
    const SceneGeometry& geometry = scene_geometry(scene);
    const From from{geometry, geometry.face(launch.face), rest_state(launch.feet), fastest, check};
    check();
    const TransferTable table = transfer_table(scene, geometry, launch);
    std::vector<MovementChoice> out;
    add_flights(from, table, {StartKind::jump, StartKind::walk_off}, true, out);
    if (table.run_tick) {
        const Face& face = geometry.face(launch.face);
        const std::int64_t t = table.run_tick->ticks - 1;  // the landing tick
        add_built(traced_choice(MovementType::normal, from.state, table.run_tick,
                                landing_parts(face, t, with_part(finite_rows(1, bounding_region(face.regions), t), RowPart::variant))),
                  out);
    }
    if (table.run_step) add_ground(from, *table.run_step, out);
    for (const GroundMove& move : table.ground) add_ground(from, move, out);
    add_flights(from, table, {StartKind::corner_jump_cancel}, true, out);
    add_flights(from, table,
                {StartKind::jump, StartKind::corner_jump_cancel, StartKind::walk_off, StartKind::slab_boost}, false, out);
    add_flights(from, table, {StartKind::ceiling, StartKind::grind}, true, out);
    add_flights(from, table, {StartKind::ceiling, StartKind::grind}, false, out);
    return out;
}

}  // namespace pkc
