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
    const Launch& launch;
    const ScalarState state;  // at rest on it
    const std::function<void()>& check;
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
        HeldRegions held = start_taken.rectangles;
        for (const auto& [state, r] : ending_taken.rectangles) {
            const auto same = at(held, state);
            if (same == held.end()) held.push_back({state, r});
            else same->second = within(same->second, r).value();  // the table pairs only what holds together
        }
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
// case. A walk-off leaves from the rectangle its way borders; from each rectangle it is made by the ways forward and to
// the side, and by a backward one only when that rectangle has neither (the drop rule, as with every way in reach).
void add_flights(const From& from, const TransferTable& table, const std::set<StartKind>& kinds, bool landings,
                 std::vector<MovementChoice>& out) {
    for (const AirborneStart& start : table.starts) {
        if (!kinds.count(start.kind)) continue;
        const StartParts parts = start_parts(from.geometry, from.state.position, start);
        Alike alike(parts.cases);
        std::vector<Taken> starts;
        std::map<std::optional<Region>, std::size_t> rectangles;  // left from; one for every other start
        std::vector<std::size_t> left;                            // by start variant
        for (const TransferVariant& v : start.variants) {
            starts.push_back(alike.take_apart(v.rows));
            left.push_back(rectangles.try_emplace(v.launch, rectangles.size()).first->second);
        }
        for (const FlightEnding& ending : start.endings) {
            if ((ending.kind == EndingKind::land) != landings) continue;
            from.check();
            for (const EndingVariant& variant : ending.variants) {
                const Taken taken = alike.take_apart(variant.rows);
                std::vector<bool> ahead(rectangles.size(), false);
                const auto add = [&](std::size_t i) { alike.add(start.variants[i].rows, starts[i], variant.rows, taken); };
                for (const std::vector<std::size_t>* ways : {&variant.forward, &variant.side})
                    for (std::size_t i : *ways) ahead[left[i]] = true, add(i);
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
    for (const TransferVariant& v : move.variants) alike.add(v.rows, alike.take_apart(v.rows), kNone, none);
    for (Rows& rows : alike.made())
        add_built(traced_choice(MovementType::stepping, from.state, move.trace,
                                ground_parts(move, face, event, std::move(rows))), out);
}

}  // namespace

std::vector<MovementChoice> choices_from_anywhere(const Scene& scene, const Launch& launch,
                                                  const std::function<void()>& check) {
    const SceneGeometry& geometry = scene_geometry(scene);
    const From from{geometry, launch, rest_state(launch.feet), check};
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
