#include "pkc/frame/held_strats.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <initializer_list>
#include <map>
#include <optional>
#include <set>

#include "pkc/reachability/service.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "../value_ops.hpp"

namespace pkc::frame {

std::optional<std::array<double, 4>> ground_region(const Program& program) {
    for (auto e = program.profile.contact_events.rbegin(); e != program.profile.contact_events.rend(); ++e) {
        if (e->axis != "Y" || e->direction != -1 || !e->regions || e->regions->empty()) continue;
        std::array<double, 4> out{INFINITY, INFINITY, -INFINITY, -INFINITY};
        for (const Region& r : *e->regions)
            for (int k = 0; k < 4; ++k) out[k] = k < 2 ? std::min(out[k], r[k].value) : std::max(out[k], r[k].value);
        return out;
    }
    return std::nullopt;
}

namespace {

// Two region edges are one edge when they agree to this (the solver margin is 1e-4).
constexpr double kSameEdge = 2e-4;
// The variants kept per shape of moves while enumerating; a shape names its moves' entry sides.
constexpr std::size_t kVariantsPerShape = 1;

std::vector<MovementChoice> choices_from(const GenerationContext& base, const Program& program,
                                         std::initializer_list<const char*> kinds = {"normal", "stepping", "ceiling"}) {
    GenerationContext context = base;
    context.program = std::make_shared<const Program>(program);
    context.state = boundary_state(program);
    context.max_inputs = base.max_inputs - program.profile.duration;
    std::vector<MovementChoice> out;
    for (const char* kind : kinds)
        for (MovementChoice& choice : generate_choices(kind, context)) out.push_back(std::move(choice));
    return out;
}

// The appended program, unless the context's gate rules it out (the expansion's own screen, a sound bound).
std::optional<Program> append_screened(const GenerationContext& base, const Program& program,
                                       const MovementChoice& choice) {
    std::optional<Program> child = append_choice(program, choice);
    if (child && base.gate && !is_null(base.gate->check_program(std::make_shared<const Program>(*child), kNull).first))
        return std::nullopt;
    return child;
}

const std::string* lands_on(const MovementChoice& choice) {
    return choice.terminal_support.value ? &*choice.terminal_support.value : nullptr;
}

bool jumps(const MovementChoice& choice) { return !choice.profile.jump.empty() && choice.profile.jump.front(); }

// Whether the rows `child` added to `parent` hold the player on one side of the edge where the parent's ground region
// meets the child's: a step across the boundary two faces share.
bool steps_across_meeting(const Program& parent, const Program& child) {
    const auto from = ground_region(parent), to = ground_region(child);
    if (!from || !to) return false;
    const auto& rows = child.profile.position_constraints;
    for (std::size_t i = parent.profile.position_constraints.size(); i < rows.size(); ++i) {
        if (rows[i].mode != "X" && rows[i].mode != "Z") continue;
        const int a = rows[i].mode == "X" ? 0 : 1;
        const double rhs = rows[i].rhs.value;
        for (int lo = 0; lo < 2; ++lo) {
            const double departure = (*from)[a + (lo ? 0 : 2)], arrival = (*to)[a + (lo ? 2 : 0)];
            if (std::fabs(departure - rhs) <= kSameEdge && std::fabs(arrival - rhs) <= kSameEdge) return true;
        }
    }
    return false;
}

// Whether `child` jumps at the first input it adds to `parent`.
bool jumps_after(const Program& parent, const Program& child) {
    const auto at = static_cast<std::size_t>(parent.profile.duration);
    return at < child.profile.jump.size() && child.profile.jump[at];
}

HeldStrat appended(const HeldStrat& from, const Program& program, const MovementChoice& choice) {
    HeldStrat out = from;
    out.program = program;
    out.moves.push_back(describe(choice));
    out.ends.push_back(program.profile.duration);
    return out;
}

// At most `per_shape` strats per sequence of moves (the shape), the first in `strats`' order. A move's description
// carries the sides it enters from, so variants that differ in parkour terms are different shapes and never merged.
std::vector<HeldStrat> by_shape(std::vector<HeldStrat> strats, std::size_t per_shape) {
    std::map<std::vector<std::string>, std::size_t> kept;
    std::vector<HeldStrat> out;
    for (HeldStrat& strat : strats)
        if (kept[strat.moves]++ < per_shape) out.push_back(std::move(strat));
    return out;
}

// `to`, a strat from `from` grounded on `face`, with the face recorded and a step across the edge where the two
// faces' regions meet counted.
HeldStrat arrive(const HeldStrat& from, HeldStrat to, const std::string& face) {
    if (!from.face.empty() && from.face != face && steps_across_meeting(from.program, to.program)) ++to.meeting_steps;
    to.face = face;
    return to;
}

// `base` with the generators building only moves whose feet land or step on `faces`: the rest of the scene is no
// move of a held strat, and screening it is most of the cost.
GenerationContext confined(const GenerationContext& base, const std::set<std::string>& faces) {
    GenerationContext context = base;
    context.feet_allowed_fn = [faces, outer = base.feet_allowed_fn](const std::string& name) {
        return faces.count(name) && (!outer || outer(name));
    };
    return context;
}

// The ways to land on any of `faces` (see `landings`), per shape the steps across a meeting edge first.
std::vector<HeldStrat> landings_on(const GenerationContext& unconfined, const HeldStrat& from,
                                   const std::set<std::string>& faces, const std::string& move) {
    const GenerationContext base = confined(unconfined, faces);
    std::vector<HeldStrat> out;
    std::set<std::string> seen;
    auto keep = [&](const HeldStrat& strat, const std::string& face) {
        if (seen.insert(program_search_key(strat.program)).second) out.push_back(arrive(from, strat, face));
    };
    for (const MovementChoice& choice : choices_from(base, from.program)) {
        const std::string* onto = lands_on(choice);
        if ((onto && !faces.count(*onto)) || (!move.empty() && move_of(choice) != move)) continue;
        const std::optional<Program> child = append_screened(base, from.program, choice);
        if (!child) continue;
        if (onto) {
            keep(appended(from, *child, choice), *onto);
            continue;
        }
        const HeldStrat airborne = appended(from, *child, choice);
        // From the air a landing is free flight or a stepping case (the ceiling generator starts from the ground).
        for (const MovementChoice& landing : choices_from(base, *child, {"normal", "stepping"})) {
            const std::string* there = lands_on(landing);
            if (!there || !faces.count(*there) || jumps(landing)) continue;
            if (const std::optional<Program> landed = append_screened(base, *child, landing))
                keep(appended(airborne, *landed, landing), *there);
        }
    }
    std::stable_sort(out.begin(), out.end(),
                     [](const HeldStrat& x, const HeldStrat& y) { return x.meeting_steps > y.meeting_steps; });
    return by_shape(std::move(out), kVariantsPerShape);
}

// Whether the moves `to` appended to `from` keep to the leg's direction (held_strats); records in `to` the furthest
// plane a forward entry crossed.
bool keeps_direction(const HeldStrat& from, HeldStrat& to, const std::optional<LegClass>& leg) {
    if (!leg) return true;
    const auto& rows = to.program.profile.position_constraints;
    for (std::size_t i = from.program.profile.position_constraints.size(); i < rows.size(); ++i) {
        const PositionConstraint& row = rows[i];
        const std::string& name = row.name ? *row.name : "";
        if (name.size() <= 8 || name.compare(name.size() - 8, 8, ":outside") != 0 || (row.mode != "X" && row.mode != "Z"))
            continue;
        // Outside at or above the plane enters moving down the axis, and the reverse.
        const std::int64_t sign = row.cmp == "GE" ? -1 : 1;
        const int a = row.mode == "X" ? 0 : 1;
        if (!leg->allowed.count({row.mode, sign})) {
            if (from.forward) return false;
            continue;
        }
        if (leg->heading[a] * static_cast<double>(sign) <= 0.) continue;
        if (from.reached[a] > row.rhs.value * static_cast<double>(sign)) return false;
        to.forward = true;
    }
    // How far forward the new ticks' rows hold the player.
    const std::int64_t begin = from.program.profile.duration, end = to.program.profile.duration;
    for (std::int64_t t = begin; t <= end; ++t)
        for (int a = 0; a < 2; ++a) {
            if (leg->heading[a] == 0.) continue;
            const bool up = leg->heading[a] > 0.;
            double held = -INFINITY;
            for (const PositionConstraint& row : rows)
                if (row.t1 == t && !row.t2 && row.mode == (a == 0 ? "X" : "Z") &&
                    (row.cmp == "EQ" || row.cmp == (up ? "GE" : "LE")))
                    held = std::max(held, up ? row.rhs.value : -row.rhs.value);
            to.reached[a] = std::max(to.reached[a], held);
        }
    return true;
}

}  // namespace

std::string move_of(const MovementChoice& choice) {
    std::string kind = jumps(choice) ? "jump" : "run";
    for (const CaseEvent& event : choice.profile.case_events) kind = event.movement_case;
    return kind;
}

std::string describe(const MovementChoice& choice) {
    std::set<std::string> sides;
    for (const PositionConstraint& row : choice.profile.position_constraints) {
        const std::string& name = row.name ? *row.name : "";
        if (name.size() > 8 && name.compare(name.size() - 8, 8, ":outside") == 0 && (row.mode == "X" || row.mode == "Z"))
            sides.insert(std::string(1, row.mode == "X" ? 'x' : 'z') + (row.cmp == "GE" ? "+" : "-"));
    }
    std::string move = move_of(choice);
    for (const std::string& side : sides) move += " " + side;
    const std::string* onto = lands_on(choice);
    return move + " " + std::to_string(choice.profile.duration) + "t onto " + (onto ? *onto : "air");
}

std::vector<MoveFacts> move_facts(const HeldStrat& strat, std::size_t first, const std::array<double, 2>& guide,
                                  const std::array<double, 2>& direction) {
    // The held set's faces: every ground contact the strat schedules.
    std::array<double, 4> faces{INFINITY, INFINITY, -INFINITY, -INFINITY};
    for (const ContactEvent& e : strat.program.profile.contact_events) {
        if (e.axis != "Y" || e.direction != -1 || !e.regions) continue;
        for (const Region& r : *e.regions)
            for (int k = 0; k < 4; ++k) faces[k] = k < 2 ? std::min(faces[k], r[k].value) : std::max(faces[k], r[k].value);
    }
    // The range of a linear function n . (p - origin) over a box, with unbounded sides.
    auto range = [](const std::array<double, 4>& box, const std::array<double, 2>& n, const std::array<double, 2>& origin) {
        double lo = 0., hi = 0.;
        for (int a = 0; a < 2; ++a) {
            if (n[a] == 0.) continue;
            const double u = (box[a] - origin[a]) * n[a], v = (box[a + 2] - origin[a]) * n[a];
            lo += std::min(u, v);
            hi += std::max(u, v);
        }
        return std::pair{lo, hi};
    };
    auto off = [](std::pair<double, double> r) { return r.first > 0. ? r.first : r.second < 0. ? -r.second : 0.; };
    const std::array<double, 2> normal{-direction[1], direction[0]};
    const auto& rows = strat.program.profile.position_constraints;
    std::vector<MoveFacts> out;
    for (std::size_t m = first; m < strat.moves.size(); ++m) {
        const std::int64_t begin = m ? strat.ends[m - 1] : 0, end = strat.ends[m];
        MoveFacts facts{strat.moves[m], end - begin, 0., 0.};
        for (std::int64_t t = begin; t <= end; ++t) {
            std::array<double, 4> box = faces;
            for (const PositionConstraint& row : rows) {
                if (row.t1 != t || row.t2 || (row.mode != "X" && row.mode != "Z")) continue;
                const int a = row.mode == "X" ? 0 : 1;
                if (row.cmp == "GE" || row.cmp == "EQ") box[a] = std::max(box[a], row.rhs.value);
                if (row.cmp == "LE" || row.cmp == "EQ") box[a + 2] = std::min(box[a + 2], row.rhs.value);
            }
            if (box[0] > box[2] || box[1] > box[3]) continue;
            facts.offset = std::max(facts.offset, off(range(box, normal, guide)));
            const double dx = std::max({0., box[0] - guide[0], guide[0] - box[2]});
            const double dz = std::max({0., box[1] - guide[1], guide[1] - box[3]});
            facts.distance = std::max(facts.distance, std::hypot(dx, dz));
        }
        out.push_back(std::move(facts));
    }
    return out;
}

std::vector<HeldStrat> landings(const GenerationContext& base, const HeldStrat& from, const std::string& face,
                                const std::string& move) {
    return landings_on(base, from, {face}, move);
}

std::vector<HeldStrat> held_strats(const GenerationContext& base, const Program& start, const HeldFace& entry,
                                   const std::vector<std::string>& faces, const std::string& takeoff,
                                   const std::array<double, 2>& progress, std::int64_t max_held) {
    const std::set<std::string> set(faces.begin(), faces.end());
    const GenerationContext on_faces = confined(base, set);
    const std::optional<LegClass> leg =
        std::hypot(progress[0], progress[1]) > 0. ? std::optional<LegClass>(leg_class(progress[0], progress[1]))
                                                  : std::nullopt;
    std::vector<HeldStrat> level;
    for (const HeldStrat& entered :
         landings(base, HeldStrat{start, {}, 0, 0, 0, ""}, entry.face, entry.entry)) {
        const std::int64_t landed = entered.program.profile.duration;
        HeldStrat on_set = entered;
        on_set.entry = entered.moves.size();
        auto held_of = [&](const HeldStrat& strat) { return strat.program.profile.duration - landed; };
        // The jumps onto a face of the set from a strat on it (a grind or ceiling hop ends at its ceiling contact and
        // lands with the next choice; a slab boost to another face of the set is one too).
        auto hops = [&](const HeldStrat& strat) {
            std::vector<HeldStrat> out;
            for (HeldStrat hop : landings_on(base, strat, set, ""))
                if (jumps_after(strat.program, hop.program) && keeps_direction(strat, hop, leg))
                    out.push_back(std::move(hop));
            return out;
        };
        std::int64_t shortest = std::numeric_limits<std::int64_t>::max();
        for (const HeldStrat& hop : hops(on_set)) shortest = std::min(shortest, held_of(hop));
        // All run ticks first, on any face of the set: fewer than the shortest jump, or up to the held bound when none
        // fits. Per tick, one run onto each face (a normal step joins two faces).
        std::vector<HeldStrat> runs{on_set}, ends{on_set};
        for (std::int64_t r = 1; r < shortest && !ends.empty(); ++r) {
            std::vector<HeldStrat> next;
            for (const HeldStrat& strat : ends) {
                if (held_of(strat) >= max_held) continue;
                std::set<std::string> ran_onto;
                for (const MovementChoice& choice : choices_from(on_faces, strat.program)) {
                    const std::string* onto = lands_on(choice);
                    if (jumps(choice) || choice.profile.duration != 1 || !onto || !set.count(*onto) ||
                        ran_onto.count(*onto))
                        continue;
                    if (const std::optional<Program> child = append_screened(on_faces, strat.program, choice)) {
                        HeldStrat ran = arrive(strat, appended(strat, *child, choice), *onto);
                        if (!keeps_direction(strat, ran, leg)) continue;
                        next.push_back(std::move(ran));
                        ran_onto.insert(*onto);
                    }
                }
            }
            ends = std::move(next);
            runs.insert(runs.end(), ends.begin(), ends.end());
        }
        // Then one, two, ... jumps after each run count; a strat grounded on the takeoff face is a held strat.
        std::vector<HeldStrat> frontier = runs;
        while (!frontier.empty()) {
            std::vector<HeldStrat> next;
            for (const HeldStrat& strat : frontier) {
                if (strat.face == takeoff) {
                    level.push_back(strat);
                    level.back().held = held_of(strat);
                }
                for (HeldStrat hop : hops(strat)) {
                    if (held_of(hop) > max_held) continue;
                    ++hop.jumps;
                    next.push_back(std::move(hop));
                }
            }
            frontier = by_shape(std::move(next), kVariantsPerShape);
        }
    }
    std::stable_sort(level.begin(), level.end(), [](const HeldStrat& x, const HeldStrat& y) {
        if (x.held != y.held) return x.held < y.held;
        if (x.jumps != y.jumps) return x.jumps < y.jumps;
        return x.meeting_steps > y.meeting_steps;
    });
    return level;
}

}  // namespace pkc::frame
