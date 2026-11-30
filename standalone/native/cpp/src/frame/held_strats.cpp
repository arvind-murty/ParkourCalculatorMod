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
#include "../value_ops.hpp"

namespace pkc::frame {
namespace {

// Two region edges are one edge when they agree to this (the solver margin is 1e-4).
constexpr double kSameEdge = 2e-4;
// The side variants kept per shape of moves while enumerating.
constexpr std::size_t kVariantsPerShape = 2;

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

// The region of the program's last ground contact, [x lo, z lo, x hi, z hi].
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
    return out;
}

// At most `per_shape` strats per sequence of moves (the shape), the first in `strats`' order: a shape's other
// variants differ only in sides and enter later as variants of a shape being solved.
std::vector<HeldStrat> by_shape(std::vector<HeldStrat> strats, std::size_t per_shape) {
    std::map<std::vector<std::string>, std::size_t> kept;
    std::vector<HeldStrat> out;
    for (HeldStrat& strat : strats)
        if (kept[strat.moves]++ < per_shape) out.push_back(std::move(strat));
    return out;
}

}  // namespace

std::string move_of(const MovementChoice& choice) {
    std::string kind = jumps(choice) ? "jump" : "run";
    for (const CaseEvent& event : choice.profile.case_events) kind = event.movement_case;
    return kind;
}

std::string describe(const MovementChoice& choice) {
    const std::string* onto = lands_on(choice);
    return move_of(choice) + " " + std::to_string(choice.profile.duration) + "t onto " + (onto ? *onto : "air");
}

std::vector<HeldStrat> landings(const GenerationContext& base, const HeldStrat& from, const std::string& face,
                                const std::string& move) {
    std::vector<HeldStrat> out;
    std::set<std::string> seen;
    auto keep = [&](const HeldStrat& strat) {
        if (seen.insert(program_search_key(strat.program)).second) out.push_back(strat);
    };
    for (const MovementChoice& choice : choices_from(base, from.program)) {
        const std::string* onto = lands_on(choice);
        if ((onto && *onto != face) || (!move.empty() && move_of(choice) != move)) continue;
        const std::optional<Program> child = append_screened(base, from.program, choice);
        if (!child) continue;
        if (onto) {
            keep(appended(from, *child, choice));
            continue;
        }
        const HeldStrat airborne = appended(from, *child, choice);
        // From the air a landing is free flight or a stepping case (the ceiling generator starts from the ground).
        for (const MovementChoice& landing : choices_from(base, *child, {"normal", "stepping"})) {
            const std::string* there = lands_on(landing);
            if (!there || *there != face || jumps(landing)) continue;
            if (const std::optional<Program> landed = append_screened(base, *child, landing))
                keep(appended(airborne, *landed, landing));
        }
    }
    return by_shape(std::move(out), kVariantsPerShape);
}

std::vector<HeldStrat> held_strats(const GenerationContext& base, const Program& start,
                                   const std::vector<HeldFace>& faces, std::int64_t max_held) {
    std::vector<HeldStrat> level;
    for (HeldStrat strat : landings(base, HeldStrat{start, {}, 0, 0, 0}, faces.at(0).face, faces.at(0).entry))
        level.push_back(std::move(strat));
    std::vector<std::int64_t> first_landing;  // per strat in `level`: the tick it landed on the first face
    for (const HeldStrat& strat : level) first_landing.push_back(strat.program.profile.duration);
    for (std::size_t f = 0; f < faces.size(); ++f) {
        const std::string& face = faces[f].face;
        std::vector<HeldStrat> exits;
        std::vector<std::int64_t> exit_landing;
        for (std::size_t s = 0; s < level.size(); ++s) {
            const HeldStrat& on_face = level[s];
            const std::int64_t landed = first_landing[s];
            auto held_of = [&](const Program& p) { return p.profile.duration - landed; };
            // The jumps back onto this face from a strat on it (a grind or ceiling hop ends at its ceiling contact and
            // lands with the next choice), and the shortest of them from where the strat landed.
            auto hops = [&](const HeldStrat& strat) {
                std::vector<HeldStrat> out;
                for (HeldStrat hop : landings(base, strat, face, ""))
                    if (jumps_after(strat.program, hop.program)) out.push_back(std::move(hop));
                return out;
            };
            std::int64_t shortest = std::numeric_limits<std::int64_t>::max();
            for (const HeldStrat& hop : hops(on_face))
                shortest = std::min(shortest, hop.program.profile.duration - on_face.program.profile.duration);
            // All run ticks first: fewer than the shortest jump, or up to the held bound when none fits.
            std::vector<HeldStrat> runs{on_face};
            for (std::int64_t r = 1; r < shortest && held_of(runs.back().program) < max_held; ++r) {
                std::optional<HeldStrat> next;
                for (const MovementChoice& choice : choices_from(base, runs.back().program)) {
                    if (jumps(choice) || choice.profile.duration != 1 || !lands_on(choice) || *lands_on(choice) != face)
                        continue;
                    if (const std::optional<Program> child = append_screened(base, runs.back().program, choice)) {
                        next = appended(runs.back(), *child, choice);
                        break;
                    }
                }
                if (!next) break;
                runs.push_back(std::move(*next));
            }
            // Then one, two, ... jumps back onto the face after each run count.
            std::vector<HeldStrat> frontier = runs;
            while (!frontier.empty()) {
                std::vector<HeldStrat> next;
                for (const HeldStrat& strat : frontier) {
                    exits.push_back(strat);
                    exit_landing.push_back(landed);
                    for (HeldStrat hop : hops(strat)) {
                        if (held_of(hop.program) > max_held) continue;
                        ++hop.jumps;
                        next.push_back(std::move(hop));
                    }
                }
                frontier = by_shape(std::move(next), kVariantsPerShape);
            }
        }
        if (f + 1 == faces.size()) {
            level = std::move(exits);
            first_landing = std::move(exit_landing);
            break;
        }
        // Land on the next held face.
        std::vector<HeldStrat> stepped;
        std::vector<std::int64_t> stepped_landing;
        for (std::size_t s = 0; s < exits.size(); ++s)
            for (HeldStrat strat : landings(base, exits[s], faces[f + 1].face, faces[f + 1].entry)) {
                if (strat.program.profile.duration - exit_landing[s] > max_held) continue;
                strat.meeting_steps += steps_across_meeting(exits[s].program, strat.program);
                stepped.push_back(std::move(strat));
                stepped_landing.push_back(exit_landing[s]);
            }
        // Per shape, steps across the meeting edge first.
        std::vector<std::size_t> order(stepped.size());
        for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
        std::stable_sort(order.begin(), order.end(), [&](std::size_t x, std::size_t y) {
            return stepped[x].meeting_steps > stepped[y].meeting_steps;
        });
        std::map<std::vector<std::string>, std::size_t> kept;
        level.clear();
        first_landing.clear();
        for (std::size_t i : order)
            if (kept[stepped[i].moves]++ < kVariantsPerShape) {
                level.push_back(std::move(stepped[i]));
                first_landing.push_back(stepped_landing[i]);
            }
    }
    for (std::size_t s = 0; s < level.size(); ++s) level[s].held = level[s].program.profile.duration - first_landing[s];
    std::stable_sort(level.begin(), level.end(), [](const HeldStrat& x, const HeldStrat& y) {
        if (x.held != y.held) return x.held < y.held;
        if (x.jumps != y.jumps) return x.jumps < y.jumps;
        return x.meeting_steps > y.meeting_steps;
    });
    return level;
}

}  // namespace pkc::frame
