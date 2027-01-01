// A list's tick problem, its solve and its program.
#include "pkc/search/backward/list.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "../../schema.hpp"
#include "low_walls.hpp"
#include "pkc/numerics/builders.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/validation/numerical.hpp"

namespace pkc::backward {
namespace {

// The reach of the first made-up tick: farther than any place is wide.
constexpr double kFirstReach = 60.;
// Room for the player's own speed against rounding.
constexpr double kSpeedRoom = 1e-9;

// Moves on by a tick's push.
void step(std::array<double, 2>& at, std::array<double, 2>& speed, const std::array<double, 2>& push, double friction) {
    for (std::size_t a = 0; a < 2; ++a) {
        const double moved = speed[a] + push[a];
        at[a] += moved;
        speed[a] = moved * friction;
    }
}

// A tick's planned wall hits: it ends on the wall and carries nothing on. `origin`: what the stops count from.
void stop_at_walls(const std::vector<TickProblem::Stop>& stops, std::size_t tick, const std::array<double, 2>& origin,
                   std::array<double, 2>& at, std::array<double, 2>& speed) {
    for (const TickProblem::Stop& s : stops)
        if (s.tick == static_cast<std::int64_t>(tick)) at[static_cast<std::size_t>(s.axis)] = origin[static_cast<std::size_t>(s.axis)] + s.plane, speed[static_cast<std::size_t>(s.axis)] = 0.;
}

// The planned wall hits of a row of moves, by the row's ticks.
struct RowHits {
    std::vector<std::pair<std::int64_t, const PlaceMove::Hit*>> all;

    void add(const PlaceMove& move, std::int64_t from) {
        for (const PlaceMove::Hit& h : move.hits) all.push_back({from + h.tick, &h});
    }
    // Before a hit the player is in front of the wall, on its tick the wall stops them.
    void stop(TickProblem& p, std::size_t from, const std::array<double, 2>& origin) const {
        for (const auto& [tick, h] : all) {
            const auto a = static_cast<std::size_t>(h->axis), t = from + static_cast<std::size_t>(tick);
            const double plane = h->plane - origin[a];
            p.stops.push_back({static_cast<std::int64_t>(t), h->axis, plane, h->direction, h->past.value_or(kSolverMargin)});
            if (h->direction > 0) p.high[a][t] = std::min(p.high[a][t], plane);
            else p.low[a][t] = std::max(p.low[a][t], plane);
        }
    }
    // A move's limit without what holds the player in front of a wall they stand on there.
    Limit on_the_walls(Limit l, std::int64_t from) const {
        for (const auto& [tick, h] : all)
            if (h->axis == l.axis && tick + 1 == from + l.state) {
                if (in_front_of(*h, l.low, false)) l.low = -kOpen;
                if (in_front_of(*h, l.high, true)) l.high = kOpen;
            }
        return l;
    }
};

// What the weaker keys of a tick on the ground and a sprint that ended before it leave of its push, and what the sprint's end leaves
// of an air tick's: that one still has the sprint of the tick before it.
class PushLeft {
public:
    PushLeft() {
        const auto push = [](std::vector<bool> grounded, std::vector<bool> jump, std::size_t tick, std::optional<WeakerPress> press, bool unsprinted) {
            CoefficientRequest request;
            request.grounded = std::move(grounded), request.jump = std::move(jump), request.shared_movement = true;
            request.inputs.incoming_sprint = true, request.inputs.force45 = true;
            if (press) request.pressed_ticks = {{static_cast<std::int64_t>(tick), *press}};
            if (unsprinted) request.contacts.push_back({1, 0});
            return compile_coefficients(request).magnitude.at(tick);
        };
        for (const bool jump : {false, true})
            for (const bool unsprinted : {false, true})
                for (const std::optional<WeakerPress> press : {std::optional<WeakerPress>{}, std::optional(WeakerPress::strafe_jump), std::optional(WeakerPress::no_sprint)})
                    if (jump || press != WeakerPress::strafe_jump)
                        ground_[jump][unsprinted][index(press)] = push({true, true}, {false, jump}, 1, press, unsprinted) / push({true, true}, {false, jump}, 1, {}, false);
        air_ = push({true, false, false}, {true, false, false}, 2, {}, true) / push({true, false, false}, {true, false, false}, 2, {}, false);
    }
    double ground(bool jump, bool unsprinted, std::optional<WeakerPress> press) const { return ground_[jump][unsprinted][index(press)]; }
    double air() const { return air_; }

private:
    static std::size_t index(std::optional<WeakerPress> press) { return press ? 1 + static_cast<std::size_t>(*press) : 0; }
    double ground_[2][2][3]{}, air_ = 1.;
};

std::optional<WeakerPress> press_on(const PlaceMove& move, std::int64_t tick) {
    for (const PressedTick& p : move.presses)
        if (p.input == tick) return p.press;
    return std::nullopt;
}

// Weakens a move's pushes, `radius` from its first tick on. `unsprinted`: the ticks without a sprint, from the one before the move on.
void weaken(double* radius, const PlaceMove& move, std::vector<bool>::const_iterator unsprinted) {
    static const PushLeft left;
    const Profile& p = move.choice->profile;
    for (std::size_t t = 0; t < static_cast<std::size_t>(move.ticks); ++t, ++unsprinted) {
        const double share = p.grounded.at(t)  ? left.ground(p.jump.at(t), unsprinted[1], press_on(move, static_cast<std::int64_t>(t)))
                             : unsprinted[0] ? left.air()
                                             : 1.;
        if (share != 1.) radius[t] = (radius[t] - kDiskAllowance) * share + kDiskAllowance;
    }
}

Path path_of(const ListProblem& problem, const TickAnswer& answer) {
    const std::vector<double>& friction = problem.ticks.friction;
    Path out;
    out.keeps = friction[1];
    std::array<double, 2> at = problem.origin, speed{};
    for (std::size_t t = 0; t < answer.pushes.size(); ++t) {
        if (t == 1) out.stood = at, out.stepped = answer.pushes[t];
        if (t >= kMadeUp) out.positions.push_back(at);
        step(at, speed, answer.pushes[t], friction[t]);
        stop_at_walls(problem.ticks.stops, t, problem.origin, at, speed);
        if (t >= kMadeUp) out.pushes.push_back(answer.pushes[t]);
    }
    out.positions.push_back(at);
    out.leaves = speed;
    return out;
}

}  // namespace

bool one_place(const Arrival& arrival) {
    const auto point = [](const Rect& r) { return r[0] == r[2] && r[1] == r[3]; };
    return point(arrival.stood) && point(arrival.begin);
}

double most_moved(const Arrival& arrival, double speed) {
    const double moved = speed / arrival.keeps;
    if (one_place(arrival)) return moved;
    return std::min(moved, arrival.keeps > .9 ? kMostInAir : kMostOnGround);  // an air tick keeps 0.91, one on the ground 0.546
}

Begin players_begin(const PlaceMoves& all) { return {all.start, all.player_speed + kSpeedRoom, true}; }

ListProblem list_problem(const PlaceMoves& all, const std::vector<int>& moves, const Arrival& arrival, double speed,
                         const std::vector<Limit>& more) {
    const Rect &stood = arrival.stood, &begin = arrival.begin;
    ListProblem out;
    out.origin = {(stood[0] + stood[2]) / 2, (stood[1] + stood[3]) / 2};
    TickProblem& p = out.ticks;
    p.radius = {kFirstReach, most_moved(arrival, speed)};
    p.friction = {0., arrival.keeps};
    for (const int id : moves) {
        const PlaceMove& m = all.move(id);
        for (const double r : m.pushes) p.radius.push_back(r + kDiskAllowance);
        p.friction.insert(p.friction.end(), m.frictions.begin(), m.frictions.end());
    }
    const std::size_t states = p.radius.size() + 1;
    for (std::size_t a = 0; a < 2; ++a) {
        p.low[a].assign(states, -kOpen);
        p.high[a].assign(states, kOpen);
        p.low[a][1] = stood[a] - out.origin[a];
        p.high[a][1] = stood[a + 2] - out.origin[a];
        p.low[a][2] = begin[a] - out.origin[a];
        p.high[a][2] = begin[a + 2] - out.origin[a];
    }
    const auto add = [&](const Limit& l, std::int64_t from) {
        const auto a = static_cast<std::size_t>(l.axis), state = kMadeUp + static_cast<std::size_t>(from + l.state);
        if (state >= states) return;  // a move's last rows can reach past its end
        p.low[a][state] = std::max(p.low[a][state], l.low - out.origin[a]);
        p.high[a][state] = std::min(p.high[a][state], l.high - out.origin[a]);
    };
    RowHits hits;
    std::int64_t from = 0;
    for (const int id : moves) hits.add(all.move(id), from), from += all.move(id).ticks;
    from = 0;
    for (const int id : moves) {
        for (const Limit& l : all.move(id).limits) add(hits.all.empty() ? l : hits.on_the_walls(l, from), from);
        from += all.move(id).ticks;
    }
    for (const Limit& l : more) add(l, 0);
    if (hits.all.empty() && std::all_of(moves.begin(), moves.end(), [&](int id) { return all.move(id).presses.empty(); })) return out;
    hits.stop(p, kMadeUp, out.origin);
    std::vector<bool> unsprinted(p.radius.size() + 1, false);
    for (const TickProblem::Stop& s : p.stops) unsprinted[static_cast<std::size_t>(s.tick) + 1] = true;
    std::size_t at = kMadeUp;
    for (const int id : moves) {
        for (const PressedTick& press : all.move(id).presses)
            if (press.press == WeakerPress::no_sprint) unsprinted[at + static_cast<std::size_t>(press.input)] = true;
        weaken(&p.radius[at], all.move(id), unsprinted.begin() + static_cast<std::ptrdiff_t>(at - 1));
        at += static_cast<std::size_t>(all.move(id).ticks);
    }
    return out;
}

bool in_front_of(const PlaceMove::Hit& hit, double bound, bool upper) {
    return (hit.direction > 0) == upper && std::abs(bound - hit.plane) < 2.5 * kSolverMargin;
}

void stand_on_the_walls(Route& route, Plan& plan, const PlaceMoves& all, const std::vector<int>& moves, std::int64_t first) {
    for (const int id : moves) {
        for (const PlaceMove::Hit& h : all.move(id).hits) {
            const auto falls_away = [&](const ConstraintRow& r) {
                return r.mode == (h.axis == 0 ? ConstraintMode::x : ConstraintMode::z) && !r.t2 && r.t1 == first + h.tick + 1 &&
                       r.cmp == (h.direction > 0 ? Comparison::less_equal : Comparison::greater_equal) && in_front_of(h, r.rhs, h.direction > 0);
            };
            for (std::vector<ConstraintRow>* rows : {&route.profile.profile.position_constraints, &plan.walls})
                rows->erase(std::remove_if(rows->begin(), rows->end(), falls_away), rows->end());
            route.profile.profile.constraint_owners.reset();  // one for each row there was
        }
        first += all.move(id).ticks;
    }
}

namespace {

// The two made-up ticks of an arrival at one place and one speed.
std::array<std::array<double, 2>, 2> made_up(const ListProblem& problem, const Arrival& arrival) {
    const Rect &stood = arrival.stood, &begin = arrival.begin;
    return {{{stood[0] - problem.origin[0], stood[1] - problem.origin[1]}, {begin[0] - stood[0], begin[1] - stood[1]}}};
}

// The problem behind them, from that place at that speed; none: the list can't begin so.
std::optional<TickProblem> from_one_place(const ListProblem& problem, const Arrival& arrival) {
    const TickProblem& p = problem.ticks;
    const Rect& begin = arrival.begin;
    const std::array<double, 2> moved = made_up(problem, arrival)[1];
    if (std::hypot(moved[0], moved[1]) > p.radius[1]) return std::nullopt;  // faster than allowed
    TickProblem q;
    q.radius.assign(p.radius.begin() + kMadeUp, p.radius.end());
    q.friction.assign(p.friction.begin() + kMadeUp, p.friction.end());
    for (std::size_t a = 0; a < 2; ++a) {
        for (const std::size_t s : {std::size_t{1}, std::size_t{2}})
            if (p.low[a][s] > p.high[a][s]) return std::nullopt;  // the list's own limits leave the start out
        const double at = begin[a] - problem.origin[a];
        q.velocity[a] = moved[a] * p.friction[1];
        for (std::size_t s = kMadeUp; s < p.low[a].size(); ++s) {
            q.low[a].push_back(s == kMadeUp ? -kOpen : p.low[a][s] - at);
            q.high[a].push_back(s == kMadeUp ? kOpen : p.high[a][s] - at);
        }
    }
    for (TickProblem::Stop s : p.stops) {
        const auto a = static_cast<std::size_t>(s.axis);
        s.tick -= kMadeUp, s.plane -= begin[a] - problem.origin[a];
        q.stops.push_back(s);
    }
    const auto pulls = [](const std::array<double, 2>& v) { return v[0] != 0. || v[1] != 0.; };
    if (p.pull.size() > kMadeUp && std::any_of(p.pull.begin() + kMadeUp, p.pull.end(), pulls))
        q.pull.assign(p.pull.begin() + kMadeUp, p.pull.end());
    return q;
}

// Whether some state's limits leave no room at all, which the tick solver isn't asked about.
bool no_room(const TickProblem& p) {
    for (std::size_t a = 0; a < 2; ++a)
        for (std::size_t s = 0; s < p.low[a].size(); ++s)
            if (p.low[a][s] > p.high[a][s]) return true;
    return false;
}

}  // namespace

TickAnswer solve_list(const ListProblem& problem, const Arrival& arrival) {
    if (!one_place(arrival)) return solve_ticks(problem.ticks);
    const std::optional<TickProblem> behind = from_one_place(problem, arrival);
    TickAnswer out;
    out.verdict = TickVerdict::infeasible;
    if (behind) out = solve_ticks(*behind);
    const auto front = made_up(problem, arrival);
    if (out.verdict == TickVerdict::feasible) out.pushes.insert(out.pushes.begin(), front.begin(), front.end());
    return out;
}

FullPath list_at_full_strength(const ListProblem& problem, const Arrival& arrival, const PushProof& proof) {
    if (no_room(problem.ticks)) return {FullStrengthVerdict::impossible, std::nullopt};
    const std::optional<TickProblem> behind = one_place(arrival) ? from_one_place(problem, arrival) : problem.ticks;
    if (!behind) return {FullStrengthVerdict::impossible, std::nullopt};
    std::vector<double> full;
    for (const double radius : behind->radius) full.push_back(radius - kDiskAllowance);
    if (!one_place(arrival)) std::fill_n(full.begin(), kMadeUp, 0.);  // the arrival's boxes and speed say what these may be
    FullStrengthPushes found = proof(*behind, full);
    if (found.verdict != FullStrengthVerdict::possible) {
        if (!one_place(arrival))
            for (std::int64_t& tick : found.short_ticks) tick -= static_cast<std::int64_t>(kMadeUp);
        return {found.verdict, std::nullopt, std::move(found.short_ticks)};
    }
    const auto front = made_up(problem, arrival);
    if (one_place(arrival)) found.pushes.insert(found.pushes.begin(), front.begin(), front.end());
    TickAnswer answer;
    answer.pushes = std::move(found.pushes);
    return {found.verdict, path_of(problem, answer)};
}

const std::vector<Arrival>& ListSolver::arrivals(const Begin& begin) const {
    return begin.players_start ? players_ : all_.place(begin.place).arrivals;
}

std::optional<Path> ListSolver::solve(const std::vector<int>& moves, const Arrival& arrival, double speed, const std::vector<Limit>& more) {
    const ListProblem problem = list_problem(all_, moves, arrival, speed, more);
    if (no_room(problem.ticks)) return std::nullopt;
    ++solves_;
    const TickAnswer answer = solve_list(problem, arrival);
    if (answer.verdict != TickVerdict::feasible) return std::nullopt;
    return path_of(problem, answer);
}

ListSolver::Unstepped ListSolver::unstepped(const std::vector<int>& moves, const Arrival& arrival, double speed, const std::vector<Limit>& more, const Path& path) {
    const auto may_step = [&](int id) {
        const std::vector<PlaceMove::Hit>& hits = all_.move(id).hits;
        return std::any_of(hits.begin(), hits.end(), [](const PlaceMove::Hit& h) { return h.may_step; });
    };
    if (std::none_of(moves.begin(), moves.end(), may_step)) return {path};
    const ListProblem problem = list_problem(all_, moves, arrival, speed, more);
    Pushes pushes{{path.stood[0] - problem.origin[0], path.stood[1] - problem.origin[1]}, path.stepped};
    pushes.insert(pushes.end(), path.pushes.begin(), path.pushes.end());
    backward::Unstepped found = backward::unstepped(all_, moves, problem, arrival, std::move(pushes));
    solves_ += found.solves;
    if (!found.pushes) return {std::nullopt, found.none};
    TickAnswer answer;
    answer.pushes = std::move(*found.pushes);
    return {path_of(problem, answer)};
}

std::optional<ListEnd> ListSolver::end_of(const std::vector<int>& moves, const Begin& begin, std::vector<std::optional<Path>>* paths) {
    for (const Arrival& arrival : arrivals(begin)) {
        std::optional<Path> path = solve(moves, arrival, begin.speed);
        std::optional<ListEnd> end;
        if (path) end = {path->positions.back(), path->leaves, {}};
        if (paths) paths->push_back(std::move(path));
        if (!end) continue;
        std::int64_t left = 0;  // ticks behind the move
        for (auto id = moves.rbegin(); id != moves.rend() && left < 2; left += all_.move(*id).ticks, ++id) {
            const PlaceMove& m = all_.move(*id);
            for (const PlaceMove::Hit& h : m.hits)
                if (const std::int64_t behind = left + m.ticks - 1 - h.tick; behind < 2) end->unsprinted[static_cast<std::size_t>(1 - behind)] = true;
            if (left == 0 && press_on(m, m.ticks - 1) == WeakerPress::no_sprint) end->unsprinted[0] = true;
        }
        return end;
    }
    return std::nullopt;
}

std::optional<ListEnd> ListSolver::one_more(const ListEnd& from, const PlaceMove& move) {
    TickProblem p;
    p.velocity = from.speed;
    for (const double r : move.pushes) p.radius.push_back(r + kDiskAllowance);
    p.friction = move.frictions;
    const std::size_t ticks = p.radius.size();
    for (std::size_t a = 0; a < 2; ++a) p.low[a].assign(ticks + 1, -kOpen), p.high[a].assign(ticks + 1, kOpen);
    RowHits hits;
    hits.add(move, 0);
    for (Limit l : move.limits) {
        if (!hits.all.empty()) l = hits.on_the_walls(l, 0);
        const auto a = static_cast<std::size_t>(l.axis), s = static_cast<std::size_t>(l.state);
        if (s > ticks) continue;
        p.low[a][s] = std::max(p.low[a][s], l.low - from.at[a]);
        p.high[a][s] = std::min(p.high[a][s], l.high - from.at[a]);
        // The solver doesn't move the first state, so its limits are checked here.
        if (p.low[a][s] > p.high[a][s] || (s == 0 && (p.low[a][s] > 0. || p.high[a][s] < 0.))) return std::nullopt;
    }
    hits.stop(p, 0, from.at);
    std::vector<bool> unsprinted(ticks + 2, false);  // from the tick before the move on
    unsprinted[0] = from.unsprinted[0], unsprinted[1] = from.unsprinted[1];
    for (const TickProblem::Stop& s : p.stops) {
        const auto a = static_cast<std::size_t>(s.axis);
        if (s.tick == 0 && (p.low[a][0] > 0. || p.high[a][0] < 0.)) return std::nullopt;  // behind the wall already
        unsprinted[static_cast<std::size_t>(s.tick) + 2] = true;
    }
    for (const PressedTick& press : move.presses)
        if (press.press == WeakerPress::no_sprint) unsprinted[static_cast<std::size_t>(press.input) + 1] = true;
    if (!move.presses.empty() || std::find(unsprinted.begin(), unsprinted.end(), true) != unsprinted.end()) weaken(p.radius.data(), move, unsprinted.begin());
    ++solves_;
    const TickAnswer answer = solve_ticks(p);
    if (answer.verdict != TickVerdict::feasible) return std::nullopt;
    ListEnd out = from;
    for (std::size_t t = 0; t < ticks; ++t) {
        step(out.at, out.speed, answer.pushes[t], p.friction[t]);
        stop_at_walls(p.stops, t, from.at, out.at, out.speed);
    }
    out.unsprinted = {unsprinted[ticks], unsprinted[ticks + 1]};
    return out;
}

std::optional<ListProgram> ListSolver::program(const std::vector<int>& moves, const Arrival& arrival, const Path& path) const {
    // The solver prepares a program only from a face; a start in the air is put over it by the replay.
    const SceneGeometry& geometry = scene_geometry(scene_);
    const Rect& over = geometry.face(arrival.over).regions.front();
    const std::array<double, 2> at = arrival.front ? path.stood : path.positions.at(0), speed = arrival.front ? path.stepped : path.carried();
    const Scene own = scene_from(scene_, arrival.over, {std::clamp(at[0], over[0], over[2]), std::clamp(at[1], over[1], over[3])}, speed);
    // Without keys: the search keeps lists by their moves, and a whole route it hands out is made anew.
    std::optional<Program> program = arrival.front ? append_choice(*arrival.program, *arrival.front, false) : std::optional<Program>(*arrival.program);
    for (const int id : moves)
        if (program) program = append_choice(*program, *all_.move(id).choice, false);
    if (!program) return std::nullopt;
    Preparation ready = gate_prepare(own, geometry, *program, false);
    stand_on_the_walls(ready.route, ready.plan, all_, moves, arrival.lead());
    Coefficients compiled = compile_coefficients(coefficient_request(ready.route, ready.plan));
    Problem problem = numerical_problem(ready.route, ready.plan, compiled, nullptr);
    return ListProgram{std::move(*program), std::move(ready), std::move(compiled), std::move(problem)};
}

Candidate candidate_of(ListProgram& list, const Arrival& arrival, const Path& path) {
    std::vector<std::array<double, 2>> pushes;
    list.problem.position = path.positions.at(0);
    list.problem.velocity = path.carried();
    if (arrival.front) {  // its movement is the start's speed
        list.problem.position = path.stood;
        list.problem.velocity = path.stepped;
        pushes.push_back({0., 0.});
    }
    pushes.insert(pushes.end(), path.pushes.begin(), path.pushes.end());
    Candidate out = validate_controls(list.problem, pushes);
    out.raw_movement = raw_movement(list.problem, out);
    out.friction = list.problem.friction;
    return out;
}

}  // namespace pkc::backward
