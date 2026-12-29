// A list's tick problem, its solve and its program.
#include "pkc/search/backward/list.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <utility>

#include "pkc/numerics/builders.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/validation/numerical.hpp"

namespace pkc::backward {
namespace {

// The made-up ticks in front of a list, and the first one's reach: farther than any place is wide.
constexpr std::size_t kMadeUp = 2;
constexpr double kFirstReach = 60.;
// Room for the player's own speed against rounding.
constexpr double kSpeedRoom = 1e-9;
// How sure the solve is that no start is further along the aim, in blocks.
constexpr double kAimGap = 1e-3;

bool one_place(const Rect& r) { return r[0] == r[2] && r[1] == r[3]; }

// Moves on by a tick's push.
void step(std::array<double, 2>& at, std::array<double, 2>& speed, const std::array<double, 2>& push, double friction) {
    for (std::size_t a = 0; a < 2; ++a) {
        const double moved = speed[a] + push[a];
        at[a] += moved;
        speed[a] = moved * friction;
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
        if (t >= kMadeUp) out.pushes.push_back(answer.pushes[t]);
    }
    out.positions.push_back(at);
    out.leaves = speed;
    return out;
}

using Bound = KnownClashes::Bound;

double limit_at(const TickProblem& p, std::size_t axis, std::size_t state, double sign) {
    return (sign > 0. ? p.high : p.low)[axis][state];
}

bool holds_all(const TickProblem& p, const std::vector<Bound>& clash) {
    return std::all_of(clash.begin(), clash.end(), [&](const Bound& b) {
        const double limit = limit_at(p, b.axis, b.state, b.sign);
        return b.sign > 0. ? limit <= b.limit : limit >= b.limit;
    });
}

// The part of an impossible way's proof its repair's limits have in it, with as few of them and as loose as the proof still
// holds; nullopt when it can't be shown again. The proof: limits weighted so that no pushes inside their disks bring the
// weighted sum of positions as low as the limits allow.
class Clash {
public:
    Clash(const ListProblem& own, const ListProblem& way, const Arrival& arrival, const TickAnswer& answer) : way_(way.ticks) {
        // An arrival at one place and speed is where the solver counted from (solve_list): its states come after the made-up
        // ticks and its limits count from there.
        fixed_ = one_place(arrival.stood) && one_place(arrival.begin);
        first_ = fixed_ ? kMadeUp : 0;
        if (fixed_)
            for (std::size_t a = 0; a < 2; ++a) {
                start_[a] = arrival.begin[a] - way.origin[a];
                speed_[a] = (arrival.begin[a] - arrival.stood[a]) * way_.friction[1];
            }
        for (const TickProofTerm& t : answer.proof) {
            if (t.limit != TickLimit::position) return;  // these problems have no other
            Term out;
            out.bound = {static_cast<std::size_t>(t.axis), static_cast<std::size_t>(t.state) + first_, t.sign, 0.};
            out.bound.limit = limit_at(way_, out.bound.axis, out.bound.state, t.sign);
            out.weight = t.weight;
            out.added = out.bound.limit != limit_at(own.ticks, out.bound.axis, out.bound.state, t.sign);
            terms_.push_back(out);
        }
    }

    std::optional<std::vector<Bound>> smallest() {
        if (terms_.empty() || spare() <= 0.) return std::nullopt;
        double top = 0.;
        for (const Term& t : terms_) top = std::max(top, t.weight);
        for (const double part : {.3, .1, .03, .01, .001}) {
            std::vector<Term> all = terms_;
            for (Term& t : terms_)
                if (t.added && t.weight < part * top) t.weight = 0.;
            if (spare() > 0.) break;
            terms_ = std::move(all);
        }
        std::vector<std::size_t> order(terms_.size());
        for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
        std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return terms_[a].weight < terms_[b].weight; });
        for (const std::size_t i : order) {
            if (!terms_[i].added || terms_[i].weight == 0.) continue;
            const double was = std::exchange(terms_[i].weight, 0.);
            if (spare() <= 0.) terms_[i].weight = was;
        }
        double added = 0.;
        for (const Term& t : terms_)
            if (t.added) added += t.weight;
        const double looser = added > 0. ? spare() / added : 0.;
        std::vector<Bound> out;
        for (const Term& t : terms_)
            if (t.added && t.weight > 0.) {
                out.push_back(t.bound);
                out.back().limit += t.bound.sign * looser;
            }
        return out;
    }

private:
    struct Term {
        Bound bound;
        double weight = 0.;
        bool added = false;  // the repair's, not the list's own
    };

    // How far the least weighted sum the pushes reach stays above what the limits allow, less the room rounding needs.
    double spare() const {
        const std::size_t ticks = way_.radius.size();
        double allowed = 0., size = 0.;
        std::array<std::vector<double>, 2> weights;
        for (auto& w : weights) w.assign(ticks + 1, 0.);
        for (const Term& t : terms_) {
            const double limit = t.bound.limit - start_[t.bound.axis];
            allowed += t.weight * t.bound.sign * limit;
            size += t.weight * (1. + std::abs(limit));
            weights[t.bound.axis][t.bound.state] += t.weight * t.bound.sign;
        }
        // Per unit of tick t's push the sum changes by that of its speed: every later position, and the speed it keeps.
        std::array<double, 2> later{}, change{};
        double least = 0.;
        for (std::size_t t = ticks; t-- > first_;) {
            for (std::size_t a = 0; a < 2; ++a) {
                later[a] += weights[a][t + 1];
                change[a] = later[a] + way_.friction[t] * change[a];
            }
            least -= way_.radius[t] * std::hypot(change[0], change[1]);
        }
        least += speed_[0] * change[0] + speed_[1] * change[1];
        return least - allowed - 1e-9 * size;
    }

    const TickProblem& way_;
    bool fixed_ = false;
    std::size_t first_ = 0;
    std::array<double, 2> start_{}, speed_{};
    std::vector<Term> terms_;
};

}  // namespace

Begin players_begin(const PlaceMoves& all) { return {all.start, all.player_speed + kSpeedRoom, true}; }

ListProblem list_problem(const PlaceMoves& all, const std::vector<int>& moves, const Arrival& arrival, double speed,
                         const std::vector<Limit>& more) {
    const Rect &stood = arrival.stood, &begin = arrival.begin;
    ListProblem out;
    out.origin = {(stood[0] + stood[2]) / 2, (stood[1] + stood[3]) / 2};
    TickProblem& p = out.ticks;
    p.radius = {kFirstReach, speed / arrival.keeps};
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
        const auto a = static_cast<std::size_t>(l.axis), state = static_cast<std::size_t>(from + l.state);
        if (state >= states) return;  // a move's last rows can reach past its end
        p.low[a][state] = std::max(p.low[a][state], l.low - out.origin[a]);
        p.high[a][state] = std::min(p.high[a][state], l.high - out.origin[a]);
    };
    std::int64_t from = kMadeUp;
    for (const int id : moves) {
        for (const Limit& l : all.move(id).limits) add(l, from);
        from += all.move(id).ticks;
    }
    for (const Limit& l : more) add(l, kMadeUp);
    return out;
}

TickAnswer solve_list(const ListProblem& problem, const Arrival& arrival) {
    const TickProblem& p = problem.ticks;
    const Rect &stood = arrival.stood, &begin = arrival.begin;
    if (!one_place(stood) || !one_place(begin)) return solve_ticks(p);
    TickAnswer none;
    none.verdict = TickVerdict::infeasible;
    const std::array<double, 2> to{stood[0] - problem.origin[0], stood[1] - problem.origin[1]}, moved{begin[0] - stood[0], begin[1] - stood[1]};
    if (std::hypot(moved[0], moved[1]) > p.radius[1]) return none;  // faster than allowed
    TickProblem q;
    q.radius.assign(p.radius.begin() + kMadeUp, p.radius.end());
    q.friction.assign(p.friction.begin() + kMadeUp, p.friction.end());
    q.gap_wanted = p.gap_wanted;
    for (std::size_t a = 0; a < 2; ++a) {
        for (const std::size_t s : {std::size_t{1}, std::size_t{2}})
            if (p.low[a][s] > p.high[a][s]) return none;  // the list's own limits leave the start out
        const double at = begin[a] - problem.origin[a];
        q.velocity[a] = moved[a] * p.friction[1];
        for (std::size_t s = kMadeUp; s < p.low[a].size(); ++s) {
            q.low[a].push_back(s == kMadeUp ? -kOpen : p.low[a][s] - at);
            q.high[a].push_back(s == kMadeUp ? kOpen : p.high[a][s] - at);
        }
    }
    const auto pulls = [](const std::array<double, 2>& v) { return v[0] != 0. || v[1] != 0.; };
    if (p.pull.size() > kMadeUp && std::any_of(p.pull.begin() + kMadeUp, p.pull.end(), pulls))
        q.pull.assign(p.pull.begin() + kMadeUp, p.pull.end());
    TickAnswer out = solve_ticks(q);
    if (out.verdict == TickVerdict::feasible) out.pushes.insert(out.pushes.begin(), {to, moved});
    return out;
}

const std::vector<Arrival>& ListSolver::arrivals(const Begin& begin) const {
    return begin.players_start ? players_ : all_.place(begin.place).arrivals;
}

KnownClashes::Shared::List& KnownClashes::Shared::of(const std::vector<int>& moves, const Begin& begin) {
    const auto [found, fresh] = lists.try_emplace(moves);
    if (fresh) {
        found->second.moves = moves, found->second.begin = begin;
        const auto rest = lists.find(std::vector<int>(moves.begin() + 1, moves.end()));
        if (rest != lists.end()) found->second.rest = &rest->second;
    }
    return found->second;
}

bool ListSolver::rules_out(const std::vector<int>& moves, const Arrival& arrival, double speed, const std::vector<Limit>& limits,
                           std::vector<KnownClashes::Bound>* clash) const {
    const ListProblem problem = list_problem(all_, moves, arrival, speed, limits);
    const TickProblem& p = problem.ticks;
    for (std::size_t a = 0; a < 2; ++a)
        for (std::size_t s = 0; s < p.low[a].size(); ++s)
            if (p.low[a][s] > p.high[a][s]) return true;
    const TickAnswer answer = solve_list(problem, arrival);
    if (answer.verdict != TickVerdict::infeasible) return false;
    if (clash)
        if (auto smallest = Clash(list_problem(all_, moves, arrival, speed), problem, arrival, answer).smallest()) *clash = std::move(*smallest);
    return true;
}

bool ListSolver::holds_everywhere(KnownClashes::Shared& shared, KnownClashes::Shared::List& list, KnownClashes::Shared::Clash& clash) const {
    const std::vector<Arrival>& all = arrivals(list.begin);
    std::int64_t ticks = 0;
    for (const int id : list.moves) ticks += all_.move(id).ticks;
    std::vector<Limit> limits;
    for (const KnownClashes::Bound& b : clash.bounds) {
        Limit l{static_cast<int>(b.axis), ticks - static_cast<std::int64_t>(b.state)};
        (b.sign > 0. ? l.high : l.low) = b.limit;
        limits.push_back(l);
    }
    for (std::size_t i = 0; i < all.size(); ++i) {
        if (clash.from[i] < 0) {
            ++shared.asked;
            clash.from[i] = rules_out(list.moves, all[i], list.begin.speed, limits) ? 1 : 0;
            shared.refused += clash.from[i] == 0;
        }
        if (clash.from[i] == 0) return false;
    }
    return true;
}

bool ListSolver::passed_on(const ListProblem& problem, KnownClashes::Shared& shared, const std::vector<int>& moves) const {
    const auto mine = shared.lists.find(moves);
    if (mine == shared.lists.end()) return false;
    const TickProblem& p = problem.ticks;
    const std::size_t end = p.radius.size();
    for (KnownClashes::Shared::List* list = mine->second.rest; list; list = list->rest)
        for (KnownClashes::Shared::Clash& clash : list->clashes) {
            const bool holds = std::all_of(clash.bounds.begin(), clash.bounds.end(), [&](const KnownClashes::Bound& b) {
                const double limit = limit_at(p, b.axis, end - b.state, b.sign), wanted = b.limit - problem.origin[b.axis];
                return b.sign > 0. ? limit <= wanted : limit >= wanted;
            });
            if (holds && holds_everywhere(shared, *list, clash)) return true;
        }
    return false;
}

void ListSolver::remember(const ListProblem& problem, const std::vector<int>& moves, const Arrival& arrival, double speed,
                          std::vector<KnownClashes::Bound> clash, std::size_t given, KnownClashes& known) const {
    ++known.sets, known.limits += static_cast<std::int64_t>(clash.size()), known.given += static_cast<std::int64_t>(given);
    if (known.shared && !clash.empty()) {
        const Begin begin{all_.move(moves.front()).from, speed};
        const std::vector<Arrival>& all = arrivals(begin);
        KnownClashes::Shared::Clash out;
        out.bounds = clash;
        for (KnownClashes::Bound& b : out.bounds) b.state = problem.ticks.radius.size() - b.state, b.limit += problem.origin[b.axis];
        out.from.assign(all.size(), -1);
        for (std::size_t i = 0; i < all.size(); ++i)
            if (&all[i] == &arrival) out.from[i] = 1;
        known.shared->of(moves, begin).clashes.push_back(std::move(out));
    }
    known.clashes.push_back(std::move(clash));
}

bool ListSolver::one_rules_out(const ListProblem& problem, const std::vector<int>& moves, const Arrival& arrival, double speed,
                               const std::vector<Limit>& more, KnownClashes& known) const {
    const auto same = [](const Limit& a, const Limit& b) { return std::tie(a.axis, a.state, a.low, a.high) == std::tie(b.axis, b.state, b.low, b.high); };
    for (auto l = more.rbegin(); l != more.rend(); ++l) {
        if (std::any_of(known.fine.begin(), known.fine.end(), [&](const Limit& f) { return same(f, *l); })) continue;
        ++known.extra;
        std::vector<KnownClashes::Bound> clash;
        if (!rules_out(moves, arrival, speed, {*l}, &clash)) {
            known.fine.push_back(*l);
            continue;
        }
        if (clash.empty()) {  // it leaves its state no room, or its proof can't be shown again
            const double sign = l->high < kOpen ? 1. : -1.;
            clash.push_back({static_cast<std::size_t>(l->axis), static_cast<std::size_t>(l->state) + kMadeUp, sign,
                             (sign > 0. ? l->high : l->low) - problem.origin[static_cast<std::size_t>(l->axis)]});
        }
        remember(problem, moves, arrival, speed, std::move(clash), more.size(), known);
        return true;
    }
    return false;
}

std::optional<Path> ListSolver::solve(const std::vector<int>& moves, const Arrival& arrival, double speed, const std::vector<Limit>& more,
                                      const std::optional<std::array<double, 2>>& aim, KnownClashes* known) {
    ListProblem problem = list_problem(all_, moves, arrival, speed, more);
    TickProblem& p = problem.ticks;
    for (std::size_t a = 0; a < 2; ++a)
        for (std::size_t s = 0; s < p.low[a].size(); ++s)
            if (p.low[a][s] > p.high[a][s]) {
                if (known) ++known->at_odds;
                return std::nullopt;
            }
    bool skips = known && std::any_of(known->clashes.begin(), known->clashes.end(), [&](const auto& c) { return holds_all(p, c); });
    if (known && !skips && known->shared && passed_on(problem, *known->shared, moves)) skips = true, ++known->passed_on;
    if (known && !skips && known->alone == 2) skips = one_rules_out(problem, moves, arrival, speed, more, *known);
    if (skips) {
        ++known->skipped;
        if (!known->check) return std::nullopt;
    } else if (known) {
        ++known->solved;
    }
    if (aim) {  // the first push alone says where the tick in front starts
        p.pull.assign(p.radius.size(), {0., 0.});
        p.pull[0] = *aim;
        p.gap_wanted = kAimGap;
    }
    ++solves_;
    const TickAnswer answer = solve_list(problem, arrival);
    if (skips && answer.verdict == TickVerdict::feasible) ++known->wrong;
    const bool by_one = known && !skips && answer.verdict != TickVerdict::feasible && known->alone == 1 &&
                        one_rules_out(problem, moves, arrival, speed, more, *known);
    if (known && !skips && !by_one && answer.verdict != TickVerdict::feasible) {
        if (!known->own) known->own = list_problem(all_, moves, arrival, speed);
        std::vector<Limit> kept = more;
        ListProblem least = problem;
        TickAnswer refused = answer;
        if (known->plain) {  // as upstream proves it: the same limits, nothing to aim for
            ListProblem same = list_problem(all_, moves, arrival, speed, more);
            ++known->extra;
            if (TickAnswer again = solve_list(same, arrival); again.verdict == TickVerdict::infeasible) refused = std::move(again);
        }
        for (std::size_t i = 0; known->smallest && i < kept.size();) {
            std::vector<Limit> fewer = kept;
            fewer.erase(fewer.begin() + static_cast<std::ptrdiff_t>(i));
            ListProblem trial = list_problem(all_, moves, arrival, speed, fewer);
            ++known->extra;
            TickAnswer again = solve_list(trial, arrival);
            if (again.verdict == TickVerdict::infeasible) {
                kept = std::move(fewer), least = std::move(trial), refused = std::move(again);
            } else {
                ++i;
            }
        }
        std::optional<std::vector<KnownClashes::Bound>> clash = Clash(*known->own, least, arrival, refused).smallest();
        if (clash) remember(problem, moves, arrival, speed, std::move(*clash), more.size(), *known);
        else ++known->unproven;
    }
    if (answer.verdict != TickVerdict::feasible) return std::nullopt;
    Path out = path_of(problem, answer);
    if (aim) out.score = answer.pushes[0][0] * (*aim)[0] + answer.pushes[0][1] * (*aim)[1];
    return out;
}

std::optional<ListEnd> ListSolver::end_of(const std::vector<int>& moves, const Begin& begin) {
    for (const Arrival& arrival : arrivals(begin))
        if (const std::optional<Path> path = solve(moves, arrival, begin.speed)) return ListEnd{path->positions.back(), path->leaves};
    return std::nullopt;
}

std::optional<ListEnd> ListSolver::one_more(const ListEnd& from, const PlaceMove& move) {
    TickProblem p;
    p.velocity = from.speed;
    for (const double r : move.pushes) p.radius.push_back(r + kDiskAllowance);
    p.friction = move.frictions;
    const std::size_t ticks = p.radius.size();
    for (std::size_t a = 0; a < 2; ++a) p.low[a].assign(ticks + 1, -kOpen), p.high[a].assign(ticks + 1, kOpen);
    for (const Limit& l : move.limits) {
        const auto a = static_cast<std::size_t>(l.axis), s = static_cast<std::size_t>(l.state);
        if (s > ticks) continue;
        p.low[a][s] = std::max(p.low[a][s], l.low - from.at[a]);
        p.high[a][s] = std::min(p.high[a][s], l.high - from.at[a]);
        // The solver doesn't move the first state, so its limits are checked here.
        if (p.low[a][s] > p.high[a][s] || (s == 0 && (p.low[a][s] > 0. || p.high[a][s] < 0.))) return std::nullopt;
    }
    ++solves_;
    const TickAnswer answer = solve_ticks(p);
    if (answer.verdict != TickVerdict::feasible) return std::nullopt;
    ListEnd out = from;
    for (std::size_t t = 0; t < ticks; ++t) step(out.at, out.speed, answer.pushes[t], p.friction[t]);
    return out;
}

std::optional<ListProgram> ListSolver::program(const std::vector<int>& moves, const Arrival& arrival, const Path& path) const {
    // The solver prepares a program only from a face; a start in the air is put over it by the replay.
    const SceneGeometry& geometry = scene_geometry(scene_);
    const Rect& over = geometry.face(arrival.over).regions.front();
    const std::array<double, 2> at = arrival.front ? path.stood : path.positions.at(0), speed = arrival.front ? path.stepped : path.carried();
    const Scene own = scene_from(scene_, arrival.over, {std::clamp(at[0], over[0], over[2]), std::clamp(at[1], over[1], over[3])}, speed);
    std::optional<Program> program = arrival.front ? append_choice(*arrival.program, *arrival.front) : std::optional<Program>(*arrival.program);
    for (const int id : moves)
        if (program) program = append_choice(*program, *all_.move(id).choice);
    if (!program) return std::nullopt;
    Preparation ready = gate_prepare(own, geometry, *program, false);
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
    out.objective = path.score;
    return out;
}

}  // namespace pkc::backward
