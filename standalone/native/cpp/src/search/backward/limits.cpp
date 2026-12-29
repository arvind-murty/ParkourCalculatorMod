// Moves that hit alone, fastest arrivals, impossible runs and earliest ticks.
#include "pkc/search/backward/limits.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <queue>
#include <tuple>

#include "pkc/search/backward/list_repair.hpp"

namespace pkc::backward {
namespace {

constexpr double kPi = 3.14159265358979;
// The fastest arrivals are looked for in this many directions, and lowered in at most this many rounds or until none falls
// by more than the last.
constexpr int kDirections = 16, kRounds = 12;
constexpr double kSpeedSettled = 1e-3;
constexpr std::size_t kLongestRun = 8;  // of the impossible runs remembered

// The most speed the last tick of a move leaves in one direction.
struct Try {
    int move;
    std::size_t arrival;  // which one of its place
    double angle;
    double promise;     // no more than this
    double from = -1.;  // the start speed `promise` was solved for; -1: not solved yet
};

// Every try of the moves onto each place, promising what every push straight ahead would give.
std::vector<std::vector<Try>> tries_onto(const PlaceMoves& all, const std::set<int>& without) {
    std::vector<std::vector<Try>> out(all.places.size());
    for (std::size_t i = 0; i < all.moves.size(); ++i) {
        const int id = static_cast<int>(i);
        if (without.count(id)) continue;
        const std::vector<Arrival>& arrivals = all.place(all.moves[i].from).arrivals;
        for (std::size_t s = 0; s < arrivals.size(); ++s) {
            const TickProblem p = list_problem(all, {id}, arrivals[s], kFastest).ticks;
            double most = 0., carry = 1.;
            for (std::size_t t = p.radius.size(); t-- > 0;) carry *= p.friction[t], most += carry * p.radius[t];
            for (int d = 0; d < kDirections; ++d)
                out[static_cast<std::size_t>(all.moves[i].to)].push_back({id, s, d * kPi / (kDirections / 2), most});
        }
    }
    return out;
}

// Solves a try from the start speed `speed`.
void solve_try(const PlaceMoves& all, Try& t, double speed) {
    const Arrival& arrival = all.place(all.move(t.move).from).arrivals[t.arrival];
    ListProblem problem = list_problem(all, {t.move}, arrival, speed);
    TickProblem& p = problem.ticks;
    p.pull.assign(p.radius.size(), {0., 0.});
    double carry = 1.;
    for (std::size_t k = p.radius.size(); k-- > 0;) {
        carry *= p.friction[k];
        p.pull[k] = {std::cos(t.angle) * carry, std::sin(t.angle) * carry};
    }
    const TickAnswer answer = solve_list(problem, arrival);
    t.from = speed;
    t.promise = -1.;
    if (answer.verdict != TickVerdict::feasible) return;
    t.promise = 0.;
    for (std::size_t k = 0; k < answer.pushes.size(); ++k) t.promise += p.pull[k][0] * answer.pushes[k][0] + p.pull[k][1] * answer.pushes[k][1];
}

}  // namespace

MoveListPtr longer(int move, const MoveListPtr& rest, std::int64_t ticks) {
    return std::make_shared<const MoveList>(MoveList{move, rest, ticks});
}

std::vector<int> moves_of(const MoveListPtr& list) {
    std::vector<int> out;
    for (const MoveList* l = list.get(); l && l->move >= 0; l = l->rest.get()) out.push_back(l->move);
    return out;
}

std::set<int> moves_that_hit_alone(const Scene& scene, const PlaceMoves& all, ListSolver& solver, const std::function<void()>& check) {
    std::set<int> out;
    for (std::size_t i = 0; i < all.moves.size(); ++i) {
        ListRepair alone;
        alone.moves = {static_cast<int>(i)};
        alone.begin = {all.moves[i].from, kFastest};
        if (repair_list(scene, all, solver, alone, check).verdict == Verdict::hits) out.insert(static_cast<int>(i));
    }
    return out;
}

std::vector<double> fastest_arrivals(const PlaceMoves& all, const std::set<int>& without, const std::function<void()>& check) {
    std::vector<double> out(all.places.size(), kFastest);
    std::vector<std::vector<Try>> onto = tries_onto(all, without);
    for (int round = 0; round < kRounds; ++round) {
        std::vector<double> next(out.size(), 0.);
        next[static_cast<std::size_t>(all.start)] = all.player_speed;
        // The start speeds only fall from round to round, so what a try gave before is the most it can give now: the ones
        // that promise most go first, and once none promises more than the best one gives, the rest are left.
        for (std::size_t to = 0; to < onto.size(); ++to) {
            double& most = next[to];
            std::stable_sort(onto[to].begin(), onto[to].end(), [](const Try& a, const Try& b) { return a.promise > b.promise; });
            for (Try& t : onto[to]) {
                if (t.promise <= most) break;
                const double speed = out[static_cast<std::size_t>(all.move(t.move).from)];
                if (t.from != speed) {
                    check();
                    solve_try(all, t, speed);
                }
                most = std::max(most, t.promise);
            }
        }
        double change = 0.;
        for (std::size_t to = 0; to < onto.size(); ++to) {
            if (onto[to].empty()) continue;  // nothing arrives there: nothing to know
            const double between = std::cos(kPi / kDirections);  // a direction between two of them gives up to this much more
            const double most = std::min(kFastest, next[to] / between + 1e-6);
            change = std::max(change, out[to] - most);
            out[to] = std::min(out[to], most);
        }
        if (change < kSpeedSettled) break;
    }
    return out;
}

void ImpossibleRuns::learn(const std::vector<int>& moves, bool beginning) {
    if (!learns_) return;
    for (std::size_t k = 1; k <= std::min(moves.size(), kLongestRun); ++k) {
        const auto count = static_cast<std::ptrdiff_t>(k);
        std::vector<int> run = beginning ? std::vector<int>(moves.begin(), moves.begin() + count) : std::vector<int>(moves.end() - count, moves.end());
        const int place = all_.move(run.front()).from;
        if (solver_.possible(run, {place, fastest(place)})) continue;
        runs_.insert(std::move(run));
        return;
    }
}

bool ImpossibleRuns::holds(int move, const MoveList* list, bool in_front) const {
    if (known_.count(move)) return true;
    std::vector<int> run{move};
    if (runs_.count(run)) return true;
    for (; list && list->move >= 0 && run.size() < kLongestRun; list = list->rest.get()) {
        run.insert(in_front ? run.end() : run.begin(), list->move);
        if (runs_.count(run)) return true;
    }
    return false;
}

namespace {

using Next = std::pair<std::int64_t, int>;  // ticks and a state's number
using LeastFirst = std::priority_queue<Next, std::vector<Next>, std::greater<Next>>;

}  // namespace

EarliestTicks::EarliestTicks(const PlaceMoves& all, ListSolver& solver, ImpossibleRuns& impossible, std::function<void()> check)
    : all_(all), solver_(solver), impossible_(impossible), check_(std::move(check)), sources_(all.anchors.size() - 1), anchors_(all.anchors.size(), 0) {
    find_steps();
}

void EarliestTicks::find_steps() {
    const auto number = [&](PlaceState state) {
        const auto [entry, fresh] = numbers_.try_emplace(state, static_cast<int>(states_.size()));
        if (fresh) states_.push_back(state), leaving_.emplace_back(), into_.emplace_back();
        return entry->second;
    };
    number({all_.start, 0});
    for (std::size_t from = 0; from < states_.size(); ++from) {
        const PlaceState state = states_[from];
        for (const int id : all_.out_of[static_cast<std::size_t>(state.place)]) {
            const std::optional<int> reached = anchor_after(all_, all_.move(id), state.reached);
            if (!reached || impossible_.known().count(id)) continue;
            const int to = number({all_.move(id).to, *reached}), step = static_cast<int>(steps_.size());
            steps_.push_back({id, static_cast<int>(from), to, all_.move(id).ticks});
            leaving_[from].push_back(step);
            into_[static_cast<std::size_t>(to)].push_back(step);
        }
    }
}

int EarliestTicks::number_of(PlaceState state) const {
    const auto found = numbers_.find(state);
    return found == numbers_.end() ? -1 : found->second;
}

void EarliestTicks::make(std::int64_t rows) {
    std::fill(anchors_.begin(), anchors_.end(), 0);
    combine(0);
    for (int anchor = 0; anchor < static_cast<int>(sources_.size()); ++anchor) {
        Source& source = sources_[static_cast<std::size_t>(anchor)];
        if (source.rows.empty()) begin_on(anchor);
        // The faces before the anchor after the next: from there on the next one's own rows tell as much. But from the player's
        // start as far as the goal, as it is one exact place. The nearest first: rows made for one face are there for those
        // behind it.
        std::vector<Next> targets;
        for (std::size_t s = 0; s < states_.size(); ++s) {
            const int reached = states_[s].reached;
            if (reached >= anchor && (!anchor || reached <= anchor + 1) && !all_.place(states_[s].place).pretend() && earliest_[s] < kNever)
                targets.push_back({earliest_[s], static_cast<int>(s)});
        }
        std::sort(targets.begin(), targets.end());
        for (const auto& [tick, target] : targets) aim(source, anchor, target, rows);
        look_beyond(source);
        combine(anchor + 1);
    }
}

// The rows that stand on the anchor, or visit it on the way from any start on the place that move leaves.
void EarliestTicks::begin_on(int anchor) {
    Source& source = sources_[static_cast<std::size_t>(anchor)];
    source.rows.resize(states_.size());
    source.tried.resize(steps_.size());
    source.begun.assign(steps_.size(), kNever);
    for (std::size_t s = 0; s < states_.size(); ++s)
        if (const Place& p = all_.place(states_[s].place); p.anchor == anchor && !p.pretend()) source.rows[s][0].push_back({});
    for (const Passing& p : all_.passing[static_cast<std::size_t>(anchor)]) {
        const PlaceMove& m = all_.move(p.move);
        const int state = number_of({m.to, p.after});
        if (state < 0 || impossible_.ends_impossible(p.move, nullptr)) continue;
        check_();
        ++solved_;
        const std::int64_t left = m.ticks - p.tick;
        if (const std::optional<ListEnd> end = solver_.end_of({p.move}, {m.from, impossible_.fastest(m.from)}))
            source.rows[static_cast<std::size_t>(state)][left].push_back({longer(p.move, nullptr, left), end});
        else
            impossible_.learn_ending({p.move});
    }
}

std::int64_t EarliestTicks::waiting(const Source& source, int step) const {
    const auto& tried = source.tried[static_cast<std::size_t>(step)];
    for (const auto& [tick, rows] : source.rows[static_cast<std::size_t>(steps_[static_cast<std::size_t>(step)].from)]) {
        const auto count = tried.find(tick);
        if (count == tried.end() || count->second < rows.size()) return tick;
    }
    return kNever;
}

// Makes rows longer until one ends in `target` and none could sooner, or `most` are made.
void EarliestTicks::aim(Source& source, int anchor, int target, std::int64_t most) {
    std::vector<std::int64_t> to_go(states_.size(), kNever);  // the least own ticks of the moves from there to the target
    LeastFirst near;
    near.push({to_go[static_cast<std::size_t>(target)] = 0, target});
    while (!near.empty()) {
        const auto [ticks, state] = near.top();
        near.pop();
        if (ticks > to_go[static_cast<std::size_t>(state)]) continue;
        for (const int id : into_[static_cast<std::size_t>(state)]) {
            const Step& step = steps_[static_cast<std::size_t>(id)];
            std::int64_t& before = to_go[static_cast<std::size_t>(step.from)];
            if (ticks + step.ticks < before) near.push({before = ticks + step.ticks, step.from});
        }
    }
    struct Open {  // a step, and the ticks of the row it goes behind
        std::int64_t least, tick;
        int step;
        // Least first, then the longest row: nearest the target.
        bool operator<(const Open& o) const { return std::make_tuple(least, -tick, step) > std::make_tuple(o.least, -o.tick, o.step); }
    };
    std::priority_queue<Open> open;
    std::vector<std::int64_t> queued(steps_.size(), kNever);  // each step has one entry that counts
    const auto queue = [&](int id) {
        const Step& step = steps_[static_cast<std::size_t>(id)];
        const std::int64_t left = to_go[static_cast<std::size_t>(step.to)], tick = left < kNever ? waiting(source, id) : kNever;
        if (tick == queued[static_cast<std::size_t>(id)]) return;
        queued[static_cast<std::size_t>(id)] = tick;
        if (tick < kNever) open.push({tick + step.ticks + left, tick, id});
    };
    for (std::size_t id = 0; id < steps_.size(); ++id) queue(static_cast<int>(id));
    const auto& there = source.rows[static_cast<std::size_t>(target)];
    for (const std::int64_t stop = solved_ + most; !open.empty() && solved_ < stop;) {
        const Open next = open.top();
        if (!there.empty() && there.begin()->first <= next.least) return;
        open.pop();
        std::int64_t& entry = queued[static_cast<std::size_t>(next.step)];
        if (entry != next.tick) continue;
        entry = kNever;
        const int to = steps_[static_cast<std::size_t>(next.step)].to;
        const bool possible = try_step(source, anchor, next.step, next.tick);
        queue(next.step);
        if (possible)
            for (const int id : leaving_[static_cast<std::size_t>(to)]) queue(id);
    }
}

// Puts the step behind the first row of that many ticks it wasn't put behind yet. Whether that is possible.
bool EarliestTicks::try_step(Source& source, int anchor, int id, std::int64_t tick) {
    check_();
    const Step& step = steps_[static_cast<std::size_t>(id)];
    const Row before = source.rows[static_cast<std::size_t>(step.from)][tick][source.tried[static_cast<std::size_t>(id)][tick]++];
    if (impossible_.ends_impossible(step.move, before.moves.get())) return false;
    ++solved_;
    const MoveListPtr list = longer(step.move, before.moves, tick + step.ticks);
    std::vector<int> moves = moves_of(list);
    std::reverse(moves.begin(), moves.end());
    const int from = all_.move(moves.front()).from;
    std::optional<ListEnd> end;  // its last move alone first; only the whole row's solve may say no
    if (before.end) end = solver_.one_more(*before.end, all_.move(step.move));
    if (!end) end = solver_.end_of(moves, anchor ? Begin{from, impossible_.fastest(from)} : players_begin(all_));
    if (!end) {
        impossible_.learn_ending(moves);
        return false;
    }
    std::int64_t& begun = source.begun[static_cast<std::size_t>(id)];
    begun = std::min(begun, tick);
    source.rows[static_cast<std::size_t>(step.to)][list->ticks].push_back({list, end});
    return true;
}

// Past where the rows stopped: from those a step wasn't put behind yet, every further move takes at least its own ticks.
void EarliestTicks::look_beyond(Source& source) const {
    source.beyond.assign(states_.size(), kNever);
    LeastFirst further;
    for (std::size_t id = 0; id < steps_.size(); ++id)
        if (const std::int64_t tick = waiting(source, static_cast<int>(id)); tick < kNever) further.push({tick + steps_[id].ticks, steps_[id].to});
    while (!further.empty()) {
        const auto [ticks, state] = further.top();
        further.pop();
        if (source.beyond[static_cast<std::size_t>(state)] < kNever) continue;
        source.beyond[static_cast<std::size_t>(state)] = ticks;
        for (const int id : leaving_[static_cast<std::size_t>(state)]) {
            const Step& step = steps_[static_cast<std::size_t>(id)];
            further.push({ticks + step.ticks, step.to});
        }
    }
}

// Every route passes each anchor before a state, so the rows of each of the first `sources` give ticks of their own, and it
// comes there by a move from another state. So a state's tick is the latest of these.
void EarliestTicks::combine(int sources) {
    // From each anchor passed by then: `tick_of` its rows.
    const auto from_anchors = [&](std::int64_t tick, int reached, const auto& tick_of) {
        for (int r = 0; r < sources && r <= reached; ++r)
            tick = std::max(tick, std::min(kNever, anchors_[static_cast<std::size_t>(r)] + tick_of(sources_[static_cast<std::size_t>(r)])));
        return tick;
    };
    earliest_.assign(states_.size(), kNever);
    begins_.assign(steps_.size(), kNever);
    std::vector<bool> known(states_.size(), false);
    std::vector<std::int64_t> visited(anchors_.size(), kNever);
    LeastFirst next;
    next.push({0, 0});
    while (!next.empty()) {
        const auto [arrives, state] = next.top();
        next.pop();
        const auto s = static_cast<std::size_t>(state);
        if (known[s]) continue;
        known[s] = true;
        const int reached = states_[s].reached;
        earliest_[s] = from_anchors(arrives, reached, [&](const Source& source) {
            return std::min(source.rows[s].empty() ? kNever : source.rows[s].begin()->first, source.beyond[s]);
        });
        if (earliest_[s] >= kNever) continue;
        for (const int id : leaving_[s]) {
            const Step& step = steps_[static_cast<std::size_t>(id)];
            std::int64_t& begins = begins_[static_cast<std::size_t>(id)];
            begins = from_anchors(earliest_[s], reached, [&](const Source& source) {
                return std::min({source.begun[static_cast<std::size_t>(id)], waiting(source, id), source.beyond[s]});
            });
            if (begins >= kNever) continue;
            next.push({begins + step.ticks, step.to});
            for (const PlaceVisit& v : all_.move(step.move).visits)
                if (v.anchor > reached) visited[static_cast<std::size_t>(v.anchor)] = std::min(visited[static_cast<std::size_t>(v.anchor)], begins + v.tick);
        }
    }
    for (std::size_t r = 1; r < anchors_.size(); ++r) anchors_[r] = visited[r];
}

std::int64_t EarliestTicks::at(PlaceState state) const {
    const int s = number_of(state);
    return s < 0 ? kNever : earliest_[static_cast<std::size_t>(s)];
}

std::int64_t EarliestTicks::begins(PlaceState state, int move) const {
    const int s = number_of(state);
    if (s < 0) return kNever;
    const std::vector<int>& leaving = leaving_[static_cast<std::size_t>(s)];
    const auto step = std::lower_bound(leaving.begin(), leaving.end(), move,
                                       [&](int id, int wanted) { return steps_[static_cast<std::size_t>(id)].move < wanted; });
    return step == leaving.end() || steps_[static_cast<std::size_t>(*step)].move != move ? kNever : begins_[static_cast<std::size_t>(*step)];
}

}  // namespace pkc::backward
