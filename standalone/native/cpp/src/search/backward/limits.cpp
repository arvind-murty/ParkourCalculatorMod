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

// A row of moves from an anchor on.
struct EarliestTicks::Row {
    std::int64_t ticks, serial;
    MoveListPtr moves;               // last first
    PlaceState state, prior;         // where it ends, and where its last move began
    int passes = 0;                  // set: it only marks when its last move visits this anchor on the way
    std::optional<ListEnd> before;   // where the row without its last move ended
    bool operator<(const Row& o) const { return std::tie(ticks, serial) > std::tie(o.ticks, o.serial); }  // least first
};

EarliestTicks::EarliestTicks(const PlaceMoves& all, ListSolver& solver, ImpossibleRuns& impossible, std::function<void()> check)
    : all_(all), solver_(solver), impossible_(impossible), check_(std::move(check)), on_anchor_(all.anchors.size()), anchors_(all.anchors.size(), 0) {
    for (std::size_t i = 0; i < all.places.size(); ++i)
        if (const Place& p = all.places[i]; p.anchor >= 0 && !p.pretend()) on_anchor_[static_cast<std::size_t>(p.anchor)] = static_cast<int>(i);
}

void EarliestTicks::make(std::int64_t rows) {
    states_.clear();
    begins_.clear();
    sources_.assign(all_.anchors.size(), {});
    for (int source = 0; source + 1 < static_cast<int>(all_.anchors.size()); ++source) make_from(source, source ? rows : 5 * rows);
}

void EarliestTicks::make_from(int source, std::int64_t rows) {
    Source& own = sources_[static_cast<std::size_t>(source)];
    // The earliest visit to this anchor, standing on it or on the way through.
    const std::int64_t base = anchors_[static_cast<std::size_t>(source)];
    std::priority_queue<Row> queue;
    std::int64_t serial = 0, taken = 0, at = 0;
    const auto none = std::make_shared<const MoveList>();
    const auto add = [&](std::int64_t ticks, MoveListPtr moves, PlaceState state, PlaceState prior, int passes = 0,
                         const std::optional<ListEnd>& before = std::nullopt) {
        queue.push({ticks, serial++, std::move(moves), state, prior, passes, before});
    };
    if (const std::optional<int> place = on_anchor_[static_cast<std::size_t>(source)]) add(0, none, {*place, source}, {*place, source});
    // Or a route visits it on the way, from any start on the place that move leaves.
    for (const Passing& p : all_.passing[static_cast<std::size_t>(source)]) {
        if (impossible_.ends_impossible(p.move, nullptr)) continue;
        const PlaceMove& m = all_.move(p.move);
        const std::int64_t left = m.ticks - p.tick;
        add(left, longer(p.move, none, left), {m.to, p.after}, {m.from, p.before});
    }

    std::map<int, std::int64_t> visited;  // the first visit to each later anchor
    for (; !queue.empty() && taken < rows; ++taken) {
        const Row row = queue.top();
        queue.pop();
        check_();
        at = row.ticks;
        std::vector<int> moves = moves_of(row.moves);
        std::reverse(moves.begin(), moves.end());
        std::optional<ListEnd> end;
        if (!moves.empty()) {  // its last move alone first; only the whole row's solve may say no
            const int from = all_.move(moves.front()).from;
            if (row.before) end = solver_.one_more(*row.before, all_.move(moves.back()));
            if (!end) end = solver_.end_of(moves, source ? Begin{from, impossible_.fastest(from)} : players_begin(all_));
            if (!end) {
                impossible_.learn_ending(moves);
                continue;
            }
        }
        if (row.passes) {
            visited.try_emplace(row.passes, row.ticks);
            continue;
        }
        if (all_.place(row.state.place).anchor > source) visited.try_emplace(row.state.reached, row.ticks);
        if (!moves.empty()) own.moves.try_emplace({row.prior, moves.back()}, base + row.ticks - all_.move(moves.back()).ticks);
        if (own.states.try_emplace(row.state, base + row.ticks).second) reach(row.state, base + row.ticks);
        for (const int id : all_.out_of[static_cast<std::size_t>(row.state.place)]) {
            const PlaceMove& m = all_.move(id);
            const std::optional<int> reached = anchor_after(all_, m, row.state.reached);
            if (!reached || impossible_.ends_impossible(id, row.moves.get())) continue;
            const MoveListPtr more = longer(id, row.moves, row.ticks + m.ticks);
            for (std::size_t v = 0; v + 1 < m.visits.size(); ++v)
                if (m.visits[v].anchor > row.state.reached)
                    add(row.ticks + m.visits[v].tick, more, {m.to, *reached}, row.state, m.visits[v].anchor, end);
            add(more->ticks, more, {m.to, *reached}, row.state, 0, end);
        }
    }
    own.beyond = queue.empty() ? kNever : base + at;
    std::vector<Row> waiting;
    for (; !queue.empty(); queue.pop()) waiting.push_back(queue.top());
    look_beyond(source, std::move(waiting), visited);

    for (std::size_t r = static_cast<std::size_t>(source) + 1; r < all_.anchors.size(); ++r) {
        if (on_anchor_[r])
            if (const PlaceState on{*on_anchor_[r], static_cast<int>(r)}; !own.states.count(on)) states_[on] = kNever;
        const auto visit = visited.find(static_cast<int>(r));
        anchors_[r] = std::max(anchors_[r], visit == visited.end() ? kNever : base + visit->second);
    }
}

// Past where the rows stopped: from those still waiting, every further move takes at least its own ticks.
void EarliestTicks::look_beyond(int source, std::vector<Row> waiting, std::map<int, std::int64_t>& visited) {
    Source& own = sources_[static_cast<std::size_t>(source)];
    const std::int64_t base = anchors_[static_cast<std::size_t>(source)];
    using Next = std::pair<std::int64_t, PlaceState>;
    std::priority_queue<Next, std::vector<Next>, std::greater<Next>> further;
    const auto visit = [&](int anchor, std::int64_t ticks) {
        std::int64_t& first = visited.try_emplace(anchor, kNever).first->second;
        first = std::min(first, ticks);
    };
    for (const Row& row : waiting) {
        if (row.passes) visit(row.passes, row.ticks);
        else further.push({row.ticks, row.state});
    }
    std::set<PlaceState> known;
    while (!further.empty()) {
        const auto [ticks, state] = further.top();
        further.pop();
        if (!known.insert(state).second) continue;
        if (all_.place(state.place).anchor > source) visit(state.reached, ticks);
        if (own.states.try_emplace(state, base + ticks).second) reach(state, base + ticks);
        for (const int id : all_.out_of[static_cast<std::size_t>(state.place)]) {
            if (impossible_.known().count(id)) continue;
            const PlaceMove& m = all_.move(id);
            const std::optional<int> reached = anchor_after(all_, m, state.reached);
            if (!reached) continue;
            for (std::size_t v = 0; v + 1 < m.visits.size(); ++v)
                if (m.visits[v].anchor > state.reached) visit(m.visits[v].anchor, ticks + m.visits[v].tick);
            further.push({ticks + m.ticks, {m.to, *reached}});
        }
    }
}

std::int64_t EarliestTicks::at(PlaceState state) const {
    const auto found = states_.find(state);
    return found == states_.end() ? kNever : found->second;
}

std::int64_t EarliestTicks::begins(PlaceState state, int move) {
    const auto [entry, fresh] = begins_.try_emplace({state, move}, 0);
    if (!fresh) return entry->second;
    std::int64_t tick = at(state);
    for (int r = 0; r <= state.reached && r + 1 < static_cast<int>(all_.anchors.size()); ++r) {
        const Source& own = sources_[static_cast<std::size_t>(r)];
        const auto seen = own.states.find(state);
        const auto begun = own.moves.find({state, move});
        tick = std::max({tick, seen == own.states.end() ? kNever : seen->second,
                         begun == own.moves.end() ? own.beyond - all_.move(move).ticks : begun->second});
    }
    return entry->second = tick;
}

}  // namespace pkc::backward
