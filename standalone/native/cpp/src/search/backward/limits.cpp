// Moves that hit alone, fastest arrivals, failing runs, earliest ticks and why lists can't begin sooner.
#include "pkc/search/backward/limits.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <map>
#include <optional>
#include <queue>
#include <tuple>

namespace pkc::backward {
namespace {

constexpr double kPi = 3.14159265358979;
// The fastest arrivals are looked for in this many directions, and lowered in at most this many rounds or until none falls
// by more than the last.
constexpr int kDirections = 16, kRounds = 12;
constexpr double kSpeedSettled = 1e-3;
constexpr std::size_t kLongestEnding = 8;  // of a row, looked for as an impossible run

// The ways to arrive on a place in groups, each split in two halves down to the single ways. A solve only knows an arrival by
// where its tick starts, where it ends and what it keeps. So no way of a group leads to more than the boxes around all their
// starts and ends do.
struct Groups {
    struct Group {
        Arrival around;  // for a single way the arrival's own boxes
        std::optional<std::array<int, 2>> halves;
    };
    std::vector<Group> groups;
    std::vector<int> whole;  // those that are no half of another

    explicit Groups(const std::vector<Arrival>& arrivals) {
        std::map<double, std::vector<Arrival>> alike;  // by what the tick keeps
        for (const Arrival& a : arrivals) {
            Arrival boxes;
            boxes.stood = a.stood, boxes.begin = a.begin, boxes.keeps = a.keeps;
            if (one_place(a))
                whole.push_back(add({boxes, {}}));  // its solve isn't the one of a box
            else
                alike[a.keeps].push_back(boxes);
        }
        for (auto& [keeps, ways] : alike) whole.push_back(group(ways.begin(), ways.end()));
    }

private:
    using Ways = std::vector<Arrival>::iterator;

    int add(Group g) {
        groups.push_back(std::move(g));
        return static_cast<int>(groups.size()) - 1;
    }

    int group(Ways first, Ways last) {
        Group out{*first, {}};
        if (last - first == 1) return add(out);
        const auto widen = [](Rect& box, const Rect& by) {
            for (std::size_t a = 0; a < 2; ++a) box[a] = std::min(box[a], by[a]), box[a + 2] = std::max(box[a + 2], by[a + 2]);
        };
        for (Ways w = first; w != last; ++w) widen(out.around.stood, w->stood), widen(out.around.begin, w->begin);
        const Rect& box = out.around.begin;
        const std::size_t axis = box[2] - box[0] >= box[3] - box[1] ? 0 : 1;  // halved along its longer side
        std::stable_sort(first, last, [&](const Arrival& a, const Arrival& b) { return a.begin[axis] + a.begin[axis + 2] < b.begin[axis] + b.begin[axis + 2]; });
        const Ways middle = first + (last - first) / 2;
        const int left = group(first, middle), right = group(middle, last);
        out.halves = {left, right};
        return add(out);
    }
};

// The most speed the last tick of a move leaves in one direction, from any of a group of ways to arrive.
struct Try {
    int move;
    int group;  // of its place
    double angle;
    double promise;     // no more than this; -1: impossible
    double from = -1.;  // the start speed `promise` was solved for; -1: not solved yet
};

// The tries of the moves onto each place, of whole groups, promising what every push straight ahead would give. `groups`: by
// place, of those a move leaves.
std::vector<std::vector<Try>> tries_onto(const PlaceMoves& all, const std::set<int>& without, std::vector<std::optional<Groups>>& groups) {
    std::vector<std::vector<Try>> out(all.places.size());
    for (std::size_t i = 0; i < all.moves.size(); ++i) {
        const int id = static_cast<int>(i);
        if (without.count(id)) continue;
        std::optional<Groups>& of = groups[static_cast<std::size_t>(all.moves[i].from)];
        if (!of) of.emplace(all.place(all.moves[i].from).arrivals);
        for (const int group : of->whole) {
            const TickProblem p = list_problem(all, {id}, of->groups[static_cast<std::size_t>(group)].around, kFastest).ticks;
            double most = 0., carry = 1.;
            for (std::size_t t = p.radius.size(); t-- > 0;) carry *= p.friction[t], most += carry * p.radius[t];
            for (int d = 0; d < kDirections; ++d)
                out[static_cast<std::size_t>(all.moves[i].to)].push_back({id, group, d * kPi / (kDirections / 2), most});
        }
    }
    return out;
}

// The most speed the try's move leaves in its direction, started with at most `speed`; -1: impossible; none: undecided.
std::optional<double> most_left(const PlaceMoves& all, const Arrival& arrival, const Try& t, double speed) {
    ListProblem problem = list_problem(all, {t.move}, arrival, speed);
    TickProblem& p = problem.ticks;
    p.pull.assign(p.radius.size(), {0., 0.});
    double carry = 1.;
    for (std::size_t k = p.radius.size(); k-- > 0;) {
        carry *= p.friction[k];
        p.pull[k] = {std::cos(t.angle) * carry, std::sin(t.angle) * carry};
    }
    const TickAnswer answer = solve_list(problem, arrival);
    if (answer.verdict == TickVerdict::undecided) return std::nullopt;
    double most = answer.verdict == TickVerdict::feasible ? 0. : -1.;
    for (std::size_t k = 0; k < answer.pushes.size(); ++k) most += p.pull[k][0] * answer.pushes[k][0] + p.pull[k][1] * answer.pushes[k][1];
    return most;
}

// Solves a try from the start speed `speed`, unless it was before. Undecided it promises what it did before.
void solve_try(const PlaceMoves& all, const Arrival& arrival, Try& t, double speed, SolvedSpeeds& solved) {
    const auto [known, fresh] = solved.most.try_emplace({t.move, t.angle, speed, arrival.keeps, arrival.stood, arrival.begin});
    if (fresh) known->second = most_left(all, arrival, t, speed);
    t.from = speed;
    t.promise = known->second.value_or(t.promise);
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

std::set<int> moves_that_hit_alone(const Scene& scene, const PlaceMoves& all, const std::vector<int>& moves, ListSolver& solver,
                                   const std::function<void()>& check, TriedAlone& tried) {
    std::set<int> out;
    for (const int id : moves) {
        ListRepair alone;
        alone.moves = {id};
        alone.begin = {all.move(id).from, kFastest};
        const std::vector<Arrival>& arrivals = solver.arrivals(alone.begin);
        // One way that doesn't always hit keeps the move, so a known one spares the rest.
        const auto stays = [](std::optional<Verdict> verdict) { return verdict && *verdict != Verdict::hits; };
        bool hits = std::none_of(arrivals.begin(), arrivals.end(), [&](const Arrival& a) { return stays(tried.of(id, a)); });
        for (std::size_t i = 0; i < arrivals.size() && hits; ++i) {
            if (tried.of(id, arrivals[i])) continue;
            alone.arrival = &arrivals[i];
            alone.tries = tried.tries_left(id);
            const RepairedList repaired = repair_list(scene, all, solver, alone, check);
            tried.add(id, arrivals[i], repaired.verdict, repaired.tries);
            hits = repaired.verdict == Verdict::hits;
        }
        if (hits) out.insert(id);
    }
    return out;
}

std::optional<Verdict> TriedAlone::of(int move, const Arrival& arrival) const {
    const auto known = moves_.find(move);
    if (known == moves_.end()) return std::nullopt;
    const auto verdict = known->second.verdicts.find(arrival.number);
    return verdict == known->second.verdicts.end() ? std::nullopt : std::optional(verdict->second);
}

void TriedAlone::add(int move, const Arrival& arrival, Verdict verdict, int tries) {
    Tried& of = moves_[move];
    of.verdicts[arrival.number] = verdict, of.tries += tries;
}

int TriedAlone::tries_left(int move) const {
    const auto known = moves_.find(move);
    return ListRepair{}.tries - (known == moves_.end() ? 0 : known->second.tries);
}

std::vector<double> fastest_arrivals(const PlaceMoves& all, const std::set<int>& without, const std::function<void()>& check, SolvedSpeeds& solved) {
    std::vector<double> out(all.places.size(), kFastest);
    std::vector<std::optional<Groups>> groups(all.places.size());
    std::vector<std::vector<Try>> onto = tries_onto(all, without, groups);
    const auto promises_less = [](const Try& a, const Try& b) { return a.promise < b.promise; };
    for (std::vector<Try>& tries : onto) std::make_heap(tries.begin(), tries.end(), promises_less);
    for (int round = 0; round < kRounds; ++round) {
        std::vector<double> next(out.size(), 0.);
        next[static_cast<std::size_t>(all.start)] = all.player_speed;
        // The start speeds only fall from round to round, so what a try gave before is the most it can give now: the ones
        // that promise most go first, and once none promises more than the best one gives, the rest are left. A group that
        // still promises most once solved makes way for its halves; only a single way's answer counts.
        for (std::size_t to = 0; to < onto.size(); ++to) {
            double& most = next[to];
            std::vector<Try>&tries = onto[to], counted;
            const auto put = [&](const Try& t) {
                tries.push_back(t);
                std::push_heap(tries.begin(), tries.end(), promises_less);
            };
            while (!tries.empty() && tries.front().promise > most) {
                std::pop_heap(tries.begin(), tries.end(), promises_less);
                Try t = tries.back();
                tries.pop_back();
                const auto from = static_cast<std::size_t>(all.move(t.move).from);
                const Groups::Group& group = groups[from]->groups[static_cast<std::size_t>(t.group)];
                if (t.from != out[from]) {
                    check();
                    solve_try(all, group.around, t, out[from], solved);
                    put(t);
                } else if (group.halves) {
                    for (const int half : *group.halves) put({t.move, half, t.angle, t.promise});
                } else {
                    most = std::max(most, t.promise);
                    counted.push_back(t);
                }
            }
            for (const Try& t : counted) put(t);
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

void FailingRuns::start_over(std::vector<double> fastest, const std::set<int>& known) {
    fastest_ = std::move(fastest);
    known_.assign(all_.moves.size(), false);
    for (const int id : known) known_[static_cast<std::size_t>(id)] = true;
    runs_.clear();
    trees_ = {};
}

void FailingRuns::forget(const std::set<int>& places) {
    for (auto it = runs_.begin(); it != runs_.end();) {
        const bool begins_there = places.count(all_.move(it->front()).from) > 0;
        if (begins_there) trees_.mark(*it, false);
        it = begins_there ? runs_.erase(it) : std::next(it);
    }
    for (const int place : places)
        for (const int id : all_.out_of[static_cast<std::size_t>(place)])
            if (known(id)) known_[static_cast<std::size_t>(id)] = false;
}

void FailingRuns::rule_out(int move) {
    if (known_.size() < all_.moves.size()) known_.resize(all_.moves.size(), false);  // more were listed since
    known_[static_cast<std::size_t>(move)] = true;
}

void FailingRuns::add(const std::vector<int>& run) {
    if (!learns_) return;
    trees_.mark(run, true);
    runs_.insert(run);
}

std::size_t shortest_beginning(const std::vector<int>& moves, const std::function<bool(const std::vector<int>&)>& fails) {
    std::size_t good = 0, bad = moves.size();
    while (bad - good > 1) {
        const std::size_t half = (good + bad) / 2;
        (fails({moves.begin(), moves.begin() + static_cast<std::ptrdiff_t>(half)}) ? bad : good) = half;
    }
    return bad;
}

std::size_t FailingRuns::learn_beginning(const std::vector<int>& moves, const std::function<bool(const std::vector<int>&)>& fails) {
    if (!learns_) return moves.size();
    const std::size_t count = shortest_beginning(moves, fails);
    add({moves.begin(), moves.begin() + static_cast<std::ptrdiff_t>(count)});
    return count;
}

void FailingRuns::learn_ending(const std::vector<int>& moves) {
    if (!learns_) return;
    for (std::size_t k = 1; k <= std::min(moves.size(), kLongestEnding); ++k) {
        const std::vector<int> run(moves.end() - static_cast<std::ptrdiff_t>(k), moves.end());
        const int place = all_.move(run.front()).from;
        const double speed = fastest(place);
        if (const auto known = possible_.find(run); known != possible_.end() && known->second <= speed) continue;
        if (!solver_.possible(run, {place, speed})) return add(run);
        possible_[run] = speed;
    }
}

void FailingRuns::Trees::mark(const std::vector<int>& run, bool known) {
    const auto along = [&](int node, auto from, auto to) {
        for (; from != to; ++from) {
            const auto [after, fresh] = next.try_emplace(tree_key(node, *from), static_cast<int>(ends.size()));
            if (fresh) ends.push_back(false);
            node = after->second;
        }
        ends[static_cast<std::size_t>(node)] = known;
    };
    along(0, run.begin(), run.end());
    along(1, run.rbegin(), run.rend());
}

std::size_t FailingRuns::holds(int move, const MoveList* list, bool in_front) const {
    if (known(move)) return 1;
    int node = in_front ? 0 : 1;
    for (std::size_t length = 1;; ++length, list = list->rest.get()) {
        const auto after = trees_.next.find(tree_key(node, move));
        if (after == trees_.next.end()) return 0;
        node = after->second;
        if (trees_.ends[static_cast<std::size_t>(node)]) return length;
        if (!list || list->move < 0) return 0;
        move = list->move;
    }
}

namespace {

using Next = std::pair<std::int64_t, int>;  // ticks and a state's number
using LeastFirst = std::priority_queue<Next, std::vector<Next>, std::greater<Next>>;

}  // namespace

EarliestTicks::EarliestTicks(const PlaceMoves& all, ListSolver& solver, FailingRuns& impossible, std::function<void()> check,
                             std::function<bool(int)> hits_alone)
    : all_(all), solver_(solver), failing_(impossible), check_(std::move(check)), hits_alone_(std::move(hits_alone)),
      sources_(all.anchors.size() - 1), anchors_(all.anchors.size(), 0) {
    number({all_.start, 0});
    for (std::size_t place = 0; place < all_.places.size(); ++place)
        if (!all_.out_of[place].empty()) listed(static_cast<int>(place));
    listed(all_.goal);
}

int EarliestTicks::number(PlaceState state) {
    const auto [entry, fresh] = numbers_.try_emplace(state, static_cast<int>(states_.size()));
    const int out = entry->second;
    if (!fresh) return out;
    states_.push_back(state), leaving_.emplace_back(), into_.emplace_back(), earliest_.push_back(kNever);
    for (Source& source : sources_) source.rows.emplace_back(), source.beyond.push_back(kNever), source.aimed.push_back(0);
    const auto place = static_cast<std::size_t>(state.place);
    if (states_on_.size() <= place) states_on_.resize(place + 1), listed_.resize(place + 1);
    states_on_[place].push_back(out);
    if (listed_[place]) add_steps(out);
    return out;
}

void EarliestTicks::listed(int id) {
    const auto place = static_cast<std::size_t>(id);
    if (states_on_.size() <= place) states_on_.resize(place + 1), listed_.resize(place + 1);
    if (listed_[place]) return;
    listed_[place] = true;
    const std::vector<int> states = states_on_[place];  // a copy: a move may lead to a new state of the same place
    for (const int state : states) add_steps(state);
}

void EarliestTicks::add_steps(int from) {
    const PlaceState state = states_[static_cast<std::size_t>(from)];
    for (const int id : all_.out_of[static_cast<std::size_t>(state.place)]) {
        const PlaceMove& m = all_.move(id);
        const std::optional<int> reached = anchor_after(all_, m, state.reached);
        if (!reached) continue;
        const int to = number({m.to, *reached}), step = static_cast<int>(steps_.size());  // `to` may add steps of its own first
        steps_.push_back({id, from, to, m.ticks});
        begins_.push_back(kNever);
        for (Source& source : sources_) source.tried.emplace_back(), source.begun.push_back(kNever);
        leaving_[static_cast<std::size_t>(from)].push_back(step);
        into_[static_cast<std::size_t>(to)].push_back(step);
    }
}

void EarliestTicks::limit(std::int64_t ticks) {
    limit_ = ticks;
    for (Source& source : sources_) std::fill(source.aimed.begin(), source.aimed.end(), 0);
}

void EarliestTicks::arrives_anew(const std::set<int>& places) {
    for (std::size_t anchor = 1; anchor < sources_.size(); ++anchor) {  // the player's own start is what it is
        const std::vector<Passing>& passing = all_.passing[anchor];
        if (std::none_of(places.begin(), places.end(), [&](int p) { return all_.place(p).anchor == static_cast<int>(anchor) && !all_.place(p).pretend(); }) &&
            std::none_of(passing.begin(), passing.end(), [&](const Passing& p) { return places.count(all_.move(p.move).from); }))
            continue;
        sources_[anchor] = no_rows();
    }
}

EarliestTicks::Source EarliestTicks::no_rows() const {
    Source out;
    out.rows.resize(states_.size()), out.beyond.assign(states_.size(), kNever), out.aimed.assign(states_.size(), 0);
    out.tried.resize(steps_.size()), out.begun.assign(steps_.size(), kNever);
    return out;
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
        if (anchors_[static_cast<std::size_t>(anchor)] >= kNever) break;  // no route within the limit gets there
        begin_on(anchor);
        // The faces before the anchor after the next: from there on the next one's own rows tell as much. But from the player's
        // start as far as the goal, as it is one exact place. The nearest first: rows made for one face are there for those
        // behind it. Pretend faces take their ticks from where the rows stop, but whether one's moves are worth listing is worth
        // rows of its own.
        std::vector<Next> targets;
        for (std::size_t s = 0; s < states_.size(); ++s) {
            const int reached = states_[s].reached, place = states_[s].place;
            if (reached >= anchor && (!anchor || reached <= anchor + 1) && earliest_[s] < kNever &&
                (!all_.place(place).pretend() || !listed_[static_cast<std::size_t>(place)]))
                targets.push_back({earliest_[s], static_cast<int>(s)});
        }
        std::sort(targets.begin(), targets.end());
        for (const auto& [tick, target] : targets) {
            std::int64_t& aimed = source.aimed[static_cast<std::size_t>(target)];
            const std::int64_t before = solved_;
            if (aimed < rows) aim(source, anchor, target, rows - aimed);
            aimed += solved_ - before;
        }
        look_beyond(source, anchor);
        combine(anchor + 1);
    }
}

// The rows that stand on the anchor, or visit it on the way from any start on the place that move leaves; those it doesn't
// have yet.
void EarliestTicks::begin_on(int anchor) {
    Source& source = sources_[static_cast<std::size_t>(anchor)];
    for (std::size_t s = 0; s < states_.size(); ++s)
        if (const Place& p = all_.place(states_[s].place); p.anchor == anchor && !p.pretend() && !source.rows[s].count(0)) source.rows[s][0].push_back({});
    const std::vector<Passing>& passing = all_.passing[static_cast<std::size_t>(anchor)];
    for (std::size_t i = 0; i < passing.size(); ++i) {
        const Passing& p = passing[i];
        const PlaceMove& m = all_.move(p.move);
        const int state = number_of({m.to, p.after});
        if (state < 0 || failing_.known(p.move) || !source.passed.insert(i).second || failing_.ends_failing(p.move, nullptr)) continue;
        check_();
        ++solved_;
        const std::int64_t left = m.ticks - p.tick;
        const std::optional<ListEnd> end = solver_.end_of({p.move}, {m.from, failing_.fastest(m.from)});
        if (!end)
            failing_.learn_ending({p.move});
        else if (ruled_out_now(p.move))
            source.passed.erase(i);  // for when the move is judged again
        else
            source.rows[static_cast<std::size_t>(state)][left].push_back({longer(p.move, nullptr, left), end});
    }
}

bool EarliestTicks::ruled_out_now(int move) {
    if (!hits_alone_ || !hits_alone_(move)) return false;
    failing_.rule_out(move);
    return true;
}

bool EarliestTicks::within(int anchor, int id, std::int64_t tick) const {
    const Step& step = steps_[static_cast<std::size_t>(id)];
    return anchors_[static_cast<std::size_t>(anchor)] + tick + step.ticks + all_.place(states_[static_cast<std::size_t>(step.to)].place).to_go <= limit_;
}

std::int64_t EarliestTicks::waiting(const Source& source, int anchor, int step) const {
    if (failing_.known(steps_[static_cast<std::size_t>(step)].move)) return kNever;
    const auto& tried = source.tried[static_cast<std::size_t>(step)];
    for (const auto& [tick, rows] : source.rows[static_cast<std::size_t>(steps_[static_cast<std::size_t>(step)].from)]) {
        const auto count = tried.find(tick);
        if (count == tried.end() || count->second < rows.size()) return within(anchor, step, tick) ? tick : kNever;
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
            if (failing_.known(step.move)) continue;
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
    // A row that gets to the target too late for the goal is no use either.
    const std::int64_t latest = limit_ - anchors_[static_cast<std::size_t>(anchor)] - all_.place(states_[static_cast<std::size_t>(target)].place).to_go;
    const auto queue = [&](int id) {
        const Step& step = steps_[static_cast<std::size_t>(id)];
        const std::int64_t left = to_go[static_cast<std::size_t>(step.to)];
        std::int64_t tick = left < kNever ? waiting(source, anchor, id) : kNever;
        if (tick + step.ticks + left > latest) tick = kNever;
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
    if (failing_.known(step.move)) return false;  // ruled out since the step was queued
    std::size_t& tried = source.tried[static_cast<std::size_t>(id)][tick];
    const Row before = source.rows[static_cast<std::size_t>(step.from)][tick][tried++];
    if (failing_.ends_failing(step.move, before.moves.get())) return false;
    ++solved_;
    const MoveListPtr list = longer(step.move, before.moves, tick + step.ticks);
    std::vector<int> moves = moves_of(list);
    std::reverse(moves.begin(), moves.end());
    const int from = all_.move(moves.front()).from;
    std::optional<ListEnd> end;  // its last move alone first; only the whole row's solve may say no
    if (before.end) end = solver_.one_more(*before.end, all_.move(step.move));
    if (!end) end = solver_.end_of(moves, anchor ? Begin{from, failing_.fastest(from)} : players_begin(all_));
    if (!end) {
        failing_.learn_ending(moves);
        return false;
    }
    if (ruled_out_now(step.move)) {
        --tried;  // the row still waits for this step, for when the move is judged again
        return false;
    }
    std::int64_t& begun = source.begun[static_cast<std::size_t>(id)];
    begun = std::min(begun, tick);
    source.rows[static_cast<std::size_t>(step.to)][list->ticks].push_back({list, end});
    return true;
}

// Past where the rows stopped: from those a step wasn't put behind yet, every further move takes at least its own ticks.
void EarliestTicks::look_beyond(Source& source, int anchor) const {
    source.beyond.assign(states_.size(), kNever);
    LeastFirst further;
    for (std::size_t id = 0; id < steps_.size(); ++id)
        if (const std::int64_t tick = waiting(source, anchor, static_cast<int>(id)); tick < kNever) further.push({tick + steps_[id].ticks, steps_[id].to});
    while (!further.empty()) {
        const auto [ticks, state] = further.top();
        further.pop();
        if (source.beyond[static_cast<std::size_t>(state)] < kNever) continue;
        source.beyond[static_cast<std::size_t>(state)] = ticks;
        for (const int id : leaving_[static_cast<std::size_t>(state)]) {
            const Step& step = steps_[static_cast<std::size_t>(id)];
            if (!failing_.known(step.move) && within(anchor, id, ticks)) further.push({ticks + step.ticks, step.to});
        }
    }
}

// Every route passes each anchor before a state, so the rows of each of the first `sources` give ticks of their own, and it
// comes there by a move from another state. So a state's tick is the latest of these.
void EarliestTicks::combine(int sources) {
    // From each anchor passed by then: `tick_of` its rows.
    const auto from_anchors = [&](std::int64_t tick, int reached, const auto& tick_of) {
        for (int r = 0; r < sources && r <= reached; ++r)
            tick = std::max(tick, std::min(kNever, anchors_[static_cast<std::size_t>(r)] + tick_of(sources_[static_cast<std::size_t>(r)], r)));
        return tick;
    };
    const auto to_go = [&](int state) { return all_.place(states_[static_cast<std::size_t>(state)].place).to_go; };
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
        const std::int64_t there = from_anchors(arrives, reached, [&](const Source& source, int) {
            return std::min(source.rows[s].empty() ? kNever : source.rows[s].begin()->first, source.beyond[s]);
        });
        if (there + to_go(state) > limit_) continue;
        earliest_[s] = there;
        for (const int id : leaving_[s]) {
            const Step& step = steps_[static_cast<std::size_t>(id)];
            if (failing_.known(step.move)) continue;
            const std::int64_t begins = from_anchors(there, reached, [&](const Source& source, int anchor) {
                return std::min({source.begun[static_cast<std::size_t>(id)], waiting(source, anchor, id), source.beyond[s]});
            });
            if (begins + step.ticks + to_go(step.to) > limit_) continue;
            begins_[static_cast<std::size_t>(id)] = begins;
            next.push({begins + step.ticks, step.to});
            const PlaceMove& move = all_.move(step.move);
            for (std::size_t v = 0; v < move.anchors.size(); ++v)
                if (move.anchors[v] > reached) {
                    std::int64_t& at = visited[static_cast<std::size_t>(move.anchors[v])];
                    at = std::min(at, begins + move.visits[v].tick);
                }
        }
    }
    for (std::size_t r = 1; r < anchors_.size(); ++r) anchors_[r] = visited[r];
}

std::int64_t EarliestTicks::at(PlaceState state) const {
    const int s = number_of(state);
    return s < 0 ? kNever : earliest_[static_cast<std::size_t>(s)];
}

std::int64_t EarliestTicks::at(int place) const {
    std::int64_t out = kNever;
    if (static_cast<std::size_t>(place) < states_on_.size())
        for (const int s : states_on_[static_cast<std::size_t>(place)]) out = std::min(out, earliest_[static_cast<std::size_t>(s)]);
    return out;
}

bool EarliestTicks::ever(int place) const {
    std::vector<bool> seen(states_.size(), false);
    std::vector<int> states{0};  // the player's start
    seen[0] = true;
    while (!states.empty()) {
        const int state = states.back();
        states.pop_back();
        if (states_[static_cast<std::size_t>(state)].place == place) return true;
        for (const int id : leaving_[static_cast<std::size_t>(state)]) {
            const Step& step = steps_[static_cast<std::size_t>(id)];
            if (seen[static_cast<std::size_t>(step.to)] || failing_.known(step.move)) continue;
            seen[static_cast<std::size_t>(step.to)] = true;
            states.push_back(step.to);
        }
    }
    return false;
}

std::vector<bool> EarliestTicks::moves_within() const {
    std::vector<bool> out(all_.moves.size(), false);
    for (std::size_t id = 0; id < steps_.size(); ++id)
        if (begins_[id] < kNever) out[static_cast<std::size_t>(steps_[id].move)] = true;
    return out;
}

std::int64_t EarliestTicks::begins(PlaceState state, int move) const {
    const int s = number_of(state);
    if (s < 0) return kNever;
    const std::vector<int>& leaving = leaving_[static_cast<std::size_t>(s)];
    const auto step = std::lower_bound(leaving.begin(), leaving.end(), move,
                                       [&](int id, int wanted) { return steps_[static_cast<std::size_t>(id)].move < wanted; });
    return step == leaving.end() || steps_[static_cast<std::size_t>(*step)].move != move ? kNever : begins_[static_cast<std::size_t>(*step)];
}

bool Reasons::ever(int place) const {
    const auto [out, fresh] = ever_.try_emplace(place, false);
    if (fresh) out->second = earliest_.ever(place);
    return out->second;
}

Reasons::Known Reasons::of(PlaceState state, int move, const MoveList* list, std::int64_t tick) const {
    Known out{earliest_.at(state), 0, false};
    bool by_rows = true;  // no reason says it, only the earliest ticks
    const auto reason = [&](int node, std::size_t count) {
        if (node < 0) return;
        if (const Node& known = nodes_[static_cast<std::size_t>(node)]; known.tick > out.tick) out = {known.tick, count, known.later}, by_rows = false;
    };
    const auto after = [&](int node, int next_move) {
        const auto next = node < 0 ? next_.end() : next_.find(tree_key(node, next_move));
        return next == next_.end() ? -1 : next->second;
    };
    const auto root = roots_.find(state);
    int node = root == roots_.end() ? -1 : root->second;
    reason(node, 0);
    if (out.tick <= tick && move >= 0) {
        if (first_moves_)
            if (const std::int64_t begins = earliest_.begins(state, move); begins > out.tick) out = {begins, 1, false}, by_rows = true;
        node = after(node, move);
        reason(node, 1);
        for (std::size_t count = 2; out.tick <= tick && node >= 0 && list->move >= 0; ++count, list = list->rest.get()) {
            node = after(node, list->move);
            reason(node, count);
        }
    }
    if (by_rows && out.tick >= kNever) out.later = ever(state.place);
    return out;
}

void Reasons::add(PlaceState state, const MoveList* list, const Known& why) {
    const auto new_node = [&] {
        nodes_.push_back({state.place});
        return static_cast<int>(nodes_.size()) - 1;
    };
    const auto [root, fresh] = roots_.try_emplace(state, 0);
    if (fresh) root->second = new_node();
    int node = root->second;
    for (std::size_t count = 0; count < why.moves; ++count, list = list->rest.get()) {
        const auto [next, first] = next_.try_emplace(tree_key(node, list->move), 0);
        if (first) next->second = new_node();
        node = next->second;
    }
    Node& known = nodes_[static_cast<std::size_t>(node)];
    if (why.tick >= known.tick) known.tick = why.tick, known.later = why.later;
}

void Reasons::limit_rose(std::int64_t old, bool gained) {
    ever_.clear();
    for (Node& known : nodes_) {
        if (known.tick >= kNever && !known.later && !gained) continue;
        if (const std::int64_t to_go = all_.place(known.place).to_go; to_go < kNever) known.tick = std::min(known.tick, old + 1 - to_go);
    }
}

}  // namespace pkc::backward
