// Planned wall hits: the walls a tick can end on, the hits that make a failing run work, and how fast one lets a player arrive.
#include "pkc/search/backward/wall_hits.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

#include "../../schema.hpp"
#include "arrival_groups.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/search/backward/limits.hpp"
#include "pkc/search/backward/list_repair.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/vertical.hpp"
#include "stopped_ticks.hpp"

namespace pkc::backward {
namespace {

using Hit = PlaceMove::Hit;

constexpr double kRound = 1e-7;       // room for rounding in the arithmetic, so it never says no too soon
constexpr int kTries = 2000;         // ListRepair::tries with a hit: undecided counts as working, and the search judges it on
constexpr int kMostRounds = 40;       // of raising arrivals

// Where a player can be on one axis, or how fast.
struct Span {
    double low, high;
    bool empty() const { return low > high + kRound; }
};
struct Walk {
    Span at{0, 0}, speed{0, 0};
};

// Whether a tick can go past a wall it starts in front of, by `past` or more and by `most` at most.
bool gets_past(const Walk& w, double push, int direction, double plane, double past, double most) {
    return direction > 0 ? w.at.low <= plane + kRound && std::min(w.at.high, plane) + w.speed.high + push >= plane + past - kRound && w.at.low + w.speed.low - push <= plane + most + kRound
                         : w.at.high >= plane - kRound && std::max(w.at.low, plane) + w.speed.low - push <= plane - past + kRound && w.at.high + w.speed.high + push >= plane - most - kRound;
}

// One tick on, each axis with the whole push for itself. False: nowhere to be.
bool go_on(const TickProblem& p, std::size_t a, std::size_t t, Walk& w) {
    const double low = p.low[a][t + 1], high = p.high[a][t + 1];
    for (const TickProblem::Stop& s : p.stops)
        if (s.tick == static_cast<std::int64_t>(t) && s.axis == static_cast<int>(a)) {
            if (!gets_past(w, p.radius[t], s.direction, s.plane, s.past, s.most)) return false;
            w = {{s.plane, s.plane}, {0, 0}};
            return s.plane >= low - kRound && s.plane <= high + kRound;
        }
    Span moved{w.speed.low - p.radius[t], w.speed.high + p.radius[t]};
    const Span to{std::max(w.at.low + moved.low, low), std::min(w.at.high + moved.high, high)};
    moved = {std::max(moved.low, to.low - w.at.high), std::min(moved.high, to.high - w.at.low)};
    w = {to, {moved.low * p.friction[t], moved.high * p.friction[t]}};
    return !to.empty();
}

// Each axis of a list by itself, tick by tick.
struct Reach {
    std::vector<Walk> by_state;
    std::size_t dead = 0;  // the first state with none; past the last: none

    Reach(const TickProblem& p, std::size_t a) : by_state{{}}, dead(p.radius.size() + 1) {
        Walk w;
        for (std::size_t t = 0; t < p.radius.size(); ++t) {
            const bool on = go_on(p, a, t, w);
            by_state.push_back(w);
            if (on) continue;
            dead = t + 1;
            break;
        }
    }
};

struct Base {  // a list from a group of ways to arrive
    ListProblem problem;
    std::array<Reach, 2> reach;
    int group;
    Base(ListProblem p, int g) : problem(std::move(p)), reach{Reach(problem.ticks, 0), Reach(problem.ticks, 1)}, group(g) {}
};

// The limits of the state a hit on tick `T` ends in, on its axis, without those only in front of the wall.
Span on_the_wall(const PlaceMoves& all, const std::vector<int>& run, std::size_t T, const Hit& h) {
    Span out{-kOpen, kOpen};
    std::int64_t state = static_cast<std::int64_t>(T + 1 - kMadeUp);  // counted from each move's start; its rows can reach past its end
    for (const int id : run) {
        for (const Limit& l : all.move(id).limits) {
            if (l.axis != h.axis || l.state != state) continue;
            if (!in_front_of(h, l.low, false)) out.low = std::max(out.low, l.low);
            if (!in_front_of(h, l.high, true)) out.high = std::min(out.high, l.high);
        }
        if ((state -= all.move(id).ticks) < 0) break;
    }
    return out;
}

// Where between `low` and `high` the player can be on an axis, when tick T begins (`state` T) or ends (T + 1). `corner`: the tick's other
// hit, in an inner corner. Ending on a wall, the player is right where the other one ends, no margin off (RowHits::on_the_walls).
std::optional<Span> may_be(const Base& base, std::size_t T, std::size_t state, std::size_t axis, double low, double high, const Hit* corner) {
    const double from = base.problem.origin[axis];
    const auto stops_here = [&](const TickProblem::Stop& s) { return s.tick == static_cast<std::int64_t>(T) && s.axis == static_cast<int>(axis); };
    const std::vector<TickProblem::Stop>& stops = base.problem.ticks.stops;  // of the hits the run has already
    const bool meets = state == T + 1 && corner && corner->axis == static_cast<int>(axis);
    if (!meets && base.reach[axis].dead <= state) return std::nullopt;
    const bool on_a_wall = meets || (state == T + 1 && std::any_of(stops.begin(), stops.end(), stops_here));
    const Span at = meets ? Span{corner->plane - from, corner->plane - from} : base.reach[axis].by_state[state].at;
    const double margin = on_a_wall ? 0. : kSolverMargin;
    const Span out{std::max(at.low, low + margin - from), std::min(at.high, high - margin - from)};
    return out.empty() ? std::nullopt : std::optional(out);
}

// Between the wall's two ends when the tick meets it, on the other axis (Lister::add_hit).
std::optional<Span> along_the_wall(const Base& base, std::size_t T, const Hit& h, const Hit* corner = nullptr) {
    return may_be(base, T, h.axis == 0 ? T : T + 1, static_cast<std::size_t>(1 - h.axis), h.low, h.high, corner);
}

// Whether the tick can start and end where the game stops it at the wall (Lister::add_hit).
bool fits(const Base& base, std::size_t T, const Hit& h, const Hit* corner) {
    const auto within = [&](std::size_t state, std::size_t axis, const Region& r) {
        return (std::isinf(r[axis]) && std::isinf(r[axis + 2])) || may_be(base, T, state, axis, r[axis], r[axis + 2], corner);
    };
    return within(T, 0, h.starts) && within(T, 1, h.starts) && within(T + 1, static_cast<std::size_t>(1 - h.axis), h.ends);
}

// Each axis for itself: can the player get past the plane on tick T of a run, and from rest there meet the later limits? With `corner`
// the tick's other hit stops the other axis, which then is that one's to ask.
bool may_hit(const PlaceMoves& all, const std::vector<int>& run, const Base& base, std::size_t T, const Hit& h, const Hit* corner = nullptr) {
    const TickProblem& p = base.problem.ticks;
    const auto a = static_cast<std::size_t>(h.axis);
    if (base.reach[1 - a].dead <= (corner ? T : p.radius.size()) || base.reach[a].dead <= T) return false;
    const double plane = h.plane - base.problem.origin[a];
    if (!gets_past(base.reach[a].by_state[T], p.radius[T], h.direction, plane, h.least(), h.most())) return false;
    if (!fits(base, T, h, corner) || !along_the_wall(base, T, h, corner)) return false;
    const Span wall = on_the_wall(all, run, T, h);  // last of these: it goes through the whole run's limits
    if (h.plane < wall.low - kRound || h.plane > wall.high + kRound) return false;
    Walk w{{plane, plane}, {0, 0}};
    for (std::size_t t = T + 1; t < p.radius.size(); ++t)
        if (!go_on(p, a, t, w)) return false;
    return true;
}

// A tick's hits that are asked for as one: one wall, or both of an inner corner.
struct TickHits {
    Hit one;
    std::optional<Hit> corner;  // facing z, where `one` faces x
};
bool may_hit(const PlaceMoves& all, const std::vector<int>& run, const Base& base, std::size_t T, const TickHits& h) {
    if (!h.corner) return may_hit(all, run, base, T, h.one);
    return may_hit(all, run, base, T, h.one, &*h.corner) && may_hit(all, run, base, T, *h.corner, &h.one);
}

}  // namespace

std::vector<int> rescued(std::vector<int> run, const Rescue& by) {
    run.at(by.at) = by.with;
    return run;
}

class WallHits::Asking {
public:
    Asking(const Scene& scene, MoveLister& lister, ListSolver& solver, std::function<double(int)> fastest, std::function<void()> check,
           std::function<void()> before_solve, Counts& counts)
        : scene_(scene), lister_(lister), all_(lister.all()), solver_(solver), fastest_(std::move(fastest)), check_(std::move(check)), before_solve_(std::move(before_solve)), counts_(counts),
          player_({all_.player_start}) {
        for (Face& f : scene_geometry(scene).all_faces())
            if (f.axis != 1 && !f.floor_edge) walls_.push_back(std::move(f));
        for (const Face& f : walls_)
            for (const Rect& r : f.cover)
                for (const std::size_t side : {0, 2}) wall_ends_.push_back(r[height_of(f) + side]);
        std::sort(wall_ends_.begin(), wall_ends_.end());
        wall_ends_.erase(std::unique(wall_ends_.begin(), wall_ends_.end()), wall_ends_.end());
        for (const NumBox& b : scene_geometry(scene).boxes()) undersides_.insert(b[1]);
    }

    std::vector<Hit> on_tick(const PlaceMove& move, std::int64_t tick) {
        std::vector<Hit> out;
        for (const TickHits& h : hits_of(move, tick))
            if (!h.corner && leaves_free(move, tick, h)) out.push_back(on(tick, h).one);
        return out;
    }

    // Each wall the tick can end on, and then each two that meet in an inner corner in front of the player. All moves and ticks at the
    // same heights share the list, as a copy for each takes some 30 GB on a large map: so its hits are on tick 0 (`on`), and some are
    // on an axis the move has a hit on already (`leaves_free`).
    const std::vector<TickHits>& hits_of(const PlaceMove& move, std::int64_t tick) {
        const Profile& p = move.choice->profile;
        const auto s = static_cast<std::size_t>(tick);
        const auto event = std::find_if(p.case_events.begin(), p.case_events.end(), [&](const CaseEvent& e) { return e.input == tick; });
        const bool any = event != p.case_events.end();
        const bool steps = any && event->movement_case != MovementCase::ceiling_hit && event->movement_case != MovementCase::grind;
        return hits_between(p.position.at(s), p.position.at(s + 1), steps, steps || p.grounded.at(s) || p.grounded.at(s + 1));
    }
    static bool leaves_free(const PlaceMove& move, std::int64_t tick, const TickHits& h) {
        return std::none_of(move.hits.begin(), move.hits.end(), [&](const Hit& o) { return o.tick == tick && (h.corner || o.axis == h.one.axis); });
    }
    static TickHits on(std::int64_t tick, TickHits h) {
        h.one.tick = tick;
        if (h.corner) h.corner->tick = tick;
        return h;
    }

    // The same by the tick's two heights alone, worked out once. `may_step`: from the ground or landing the game also tries to go from
    // higher up; `steps`: the tick is a planned step, which ends where that way does. Else only the walls at its end count.
    const std::vector<TickHits>& hits_between(double from, double to, bool steps, bool may_step) {
        const auto place_in = [](auto& lists, const auto& key) {
            const auto [known, fresh] = lists.try_emplace(key);
            return std::pair{&known->second, fresh};
        };
        const auto [list, fresh] = may_step ? place_in(between_, std::tuple{from, to, steps}) : place_in(in_the_air_, stretch_of(to));
        std::vector<TickHits>& out = *list;
        if (!fresh) return out;
        std::vector<Hit> walls = lines_at(to), anywhere = walls;
        const std::vector<NumBox>& blocks = scene_geometry(scene_).boxes();
        if (may_step) {
            const double top = from + kStepHeight;
            if (steps) {
                walls = lines_at(top);
                for (auto under = undersides_.lower_bound(from); under != undersides_.end() && *under < top; ++under)
                    for (const Hit& wall : lines_at(*under)) walls.push_back(wall);
                std::sort(walls.begin(), walls.end());
                walls.erase(std::unique(walls.begin(), walls.end(), [](const Hit& a, const Hit& b) { return !(a < b) && !(b < a); }), walls.end());
                anywhere = lines_at(top);
            }
            // Stretches of walls that stand at every height the game may lift the player to: they stop every tick that comes to them.
            for (auto under = undersides_.lower_bound(from); under != undersides_.end() && *under < top; ++under) anywhere = also_at(anywhere, *under);
            anywhere = also_at(anywhere, top);
            // But for one facing z beside whose end a block hangs: that can stop the lifted player's x before they are in front of the wall.
            const double tick = reach_radius(Takeoff::jump, 1);
            const auto beside_its_end = [&](const Hit& wall) {
                return wall.axis == 1 && std::any_of(blocks.begin(), blocks.end(), [&](const NumBox& box) {
                           const auto near = [&](std::size_t axis, double at) { return box[axis] <= at + tick && at - tick <= box[axis + 3]; };
                           return std::min(from, to) <= box[1] && box[1] < top && near(2, wall.plane) && (near(0, wall.low) || near(0, wall.high));
                       });
            };
            anywhere.erase(std::remove_if(anywhere.begin(), anywhere.end(), beside_its_end), anywhere.end());
        }
        for (const Hit& h : anywhere) out.push_back({h, std::nullopt});
        if (may_step)
            for (const Hit& wall : walls) {
                std::vector<Stretch> there;
                for (const Hit& h : anywhere)
                    if (same_wall(h, wall)) there.push_back({h.low, h.high});
                if (std::any_of(there.begin(), there.end(), [&](const Stretch& s) { return s.low <= wall.low && wall.high <= s.high; })) continue;
                for (StoppedTicks& ticks : ticks_stopped_at(blocks, wall, nullptr, from, to, steps, there)) {
                    Hit h = wall;
                    h.starts = ticks.starts, h.ends = ticks.ends, h.lifted = std::move(ticks.lifted);
                    out.push_back({std::move(h), std::nullopt});
                }
            }
        // X moves first, so the player comes to the wall facing x in front of the other, and to that one where the first has its plane.
        for (const Hit& x : walls)
            for (const Hit& z : walls) {
                if (x.axis != 0 || z.axis != 1 || x.plane < z.low - kRound || z.high + kRound < x.plane || !(z.direction > 0 ? x.low < z.plane : z.plane < x.high)) continue;
                if (!may_step) {
                    out.push_back({x, z});
                    continue;
                }
                for (StoppedTicks& ticks : ticks_stopped_at(blocks, x, &z, from, to, steps, {})) {
                    Hit one = x, other = z;
                    one.starts = other.starts = ticks.starts;
                    // Each wall's own axis says how far past it the tick would go; on the other one it ends at the other wall.
                    for (const std::size_t end : {0, 2}) one.ends[end] = ticks.ends[end], other.ends[end + 1] = ticks.ends[end + 1];
                    one.lifted = std::move(ticks.lifted), other.lifted = std::move(ticks.lifted_past_corner);
                    out.push_back({std::move(one), std::move(other)});
                }
            }
        out.shrink_to_fit();  // kept to the end, and up to a thousand long on a large map
        return out;
    }
    static bool same_wall(const Hit& h, const Hit& o) { return h.axis == o.axis && h.direction == o.direction && h.plane == o.plane; }
    // What of the walls stands at this height too.
    std::vector<Hit> also_at(const std::vector<Hit>& walls, double feet) {
        std::vector<Hit> both;
        for (const Hit& a : walls)
            for (const Hit& b : lines_at(feet)) {
                if (!same_wall(a, b)) continue;
                Hit h = a;
                h.low = std::max(a.low, b.low), h.high = std::min(a.high, b.high);
                if (h.low < h.high) both.push_back(std::move(h));
            }
        return both;
    }

    std::vector<Rescue> rescue(const std::vector<int>& run, const Begin& begin) {
        Answer& known = answers_[{begin.players_start, run}];
        const int newest = newest_arrival(begin);
        if (known.speed == begin.speed && known.newest == newest) return known.by;
        counts_.runs += known.speed < 0;  // for the first time
        std::vector<Rescue> out;
        const bool by_the_scene = solver_.possible(run, begin);
        for (const Rescue& r : in_the_open(run, begin))
            if (by_the_scene ? past_the_scene_in_parts(run, r, begin) : past_the_scene(rescued(run, r), begin)) out.push_back(r);
        known = {begin.speed, newest, out};
        return out;
    }
    std::vector<Rescue> in_open_air(const std::vector<int>& run, const Begin& begin) {
        Answer& known = open_answers_[{begin.players_start, run}];
        const int newest = newest_arrival(begin);
        if (known.speed == begin.speed && known.newest == newest) return known.by;
        known = {begin.speed, newest, in_the_open(run, begin)};
        return known.by;
    }
    bool hopeless(const std::vector<int>& run, const Begin& begin) const {
        const auto known = answers_.find({begin.players_start, run});
        return known != answers_.end() && known->second.speed == begin.speed && known->second.newest == newest_arrival(begin) && known->second.by.empty();
    }

    void raise(std::vector<double>& fastest, const std::set<int>& without, const std::map<int, std::vector<int>>& alone);

private:
    // An answer holds for a faster start (yes) or a slower one with no other way to arrive (no).
    struct Known {
        double yes = INFINITY, no = -1.;
        int newest = 0;  // newest_arrival, of the no
        std::optional<bool> at(double speed, int arrival) const {
            if (speed >= yes) return true;
            return speed <= no && arrival == newest ? std::optional(false) : std::nullopt;
        }
        bool learn(bool works, double speed, int arrival) {
            if (works) yes = std::min(yes, speed);
            else no = newest == arrival ? std::max(no, speed) : speed, newest = arrival;
            return works;
        }
    };
    struct Answer {
        double speed = -1.;
        int newest = 0;
        std::vector<Rescue> by;
    };
    using Key = std::pair<bool, std::vector<int>>;  // from the player's own start; the moves

    // Which number of a wall's rectangles is the height.
    static std::size_t height_of(const Face& wall) { return wall.axis == 0 ? 0 : 1; }

    // Heights with one number have the same walls: all between the same two ends of wall parts, or the same end, which a part may reach
    // or not (Face::closed).
    std::size_t stretch_of(double feet) const {
        const auto next = std::lower_bound(wall_ends_.begin(), wall_ends_.end(), feet);
        return 2 * static_cast<std::size_t>(next - wall_ends_.begin()) + (next != wall_ends_.end() && *next == feet);
    }

    // Wall parts in one plane that touch at this height, as hits on tick 0.
    const std::vector<Hit>& lines_at(double feet) {
        const auto [known, fresh] = lines_.try_emplace(stretch_of(feet));
        if (!fresh) return known->second;
        std::vector<Hit> parts;
        for (const Face& f : walls_) {
            const std::size_t y = height_of(f), along = 1 - y;
            for (std::size_t i = 0; i < f.cover.size(); ++i) {
                // Exactly at a closed edge the player touches it: feet on a floor the wall stands on.
                const Rect& r = f.cover[i];
                const std::array<bool, 4>& closed = f.closed[i];
                if ((feet > r[y] || (closed[y] && feet == r[y])) && (feet < r[y + 2] || (closed[y + 2] && feet == r[y + 2])))
                    parts.push_back({0, f.axis == 0 ? 0 : 1, static_cast<int>(-f.sign), f.plane, r[along], r[along + 2], f.name});
            }
        }
        std::sort(parts.begin(), parts.end());
        for (Hit& part : parts) {
            Hit* before = known->second.empty() ? nullptr : &known->second.back();
            if (before && before->axis == part.axis && before->direction == part.direction && before->plane == part.plane && part.low <= before->high)
                before->high = std::max(before->high, part.high);
            else
                known->second.push_back(std::move(part));
        }
        return known->second;
    }

    // The number of the way to arrive there that was added last. It tells whether there is a new one, which their count doesn't: one
    // takes the place of those it allows all of.
    int newest_arrival(const Begin& begin) const {
        int out = 0;
        for (const Arrival& a : solver_.arrivals(begin)) out = std::max(out, a.number);
        return out;
    }

    int with_hits(int move, const TickHits& h) {
        const int with = lister_.with_hit(move, h.one);
        return h.corner ? lister_.with_hit(with, *h.corner) : with;
    }

    const Groups& groups_of(const Begin& begin) {
        if (begin.players_start) return player_;
        const int newest = newest_arrival(begin);
        auto known = groups_.find(begin.place);
        if (known != groups_.end() && known->second.first != newest) groups_.erase(known), known = groups_.end();
        if (known == groups_.end()) known = groups_.emplace(begin.place, std::pair{newest, Groups(solver_.arrivals(begin))}).first;
        return known->second.second;
    }

    // Where the part of a run from its move `at` on begins.
    Begin begin_of(const std::vector<int>& run, std::size_t at, const Begin& begin) const {
        if (at == 0) return begin;
        const int place = all_.move(run[at]).from;
        return {place, fastest_(place)};
    }

    bool solves(const std::vector<int>& moves, const Arrival& around, double speed) {
        const ListProblem problem = list_problem(all_, moves, around, speed);
        for (std::size_t a = 0; a < 2; ++a)
            for (std::size_t s = 0; s < problem.ticks.low[a].size(); ++s)
                if (problem.ticks.low[a][s] > problem.ticks.high[a][s]) return false;
        check_();
        // Why these moves are impossible with one hit is often why they are with the next: the proof is tried first. A single place
        // has a problem of its own, without the ticks in front, so its proof is for no other.
        std::vector<TickProofTerm>* proof = nullptr;
        if (!one_place(around)) {
            std::vector<int> plain = moves;
            for (int& id : plain)
                if (const int without = all_.move(id).plain; without >= 0) id = without;
            proof = &proofs_[std::move(plain)];
            if (!proof->empty() && proves_impossible(problem.ticks, *proof)) return ++counts_.proven, false;
        }
        TickAnswer answer = solve_list(problem, around);
        if (answer.verdict != TickVerdict::infeasible) return true;
        if (proof) *proof = std::move(answer.proof);
        return false;
    }

    // Whether these moves are possible in open air: from the box around all ways to arrive of a group, or (`exact`) from any single
    // way.
    bool possible(const std::vector<int>& moves, const Begin& begin, bool exact) {
        Known& known = (exact ? whole_ : parts_)[{begin.players_start, moves}];
        const int newest = newest_arrival(begin);
        if (const std::optional<bool> answer = known.at(begin.speed, newest)) return *answer;
        const Groups& of = groups_of(begin);
        std::vector<int> stack = of.whole;
        bool works = false;
        while (!works && !stack.empty()) {
            const Groups::Group& g = of.groups[static_cast<std::size_t>(stack.back())];
            stack.pop_back();
            if (!solves(moves, g.around, begin.speed)) continue;
            if (exact && g.halves) stack.insert(stack.end(), g.halves->begin(), g.halves->end());
            else works = true;
        }
        return known.learn(works, begin.speed, newest);
    }

public:
    // The hits a player can come to by the arithmetic, and whose move is possible alone.
    std::vector<Rescue> in_reach(const std::vector<int>& run, const Begin& begin) {
        const Groups& ways = groups_of(begin);
        std::vector<Base> bases;
        for (const int group : ways.whole) bases.emplace_back(list_problem(all_, run, ways.groups[static_cast<std::size_t>(group)].around, begin.speed), group);
        std::vector<std::pair<std::size_t, TickHits>> asked;
        std::size_t start = kMadeUp;
        for (std::size_t j = 0; j < run.size(); ++j) {
            const PlaceMove& m = all_.move(run[j]);
            for (std::int64_t t = 0; t < m.ticks; ++t) {
                const std::size_t T = start + static_cast<std::size_t>(t);
                if (std::none_of(bases.begin(), bases.end(), [&](const Base& b) { return b.reach[0].dead > T && b.reach[1].dead > T; })) break;
                for (const TickHits& h : hits_of(m, t))
                    if (leaves_free(m, t, h) && std::any_of(bases.begin(), bases.end(), [&](const Base& b) { return may_hit(all_, run, b, T, h); })) asked.push_back({j, on(t, h)});
            }
            start += static_cast<std::size_t>(m.ticks);
        }
        std::vector<Rescue> out;
        for (const auto& [j, h] : asked) {
            const Rescue r{j, with_hits(run[j], h)};
            if (possible({r.with}, begin_of(run, j, begin), false)) out.push_back(r);
        }
        return out;
    }

private:
    // The hits that make the run possible in open air.
    std::vector<Rescue> in_the_open(const std::vector<int>& run, const Begin& begin) {
        std::vector<Rescue> out;
        for (const Rescue& r : in_reach(run, begin)) {
            const std::size_t j = r.at;
            const std::vector<int> moves = rescued(run, r);
            const auto from = moves.begin() + static_cast<std::ptrdiff_t>(j);
            // From the hit's move on, up to it, and the whole run from its single ways to arrive.
            if (j > 0 && !possible({from, moves.end()}, begin_of(run, j, begin), false)) continue;
            if (j + 1 < run.size() && !possible({moves.begin(), from + 1}, begin, false)) continue;
            if (possible(moves, begin, true)) out.push_back(r);
        }
        return out;
    }

    bool past_the_scene(const std::vector<int>& moves, const Begin& begin) {
        Known& known = scene_known_[{begin.players_start, moves}];
        const int newest = newest_arrival(begin);
        if (const std::optional<bool> answer = known.at(begin.speed, newest)) return *answer;
        ListRepair wanted;
        wanted.moves = moves, wanted.begin = begin, wanted.tries = kTries;
        wanted.unfinished = !begin.players_start;  // nothing comes in front of the player's own start
        const RepairedList repaired = repair_list(scene_, all_, solver_, wanted, before_solve_);
        counts_.undecided.add(all_, moves, repaired);
        // At a low wall undecided nearly always means that the game steps, and following those lists costs far more than it finds.
        const auto may_step = [&](int id) { return std::any_of(all_.move(id).hits.begin(), all_.move(id).hits.end(), [](const Hit& h) { return h.may_step(); }); };
        const bool follows = repaired.verdict == Verdict::undecided && std::none_of(moves.begin(), moves.end(), may_step);
        return known.learn(repaired.verdict == Verdict::clear || follows, begin.speed, newest);
    }

    // The same of a run that always hits something without the hit. Part of it always hitting makes the whole run hit, many runs
    // share their parts, and a short list's repair is cheap: so longer and longer around the hit, then the run.
    bool past_the_scene_in_parts(const std::vector<int>& run, const Rescue& r, const Begin& begin) {
        const std::vector<int> moves = rescued(run, r);
        const std::size_t at = r.at, size = moves.size();
        const auto stays = [&](std::size_t from, std::size_t to) {
            return past_the_scene({moves.begin() + static_cast<std::ptrdiff_t>(from), moves.begin() + static_cast<std::ptrdiff_t>(to)}, begin_of(run, from, begin));
        };
        if (!stays(at, at + 1)) return false;
        for (std::size_t many = 2; at + many < size; many *= 2)
            if (!stays(at, at + many)) return false;
        for (std::size_t many = 1; many < at; many *= 2)
            if (!stays(at - many, at + 1)) return false;
        if (at > 0 && at + 1 < size && !(stays(at, size) && stays(0, at + 1))) return false;
        return past_the_scene(moves, begin);
    }

    // The hits in a move that may let a player arrive faster than `limit`, by the direction it could be in and the groups of ways to
    // arrive it could be from. Arithmetic on each axis: the hit's is at rest on the wall, so only the ticks behind it give speed.
    struct Fast {
        int move;  // with the hit
        int direction;
        std::vector<int> groups;
    };
    std::vector<Fast> maybe_faster(int id, const Groups& of, double start, double limit) {
        const double between = std::cos(kPi / kDirections);
        const std::vector<int> alone{id};
        std::vector<Base> bases;
        for (const int group : of.whole) bases.emplace_back(list_problem(all_, alone, of.groups[static_cast<std::size_t>(group)].around, start), group);
        std::vector<Fast> out;
        for (std::int64_t t = 0; t < all_.move(id).ticks; ++t) {
            const std::size_t T = kMadeUp + static_cast<std::size_t>(t);
            for (const TickHits& h : hits_of(all_.move(id), t)) {
                if (!leaves_free(all_.move(id), t, h)) continue;
                const auto a = static_cast<std::size_t>(h.one.axis), b = 1 - a;
                std::array<std::vector<int>, kDirections> groups;
                for (const Base& base : bases) {
                    if (!may_hit(all_, alone, base, T, h)) continue;
                    const TickProblem& p = base.problem.ticks;
                    const auto at_rest = [&](const Hit& wall) {
                        const double plane = wall.plane - base.problem.origin[static_cast<std::size_t>(wall.axis)];
                        return Walk{{plane, plane}, {0, 0}};
                    };
                    const std::size_t beside = a == 0 && !h.corner ? T : T + 1;
                    Walk on = at_rest(h.one), other = h.corner ? at_rest(*h.corner) : Walk{*along_the_wall(base, T, h.one), base.reach[b].by_state[beside].speed};
                    bool gets_there = true;
                    for (std::size_t s = T + 1; gets_there && s < p.radius.size(); ++s) gets_there = go_on(p, a, s, on);
                    for (std::size_t s = beside; gets_there && s < p.radius.size(); ++s) gets_there = go_on(p, b, s, other);
                    if (!gets_there) continue;
                    for (int d = 0; d < kDirections; ++d) {
                        const double angle = d * kPi / (kDirections / 2);
                        const std::array<double, 2> way{std::cos(angle), std::sin(angle)};
                        const double most = std::max(way[a] * on.speed.low, way[a] * on.speed.high) + std::max(way[b] * other.speed.low, way[b] * other.speed.high);
                        if (most / between + 1e-6 > limit) groups[static_cast<std::size_t>(d)].push_back(base.group);
                    }
                }
                for (int d = 0; d < kDirections; ++d)
                    if (std::vector<int>& some = groups[static_cast<std::size_t>(d)]; !some.empty()) out.push_back({with_hits(id, on(t, h)), d, std::move(some)});
            }
        }
        return out;
    }

    const Scene& scene_;
    MoveLister& lister_;
    const PlaceMoves& all_;
    ListSolver& solver_;
    const std::function<double(int)> fastest_;
    const std::function<void()> check_, before_solve_;
    Counts& counts_;
    const Groups player_;  // the player's own start
    std::vector<Face> walls_;
    std::set<double> undersides_;  // the heights the blocks begin at: how far the game may lift the player
    std::vector<double> wall_ends_;  // the heights at which a part of a wall begins or ends, rising
    std::map<std::tuple<double, double, bool>, std::vector<TickHits>> between_;  // hits_between, where the tick may step
    std::map<std::size_t, std::vector<TickHits>> in_the_air_;  // and where not, by stretch_of its end
    std::map<std::size_t, std::vector<Hit>> lines_;          // by stretch_of the feet
    std::map<int, std::pair<int, Groups>> groups_;           // by place, with newest_arrival when they were made
    std::map<std::vector<int>, std::vector<TickProofTerm>> proofs_;  // by the moves without hits: of the last found impossible with one
    std::map<Key, Known> parts_, whole_, scene_known_;       // of lists with hits
    std::map<Key, Answer> answers_, open_answers_;           // of failing runs: rescue's and in_open_air's
    struct Raised {
        double start = -1., limit = INFINITY;
        int newest = 0;
    };
    std::map<int, Raised> raised_;  // by move: asked from `start`, no hit in it gave more than `limit`
    SolvedSpeeds speeds_;           // of moves with hits, and of others from a raised start
};

void WallHits::Asking::raise(std::vector<double>& fastest, const std::set<int>& without, const std::map<int, std::vector<int>>& alone) {
    const double between = std::cos(kPi / kDirections);  // a direction between two of them gives up to this much more
    const auto at = [](int i) { return static_cast<std::size_t>(i); };
    // Of one move from a group of ways to arrive, down to the single ones: the most in one direction when it is over `limit`, else 0.
    const auto over = [&](int move, const Groups& of, std::vector<int> groups, double start, int direction, double limit) {
        double most = 0.;
        while (!groups.empty()) {
            const Groups::Group& g = of.groups[at(groups.back())];
            groups.pop_back();
            check_();
            const double angle = direction * kPi / (kDirections / 2);
            const auto [known, fresh] = speeds_.most.try_emplace({move, angle, start, g.around.keeps, g.around.stood, g.around.begin});
            if (fresh) {
                const auto [verdict, speed] = most_speed(all_, move, g.around, start, angle);
                if (verdict != TickVerdict::undecided) known->second = verdict == TickVerdict::feasible ? speed : -1.;
            }
            if (known->second == -1.) continue;
            const double here = known->second ? *known->second / between + 1e-6 : kFastest;
            if (here <= std::max(most, limit)) continue;
            if (g.halves) groups.insert(groups.end(), g.halves->begin(), g.halves->end());
            else most = here;
        }
        return most;
    };
    std::set<int> from;  // the places raised in the round before
    for (int round = 0; round < kMostRounds && (round == 0 || !from.empty()); ++round) {
        std::map<int, double> more;
        for (int id = 0, moves = static_cast<int>(all_.moves.size()); id < moves; ++id) {
            const int off = all_.move(id).from, onto = all_.move(id).to;  // no reference to the move: more are made on the way
            if (all_.move(id).plain >= 0 || onto == all_.goal || (round && !from.count(off))) continue;
            const double limit = fastest[at(onto)], start = fastest[at(off)];
            if (limit >= kFastest) continue;
            const Begin begin{off, start};
            const Groups& of = groups_of(begin);
            double most = 0.;
            const auto every_way = [&](int move) {
                for (int d = 0; d < kDirections; ++d) most = std::max(most, over(move, of, of.whole, start, d, std::max(limit, most)));
            };
            if (without.count(id)) {
                if (const auto by = alone.find(id); by != alone.end())
                    for (const int move : by->second) every_way(move);
            } else {
                if (round) every_way(id);
                Raised& known = raised_[id];
                const int newest = newest_arrival(begin);
                if (start > known.start || limit < known.limit || newest != known.newest) {
                    double with_one = 0.;
                    for (const Fast& f : maybe_faster(id, of, start, limit)) with_one = std::max(with_one, over(f.move, of, f.groups, start, f.direction, std::max(limit, with_one)));
                    most = std::max(most, with_one);
                    known = with_one > 0. ? Raised{} : Raised{start, limit, newest};
                }
            }
            if (most > limit) more[onto] = std::max(more[onto], most);
        }
        from.clear();
        for (const auto& [place, speed] : more)
            if (const double to = std::min(kFastest, speed); to > fastest[at(place)]) fastest[at(place)] = to, from.insert(place);
    }
    if (!from.empty()) fastest.assign(fastest.size(), kFastest);  // still rising: no limit is known to hold
}

WallHits::WallHits(const Scene& scene, MoveLister& lister, ListSolver& solver, std::function<double(int)> fastest, std::function<void()> check,
                   std::function<void()> before_solve)
    : asking_(std::make_unique<Asking>(scene, lister, solver, std::move(fastest), std::move(check), std::move(before_solve), counts_)) {}
WallHits::~WallHits() = default;
std::vector<PlaceMove::Hit> WallHits::on_tick(const PlaceMove& move, std::int64_t tick) { return asking_->on_tick(move, tick); }
std::vector<Rescue> WallHits::rescue(const std::vector<int>& run, const Begin& begin) { return asking_->rescue(run, begin); }
std::vector<Rescue> WallHits::in_open_air(const std::vector<int>& run, const Begin& begin) { return asking_->in_open_air(run, begin); }
std::vector<Rescue> WallHits::in_reach(const std::vector<int>& run, const Begin& begin) { return asking_->in_reach(run, begin); }
bool WallHits::hopeless(const std::vector<int>& run, const Begin& begin) const { return asking_->hopeless(run, begin); }
void WallHits::raise(std::vector<double>& fastest, const std::set<int>& without, const std::map<int, std::vector<int>>& alone) { asking_->raise(fastest, without, alone); }

}  // namespace pkc::backward
