// The backward search's loop: one total after another, each followed from the goal back, and whole routes at full strength.
#include "pkc/search/backward/search.hpp"

#include <algorithm>
#include <array>
#include <iterator>
#include <map>
#include <memory>
#include <utility>

#include "pkc/coefficients.hpp"
#include "pkc/numerics/builders.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/search/backward/place_map.hpp"

namespace pkc::backward {
namespace {

constexpr int kFullStrengthTries = 400;  // each clear way costs a whole route a full-strength solve
// The limit on a route's ticks goes up by so many at a time. Each has a setup of its own, and one too high lists moves no route
// needs.
constexpr std::int64_t kLimitStep = 4;
// The search solves to a face on the way when at least this part of its lists that reach back as far goes through it, and when
// those are more than a small part of all. All such faces together may take this many times the course's own lists. It looks for
// faces again once those are more by a tenth.
constexpr double kMostLists = .5, kLeastBack = .02;
constexpr std::int64_t kFaceLists = 3;
constexpr std::pair<std::int64_t, std::int64_t> kAskAgain{11, 10};
// An opening that gets as far as another to within this much in place and speed counts as getting as far. No known route is
// lost by it; much looser rules lose some.
constexpr double kAsFar = 1e-3;

enum class Finish { works, not_proven, hits, undecided, not_allowed };

// Adds a scope's seconds.
struct Timer {
    double& seconds;
    const double started = seconds_now();
    ~Timer() { seconds += seconds_now() - started; }
};

class Search {
public:
    Search(const Scene& scene, const BackwardOptions& options, const BackwardServices& services, const BackwardEvents& events, MoveLister& lister)
        : scene_(scene), options_(options), services_(services), events_(events), lister_(lister), all_(lister.all()), solver_(scene_, all_),
          failing_(all_, solver_, options_.learn_failing),
          earliest_(all_, solver_, failing_, services_.check, [this](int move) { return hits_alone(move); }),
          reasons_(all_, earliest_, options_.time_first_moves) {}

    BackwardResult run() {
        try {
            out_.ending.termination = finds_a_route() ? Termination::first_feasible : Termination::search_exhausted;
        } catch (const Timeout& stopped) {
            out_.ending = {stopped.termination, stopped.message};
        }
        out_.earliest = earliest_.anchors();
        out_.counts.solves = solver_.solves();
        out_.by_place.resize(all_.places.size());
        for (const auto& [state, to] : faces_) out_.faces.push_back(to.face);
        out_.moves = lister_.take();
        return std::move(out_);
    }

private:
    // Goes on with a greater limit until a route works or no limit brings anything new.
    bool finds_a_route() {
        for (limit_ = all_.place(all_.start).to_go; limit_ < kNever; limit_ += kLimitStep) {
            list_moves();
            bool later = earliest_.ever(all_.goal);  // whether a greater limit may bring more
            if (earliest_.at(all_.goal) < kNever) {
                set_up();
                later = solve_to(goal());
                if (out_.route) return true;
            }
            out_.total = std::max(out_.total, limit_ + 1);
            if (!later && all_listed()) return false;
        }
        return false;
    }

    // Lists every move a route within the limit may have (EarliestTicks says why).
    void list_moves() {
        const Timer timer{out_.setup_seconds};
        // More moves may bring faster arrivals, so none is held to less than kFastest here, nor are the runs that failed.
        kept_.insert(failing_.runs().begin(), failing_.runs().end());
        failing_.start_over({}, hits_);
        earliest_.arrives_anew(every_place());
        earliest_.limit(limit_);
        while (true) {
            earliest_.make(options_.rows);
            std::vector<std::pair<std::int64_t, int>> wanted;
            for (int place = 0; place < static_cast<int>(all_.places.size()); ++place)
                if (const std::int64_t tick = earliest_.at(place); tick < kNever && !lister_.listed(place)) wanted.push_back({tick, place});
            if (wanted.empty()) return;
            std::sort(wanted.begin(), wanted.end());
            std::set<int> gained;
            for (const auto& [tick, place] : wanted) {
                gained.merge(lister_.list(place));
                earliest_.listed(place);
            }
            // What was ruled out from every way to arrive there holds no longer, and may lead on to more places.
            failing_.forget(gained);
            earliest_.arrives_anew(gained);
            for (const int place : gained)
                for (const int id : all_.out_of[static_cast<std::size_t>(place)])
                    if (hits_.erase(id)) tried_alone_[static_cast<std::size_t>(id)] = false;
            gained_.merge(gained);
        }
    }
    // Whether a greater limit could list no other place.
    bool all_listed() const {
        for (int place = 0; place < static_cast<int>(all_.places.size()); ++place)
            if (!lister_.listed(place) && all_.place(place).to_go < kNever && earliest_.ever(place)) return false;
        return true;
    }
    std::set<int> every_place() const {
        std::set<int> out;
        for (int place = 0; place < static_cast<int>(all_.places.size()); ++place) out.insert(out.end(), place);
        return out;
    }

    // Whether the move is known to hit alone, tried now unless it was before.
    bool hits_alone(int move) {
        if (!options_.drop_moves_that_hit_alone) return false;
        if (tried_alone_.size() < all_.moves.size()) tried_alone_.resize(all_.moves.size());
        if (!tried_alone_[static_cast<std::size_t>(move)]) {
            tried_alone_[static_cast<std::size_t>(move)] = true;
            hits_.merge(moves_that_hit_alone(scene_, all_, {move}, solver_, services_.before_solve, tried_));
        }
        return hits_.count(move) > 0;
    }

    // Judges the moves by themselves, with those listed for this limit: also those the rows haven't come to yet. What was ruled
    // out from the fastest arrival on a place holds until the place gains a way to arrive or a faster one; what stays, stays.
    void set_up() {
        const Timer timer{out_.setup_seconds};
        out_.by_place.resize(all_.places.size());
        const std::vector<bool> within = earliest_.moves_within();
        for (std::size_t id = 0; id < within.size(); ++id)
            if (within[id]) hits_alone(static_cast<int>(id));
        out_.counts.moves_that_hit_alone = static_cast<std::int64_t>(hits_.size());
        std::set<int> without = hits_;
        for (std::size_t id = 0; id < within.size(); ++id)
            if (!within[id]) without.insert(static_cast<int>(id));
        std::vector<double> fastest(all_.places.size(), kFastest);
        if (options_.lower_arrivals) fastest = fastest_arrivals(all_, without, services_.check);
        for (std::size_t place = 0; place < fastest_.size(); ++place)
            if (fastest[place] > fastest_[place]) gained_.insert(static_cast<int>(place));
        for (auto it = judged_.begin(); it != judged_.end();)
            it = it->second && gained_.count(all_.move(it->first.front()).from) ? judged_.erase(it) : std::next(it);
        fastest_ = fastest;
        // What failed from kFastest while the moves were listed fails from these arrivals too.
        std::set<std::vector<int>> runs = failing_.runs();
        for (const std::vector<int>& run : kept_)
            if (!gained_.count(all_.move(run.front()).from)) runs.insert(run);
        failing_.start_over(std::move(fastest), hits_);
        for (const std::vector<int>& run : runs) failing_.add(run);
        kept_.clear();
        earliest_.arrives_anew(every_place());
        earliest_.make(options_.rows);
        reasons_.limit_rose(set_up_at_, !gained_.empty());
        gained_.clear();
        set_up_at_ = limit_;
        if (events_.set_up) events_.set_up(earliest_, failing_);
    }

    PlaceState goal() const { return {all_.goal, static_cast<int>(all_.anchors.size()) - 1}; }

    // Follows the lists that end in `end`, one total after another within the limit, until one is a route that works. Whether a
    // greater limit may bring more.
    bool solve_to(PlaceState end) {
        const auto none = std::make_shared<const MoveList>();
        Reasons::Known known = reasons_.of(end, -1, none.get(), kNever - 1);
        while (known.tick <= limit_ - all_.place(end.place).to_go) {
            if (!aside_ && options_.solve_to_faces) solve_to_faces();
            total_ = known.tick;
            out_.total = std::max(out_.total, total_);
            const std::optional<Reasons::Known> why = follow(end, none);
            if (!why) return false;
            known = *why;
        }
        return known.tick < kNever || known.later;
    }

    // Solves to the faces on the way that most of the course's lists go through, as far as they reach back to them, in the order a
    // route comes to them. What it learns are reasons like any other: nobody stands there sooner, whatever comes behind.
    void solve_to_faces() {
        const std::int64_t own = out_.counts.taken;
        if (own < options_.before_faces || own * kAskAgain.second < asked_at_ * kAskAgain.first) return;
        asked_at_ = own;
        const auto none = std::make_shared<const MoveList>();
        const auto known = [&](PlaceState state) { return reasons_.of(state, -1, none.get(), kNever - 1).tick; };
        std::int64_t all = 0;
        for (const auto& [state, lists] : begins_) all += lists;
        std::vector<std::pair<std::int64_t, PlaceState>> faces;
        for (const auto& [state, lists] : through_) {
            const auto before = faces_.find(state);
            const std::int64_t tick = known(state);
            if ((before != faces_.end() && before->second.done) || tick >= kNever) continue;
            std::int64_t back = 0;  // the lists that reach back at least that far
            for (const auto& [begins, begun] : begins_)
                if (earliest_.at(begins) <= earliest_.at(state)) back += begun;
            if (static_cast<double>(back) > kLeastBack * static_cast<double>(all) && static_cast<double>(lists) >= kMostLists * static_cast<double>(back)) faces.push_back({tick, state});
        }
        std::sort(faces.begin(), faces.end());
        for (const auto& [tick, state] : faces) {
            most_ = kFaceLists * own - face_lists_;
            if (most_ <= 0) break;
            const Place& place = all_.place(state.place);
            OnTheWay to{faces_.try_emplace(state).first->second};
            {
                const Aside aside(*this);
                solve_to(state);
                to.face.reached = out_.route.has_value();
                to.done = to.face.reached || (!out_.open.empty() && out_.open.back().undecided);
                to.face.lists += out_.counts.taken, face_lists_ += out_.counts.taken;
            }
            to.face.face = place.launch.face, to.face.behind = place.anchor >= 0 ? place.anchor - 1 : state.reached;
            to.face.tick = to.face.reached ? total_ : std::min(known(state), limit_ + 1 - place.to_go);
            faces_[state] = to;
        }
        most_ = kNever;
    }
    struct OnTheWay {
        SearchedFace face;
        bool done = false;  // a route works, or one may that nobody can tell of: its tick stays
    };
    // What is found on the way to a face is no part of the course's result, but for its seconds.
    struct Aside {
        Search& search;
        BackwardResult course;
        explicit Aside(Search& of) : search(of), course(std::exchange(of.out_, {})) {
            search.aside_ = true;
            search.out_.by_place.resize(course.by_place.size());
        }
        Aside(const Aside&) = delete;
        ~Aside() {
            const BackwardResult& found = search.out_;
            course.setup_seconds += found.setup_seconds, course.repair_seconds += found.repair_seconds, course.full_strength_seconds += found.full_strength_seconds;
            search.out_ = std::move(course);
            search.aside_ = false;
        }
    };
    // Counts a list of the course for where it begins and for each face it goes through, the one it begins on too.
    void goes_through(PlaceState begins) {
        ++begins_[begins];
        std::set<PlaceState> at(trail_.begin(), trail_.end());
        at.insert(begins);
        for (const PlaceState& state : at)
            if (!all_.place(state.place).pretend() && !(state == goal()) && !(state == PlaceState{all_.start, 0})) ++through_[state];
    }

    // Follows every list one move longer that can still make the total, depth first, back to the player's start. The list itself
    // stays. Why none of them did, which holds for every list there that begins with the same moves; nothing once a route works,
    // or when a search to a face stops.
    std::optional<Reasons::Known> follow(PlaceState state, const MoveListPtr& list) {
        services_.check();
        if (aside_ && out_.counts.taken >= most_) return std::nullopt;
        struct OnTrail {
            std::vector<PlaceState>& trail;
            OnTrail(std::vector<PlaceState>& of, PlaceState state) : trail(of) { trail.push_back(state); }
            OnTrail(const OnTrail&) = delete;
            ~OnTrail() { trail.pop_back(); }
        } const on_trail(trail_, state);
        Reasons::Known why{kNever, 0, false};
        const auto count = [&](std::int64_t tick, std::size_t moves, bool later) {
            why.tick = std::min(why.tick, tick), why.moves = std::max(why.moves, moves), why.later = why.later || later;
        };
        if (list->move >= 0 && state == PlaceState{all_.start, 0}) {
            const std::size_t fail = as_a_route(moves_of(list), list->ticks);
            if (!fail) return std::nullopt;
            count(kNever, fail, false);
        }
        // What is known of a list one move longer, as far as it says something about this one.
        const auto known_of = [&](PlaceState before, int move) {
            const std::int64_t ticks = all_.move(move).ticks;
            Reasons::Known known = reasons_.of(before, move, list.get(), total_ - list->ticks - ticks);
            known.tick = std::min(kNever, known.tick + ticks), known.moves -= known.moves > 0;
            return known;
        };
        struct Longer {
            std::int64_t tick;  // the earliest its move ends
            int move;
            PlaceState state;
        };
        const std::int64_t begins = total_ - list->ticks;  // the list, in a route of this total
        std::vector<Longer> open;
        for (const int id : all_.into[static_cast<std::size_t>(state.place)]) {
            const std::size_t fail = failing_.begins_failing(id, list.get());
            if (fail) {
                count(kNever, fail - 1, false);
                continue;
            }
            for (const PlaceState& before : states_before(all_, all_.move(id), state)) {
                const Reasons::Known known = known_of(before, id);
                if (known.tick > begins) count(known.tick, known.moves, known.later);
                else open.push_back({known.tick, id, before});
            }
        }
        std::stable_sort(open.begin(), open.end(), [](const Longer& a, const Longer& b) { return a.tick < b.tick; });
        for (const Longer& next : open) {
            // More may be known by now.
            if (const std::size_t fail = failing_.begins_failing(next.move, list.get())) {
                count(kNever, fail - 1, false);
                continue;
            }
            if (const Reasons::Known known = known_of(next.state, next.move); known.tick > begins) {
                count(known.tick, known.moves, known.later);
                continue;
            }
            const std::int64_t own = all_.move(next.move).ticks;
            const MoveListPtr longer_list = longer(next.move, list, list->ticks + own);
            if (const std::size_t fail = judged(next.state, longer_list)) {
                count(kNever, fail - 1, false);
                continue;
            }
            const std::optional<Reasons::Known> behind = follow(next.state, longer_list);
            if (!behind) return std::nullopt;
            count(std::min(kNever, behind->tick + own), behind->moves - (behind->moves > 0), behind->later);
        }
        if (!options_.remember_reasons) why.moves = length(list);
        reasons_.add(state, list.get(), why);
        return why;
    }
    static std::size_t length(const MoveListPtr& list) {
        std::size_t out = 0;
        for (const MoveList* at = list.get(); at->move >= 0; at = at->rest.get()) ++out;
        return out;
    }

    // How many of the list's first moves fail already, from every way to arrive where it begins; 0: it stays, for longer ones.
    std::size_t judged(PlaceState state, const MoveListPtr& list) {
        const auto [fail, fresh] = judged_.try_emplace(moves_of(list), 0);
        if (fresh) {
            fail->second = judge(state, fail->first, list->ticks);
            if (!aside_) goes_through(state);
        }
        return fail->second;
    }
    std::size_t judge(PlaceState state, const std::vector<int>& moves, std::int64_t ticks) {
        ++out_.counts.taken;
        PlaceCounts& here = out_.by_place[static_cast<std::size_t>(state.place)];
        const auto say = [&](const std::string& verdict, const RepairedList* repair = nullptr) {
            if (events_.judged && !aside_) events_.judged(state, total_, ticks, moves, verdict, repair);
        };
        const Begin begin{state.place, failing_.fastest(state.place)};
        if (!solver_.possible(moves, begin)) {
            ++out_.counts.impossible, ++here.impossible;
            say("impossible");
            return failing_.learn_beginning(moves, [&](const std::vector<int>& run) { return !solver_.possible(run, begin); });
        }
        if (!options_.repair_lists) return 0;
        const RepairedList repaired = repair_unfinished(moves, begin);
        say(repaired.verdict == Verdict::clear ? "clear" : repaired.verdict == Verdict::hits ? "hits" : "undecided", &repaired);
        if (repaired.verdict == Verdict::clear) ++here.clear;
        if (repaired.verdict == Verdict::undecided) ++out_.counts.undecided, ++here.undecided;
        if (repaired.verdict != Verdict::hits) return 0;
        ++out_.counts.hits, ++here.hits;
        return failing_.learn_beginning(moves, [&](const std::vector<int>& run) { return repair_unfinished(run, begin).verdict == Verdict::hits; });
    }

    // From the player's own start, as a whole route: how many of its first moves fail; 0: it works and is the answer, or, on the
    // way to a face, it may work. That says nothing of lists that begin elsewhere on the start face, so no other hears of it.
    std::size_t as_a_route(const std::vector<int>& moves, std::int64_t ticks) {
        const auto [fail, fresh] = routes_.try_emplace(moves, moves.size());
        if (!fresh) return fail->second;
        const Begin begin = players_begin(all_);
        const auto impossible = [&](const std::vector<int>& run) { return !solver_.possible(run, begin); };
        if (impossible(moves)) return fail->second = shortest_beginning(moves, impossible);
        std::vector<ConstraintRow> through;
        if (options_.repair_lists) {
            // First as an unfinished list, which settles most of them: past the sides of walls, and any path will do.
            RepairedList repaired = repair_unfinished(moves, begin);
            if (repaired.verdict == Verdict::hits) {
                ++out_.counts.routes_that_hit;
                return fail->second = shortest_beginning(moves, [&](const std::vector<int>& run) { return repair_unfinished(run, begin).verdict == Verdict::hits; });
            }
            through = std::move(repaired.way);
        }
        const Finish end = finish(moves, ticks, through);
        if (events_.judged && !aside_) events_.judged({all_.start, 0}, total_, ticks, moves, "whole " + std::to_string(static_cast<int>(end)), nullptr);
        if (end == Finish::works) fail->second = 0;
        if (end == Finish::undecided && aside_) {  // it may work, so nothing is learned from it
            routes_.erase(fail);
            return 0;
        }
        return fail->second;
    }

    // It begins with the way its list without the first move got past the walls.
    RepairedList repair_unfinished(const std::vector<int>& moves, const Begin& begin) {
        ListRepair wanted;
        wanted.moves = moves;
        wanted.begin = begin;
        wanted.unfinished = true;
        if (const auto shorter = ways_.find({moves.begin() + 1, moves.end()}); shorter != ways_.end()) wanted.way = shorter->second;
        RepairedList repaired = repair(wanted);
        if (!repaired.way.empty()) ways_[moves] = repaired.way;
        return repaired;
    }
    RepairedList repair(const ListRepair& wanted) {
        const Timer timer{out_.repair_seconds};
        RepairedList out = repair_list(scene_, all_, solver_, wanted, services_.before_solve);
        out_.counts.checks += out.checks;
        out_.counts.waited += out.waited;
        return out;
    }

    // A whole route from the player's own start: every clear way around its walls is tried at full strength before it is
    // given up. That solve is local, so a "no" means not proven, never impossible. It speaks for every route that only differs
    // in an opening of as many ticks to the same face that gets no farther there in any direction. `through`: the way it got
    // past the walls as an unfinished list, tried first: finding it again would cost its solves once more.
    Finish finish(const std::vector<int>& moves, std::int64_t ticks, const std::vector<ConstraintRow>& through) {
        if (!aside_ && services_.allowed && !services_.allowed(program_of(moves))) {  // it may be though its beginning alone isn't
            ++out_.counts.routes_not_allowed;
            return Finish::not_allowed;
        }
        if (!options_.spare_like_failed) return solved_whole(moves, ticks, through);
        const std::vector<Split> splits = splits_of(moves);
        for (const Split& s : splits)
            if (const auto failed = failed_.find({s.rest, s.ticks}); failed != failed_.end())
                if (const std::optional<Reach>& reach = reach_of(s.opening, false))
                    for (const Reach& other : failed->second)
                        if (gets_as_far(other, *reach)) {
                            ++out_.counts.routes_spared;
                            out_.open.push_back({moves, ticks, false});
                            return Finish::not_proven;
                        }
        const Finish end = solved_whole(moves, ticks, through);
        if (end == Finish::not_proven)
            for (const Split& s : splits)
                if (const std::optional<Reach>& reach = reach_of(s.opening, true)) failed_[{s.rest, s.ticks}].push_back(*reach);
        return end;
    }

    // A whole route cut where it lands on an anchor or on a face solved to.
    struct Split {
        std::vector<int> opening, rest;
        std::int64_t ticks;  // of the opening
    };
    std::vector<Split> splits_of(const std::vector<int>& moves) const {
        std::vector<Split> out;
        PlaceState at{all_.start, 0};
        std::int64_t ticks = 0;
        for (std::size_t k = 0; k + 1 < moves.size(); ++k) {
            const PlaceMove& m = all_.move(moves[k]);
            const PlaceState to{m.to, anchor_after(all_, m, at.reached).value()};
            ticks += m.ticks;
            if (to.place != at.place && to.place != all_.start && (all_.place(to.place).anchor > at.reached || faces_.count(to))) {
                const auto cut = moves.begin() + static_cast<std::ptrdiff_t>(k + 1);
                out.push_back({{moves.begin(), cut}, {cut, moves.end()}, ticks});
            }
            at = to;
        }
        return out;
    }

    // How far an opening gets: the most and least x, z, speed in x and in z it can end with. None when that isn't known.
    // `round_walls`: on the way its repair found, for a route that failed. Another way may get farther, so it can be too
    // short, which only leaves more to solve. A route about to be left out is taken as far as it gets without walls: too
    // short there, it would be left out for one that got less far.
    using Reach = std::array<double, 8>;
    static bool gets_as_far(const Reach& a, const Reach& b) {
        for (std::size_t i = 0; i < a.size(); ++i)
            if (a[i] < b[i] - kAsFar) return false;
        return true;
    }
    const std::optional<Reach>& reach_of(const std::vector<int>& opening, bool round_walls) {
        const auto [known, fresh] = reaches_.try_emplace({opening, round_walls});
        if (!fresh) return known->second;
        const Begin begin = players_begin(all_);
        std::vector<Limit> way;
        if (round_walls) {
            ListRepair wanted;  // not `unfinished`: nothing comes in front of it, so no hit waits
            wanted.moves = opening;
            wanted.begin = begin;
            const RepairedList repaired = repair(wanted);
            if (repaired.verdict != Verdict::clear) return known->second;
            std::int64_t ticks = 0;
            for (const int id : opening) ticks += all_.move(id).ticks;
            way = as_limits(repaired.way, -ticks);
        }
        Reach reach{};
        for (std::size_t i = 0; i < reach.size(); ++i) {
            std::array<double, 4> toward{};
            toward[i / 2] = i % 2 ? -1. : 1.;
            const std::optional<double> most = solver_.farthest(opening, all_.player_start, begin.speed, way, toward);
            if (!most) return known->second;
            reach[i] = *most;
        }
        known->second = reach;
        return known->second;
    }

    Finish solved_whole(const std::vector<int>& moves, std::int64_t ticks, const std::vector<ConstraintRow>& through) {
        std::optional<BackwardRoute> solved;  // the last one
        int ways = 0;
        ListRepair wanted;
        wanted.moves = moves;
        wanted.begin = players_begin(all_);
        wanted.tries = kFullStrengthTries;
        wanted.way = through;
        wanted.at_full_strength = [&](const Path& relaxed, const std::vector<ConstraintRow>& rows) -> std::optional<Path> {
            ++ways;
            std::optional<BackwardRoute> route = at_full_strength(moves, rows);
            if (!route) return std::nullopt;
            solved = std::move(route);
            Path out = relaxed;
            const Candidate& c = solved->candidate;
            out.positions = c.positions;
            out.pushes.clear();
            for (std::size_t t = 0; t + 1 < c.positions.size(); ++t)
                out.pushes.push_back({c.positions[t + 1][0] - c.positions[t][0] - c.velocity[t][0], c.positions[t + 1][1] - c.positions[t][1] - c.velocity[t][1]});
            return out;
        };
        const RepairedList repaired = repair(wanted);
        if (repaired.verdict == Verdict::clear) {
            solved->ticks = ticks;
            out_.route = std::move(solved);
            return Finish::works;
        }
        if (!ways && repaired.verdict == Verdict::hits) {
            ++out_.counts.routes_that_hit;
            return Finish::hits;
        }
        out_.open.push_back({moves, ticks, !ways});
        return ways ? Finish::not_proven : Finish::undecided;
    }

    // A whole route's program.
    Program program_of(const std::vector<int>& moves) const {
        Program out = *all_.player_start.program;
        for (const int id : moves) out = append_choice(out, *all_.move(id).made->choice).value();
        return out;
    }

    // The solver's own problem for a whole route with its repair's rows, every tick's push as strong as the game's.
    std::optional<BackwardRoute> at_full_strength(const std::vector<int>& moves, const std::vector<ConstraintRow>& rows) {
        BackwardRoute out;
        out.moves = moves;
        out.program = program_of(moves);
        out.route = gate_prepare(scene_, scene_geometry(scene_), out.program, false).route;
        out.route.constraints.insert(out.route.constraints.end(), rows.begin(), rows.end());
        out.plan = schedule(out.route);
        out.problem = numerical_problem(out.route, out.plan, compile_coefficients(coefficient_request(out.route, out.plan)), nullptr);
        services_.before_solve();
        const double began = seconds_now();
        const NumericalResult result = services_.full_strength(out.problem);
        const double took = seconds_now() - began;
        out_.full_strength_seconds += took, out_.repair_seconds -= took;
        if (!result.feasible || !result.candidate) {
            services_.check();  // a cancelled solve is no "not proven"
            return std::nullopt;
        }
        out.candidate = *result.candidate;
        return out;
    }

    const Scene& scene_;
    const BackwardOptions& options_;
    const BackwardServices& services_;
    const BackwardEvents& events_;
    BackwardResult out_;
    MoveLister& lister_;
    const PlaceMoves& all_;
    ListSolver solver_;
    FailingRuns failing_;
    EarliestTicks earliest_;
    Reasons reasons_;

    std::int64_t limit_ = 0;      // on a whole route's ticks
    std::int64_t set_up_at_ = 0;  // the last limit with a setup
    std::int64_t total_ = 0;      // of the routes looked for now
    // The lists of the course judged so far: by where they begin, and by the faces they go through.
    std::map<PlaceState, std::int64_t> begins_, through_;
    std::vector<PlaceState> trail_;                        // the states of the list followed now, from its end on
    std::map<PlaceState, OnTheWay> faces_;                 // the faces solved to
    std::int64_t asked_at_ = 0, face_lists_ = 0;           // the course's own lists the last time; all that those took
    bool aside_ = false;                                   // on the way to a face now
    std::int64_t most_ = kNever;                           // lists that may take
    TriedAlone tried_;
    std::set<int> hits_;             // the moves that hit alone
    std::vector<bool> tried_alone_;  // by move
    std::set<std::vector<int>> kept_;  // the runs that failed before the moves for this limit were listed
    std::set<int> gained_;           // places with a new way to arrive since their lists were judged
    std::vector<double> fastest_;    // the arrivals they were judged with

    std::map<std::vector<int>, std::size_t> judged_, routes_;      // by list: judge's answer; as_a_route's
    std::map<std::vector<int>, std::vector<ConstraintRow>> ways_;  // of the clear lists that met something (RepairedList::way)
    // The openings of routes that failed at full strength, by the rest behind them and their ticks.
    std::map<std::pair<std::vector<int>, std::int64_t>, std::vector<Reach>> failed_;
    std::map<std::pair<std::vector<int>, bool>, std::optional<Reach>> reaches_;  // reach_of's
};

}  // namespace

BackwardResult search_backward(const Scene& scene, const std::vector<std::string>& anchors, const BackwardOptions& options,
                               const BackwardServices& services, const BackwardEvents& events) {
    const double started = seconds_now();
    CourseMoves course_moves(scene, anchors.front());
    std::optional<PlaceMap> map;
    try {
        map.emplace(course_moves, anchors.back(), services.check);
    } catch (const Timeout& stopped) {
        BackwardResult out;
        out.ending = {stopped.termination, stopped.message};
        out.setup_seconds = seconds_now() - started;
        return out;
    }
    const double mapped = seconds_now() - started;
    MoveLister lister(course_moves, anchors, *map, services.check);
    BackwardResult out = Search(scene, options, services, events, lister).run();
    out.setup_seconds += mapped;
    return out;
}

}  // namespace pkc::backward
