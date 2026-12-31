// The backward search's loop: one total after another, each followed from the goal back, and whole routes at full strength.
#include "pkc/search/backward/search.hpp"

#include <algorithm>
#include <iterator>
#include <map>
#include <memory>
#include <utility>

#include "pkc/coefficients.hpp"
#include "pkc/numerics/builders.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/search/backward/place_map.hpp"
#include "pkc/validation/numerical.hpp"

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

enum class Finish { works, not_proven, hits, undecided, not_allowed, impossible };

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
          failing_(all_, solver_, options_.learn_failing), at_full_strength_(all_, solver_),
          wall_hits_(scene_, lister_, solver_, [this](int place) { return failing_.fastest(place); }, services_.check, services_.before_solve),
          earliest_(all_, solver_, failing_, services_.check, [this](int move) { return hits_alone(move) && !saved_.count(move); },
                    options_.wall_hits ? &wall_hits_ : nullptr),
          reasons_(all_, earliest_, options_.time_first_moves), reasons_with_hits_(all_, earliest_, options_.time_first_moves) {}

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
        out_.wall_hits = wall_hits_.counts();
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
        failing_.start_over({}, hopeless_alone());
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
                    if (hits_.erase(id)) tried_alone_[static_cast<std::size_t>(id)] = false, saved_.erase(id);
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
            if (options_.wall_hits && hits_.count(move))
                for (const Rescue& by : wall_hits_.rescue({move}, {all_.move(move).from, kFastest})) saved_[move].push_back(by.with);
        }
        return hits_.count(move) > 0;
    }
    // Those that hit alone, whatever wall hit is put in.
    std::set<int> hopeless_alone() const {
        std::set<int> out = hits_;
        for (const auto& [move, with] : saved_) out.erase(move);
        return out;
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
        if (options_.lower_arrivals) fastest = fastest_arrivals(all_, without, services_.check, speeds_);
        if (options_.wall_hits && options_.lower_arrivals) {
            std::map<int, std::vector<int>> with;  // of the moves that hit alone, those a route within the limit may have
            for (const auto& [move, by] : saved_)
                if (within[static_cast<std::size_t>(move)]) with.emplace(move, by);
            wall_hits_.raise(fastest, without, with);
        }
        for (std::size_t place = 0; place < fastest_.size(); ++place)
            if (fastest[place] > fastest_[place]) gained_.insert(static_cast<int>(place));
        const auto judge_again = [&](auto& known) {
            for (auto it = known.begin(); it != known.end();)
                it = it->second && gained_.count(all_.move(it->first.front()).from) ? known.erase(it) : std::next(it);
        };
        judge_again(judged_);
        judge_again(beginnings_);
        fastest_ = fastest;
        // What failed from kFastest while the moves were listed fails from these arrivals too.
        std::set<std::vector<int>> runs = failing_.runs();
        for (const std::vector<int>& run : kept_)
            if (!gained_.count(all_.move(run.front()).from)) runs.insert(run);
        failing_.start_over(std::move(fastest), hopeless_alone());
        for (const std::vector<int>& run : runs) failing_.add(run);
        kept_.clear();
        runs = at_full_strength_.runs();
        at_full_strength_.start_over({}, {});
        for (const std::vector<int>& run : runs)
            if (!gained_.count(all_.move(run.front()).from)) at_full_strength_.add(run);
        earliest_.arrives_anew(every_place());
        earliest_.make(options_.rows);
        reasons_.limit_rose(set_up_at_, !gained_.empty());
        reasons_with_hits_.limit_rose(set_up_at_, !gained_.empty());
        gained_.clear();
        set_up_at_ = limit_;
        if (events_.set_up) events_.set_up(earliest_, failing_);
    }

    PlaceState goal() const { return {all_.goal, static_cast<int>(all_.anchors.size()) - 1}; }

    // Follows the lists that end in `end`, one total after another within the limit, until one is a route that works. Whether a
    // greater limit may bring more.
    bool solve_to(PlaceState end) {
        const auto none = std::make_shared<const MoveList>();
        // Without planned wall hits, and with them. A route with a hit takes as many ticks as the same moves without, so a total
        // is searched without first, and hits are only asked for once it has no such route.
        Reasons::Known plain = reasons_.of(end, -1, none.get(), kNever - 1);
        Reasons::Known known = options_.wall_hits ? reasons_with_hits_.of(end, -1, none.get(), kNever - 1) : plain;
        while (known.tick <= limit_ - all_.place(end.place).to_go) {
            if (!aside_ && options_.solve_to_faces) solve_to_faces();
            total_ = known.tick;
            out_.total = std::max(out_.total, total_);
            for (const bool with_hits : {false, true}) {
                if (with_hits ? !options_.wall_hits : plain.tick > total_) continue;
                with_hits_ = with_hits;
                const std::optional<Reasons::Known> why = follow(end, none);
                with_hits_ = false;
                if (!why) return false;
                (with_hits ? known : plain) = *why;
            }
            if (!options_.wall_hits) known = plain;
        }
        return known.tick < kNever || known.later;
    }
    // Of the lists looked for now, or `all`: of every list there is.
    Reasons& reasons(bool all = false) { return with_hits_ || (all && options_.wall_hits) ? reasons_with_hits_ : reasons_; }

    // Solves to the faces on the way that most of the course's lists go through, as far as they reach back to them, in the order a
    // route comes to them. What it learns are reasons like any other: nobody stands there sooner, whatever comes behind.
    void solve_to_faces() {
        const std::int64_t own = out_.counts.taken;
        if (own < options_.before_faces || own * kAskAgain.second < asked_at_ * kAskAgain.first) return;
        asked_at_ = own;
        const auto none = std::make_shared<const MoveList>();
        const auto known = [&](PlaceState state) { return reasons(true).of(state, -1, none.get(), kNever - 1).tick; };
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
            const std::size_t fail = as_routes(list);
            if (!fail) return std::nullopt;
            count(kNever, fail, false);
            if (doomed_) return no_use(state, list);
        }
        // What is known of a list one move longer, as far as it says something about this one.
        const auto known_of = [&](PlaceState before, int move, const MoveList* rest) {
            const std::int64_t ticks = all_.move(move).ticks;
            Reasons::Known known = reasons().of(before, move, rest, total_ - list->ticks - ticks);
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
            const std::size_t fail = fails(id, list);
            if (fail && !(with_hits_ && may_be_rescued(id, list, fail))) {
                count(kNever, fail - 1, false);
                continue;
            }
            for (const PlaceState& before : states_before(all_, all_.move(id), state)) {
                const Reasons::Known known = known_of(before, id, list.get());
                if (known.tick > begins) count(known.tick, known.moves, known.later);
                else open.push_back({known.tick, id, before});
            }
        }
        std::stable_sort(open.begin(), open.end(), [](const Longer& a, const Longer& b) { return a.tick < b.tick; });
        // Goes on with a list one move longer, its move in front `move`. One that fails is out, but with hits the list with each hit
        // that makes its failing moves work goes on in its place, and what those need of the list counts as well. False: stop.
        const std::function<bool(PlaceState, int, const MoveListPtr&)> go_on = [&](PlaceState before, int move, const MoveListPtr& rest) {
            // More may be known by now.
            std::size_t fail = fails(move, rest);
            if (fail && !(with_hits_ && may_be_rescued(move, rest, fail))) {
                count(kNever, fail - 1, false);
                return true;
            }
            if (const Reasons::Known known = known_of(before, move, rest.get()); known.tick > begins) {
                count(known.tick, known.moves, known.later);
                return true;
            }
            const std::int64_t own = all_.move(move).ticks;
            const MoveListPtr longer_list = longer(move, rest, rest->ticks + own);
            if (!fail) fail = judged(before, longer_list);
            if (!fail) {
                const std::optional<Reasons::Known> behind = follow(before, longer_list);
                if (behind) count(std::min(kNever, behind->tick + own), behind->moves - (behind->moves > 0), behind->later);
                return behind.has_value();
            }
            count(kNever, fail - 1, false);
            if (!with_hits_) return true;
            for (const Rescue& by : wall_hits_.rescue(first_moves(longer_list, fail), begin_of(longer_list, fail))) {
                const MoveListPtr with = replaced(longer_list, by.at, by.with);
                if (!go_on(before, with->move, with->rest)) return false;
            }
            return true;
        };
        for (const Longer& next : open) {
            if (!go_on(next.state, next.move, list)) return std::nullopt;
            if (doomed_) return no_use(state, list);
        }
        if (!options_.remember_reasons) why.moves = length(list);
        reasons().add(state, list.get(), why);
        return why;
    }
    // A route just taught that some of the list's moves are impossible at full strength from anywhere: nothing in front of it works.
    Reasons::Known no_use(PlaceState state, const MoveListPtr& list) {
        const auto [moves, run] = doomed_.value();
        const std::size_t own = length(list);
        const Reasons::Known why{kNever, options_.remember_reasons ? own - moves + run : own, false};
        if (own == moves) doomed_.reset();  // the list that begins with them
        reasons().add(state, list.get(), why);
        return why;
    }
    // How many moves a list with `move` in front fails by, as far as that is known; 0: it isn't known to. A wall hit may make moves
    // work that only fail at full strength, and nobody asks which, so with hits these stay.
    std::size_t fails(int move, const MoveListPtr& list) const {
        if (saved_.count(move)) return 1;
        const std::size_t fail = failing_.begins_failing(move, list.get()), full = with_hits_ ? 0 : at_full_strength_.begins_failing(move, list.get());
        return fail && full ? std::min(fail, full) : fail + full;
    }
    // Whether a wall hit may make those moves work.
    bool may_be_rescued(int move, const MoveListPtr& list, std::size_t fail) const {
        const MoveListPtr whole = longer(move, list, 0);
        return !wall_hits_.hopeless(first_moves(whole, fail), begin_of(whole, fail));
    }
    static std::vector<int> first_moves(const MoveListPtr& list, std::size_t many) {
        std::vector<int> out;
        for (const MoveList* at = list.get(); out.size() < many; at = at->rest.get()) out.push_back(at->move);
        return out;
    }
    // A move that hits alone does so from the fastest start there is.
    Begin begin_of(const MoveListPtr& list, std::size_t fail) const {
        const int place = all_.move(list->move).from;
        return {place, fail == 1 && saved_.count(list->move) ? kFastest : failing_.fastest(place)};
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
        std::vector<std::optional<Path>> paths;
        if (!solver_.possible(moves, begin, &paths)) {
            ++out_.counts.impossible, ++here.impossible;
            say("impossible");
            return failing_.learn_beginning(moves, [&](const std::vector<int>& run) { return !solver_.possible(run, begin); });
        }
        if (!options_.repair_lists) return 0;
        const RepairedList repaired = repair_unfinished(moves, begin, std::move(paths));
        say(repaired.verdict == Verdict::clear ? "clear" : repaired.verdict == Verdict::hits ? "hits" : "undecided", &repaired);
        if (repaired.verdict == Verdict::clear) ++here.clear;
        if (repaired.verdict == Verdict::undecided) ++out_.counts.undecided, ++here.undecided;
        if (repaired.verdict != Verdict::hits) return 0;
        ++out_.counts.hits, ++here.hits;
        return failing_.learn_beginning(moves, [&](const std::vector<int>& run) { return beginning_hits(run, begin); });
    }
    // Whether a beginning of a list always hits, unless it was asked before, or judged as a list itself.
    bool beginning_hits(const std::vector<int>& run, const Begin& begin) {
        if (const auto judged = judged_.find(run); judged != judged_.end()) return judged->second > 0;
        const auto [known, fresh] = beginnings_.try_emplace(run, false);
        if (fresh) known->second = repair_unfinished(run, begin).verdict == Verdict::hits;
        return known->second;
    }

    // A list from the player's own start as a whole route, and with hits also with each hit that makes its failing moves work: how
    // many of its first moves that all needs; 0: one works.
    std::size_t as_routes(const MoveListPtr& list) {
        const RouteFails failed = as_a_route(moves_of(list), list->ticks);
        std::size_t most = failed.moves;
        if (!most || !with_hits_) return most;
        if (failed.at_full_strength) return length(list);  // with a hit in it, a route that begins the same may work
        for (const Rescue& by : wall_hits_.rescue(first_moves(list, failed.moves), players_begin(all_))) {
            const std::size_t fail = as_routes(replaced(list, by.at, by.with));
            if (!fail) return 0;
            most = std::max(most, fail);
        }
        return most;
    }
    // How many of a whole route's first moves fail; 0: none.
    struct RouteFails {
        std::size_t moves;
        bool at_full_strength;  // it gets past the scene
    };

    // From the player's own start, as a whole route: how many of its first moves fail; 0: it works and is the answer, or, on the
    // way to a face, it may work. That says nothing of lists that begin elsewhere on the start face, so no other hears of it.
    RouteFails as_a_route(const std::vector<int>& moves, std::int64_t ticks) {
        const auto [fail, fresh] = routes_.try_emplace(moves, RouteFails{moves.size(), false});
        if (!fresh) return fail->second;
        const Begin begin = players_begin(all_);
        const auto impossible = [&](const std::vector<int>& run) { return !solver_.possible(run, begin); };
        std::vector<std::optional<Path>> paths;
        if (!solver_.possible(moves, begin, &paths)) return fail->second = {shortest_beginning(moves, impossible), false};
        std::vector<ConstraintRow> through;
        if (options_.repair_lists) {
            // First as an unfinished list, which settles most of them: past the sides of walls, and any path will do.
            RepairedList repaired = repair_unfinished(moves, begin, std::move(paths));
            if (repaired.verdict == Verdict::hits) {
                ++out_.counts.routes_that_hit;
                return fail->second = {shortest_beginning(moves, [&](const std::vector<int>& run) { return repair_unfinished(run, begin).verdict == Verdict::hits; }), false};
            }
            through = std::move(repaired.way);
        }
        const Finish end = finish(moves, ticks, through);
        if (events_.judged && !aside_) events_.judged({all_.start, 0}, total_, ticks, moves, "whole " + std::to_string(static_cast<int>(end)), nullptr);
        fail->second = {end == Finish::works ? 0 : moves.size(), end != Finish::hits};
        if (end == Finish::undecided && aside_) {  // it may work, so nothing is learned from it
            routes_.erase(fail);
            return {0, false};
        }
        if (end == Finish::impossible && !with_hits_ && options_.learn_full_strength && services_.pushes)
            fail->second.moves = learn_at_full_strength(moves, through);
        return fail->second;
    }

    // Learns from a whole route that is impossible at full strength: gives how few of its first moves are from the player's own
    // start, and remembers the fewest of the last of those that are from anywhere, if any are. `through`: the route's way past its
    // walls (RepairedList::way).
    std::size_t learn_at_full_strength(const std::vector<int>& moves, const std::vector<ConstraintRow>& through) {
        const Timer timer{out_.full_strength_seconds};
        const std::size_t count = shortest_beginning(
            moves, [&](const std::vector<int>& run) { return judged_at_full_strength(moves, 0, run.size(), players_begin(all_), through) == Verdict::hits; });
        const auto anywhere = [&](std::size_t many) {  // of the last of them
            const int place = all_.move(moves[count - many]).from;
            return judged_at_full_strength(moves, count - many, many, {place, failing_.fastest(place)}, through);
        };
        // More are no easier. From few to many, as a long row past many walls may take all its tries without an answer.
        std::size_t works = 0, fails = 1;
        while (true) {
            const Verdict verdict = anywhere(fails);
            if (verdict == Verdict::hits) break;
            if (verdict == Verdict::undecided || fails == count) return count;
            works = fails, fails = std::min(2 * fails, count);
        }
        while (fails - works > 1) {
            const std::size_t half = (works + fails) / 2;
            (anywhere(half) == Verdict::hits ? fails : works) = half;
        }
        const auto first = moves.begin() + static_cast<std::ptrdiff_t>(count - fails);
        at_full_strength_.add({first, first + static_cast<std::ptrdiff_t>(fails)});
        ++out_.counts.runs_at_full_strength;
        doomed_ = {moves.size() - (count - fails), fails};
        return count;
    }
    // Whether `many` of a route's moves from `first` on have a path past the walls with every push at full strength, from any way to
    // arrive there. Hits: proven not to. It begins with the route's own way past them.
    Verdict judged_at_full_strength(const std::vector<int>& route, std::size_t first, std::size_t many, const Begin& begin, const std::vector<ConstraintRow>& through) {
        ListRepair wanted;
        wanted.moves.assign(route.begin() + static_cast<std::ptrdiff_t>(first), route.begin() + static_cast<std::ptrdiff_t>(first + many));
        const auto [known, fresh] = tried_at_full_strength_.try_emplace({begin.players_start, wanted.moves}, Verdict::undecided);
        // From the player's own start it holds for good; elsewhere a new way to arrive may get past.
        if (!fresh && (begin.players_start || known->second != Verdict::hits)) return known->second;
        std::int64_t own = 0, behind = 0;
        for (std::size_t i = first; i < route.size(); ++i) (i < first + many ? own : behind) += all_.move(route[i]).ticks;
        for (ConstraintRow row : through)
            if (*row.t1 += behind; *row.t1 <= 0 && *row.t1 > -own) wanted.way.push_back(std::move(row));
        wanted.begin = begin;
        wanted.tries = kFullStrengthTries;
        wanted.unfinished = !begin.players_start;
        wanted.proof = services_.pushes;
        return known->second = repair_list(scene_, all_, solver_, wanted, services_.before_solve).verdict;
    }

    // It begins with the way its list without the first move got past the walls. `paths`: of the solver's `possible` for it,
    // when that was just asked.
    RepairedList repair_unfinished(const std::vector<int>& moves, const Begin& begin, std::vector<std::optional<Path>> paths = {}) {
        ListRepair wanted;
        wanted.moves = moves;
        wanted.begin = begin;
        wanted.first_paths = std::move(paths);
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
    // given up. It is only settled when each was proven impossible, else it stays open. `through`: the way it got past the walls as
    // an unfinished list, tried first: finding it again would cost its solves once more.
    Finish finish(const std::vector<int>& moves, std::int64_t ticks, const std::vector<ConstraintRow>& through) {
        if (!aside_ && services_.allowed && !services_.allowed(program_of(moves))) {  // it may be though its beginning alone isn't
            ++out_.counts.routes_not_allowed;
            return Finish::not_allowed;
        }
        std::optional<BackwardRoute> solved;  // the last one
        int ways = 0;
        bool ruled_out = true;  // every way that failed
        ListRepair wanted;
        wanted.moves = moves;
        wanted.begin = players_begin(all_);
        wanted.tries = kFullStrengthTries;
        wanted.way = through;
        wanted.at_full_strength = [&](const Path& relaxed, const std::vector<ConstraintRow>& rows) -> std::optional<Path> {
            ++ways;
            std::optional<BackwardRoute> route = at_full_strength(moves, rows, ruled_out);
            if (!route) return std::nullopt;
            solved = std::move(route);
            Path out = relaxed;
            const Candidate& c = solved->candidate;
            out.positions = c.positions;
            out.pushes.clear();
            const std::vector<std::array<double, 2>> moved = raw_movement(solved->problem, c);  // not cut short by a planned wall hit
            for (std::size_t t = 0; t < moved.size(); ++t) out.pushes.push_back({moved[t][0] - c.velocity[t][0], moved[t][1] - c.velocity[t][1]});
            return out;
        };
        const RepairedList repaired = repair(wanted);
        if (repaired.verdict == Verdict::clear) {
            solved->ticks = ticks;
            out_.route = std::move(solved);
            return Finish::works;
        }
        if (repaired.verdict == Verdict::hits && ruled_out) {
            ++(ways ? out_.counts.routes_impossible : out_.counts.routes_that_hit);
            return ways ? Finish::impossible : Finish::hits;
        }
        out_.open.push_back({moves, ticks, !ways});
        return ways ? Finish::not_proven : Finish::undecided;
    }

    // A whole route's program.
    Program program_of(const std::vector<int>& moves) const {
        Program out = *all_.player_start.program;
        for (const int id : moves) out = append_choice(out, *all_.move(id).choice).value();
        return out;
    }

    // The solver's own problem for a whole route with its repair's rows, every tick's push as strong as the game's. `ruled_out`
    // ends when it fails without a proof.
    std::optional<BackwardRoute> at_full_strength(const std::vector<int>& moves, const std::vector<ConstraintRow>& rows, bool& ruled_out) {
        BackwardRoute out;
        out.moves = moves;
        out.program = program_of(moves);
        out.route = gate_prepare(scene_, scene_geometry(scene_), out.program, false).route;
        out.route.constraints.insert(out.route.constraints.end(), rows.begin(), rows.end());
        out.plan = schedule(out.route);
        stand_on_the_walls(out.route, out.plan, all_, moves, 0);
        out.problem = numerical_problem(out.route, out.plan, compile_coefficients(coefficient_request(out.route, out.plan)), nullptr);
        services_.before_solve();
        const double began = seconds_now();
        FullStrengthProof known = services_.full_strength(out.problem);
        const double took = seconds_now() - began;
        out_.full_strength_seconds += took, out_.repair_seconds -= took;
        if (!known.path) {
            services_.check();  // a cancelled solve is no "not proven"
            if (known.verdict != FullStrengthVerdict::impossible) ruled_out = false;
            return std::nullopt;
        }
        out.candidate = std::move(*known.path);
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
    FailingRuns at_full_strength_;  // those that only fail there
    WallHits wall_hits_;
    EarliestTicks earliest_;
    Reasons reasons_, reasons_with_hits_;  // of lists without planned wall hits only, and of all
    bool with_hits_ = false;               // whether hits are put in now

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
    SolvedSpeeds speeds_;
    std::set<int> hits_;             // the moves that hit alone
    std::map<int, std::vector<int>> saved_;  // of them those a wall hit makes work, by the moves with one
    std::vector<bool> tried_alone_;  // by move
    std::set<std::vector<int>> kept_;  // the runs that failed before the moves for this limit were listed
    std::set<int> gained_;           // places with a new way to arrive since their lists were judged
    std::vector<double> fastest_;    // the arrivals they were judged with

    std::map<std::vector<int>, bool> beginnings_;                  // whether a beginning of a list that hits does too
    std::map<std::vector<int>, std::size_t> judged_;               // by list: judge's answer
    std::map<std::vector<int>, RouteFails> routes_;                // as_a_route's
    std::map<std::pair<bool, std::vector<int>>, Verdict> tried_at_full_strength_;  // from the player's own start; the moves
    // Moves of the list followed now that at_full_strength_ just learned: how many the list has that begins with them, and they.
    std::optional<std::pair<std::size_t, std::size_t>> doomed_;
    std::map<std::vector<int>, std::vector<ConstraintRow>> ways_;  // of the clear lists that met something (RepairedList::way)
};

}  // namespace

BackwardResult search_backward(const Scene& scene, const std::vector<std::string>& anchors, const BackwardOptions& options,
                               const BackwardServices& services, const BackwardEvents& events) {
    const double started = seconds_now();
    std::optional<PlaceMap> map;
    try {
        map.emplace(scene, anchors.front(), anchors.back(), services.check);
    } catch (const Timeout& stopped) {
        BackwardResult out;
        out.ending = {stopped.termination, stopped.message};
        out.setup_seconds = seconds_now() - started;
        return out;
    }
    const double mapped = seconds_now() - started;
    MoveLister lister(scene, anchors, *map, services.check, options.wall_hits);
    BackwardResult out = Search(scene, options, services, events, lister).run();
    out.setup_seconds += mapped;
    return out;
}

}  // namespace pkc::backward
