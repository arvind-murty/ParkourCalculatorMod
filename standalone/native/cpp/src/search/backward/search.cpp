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
// faces again once those are more by a tenth. A search to a face looks for faces inside it the same way, after fewer lists.
constexpr double kMostLists = .5, kLeastBack = .02;
constexpr std::int64_t kBeforeInside = 100;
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
          reasons_(all_, earliest_, options_.time_first_moves), reasons_with_fixes_(all_, earliest_, options_.time_first_moves) {}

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
        for (const UndecidedRepairs* of : {&tried_.undecided, &undecided_, &out_.wall_hits.undecided}) out_.undecided.add(*of);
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
        for (auto it = fixed_.begin(); it != fixed_.end();) {
            const auto& [players_start, run] = it->first;
            it = !players_start && gained_.count(all_.move(run.front()).from) ? fixed_.erase(it) : std::next(it);
        }
        earliest_.arrives_anew(every_place());
        earliest_.make(options_.rows);
        reasons_.limit_rose(set_up_at_, !gained_.empty());
        reasons_with_fixes_.limit_rose(set_up_at_, !gained_.empty());
        gained_.clear();
        set_up_at_ = limit_;
        if (events_.set_up) events_.set_up(earliest_, failing_);
    }

    PlaceState goal() const { return {all_.goal, static_cast<int>(all_.anchors.size()) - 1}; }

    // Follows the lists that end in `end`, one total after another within the limit, until one is a route that works. Whether a
    // greater limit may bring more.
    bool solve_to(PlaceState end) {
        const auto none = std::make_shared<const MoveList>();
        const OnTop solving{ends_, end};
        // Without planned wall hits and weaker presses, and with them. A route with one takes as many ticks as the same moves without,
        // so a total is searched without first, and they are only asked for once it has no such route.
        Reasons::Known plain = reasons_.of(end, -1, none.get(), kNever - 1);
        Reasons::Known known = fixes() ? reasons_with_fixes_.of(end, -1, none.get(), kNever - 1) : plain;
        while (known.tick <= limit_ - all_.place(end.place).to_go) {
            if (options_.solve_to_faces && (!aside_ || options_.solve_inside_faces)) solve_to_faces();
            total_ = known.tick;
            out_.total = std::max(out_.total, total_);
            for (const bool with_fixes : {false, true}) {
                if (with_fixes ? !fixes_tell() : plain.tick > total_) continue;
                with_fixes_ = with_fixes;
                const std::optional<Reasons::Known> why = follow(end, none);
                with_fixes_ = false;
                if (!why) return false;
                (with_fixes ? known : plain) = *why;
            }
            if (!fixes_tell()) known = plain;
        }
        return known.tick < kNever || known.later;
    }
    // Planned wall hits and weaker presses: moves that fail go on with one put in.
    bool fixes() const { return options_.wall_hits || options_.weaker_presses; }
    // Whether lists with them can differ from those without: weaker presses are only asked for where a route failed at full strength.
    bool fixes_tell() const { return options_.wall_hits || (options_.weaker_presses && failed_at_full_strength_); }
    bool hits_put_in() const { return with_fixes_ && options_.wall_hits; }
    // Whether moves that are impossible at full strength leave lists out. Right behind a wall hit they may work, which only a weaker
    // press on their first tick makes up for (fixed_at_full_strength).
    bool full_strength_tells() const { return !hits_put_in() || options_.weaker_presses; }
    // Of the lists looked for now, or `all`: of every list there is.
    Reasons& reasons(bool all = false) { return with_fixes_ || (all && fixes()) ? reasons_with_fixes_ : reasons_; }
    void remember(PlaceState state, const MoveListPtr& list, const Reasons::Known& why) {
        reasons().add(state, list.get(), why);
        if (!with_fixes_ && fixes() && !fixes_tell()) reasons_with_fixes_.add(state, list.get(), why);
    }

    // Solves to the faces on the way that most lists of the search go through, as far as they reach back to them, in the order a
    // route comes to them. What it learns are reasons like any other: nobody stands there sooner, whatever comes behind. A search to
    // a face does the same: most of its lists may go through faces the course's own never reach back to, and two short stretches
    // take far fewer than the whole.
    void solve_to_faces() {
        Judged& judged = judged_to_[ends_.back()];
        const std::int64_t least = aside_ ? std::min(options_.before_faces, kBeforeInside) : options_.before_faces;
        if (judged.lists < least || judged.lists * kAskAgain.second < judged.asked_at * kAskAgain.first) return;
        judged.asked_at = judged.lists;
        if (!aside_) most_face_lists_ = kFaceLists * judged.lists;
        const auto none = std::make_shared<const MoveList>();
        const auto known = [&](PlaceState state) { return reasons(true).of(state, -1, none.get(), kNever - 1).tick; };
        std::vector<std::pair<std::int64_t, PlaceState>> faces;
        for (const auto& [state, lists] : judged.through) {
            const auto before = faces_.find(state);
            const std::int64_t tick = known(state);
            if ((before != faces_.end() && before->second.done) || tick >= kNever || std::find(ends_.begin(), ends_.end(), state) != ends_.end()) continue;
            std::int64_t back = 0;  // the lists that reach back at least that far
            for (const auto& [begins, begun] : judged.begins)
                if (earliest_.at(begins) <= earliest_.at(state)) back += begun;
            if (static_cast<double>(back) > kLeastBack * static_cast<double>(judged.lists) && static_cast<double>(lists) >= kMostLists * static_cast<double>(back)) faces.push_back({tick, state});
        }
        std::sort(faces.begin(), faces.end());
        for (const auto& [tick, state] : faces) {
            if (face_lists_ >= most_face_lists_) break;
            const Place& place = all_.place(state.place);
            OnTheWay to{faces_.try_emplace(state).first->second};
            if (to.done) continue;  // on the way to one before
            {
                const Aside aside(*this);
                solve_to(state);
                to.face.reached = out_.route.has_value();
                to.done = to.face.reached || (!out_.open.empty() && out_.open.back().undecided);
                to.face.lists += out_.counts.taken;
            }
            to.face.face = place.launch.face, to.face.behind = place.anchor >= 0 ? place.anchor - 1 : state.reached;
            to.face.tick = to.face.reached ? total_ : std::min(known(state), limit_ + 1 - place.to_go);
            faces_[state] = to;
        }
    }
    struct OnTheWay {
        SearchedFace face;
        bool done = false;  // a route works, or one may that nobody can tell of: its tick stays
    };
    // What is found on the way to a face is no part of the course's result, but for its seconds.
    struct Aside {
        Search& search;
        BackwardResult course;  // or of the search to a face this one is inside
        const bool inside;
        explicit Aside(Search& of) : search(of), course(std::exchange(of.out_, {})), inside(std::exchange(of.aside_, true)) {
            search.out_.by_place.resize(course.by_place.size());
        }
        Aside(const Aside&) = delete;
        ~Aside() {
            const BackwardResult& found = search.out_;
            course.setup_seconds += found.setup_seconds, course.repair_seconds += found.repair_seconds, course.full_strength_seconds += found.full_strength_seconds;
            search.out_ = std::move(course);
            search.aside_ = inside;
        }
    };
    // Counts a list for where it begins and for each face it goes through, the one it begins on too.
    void goes_through(PlaceState begins) {
        Judged& judged = judged_to_[ends_.back()];
        ++judged.lists, ++judged.begins[begins];
        if (aside_) ++face_lists_;
        std::set<PlaceState> at(trail_.begin(), trail_.end());
        at.insert(begins);
        for (const PlaceState& state : at)
            if (!all_.place(state.place).pretend() && !(state == ends_.back()) && !(state == PlaceState{all_.start, 0})) ++judged.through[state];
    }
    // The states followed or solved to now, the last on top.
    struct OnTop {
        std::vector<PlaceState>& all;
        OnTop(std::vector<PlaceState>& of, PlaceState state) : all(of) { all.push_back(state); }
        OnTop(const OnTop&) = delete;
        ~OnTop() { all.pop_back(); }
    };

    // Follows every list one move longer that can still make the total, depth first, back to the player's start. The list itself
    // stays. Why none of them did, which holds for every list there that begins with the same moves; nothing once a route works,
    // or when a search to a face stops.
    std::optional<Reasons::Known> follow(PlaceState state, const MoveListPtr& list) {
        services_.check();
        if (aside_ && face_lists_ >= most_face_lists_) return std::nullopt;
        const OnTop on_trail{trail_, state};
        Reasons::Known why{kNever, 0, false};
        const auto count = [&](std::int64_t tick, std::size_t moves, bool later) {
            why.tick = std::min(why.tick, tick), why.moves = std::max(why.moves, moves), why.later = why.later || later;
        };
        if (list->move >= 0 && state == PlaceState{all_.start, 0}) {
            const std::size_t fail = as_routes(list);
            if (!fail) return std::nullopt;
            count(kNever, fail, false);
            if (taught_) return no_use(state, list);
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
            const Failing fail = fails(id, list);
            if (fail.moves && !(with_fixes_ && may_be_rescued(id, list, fail))) {
                count(kNever, fail.moves - 1, false);
                continue;
            }
            for (const PlaceState& before : states_before(all_, all_.move(id), state)) {
                const Reasons::Known known = known_of(before, id, list.get());
                if (known.tick > begins) count(known.tick, known.moves, known.later);
                else open.push_back({known.tick, id, before});
            }
        }
        std::stable_sort(open.begin(), open.end(), [](const Longer& a, const Longer& b) { return a.tick < b.tick; });
        // Goes on with a list one move longer, its move in front `move`. One that fails is out, but with fixes the list with each hit
        // or press that makes its failing moves work goes on in its place, and what those need of the list counts as well. False: stop.
        const std::function<bool(PlaceState, int, const MoveListPtr&)> go_on = [&](PlaceState before, int move, const MoveListPtr& rest) {
            // More may be known by now.
            Failing fail = fails(move, rest);
            if (fail.moves && !(with_fixes_ && may_be_rescued(move, rest, fail))) {
                count(kNever, fail.moves - 1, false);
                return true;
            }
            if (const Reasons::Known known = known_of(before, move, rest.get()); known.tick > begins) {
                count(known.tick, known.moves, known.later);
                return true;
            }
            const std::int64_t own = all_.move(move).ticks;
            const MoveListPtr longer_list = longer(move, rest, rest->ticks + own);
            // The moves that fail may begin behind a hit or press in front of them, where no list on the way here began.
            std::size_t from = 0;
            const auto fails_behind = [&] {
                const auto run = with_fixes_ ? learned_in(longer_list) : std::nullopt;
                if (run) from = run->first, fail = {run->second, true};
            };
            if (!fail.moves) fails_behind();
            if (!fail.moves) fail.moves = judged(before, longer_list);
            if (!fail.moves) {
                const std::optional<Reasons::Known> behind = follow(before, longer_list);
                if (!behind) return false;
                count(std::min(kNever, behind->tick + own), behind->moves - (behind->moves > 0), behind->later);
                // A route may have taught that some of its moves are impossible at full strength.
                if (doomed(list)) return true;
                fails_behind();
                if (!fail.at_full_strength) return true;
            }
            count(kNever, from + fail.moves - 1, false);
            if (!with_fixes_) return true;
            MoveListPtr failing = longer_list;
            for (std::size_t i = 0; i < from; ++i) failing = failing->rest;
            for (const Rescue& by : rescues(failing, fail)) {
                const MoveListPtr with = replaced(longer_list, from + by.at, by.with);
                if (!go_on(before, with->move, with->rest)) return false;
                if (doomed(list)) return true;
            }
            return true;
        };
        for (const Longer& next : open) {
            if (!go_on(next.state, next.move, list)) return std::nullopt;
            if (doomed(list)) return no_use(state, list);
        }
        if (!options_.remember_reasons) why.moves = length(list);
        remember(state, list, why);
        return why;
    }
    // Whether some of this list's moves are impossible at full strength from anywhere, as a route just taught. That route may have had
    // a hit or press among them that this list doesn't have: then it isn't.
    bool doomed(const MoveListPtr& list) {
        if (taught_ || with_fixes_) taught_ = learned_in(list).has_value();
        return taught_;
    }
    // Nothing in front of a doomed list works.
    Reasons::Known no_use(PlaceState state, const MoveListPtr& list) {
        const auto [before, run] = learned_in(list).value();
        const Reasons::Known why{kNever, options_.remember_reasons ? before + run : length(list), false};
        if (!before) taught_ = false;  // the list that begins with them
        // With weaker presses that list goes on, so it is no reason against itself.
        if (before || !with_fixes_) reasons().add(state, list.get(), why);
        return why;
    }
    // How many moves a list with `move` in front fails by, as far as that is known; 0: it isn't known to.
    struct Failing {
        std::size_t moves = 0;
        bool at_full_strength = false;  // only there
    };
    // Those that fail relaxed too come first with fixes, as no press helps them.
    Failing fails(int move, const MoveListPtr& list) const {
        if (saved_.count(move)) return {1};
        const std::size_t fail = failing_.begins_failing(move, list.get()), full = full_strength_tells() ? at_full_strength_.begins_failing(move, list.get()) : 0;
        if (!full || (fail && (with_fixes_ || fail <= full))) return {fail};
        return {full, true};
    }
    // Whether a wall hit or a weaker press may make those moves work.
    bool may_be_rescued(int move, const MoveListPtr& list, const Failing& fail) const {
        const MoveListPtr whole = longer(move, list, 0);
        const std::vector<int> moves = first_moves(whole, fail.moves);
        if (!fail.at_full_strength) return options_.wall_hits && !wall_hits_.hopeless(moves, begin_of(whole, fail.moves));
        const auto known = fixed_.find({false, moves});
        return known == fixed_.end() || !known->second.empty();
    }
    std::vector<Rescue> rescues(const MoveListPtr& list, const Failing& fail) {
        const std::vector<int> moves = first_moves(list, fail.moves);
        const Begin begin = begin_of(list, fail.moves);
        if (fail.at_full_strength) return fixed_at_full_strength(moves, begin);
        return options_.wall_hits ? wall_hits_.rescue(moves, begin) : std::vector<Rescue>{};
    }
    // Each weaker press, and with wall hits each hit, that alone makes moves work that are impossible at full strength, from any way to
    // arrive or from the player's own start. A press is only tried on the ticks that lacked push on some way past the walls: it was
    // never spread out, and those held a press that helps wherever any tick did (docs/design/BACKWARD_SEARCH.md#weaker-presses).
    std::vector<Rescue> fixed_at_full_strength(const std::vector<int>& run, const Begin& begin) {
        const auto [known, fresh] = fixed_.try_emplace({begin.players_start, run});
        std::vector<Rescue>& out = known->second;
        if (!fresh) return out;
        const Timer timer{out_.full_strength_seconds};
        const AtFullStrength plain = judge_at_full_strength(run, begin, {});
        if (plain.verdict != Verdict::hits) return out;
        ++out_.counts.runs_pressed;
        const auto works = [&](const Rescue& by) { return judge_at_full_strength(rescued(run, by), begin, plain.way).verdict != Verdict::hits; };
        // A wall hit right in front ends the sprint, which may make these moves work. S+A on their first tick leaves the same push (a
        // jump's is 0.1 for 0.098), so it is always tried: what works behind a hit goes on with that, and nothing else needs these moves.
        const bool behind_a_hit = options_.wall_hits && !begin.players_start;
        std::int64_t from = 0;
        for (std::size_t j = 0; j < run.size(); from += all_.move(run[j]).ticks, ++j) {
            const std::shared_ptr<const MovementChoice> choice = all_.move(run[j]).choice;
            const std::vector<PressedTick> has = all_.move(run[j]).presses;
            for (std::int64_t t = 0; t < all_.move(run[j]).ticks; ++t) {
                const auto at = static_cast<std::size_t>(t);
                const bool lacks = !options_.press_short_ticks || plain.short_ticks.count(from + t);
                if (!choice->profile.grounded.at(at) || !(lacks || (behind_a_hit && from + t == 0))) continue;
                if (std::any_of(has.begin(), has.end(), [&](const PressedTick& p) { return p.input == t; })) continue;
                for (const WeakerPress press : {WeakerPress::strafe_jump, WeakerPress::no_sprint}) {
                    if (press == WeakerPress::strafe_jump && !(lacks && choice->profile.jump.at(at))) continue;
                    const Rescue by{j, lister_.with_press(run[j], {t, press})};
                    if (!works(by)) continue;
                    ++out_.counts.presses;
                    out.push_back(by);
                }
            }
        }
        if (!options_.wall_hits) return out;
        for (const Rescue& by : wall_hits_.in_reach(run, begin)) {
            if (!works(by)) continue;
            ++out_.counts.full_hits;
            out.push_back(by);
        }
        return out;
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
            std::vector<UndecidedRepairs::Cost*> followed;  // the undecided repairs without which this list might not be here
            for (UndecidedRepairs* of : {&tried_.undecided, &undecided_, &wall_hits_.undecided()})
                for (UndecidedRepairs::Cost* cost : of->in(fail->first)) followed.push_back(cost);
            const std::int64_t before = solver_.solves();
            fail->second = judge(state, fail->first, list->ticks);
            for (UndecidedRepairs::Cost* cost : followed) ++cost->lists, cost->list_solves += solver_.solves() - before;
            goes_through(state);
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

    // A list from the player's own start as a whole route, and with fixes also with each hit or press that makes its failing moves
    // work: how many of its first moves that all needs; 0: one works. `followed`: the search is in this list, not in one like it.
    std::size_t as_routes(const MoveListPtr& list, bool followed = true) {
        auto run = learned_in(list);
        const RouteFails failed = run ? RouteFails{run->first + run->second, Finish::impossible} : as_a_route(moves_of(list), list->ticks);
        std::size_t most = failed.moves;
        if (!most) return 0;
        // What `by` needs in the list's moves from `from` on; whether one works.
        const auto one_works = [&](const std::vector<Rescue>& by, std::size_t from) {
            for (const Rescue& r : by) {
                const std::size_t fail = as_routes(replaced(list, from + r.at, r.with), false);
                if (!fail) return true;
                most = std::max(most, fail);
            }
            return false;
        };
        if (failed.end == Finish::hits) return hits_put_in() && one_works(wall_hits_.rescue(first_moves(list, failed.moves), players_begin(all_)), 0) ? 0 : most;
        if (failed.end == Finish::impossible) {
            if (!run) run = learned_in(list);  // now
            if (run && followed) {
                taught_ = true;
                return most;
            }
            if (with_fixes_ && options_.weaker_presses) {
                std::vector<int> moves = first_moves(list, failed.moves);
                const std::size_t from = run ? run->first : 0;
                moves.erase(moves.begin(), moves.begin() + static_cast<std::ptrdiff_t>(from));
                const int place = all_.move(moves.front()).from;
                if (one_works(fixed_at_full_strength(moves, run ? Begin{place, failing_.fastest(place)} : players_begin(all_)), from)) return 0;
            }
        }
        return full_strength_tells() ? most : length(list);  // with a hit in it, a route that begins the same may work
    }
    // The first moves of a list, behind some or none, that are known to be impossible at full strength from anywhere: how many are in
    // front of them, and how many they are.
    std::optional<std::pair<std::size_t, std::size_t>> learned_in(const MoveListPtr& list) const {
        if (!full_strength_tells()) return std::nullopt;
        std::size_t before = 0;
        for (const MoveList* at = list.get(); at->move >= 0; at = at->rest.get(), ++before)
            if (const std::size_t many = at_full_strength_.begins_failing(at->move, at->rest.get())) return std::pair{before, many};
        return std::nullopt;
    }
    // How many of a whole route's first moves fail; 0: none.
    struct RouteFails {
        std::size_t moves;
        Finish end;  // hits: also when it is impossible without full strength
    };

    // From the player's own start, as a whole route: how many of its first moves fail; 0: it works and is the answer, or, on the
    // way to a face, it may work. That says nothing of lists that begin elsewhere on the start face, so no other hears of it.
    RouteFails as_a_route(const std::vector<int>& moves, std::int64_t ticks) {
        const auto [fail, fresh] = routes_.try_emplace(moves, RouteFails{moves.size(), Finish::hits});
        if (!fresh) return fail->second;
        const Begin begin = players_begin(all_);
        const auto impossible = [&](const std::vector<int>& run) { return !solver_.possible(run, begin); };
        std::vector<std::optional<Path>> paths;
        if (!solver_.possible(moves, begin, &paths)) return fail->second = {shortest_beginning(moves, impossible), Finish::hits};
        std::vector<ConstraintRow> through;
        if (options_.repair_lists) {
            // First as an unfinished list, which settles most of them: past the sides of walls, and any path will do.
            RepairedList repaired = repair_unfinished(moves, begin, std::move(paths));
            if (repaired.verdict == Verdict::hits) {
                ++out_.counts.routes_that_hit;
                return fail->second = {shortest_beginning(moves, [&](const std::vector<int>& run) { return repair_unfinished(run, begin).verdict == Verdict::hits; }), Finish::hits};
            }
            through = std::move(repaired.way);
        }
        const Finish end = finish(moves, ticks, through);
        if (events_.judged && !aside_) events_.judged({all_.start, 0}, total_, ticks, moves, "whole " + std::to_string(static_cast<int>(end)), nullptr);
        fail->second = {end == Finish::works ? 0 : moves.size(), end};
        if (end == Finish::undecided && aside_) {  // it may work, so nothing is learned from it
            routes_.erase(fail);
            return {0, end};
        }
        if (end == Finish::impossible) {
            failed_at_full_strength_ = true;
            if (options_.learn_full_strength && services_.pushes && full_strength_tells())
                fail->second.moves = learn_at_full_strength(moves, through);
        }
        return fail->second;
    }

    // Learns from a whole route that is impossible at full strength: gives how few of its first moves are from the player's own
    // start, and remembers the fewest of the last of those that are from anywhere, if any are. `through`: the
    // route's way past its walls (RepairedList::way).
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
        return count;
    }
    // Of `many` of a route's moves from `first` on, beginning with the route's own way past the walls.
    Verdict judged_at_full_strength(const std::vector<int>& route, std::size_t first, std::size_t many, const Begin& begin, const std::vector<ConstraintRow>& through) {
        const std::vector<int> run(route.begin() + static_cast<std::ptrdiff_t>(first), route.begin() + static_cast<std::ptrdiff_t>(first + many));
        std::int64_t own = 0, behind = 0;
        for (std::size_t i = first; i < route.size(); ++i) (i < first + many ? own : behind) += all_.move(route[i]).ticks;
        std::vector<ConstraintRow> way;
        for (ConstraintRow row : through)
            if (*row.t1 += behind; *row.t1 <= 0 && *row.t1 > -own) way.push_back(std::move(row));
        return judge_at_full_strength(run, begin, std::move(way)).verdict;
    }
    // Whether moves have a path past the walls with every push at full strength, from any way to arrive there. Hits: proven not to.
    struct AtFullStrength {
        Verdict verdict = Verdict::undecided;
        std::set<std::int64_t> short_ticks;  // RepairedList's
        std::vector<ConstraintRow> way;      // what it began with
    };
    AtFullStrength judge_at_full_strength(const std::vector<int>& moves, const Begin& begin, std::vector<ConstraintRow> way) {
        const auto [known, fresh] = tried_at_full_strength_.try_emplace({begin.players_start, moves});
        AtFullStrength& out = known->second;
        // From the player's own start it holds for good; elsewhere a new way to arrive may get past, which forgets the moves.
        if (!fresh && (begin.players_start || out.verdict != Verdict::hits || at_full_strength_.runs().count(moves))) return out;
        ListRepair wanted;
        wanted.moves = moves;
        wanted.begin = begin;
        wanted.way = fresh ? std::move(way) : out.way;
        wanted.tries = kFullStrengthTries;
        wanted.unfinished = !begin.players_start;
        wanted.proof = services_.pushes;
        out.way = wanted.way;
        RepairedList repaired = repair_list(scene_, all_, solver_, wanted, services_.before_solve);
        undecided_.add(all_, moves, repaired);
        out.verdict = repaired.verdict, out.short_ticks = std::move(repaired.short_ticks);
        return out;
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
        undecided_.add(all_, wanted.moves, out);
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
    Reasons reasons_, reasons_with_fixes_;  // of lists without planned wall hits and weaker presses only, and of all
    bool with_fixes_ = false;               // whether those are put in now
    bool failed_at_full_strength_ = false;  // whether some route was impossible only there

    std::int64_t limit_ = 0;      // on a whole route's ticks
    std::int64_t set_up_at_ = 0;  // the last limit with a setup
    std::int64_t total_ = 0;      // of the routes looked for now
    // The lists a search has judged so far: by where they begin, and by the faces they go through.
    struct Judged {
        std::int64_t lists = 0, asked_at = 0;  // all; the last time it looked for faces to solve to
        std::map<PlaceState, std::int64_t> begins, through;
    };
    std::map<PlaceState, Judged> judged_to_;               // by where the search ends
    std::vector<PlaceState> ends_;                         // of the searches under way: the course's, those to faces inside it
    std::vector<PlaceState> trail_;                        // the states of the list followed now, from its end on
    std::map<PlaceState, OnTheWay> faces_;                 // the faces solved to
    bool aside_ = false;                                   // on the way to a face now
    std::int64_t face_lists_ = 0, most_face_lists_ = 0;    // judged on the way to faces; how many may be
    UndecidedRepairs undecided_;   // of the lists' repairs, also of the searches to faces on the way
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
    using RunKey = std::pair<bool, std::vector<int>>;                // from the player's own start; the moves
    std::map<RunKey, AtFullStrength> tried_at_full_strength_;
    std::map<RunKey, std::vector<Rescue>> fixed_;                    // fixed_at_full_strength's
    bool taught_ = false;  // the route followed last has moves that at_full_strength_ knows (doomed)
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
