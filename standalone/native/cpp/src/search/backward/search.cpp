// The backward search's loop: lists by their least total, and whole routes at full strength.
#include "pkc/search/backward/search.hpp"

#include <algorithm>
#include <array>
#include <iterator>
#include <map>
#include <memory>
#include <queue>
#include <tuple>
#include <utility>

#include "pkc/coefficients.hpp"
#include "pkc/numerics/builders.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/search/backward/beginnings.hpp"

namespace pkc::backward {
namespace {

// EarliestTicks gets more rows, this many times those of the last time, once the lists judged since then cost as much as that
// would: a list costs about as much as this many rows (19 on Real11, 70 to 110 where many lists always hit). Too many rows
// cost more than too few: the last batch is the largest and rules out the fewest lists.
constexpr std::int64_t kMoreRows = 4, kRowsPerList = 20;
constexpr int kFullStrengthTries = 400;  // each clear way costs a whole route a full-strength solve
// The limit on a route's ticks goes up by so many at a time. Each has a setup of its own, and one too high lists moves no route
// needs.
constexpr std::int64_t kLimitStep = 4;

// The cut where lists and beginnings meet goes later while the beginnings cost less than half the lists (solves_left). At most
// so many ticks a total: on the first totals few lists ask for a beginning, so a late cut looks cheap and isn't. It looks a
// few ticks past one with too many pairs, as the next may have fewer, and goes back in steps when it was too late.
constexpr std::int64_t kCutLater = 10, kCutAhead = 3, kCutBack = 3;
constexpr std::size_t kAskAtOnce = 50;   // lists whose beginnings are looked for together
constexpr std::int64_t kLeastPart = 5;  // they get this part of the free solves also when the beginnings cost too much already

// A search solves to a face when at least this part of its lists that reach back farther goes through it, and when those are
// more than a small part of all, both by their solves.
constexpr double kMostLists = .5, kLeastBack = .02;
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

// A face by name and the last anchor a route has to visit before it.
using FaceAfter = std::pair<std::string, int>;

class Search;
struct FaceSearch;

// What the searches of a run share: the course's own and those to faces on the way.
struct SearchRun {
    const Scene& scene;
    CourseMoves& course_moves;
    const std::vector<std::string>& anchors;
    const BackwardOptions& options;
    BackwardServices on_the_way;  // of the searches to faces
    KnownTicks known{};
    TriedAlone tried{};
    std::map<FaceAfter, std::unique_ptr<FaceSearch>> faces{};
    const Search* course = nullptr;  // the course's own
    std::int64_t face_solves() const;  // of all searches to faces
};

// The search to one goal. It can stop and go on, so that it gets no more work than the search that asked for it.
class Search {
public:
    // `from`: a limit to begin with. Too high it only costs work: the least total still comes first.
    Search(SearchRun& run, const Scene& scene, const PlaceMap& map, MoveLister& lister, const BackwardServices& services, const BackwardEvents& events,
           std::int64_t from = 0)
        : run_(run), scene_(scene), options_(run.options), services_(services), events_(events), lister_(lister), all_(lister.all()), solver_(scene_, all_),
          failing_(all_, solver_, options_.learn_failing),
          earliest_(all_, solver_, failing_, services_.check, [this](int move) { return hits_alone(move); }, &run.known),
          limit_(std::max(from, first_limit(map))) {}

    BackwardResult run() {
        try {
            go_on([] { return false; });
            out_.ending.termination = out_.route ? Termination::first_feasible : Termination::search_exhausted;
        } catch (const Timeout& stopped) {
            out_.ending = {stopped.termination, stopped.message};
        }
        out_.earliest = earliest_.anchors();
        out_.counts.solves = solver_.solves();
        out_.by_place.resize(all_.places.size());
        out_.moves = lister_.take();
        return std::move(out_);
    }

    // Goes on from where it stopped until `stop` says so, asked before each list and each total, or until it is done.
    void go_on(const std::function<bool()>& stop) {
        const Busy busy{busy_};
        while (!done_ && limit_ < kNever) {
            if (!within_) {
                list_moves();
                later_ = earliest_.ever(all_.goal);
                within_ = earliest_.at(all_.goal) < kNever;
                if (within_) {
                    set_up();
                    later_ = false;
                    begin();
                }
            }
            if (within_ && !search(stop)) return;
            within_ = false;
            if (!out_.route) out_.total = std::max(out_.total, limit_ + 1);
            done_ = out_.route || (!later_ && all_listed());  // a greater limit brings nothing new
            limit_ += kLimitStep;
            if (stop()) return;
        }
        done_ = true;
    }
    bool done() const { return done_; }  // a route works, or there is none
    bool busy() const { return busy_; }  // it asked for the search that runs now
    std::int64_t solves() const { return solver_.solves(); }
    // No route has fewer ticks: that of the one that works, else every list and pair of fewer was tried. But a whole route whose
    // repair ended undecided may work.
    std::int64_t fewest() const {
        std::int64_t out = out_.route ? out_.route->ticks : out_.total;
        for (const OpenRoute& route : out_.open)
            if (route.undecided) out = std::min(out, route.ticks);
        return out;
    }
    const BackwardResult& so_far() const { return out_; }  // but for its moves
    const PlaceMoves& moves() const { return all_; }

private:
    struct Busy {
        bool& on;
        explicit Busy(bool& flag) : on(flag) { on = true; }
        ~Busy() { on = false; }
    };

    // No route has fewer ticks: the way there from the start, or from an anchor (or the goal) nobody reaches before some tick.
    std::int64_t first_limit(const PlaceMap& map) const {
        std::int64_t out = all_.place(all_.start).to_go;
        for (std::size_t a = 1; a < all_.anchors.size() && out < kNever; ++a) {
            const Launch there = scene_geometry(scene_).launch_on(all_.anchors[a]);
            const std::int64_t tick = run_.known.on_anchor(all_.anchors[a], static_cast<int>(a) - 1);
            if (tick && map.has(there) && map.to_go(there) < kNever) out = std::max(out, tick + map.to_go(there));
        }
        return out;
    }

    struct Waiting {  // a list to judge and to put moves in front of
        std::int64_t total, ticks, serial;
        MoveListPtr list;
        PlaceState state;  // where it begins
        bool returned;     // back for the longer lists of a greater total
        std::int64_t grown_total = 0, grown_cut = 0;  // when it was made longer the last time
        // Least total first, then the longest: nearest the start.
        bool operator<(const Waiting& o) const { return std::make_tuple(total, -ticks, serial) > std::make_tuple(o.total, -o.ticks, o.serial); }
    };

    // Lists every move a route within the limit may have (EarliestTicks says why).
    void list_moves() {
        const Timer timer{out_.setup_seconds};
        // More moves may bring faster arrivals, so none is held to less than kFastest here, nor are the runs that failed.
        kept_.insert(failing_.runs().begin(), failing_.runs().end());
        failing_.start_over({}, hits_);
        earliest_.arrives_anew(every_place());
        earliest_.limit(limit_);
        while (true) {
            earliest_.make(options_.first_rows);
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
            hits_.merge(moves_that_hit_alone(scene_, all_, {move}, solver_, services_.before_solve, run_.tried, touch_ends()));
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
            it = !it->second && gained_.count(it->first.first.place) ? judged_.erase(it) : std::next(it);
        fastest_ = fastest;
        // What failed from kFastest while the moves were listed fails from these arrivals too.
        std::set<std::vector<int>> runs = failing_.runs();
        for (const std::vector<int>& run : kept_)
            if (!gained_.count(all_.move(run.front()).from)) runs.insert(run);
        failing_.start_over(std::move(fastest), hits_);
        for (const std::vector<int>& run : runs) failing_.add(run);
        kept_.clear();
        gained_.clear();
        earliest_.arrives_anew(every_place());
        make_rows(options_.first_rows);
    }

    void begin() {
        start_over();
        if (options_.meet_beginnings && !beginnings_) {
            beginnings_.emplace(all_, solver_, hits_, earliest_, services_.check);
            cut_ = 1;
        }
    }

    // Judges every list of at most `limit_` ticks in all, until a route works. False: `stop` came first.
    bool search(const std::function<bool()>& stop) {
        while ((!queue_.empty() || !asking_.empty()) && !out_.route) {
            services_.check();
            if (stop()) return false;
            if (beginnings_ && !meet(stop)) return false;
            if (out_.route || queue_.empty()) continue;
            // Later ticks came up instead of the next total: none of its lists is taken before it has begun.
            if (beginnings_ && queue_.top().total > newest_total_ && queue_.top().total <= limit_) continue;
            if (wants_more_rows()) {
                make_rows(kMoreRows * rows_);
                start_over();
                continue;
            }
            Waiting next = queue_.top();
            if (next.total > limit_) {  // meet() has tried every pair of the totals before
                later_ = true;
                break;
            }
            queue_.pop();
            out_.total = std::max(out_.total, next.total);
            if (next.total - next.ticks < cut_) {  // the cut went past where it begins: a shorter list asks instead
                next.total = next.ticks + cut_, next.serial = serial_++;
                queue_.push(std::move(next));
                continue;
            }
            const std::vector<int> moves = moves_of(next.list);
            const auto [stays, fresh] = judged_.try_emplace({next.state, moves}, moves.empty());
            if (fresh && !moves.empty()) {
                const std::int64_t before = solver_.solves();
                stays->second = judge(next, moves);
                const std::int64_t solves = solver_.solves() - before;
                list_solves_ += solves;
                if (options_.solve_to_faces) goes_through(next.state, moves, solves);
            }
            if (fresh && stays->second) staying_.push_back({next.state, next.ticks});
            if (stays->second && !out_.route && options_.known_routes_first) try_known(next, moves);
            if (stays->second && !out_.route) grow(next);
        }
        // No route within the limit is left to try, so with a greater one the lists of these totals are only made again.
        newest_total_ = finished_total_ = limit_;
        return true;
    }

    // Every route of a total has one move that begins before the total's cut and ends at it or later. The lists of that total
    // stop there and ask for the beginnings that end with such a move where and when they begin; each pair is a whole route
    // of exactly that total. The cut is chosen anew at the start of a total, once every route of the one before was tried.
    // Before that the search may solve to faces, or `stop` (false).
    bool meet(const std::function<bool()>& stop) {
        const bool total_done = queue_.empty() || queue_.top().total > newest_total_;
        if (!asking_.empty() && (total_done || asking_.size() >= kAskAtOnce)) pair_up();
        if (out_.route || queue_.empty() || queue_.top().total <= newest_total_ || queue_.top().total > limit_) return true;
        const std::int64_t coming = queue_.top().total;
        out_.total = std::max(out_.total, coming);
        if (stop()) return false;
        finished_total_ = newest_total_;
        if (options_.solve_to_faces && asked_faces_at_ < coming) asked_faces_at_ = coming, solve_to_faces();
        if (known_then_ != run_.known.raised()) {  // by this search's faces, or another's since
            known_then_ = run_.known.raised();
            if (earliest_.take_known()) {
                start_over();
                return true;
            }
        }
        newest_total_ = coming;
        choose_cut();
        // A list waits for the next total one of its longer lists has, or that it asks at. When the cut went on by more ticks
        // than the total, longer lists made before can begin before the cut now, so lists have to ask that aren't due yet.
        if (cut_ - cut_before_ > newest_total_ - finished_total_) start_over();
        return true;
    }

    // Counts what a list judged cost for each face it goes through, the one it begins on too, and for where it begins.
    void goes_through(PlaceState at, const std::vector<int>& moves, std::int64_t solves) {
        begins_cost_[at] += solves;
        std::set<FaceAfter> seen;
        for (const int id : moves) {
            if (const std::optional<FaceAfter> face = face_of(at); face && seen.insert(*face).second) {
                Through& through = through_[*face];
                through.place = at.place, through.solves += solves;
            }
            at = {all_.move(id).to, anchor_after(all_, all_.move(id), at.reached).value()};
        }
    }
    // The face stood on and the anchor before it; none on a pretend face, the start or the goal.
    std::optional<FaceAfter> face_of(PlaceState at) const {
        const Place& place = all_.place(at.place);
        if (place.pretend() || at.place == all_.start || at.place == all_.goal) return std::nullopt;
        return FaceAfter{place.launch.face, place.anchor >= 0 ? place.anchor - 1 : at.reached};
    }

    // Solves to the faces most lists go through that reach back farther than they are, in the order a route comes to them. All
    // of them together get as many solves as this search has taken by itself; one that runs out goes on before a later total.
    void solve_to_faces();

    // Solves the beginnings may still take before the cut counts as too late.
    std::int64_t solves_left() const { return list_solves_ / 2 + options_.free_solves - beginning_solves_; }

    // What the lists that stay would ask at the newest total with this cut, in place of all asked before.
    void ask_for_all(std::int64_t cut) {
        beginnings_->forget_requests();
        for (const auto& [state, ticks] : staying_)
            if (newest_total_ - ticks >= cut) beginnings_->ask({state, newest_total_ - ticks}, cut);
    }
    void set_cut(std::int64_t cut) {
        cut_ = cut;
        ask_for_all(cut_);
        if (events_.chose_cut) events_.chose_cut(newest_total_, cut_);
    }

    // Later while the beginnings, and the pairs they'd make with the lists known so far, fit in what is left.
    void choose_cut() {
        cut_before_ = cut_;
        std::int64_t best = cut_;
        const std::int64_t left = solves_left(), solved = beginnings_->solved(), latest = std::min(newest_total_ - 1, cut_ + kCutLater);
        const auto used = [&] { return beginnings_->solved() - solved; };
        for (std::int64_t cut = best + 1; cut <= latest && cut <= best + kCutAhead; ++cut) {
            ask_for_all(cut);
            if (used() >= left || !beginnings_->make(left - used())) break;
            std::int64_t pairs = 0;
            for (const auto& [state, ticks] : staying_) pairs += static_cast<std::int64_t>(beginnings_->answers({state, newest_total_ - ticks}, cut).size());
            if (used() + pairs <= left) best = cut;
        }
        beginning_solves_ += used();
        set_cut(best);
    }

    // Tries every pair of a list that asks and a beginning that answers. When there turn out to be too many, the cut goes back
    // instead and the lists of this total are taken from the goal again.
    void pair_up() {
        const std::int64_t before = solver_.solves(), most = cut_ > 1 ? std::max(options_.free_solves / kLeastPart, solves_left()) : INT64_MAX;
        const auto request = [&](const Asking& a) { return Beginnings::Request{a.state, newest_total_ - a.ticks}; };
        for (const Asking& a : asking_) beginnings_->ask(request(a), cut_);
        const bool all_made = beginnings_->make(most);
        std::vector<std::vector<int>> answers;
        std::int64_t tries = solver_.solves() - before;
        if (all_made)
            for (const Asking& a : asking_) answers.push_back(beginnings_->answers(request(a), cut_)), tries += static_cast<std::int64_t>(answers.back().size());
        const bool paired = all_made && tries <= most;
        if (paired) {
            for (std::size_t i = 0; i < asking_.size(); ++i)
                for (const int beginning : answers[i])
                    if (!out_.route && beginnings_->possible(beginning)) try_pair(beginning, asking_[i].moves);
        } else {
            for (const Asking& a : asking_) asked_.erase({a.state, a.moves});
            set_cut(std::max<std::int64_t>(1, cut_ > cut_before_ ? cut_before_ : cut_ - kCutBack));
            start_over();
        }
        asking_.clear();
        beginning_solves_ += solver_.solves() - before;
        // Back at an earlier cut the balance starts afresh: what the later one cost says nothing about this one.
        if (!paired) beginning_solves_ = std::min(beginning_solves_, list_solves_ / 2);
    }

    void try_pair(int beginning, const std::vector<int>& list) {
        services_.check();
        std::vector<int> moves = beginnings_->moves(beginning);
        moves.insert(moves.end(), list.begin(), list.end());
        if (!known_tried_.count(moves)) try_whole(moves, list, newest_total_);
    }

    // A whole route: `list` with another beginning in front.
    void try_whole(const std::vector<int>& moves, const std::vector<int>& list, std::int64_t total) {
        ++out_.counts.pairs;
        if (!solver_.possible(moves, players_begin(all_))) return;
        std::vector<ConstraintRow> through;
        if (options_.repair_lists) {
            // First as an unfinished list, which settles most of them: past the sides of walls, and any path will do.
            ListRepair wanted;
            wanted.moves = moves;
            wanted.begin = players_begin(all_);
            wanted.unfinished = true;
            if (const auto way = ways_.find(list); way != ways_.end()) wanted.way = way->second;
            RepairedList repaired = repair(wanted);
            if (repaired.verdict == Verdict::hits) {
                ++out_.counts.routes_that_hit;
                return;
            }
            through = std::move(repaired.way);
        }
        const Finish end = finish(moves, total, through);
        if (events_.judged) events_.judged({all_.start, 0}, total, total, moves, "whole " + std::to_string(static_cast<int>(end)), nullptr);
    }

    // A list that begins on a face the run knows a route to, at the tick it gets there, may make a whole route with it. That
    // pair is one of this total's; it only comes first.
    void try_known(const Waiting& list, const std::vector<int>& moves);
    // Another search's moves from the start by this one's numbers. None when one isn't listed here, or when they don't end in
    // `state`.
    std::optional<std::vector<int>> own_numbers(const PlaceMoves& there, const std::vector<int>& moves, PlaceState state) const;

    PlaceState goal() const { return {all_.goal, static_cast<int>(all_.anchors.size()) - 1}; }

    void make_rows(std::int64_t rows) {
        const std::int64_t before = earliest_.at(goal());
        rows_ = rows;
        judged_before_ = out_.counts.taken;
        earliest_.make(rows);
        rows_help_ = rows == options_.first_rows || earliest_.at(goal()) > before;
        last_solved_ = earliest_.solved() - solved_before_;
        solved_before_ = earliest_.solved();
        if (events_.made_rows) events_.made_rows(earliest_, failing_, rows);
    }
    // It counts work, not time, so runs repeat exactly. No row left to solve the last time: more would change nothing. And
    // when the last ones didn't make the goal's tick later, the next, kMoreRows times as many, cost more than the few lists
    // they leave out.
    bool wants_more_rows() const {
        return last_solved_ && rows_help_ && kMoreRows * rows_ <= options_.most_rows && (out_.counts.taken - judged_before_) * kRowsPerList >= kMoreRows * last_solved_;
    }
    // From the goal again: the earliest ticks are later now, or the cut is elsewhere. What became of each list holds, as it
    // depends on neither.
    void start_over() {
        queue_ = {};
        if (const std::int64_t tick = earliest_.at(goal()); tick < kNever)
            queue_.push({tick, 0, serial_++, std::make_shared<const MoveList>(), goal(), false});
        else later_ = later_ || earliest_.ever(all_.goal);
    }

    // Whether the list stays, for longer ones. Sets the answer when it is a whole route that works.
    bool judge(const Waiting& list, const std::vector<int>& moves) {
        ++out_.counts.taken;
        PlaceCounts& here = out_.by_place[static_cast<std::size_t>(list.state.place)];
        const auto say = [&](const std::string& verdict, const RepairedList* repair = nullptr) {
            if (events_.judged) events_.judged(list.state, list.total, list.ticks, moves, verdict, repair);
        };
        // Whether it is a route never changes; whether it stays may be judged again.
        if (!beginnings_ && list.state == PlaceState{all_.start, 0} && whole_.insert(moves).second && solver_.possible(moves, players_begin(all_))) {
            const Finish end = finish(moves, list.ticks, {});
            say("whole " + std::to_string(static_cast<int>(end)));
            if (end == Finish::works) return true;
        }
        if (failing_.begins_failing(moves.front(), list.list->rest.get())) {  // learned since it was queued
            ++out_.counts.known_impossible, ++here.impossible;
            say("known");
            return false;
        }
        const Begin begin{list.state.place, failing_.fastest(list.state.place)};
        if (!solver_.possible(moves, begin)) {
            ++out_.counts.impossible, ++here.impossible;
            say("impossible");
            failing_.learn_beginning(moves, [&](const std::vector<int>& run) { return !solver_.possible(run, begin); });
            return false;
        }
        if (!options_.repair_lists) return true;
        const auto repair_from = [&](const std::vector<int>& run) {
            ListRepair wanted;
            wanted.moves = run;
            wanted.begin = begin;
            wanted.unfinished = true;
            if (const auto shorter = ways_.find({run.begin() + 1, run.end()}); shorter != ways_.end()) wanted.way = shorter->second;
            RepairedList repaired = repair(wanted);
            if (!repaired.way.empty()) ways_[run] = repaired.way;
            return repaired;
        };
        const RepairedList repaired = repair_from(moves);
        say(repaired.verdict == Verdict::clear ? "clear" : repaired.verdict == Verdict::hits ? "hits" : "undecided", &repaired);
        if (repaired.verdict == Verdict::clear) ++here.clear;
        if (repaired.verdict == Verdict::undecided) ++out_.counts.undecided, ++here.undecided;
        if (repaired.verdict != Verdict::hits) return true;
        ++out_.counts.hits, ++here.hits;
        failing_.learn_beginning(moves, [&](const std::vector<int>& run) { return repair_from(run).verdict == Verdict::hits; });
        return false;
    }

    // A search to a face on the way tells when anyone first comes down on it, so a blip there counts. The course's goal has to be
    // stood on.
    bool touch_ends() const { return run_.course != this; }

    RepairedList repair(ListRepair& wanted) {
        const Timer timer{out_.repair_seconds};
        wanted.touch_ends = touch_ends();
        RepairedList out = repair_list(scene_, all_, solver_, wanted, services_.before_solve);
        out_.counts.checks += out.checks;
        out_.counts.waited += out.waited;
        return out;
    }

    // Queues every list one move longer of this total, but for a move that begins before the cut: those the list asks the
    // beginnings for. The list itself waits on for the next total one of them has, so the queue never holds more than one
    // entry for each list that stays.
    void grow(const Waiting& list) {
        std::int64_t next = kNever;
        bool asks = false;
        for (const int id : all_.into[static_cast<std::size_t>(list.state.place)])
            for (const PlaceState& state : states_before(all_, all_.move(id), list.state)) {
                if (failing_.begins_failing(id, list.list.get())) continue;
                const std::int64_t ticks = list.ticks + all_.move(id).ticks;
                const std::int64_t total = ticks + (options_.time_first_moves ? earliest_.begins(state, id) : earliest_.at(state));
                if (total >= kNever) {
                    later_ = later_ || earliest_.ever(state.place);
                    continue;
                }
                if (total > list.total) {
                    next = std::min(next, total);
                } else if (list.total - ticks < cut_) {
                    asks = true;
                } else if (!list.returned || total > list.grown_total || list.grown_total - ticks < list.grown_cut) {  // not made yet
                    queue_.push({list.total, ticks, serial_++, longer(id, list.list, ticks), state, false});
                }
            }
        if (asks) {
            next = std::min(next, list.total + 1);
            if (list.total > finished_total_) {
                std::vector<int> moves = moves_of(list.list);
                const auto [asked, fresh] = asked_.try_emplace({list.state, moves}, list.total);
                if (fresh || asked->second < list.total) asked->second = list.total, asking_.push_back({list.state, list.ticks, std::move(moves)});
            }
        }
        if (next < kNever) queue_.push({next, list.ticks, serial_++, list.list, list.state, true, list.total, cut_});
    }

    // A whole route from the player's own start: every clear way around its walls is tried at full strength before it is
    // given up. That solve is local, so a "no" means not proven, never impossible. It speaks for every route that only differs
    // in an opening of as many ticks to the same face that gets no farther there in any direction. `through`: the way it got
    // past the walls as an unfinished list, tried first: finding it again would cost its solves once more.
    Finish finish(const std::vector<int>& moves, std::int64_t ticks, const std::vector<ConstraintRow>& through) {
        if (services_.allowed && !services_.allowed(program_of(moves))) {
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

    // A whole route cut where it lands on an anchor, or on a face with a search of its own.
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
            const std::optional<FaceAfter> face = face_of(to);
            ticks += m.ticks;
            if (face && to.place != at.place && (all_.place(to.place).anchor > at.reached || run_.faces.count(*face))) {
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

    SearchRun& run_;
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

    std::int64_t limit_ = 0;  // on a whole route's ticks
    bool within_ = false;     // whether its lists are being judged
    bool done_ = false, busy_ = false;
    bool later_ = false;      // whether some list could go on within a greater one
    std::set<int> hits_;      // the moves that hit alone
    std::vector<bool> tried_alone_;  // by move
    std::set<std::vector<int>> kept_;  // the runs that failed before the moves for this limit were listed
    std::set<int> gained_;           // places with a new way to arrive since their lists were judged
    std::vector<double> fastest_;    // the arrivals they were judged with

    // The rows aimed at a face the last time, how many were solved for that (with those for the listing, the first time within a
    // limit), and the rows solved and the lists judged by then.
    std::int64_t rows_ = 0, last_solved_ = 0, solved_before_ = 0, judged_before_ = 0;
    bool rows_help_ = true;  // the last ones made the goal's tick later, or were the first within the limit
    std::priority_queue<Waiting> queue_;
    std::int64_t serial_ = 0;
    std::map<std::pair<PlaceState, std::vector<int>>, bool> judged_;  // whether each list judged stays
    std::set<std::vector<int>> whole_;                                // without beginnings_: those tried as a whole route
    std::map<std::vector<int>, std::vector<ConstraintRow>> ways_;    // of the clear lists that met something (RepairedList::way)

    struct Asking {  // a list of the newest total whose next move in front would begin before the cut
        PlaceState state;
        std::int64_t ticks;
        std::vector<int> moves;
    };
    std::optional<Beginnings> beginnings_;  // none: every list is made longer back to the start
    std::int64_t cut_ = 0, cut_before_ = 0;                  // of the newest total, and of the one before
    std::int64_t newest_total_ = -1, finished_total_ = -1;   // the greatest taken so far, and the last with every route tried
    std::vector<Asking> asking_;
    std::map<std::pair<PlaceState, std::vector<int>>, std::int64_t> asked_;  // by list: the last total it asked for
    std::vector<std::pair<PlaceState, std::int64_t>> staying_;               // the lists that stay: where they begin, their ticks
    std::int64_t list_solves_ = 0, beginning_solves_ = 0;                    // spent on judging lists; on beginnings and pairs

    struct Through {
        int place = 0;
        std::int64_t solves = 0;  // of the lists that go through it
    };
    std::map<FaceAfter, Through> through_;
    std::map<PlaceState, std::int64_t> begins_cost_;  // solves of the lists by where they begin
    std::int64_t asked_faces_at_ = -1;                // the last total before which this search solved to faces
    std::int64_t face_solves_ = 0;                    // what they have taken
    std::int64_t known_then_ = 0;                     // KnownTicks::raised when the earliest ticks were last brought up to date
    std::set<std::vector<int>> known_tried_;          // whole routes that begin with a known one
    // The openings of routes that failed at full strength, by the rest behind them and their ticks.
    std::map<std::pair<std::vector<int>, std::int64_t>, std::vector<Reach>> failed_;
    std::map<std::pair<std::vector<int>, bool>, std::optional<Reach>> reaches_;  // reach_of's
};

// The search to a face on the way: the same course up to there, with only the anchors before it.
struct FaceSearch {
    Scene scene;
    std::vector<std::string> anchors;
    PlaceMap map;
    MoveLister lister;
    BackwardEvents events;
    Search search;

    FaceSearch(SearchRun& run, const FaceAfter& face, std::int64_t from)
        : scene(to_face(run.scene, face.first)), anchors(up_to(run.anchors, face)), map(run.course_moves, anchors.back(), run.on_the_way.check),
          lister(run.course_moves, anchors, map, run.on_the_way.check), search(run, scene, map, lister, run.on_the_way, events, from) {}

private:
    static Scene to_face(Scene scene, const std::string& goal) {
        scene.goal_face = goal;
        return scene;
    }
    static std::vector<std::string> up_to(const std::vector<std::string>& all, const FaceAfter& face) {
        std::vector<std::string> out(all.begin(), all.begin() + face.second + 1);
        out.push_back(face.first);
        return out;
    }
};

std::int64_t SearchRun::face_solves() const {
    std::int64_t out = 0;
    for (const auto& [face, to] : faces) out += to->search.solves();
    return out;
}

void Search::solve_to_faces() {
    if (solves() < options_.before_faces) return;
    double all = 0;
    for (const auto& [state, cost] : begins_cost_) all += static_cast<double>(cost);
    std::vector<std::pair<std::int64_t, FaceAfter>> faces;
    for (const auto& [face, through] : through_) {
        const std::int64_t tick = earliest_.comes_down(through.place, face.second);
        if (tick >= kNever) continue;
        double back = 0;  // of the lists that reach back at least that far
        for (const auto& [state, cost] : begins_cost_)
            if (earliest_.at(state) <= tick) back += static_cast<double>(cost);
        if (back > kLeastBack * all && static_cast<double>(through.solves) >= kMostLists * back) faces.push_back({tick, face});
    }
    std::sort(faces.begin(), faces.end());
    for (const auto& [tick, face] : faces) {
        const std::int64_t left = solves() - face_solves_;
        if (left <= 0) break;
        const auto known = run_.faces.find(face);
        if (known != run_.faces.end() && (known->second->search.busy() || known->second->search.done())) continue;
        Search& to = (known != run_.faces.end() ? known : run_.faces.emplace(face, std::make_unique<FaceSearch>(run_, face, tick)).first)->second->search;
        // No route of the course goes over its goal before the end, so what its own search leaves out for that never counts. A
        // search to a face leaves out routes over that face, which the course's may take.
        if (run_.course == this) run_.known.raise(face.first, face.second, tick);
        const std::int64_t before = run_.face_solves();
        const auto taken = [&] { return run_.face_solves() - before; };
        to.go_on([&] { return taken() >= left; });
        face_solves_ += taken();
        run_.known.raise(face.first, face.second, to.fewest());
    }
}

void Search::try_known(const Waiting& list, const std::vector<int>& moves) {
    const std::optional<FaceAfter> face = face_of(list.state);
    const auto known = face ? run_.faces.find(*face) : run_.faces.end();
    if (known == run_.faces.end()) return;
    const Search& there = known->second->search;
    const std::optional<BackwardRoute>& route = there.so_far().route;
    if (!route || route->ticks + list.ticks != list.total) return;
    std::optional<std::vector<int>> whole = own_numbers(there.moves(), route->moves, list.state);
    if (!whole) return;
    whole->insert(whole->end(), moves.begin(), moves.end());
    if (known_tried_.insert(*whole).second) try_whole(*whole, moves, list.total);
}

std::optional<std::vector<int>> Search::own_numbers(const PlaceMoves& there, const std::vector<int>& moves, PlaceState state) const {
    std::vector<int> out;
    PlaceState at{all_.start, 0};
    for (const int id : moves) {
        const std::vector<int>& off = all_.out_of[static_cast<std::size_t>(at.place)];
        const auto own = std::find_if(off.begin(), off.end(), [&](int m) { return all_.move(m).made == there.move(id).made; });
        const std::optional<int> reached = own != off.end() ? anchor_after(all_, all_.move(*own), at.reached) : std::nullopt;
        if (!reached) return std::nullopt;
        out.push_back(*own);
        at = {all_.move(*own).to, *reached};
    }
    return at == state ? std::optional(std::move(out)) : std::nullopt;
}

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
    SearchRun run{scene, course_moves, anchors, options, services};
    run.on_the_way.allowed = nullptr;  // a route may be allowed though its beginning alone isn't
    Search course(run, scene, *map, lister, services, events);
    run.course = &course;
    BackwardResult out = course.run();
    out.setup_seconds += mapped;
    for (const auto& [face, to] : run.faces) {
        const BackwardResult& there = to->search.so_far();
        out.faces.push_back({face.first, face.second, to->search.fewest(), there.route.has_value(), to->search.solves()});
        out.setup_seconds += there.setup_seconds, out.repair_seconds += there.repair_seconds, out.full_strength_seconds += there.full_strength_seconds;
    }
    return out;
}

}  // namespace pkc::backward
