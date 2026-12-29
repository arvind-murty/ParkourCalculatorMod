// The backward search's loop: lists by their least total, and whole routes at full strength.
#include "pkc/search/backward/search.hpp"

#include <algorithm>
#include <map>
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
constexpr int kListTries = 5000;  // an undecided list is made longer, which costs more than settling it

// The cut where lists and beginnings meet goes later while the beginnings cost less than half the lists (solves_left). At most
// so many ticks a total: on the first totals few lists ask for a beginning, so a late cut looks cheap and isn't. It looks a
// few ticks past one with too many pairs, as the next may have fewer, and goes back in steps when it was too late.
constexpr std::int64_t kCutLater = 10, kCutAhead = 3, kCutBack = 3;
constexpr std::size_t kAskAtOnce = 50;   // lists whose beginnings are looked for together
constexpr std::int64_t kLeastPart = 5;  // they get this part of the free solves also when the beginnings cost too much already

enum class Finish { works, not_proven, hits, undecided, not_allowed };

// Adds a scope's seconds.
struct Timer {
    double& seconds;
    const double started = seconds_now();
    ~Timer() { seconds += seconds_now() - started; }
};

class Search {
public:
    Search(const Scene& scene, PlaceMoves all, const BackwardOptions& options, const BackwardServices& services, const BackwardEvents& events)
        : scene_(scene), options_(options), services_(services), events_(events), all_(std::move(all)), solver_(scene_, all_) {
        out_.by_place.resize(all_.places.size());
    }

    BackwardResult run() {
        try {
            set_up();
            search();
            out_.ending.termination = out_.route ? Termination::first_feasible : Termination::search_exhausted;
        } catch (const Timeout& stopped) {
            out_.ending = {stopped.termination, stopped.message};
        }
        if (earliest_) out_.earliest = earliest_->anchors();
        out_.counts.solves = solver_.solves();
        out_.moves = std::move(all_);
        return std::move(out_);
    }

private:
    struct Waiting {  // a list to judge and to put moves in front of
        std::int64_t total, ticks, serial;
        MoveListPtr list;
        PlaceState state;  // where it begins
        bool returned;     // back for the longer lists of a greater total
        std::int64_t grown_total = 0, grown_cut = 0;  // when it was made longer the last time
        // Least total first, then the longest: nearest the start.
        bool operator<(const Waiting& o) const { return std::make_tuple(total, -ticks, serial) > std::make_tuple(o.total, -o.ticks, o.serial); }
    };

    void set_up() {
        const Timer timer{out_.setup_seconds};
        std::set<int> hits;
        if (options_.drop_moves_that_hit_alone) hits = moves_that_hit_alone(scene_, all_, solver_, services_.before_solve);
        out_.counts.moves_that_hit_alone = static_cast<std::int64_t>(hits.size());
        std::vector<double> fastest(all_.places.size(), kFastest);
        if (options_.lower_arrivals) fastest = fastest_arrivals(all_, hits, services_.check);
        impossible_.emplace(all_, solver_, std::move(fastest), std::move(hits), options_.learn_impossible);
        earliest_.emplace(all_, solver_, *impossible_, services_.check);
        make_rows(options_.first_rows);
    }

    void search() {
        start_over();
        if (options_.meet_beginnings) {
            beginnings_.emplace(all_, solver_, impossible_->known(), *earliest_, services_.check);
            cut_ = 1;
        }
        while ((!queue_.empty() || !asking_.empty()) && !out_.route) {
            services_.check();
            if (beginnings_) meet();
            if (out_.route || queue_.empty()) continue;
            if (wants_more_rows()) {
                make_rows(kMoreRows * rows_);
                start_over();
            }
            Waiting next = queue_.top();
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
                list_solves_ += solver_.solves() - before;
            }
            if (fresh && stays->second) staying_.push_back({next.state, next.ticks});
            if (stays->second && !out_.route) grow(next);
        }
    }

    // Every route of a total has one move that begins before the total's cut and ends at it or later. The lists of that total
    // stop there and ask for the beginnings that end with such a move where and when they begin; each pair is a whole route
    // of exactly that total. The cut is chosen anew at the start of a total, once every route of the one before was tried.
    void meet() {
        const bool total_done = queue_.empty() || queue_.top().total > newest_total_;
        if (!asking_.empty() && (total_done || asking_.size() >= kAskAtOnce)) pair_up();
        if (out_.route || queue_.empty() || queue_.top().total <= newest_total_) return;
        finished_total_ = newest_total_;
        newest_total_ = queue_.top().total;
        choose_cut();
        // A list waits for the next total one of its longer lists has, or that it asks at. When the cut went on by more ticks
        // than the total, longer lists made before can begin before the cut now, so lists have to ask that aren't due yet.
        if (cut_ - cut_before_ > newest_total_ - finished_total_) start_over();
    }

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
        ++out_.counts.pairs;
        if (!solver_.possible(moves, players_begin(all_))) return;
        if (options_.repair_lists) {
            // First as an unfinished list, which settles most of them: past the sides of walls, and any path will do.
            ListRepair wanted;
            wanted.moves = moves;
            wanted.begin = players_begin(all_);
            wanted.unfinished = true;
            wanted.tries = kListTries;
            if (const auto way = ways_.find(list); way != ways_.end()) wanted.way = way->second;
            if (repair(wanted).verdict == Verdict::hits) {
                ++out_.counts.routes_that_hit;
                return;
            }
        }
        const Finish end = finish(moves, newest_total_);
        if (events_.judged) events_.judged({all_.start, 0}, newest_total_, newest_total_, moves, "whole " + std::to_string(static_cast<int>(end)), nullptr);
    }

    void make_rows(std::int64_t rows) {
        rows_ = rows;
        judged_before_ = out_.counts.taken;
        const std::int64_t solved = earliest_->solved();
        earliest_->make(rows);
        last_solved_ = earliest_->solved() - solved;
        if (events_.made_rows) events_.made_rows(*earliest_, *impossible_, rows);
    }
    // It counts work, not time, so runs repeat exactly. No row left to solve the last time: more would change nothing.
    bool wants_more_rows() const {
        return last_solved_ && kMoreRows * rows_ <= options_.most_rows && (out_.counts.taken - judged_before_) * kRowsPerList >= kMoreRows * last_solved_;
    }
    // From the goal again: the earliest ticks are later now, or the cut is elsewhere. What became of each list holds, as it
    // depends on neither.
    void start_over() {
        const PlaceState goal{all_.goal, static_cast<int>(all_.anchors.size()) - 1};
        queue_ = {};
        queue_.push({earliest_->at(goal), 0, serial_++, std::make_shared<const MoveList>(), goal, false});
    }

    // Whether the list stays, for longer ones. Sets the answer when it is a whole route that works.
    bool judge(const Waiting& list, const std::vector<int>& moves) {
        ++out_.counts.taken;
        PlaceCounts& here = out_.by_place[static_cast<std::size_t>(list.state.place)];
        const auto say = [&](const std::string& verdict, const RepairedList* repair = nullptr) {
            if (events_.judged) events_.judged(list.state, list.total, list.ticks, moves, verdict, repair);
        };
        if (!beginnings_ && list.state == PlaceState{all_.start, 0} && solver_.possible(moves, players_begin(all_))) {
            const Finish end = finish(moves, list.ticks);
            say("whole " + std::to_string(static_cast<int>(end)));
            if (end == Finish::works) return true;
        }
        if (impossible_->begins_impossible(moves.front(), list.list->rest.get())) {  // learned since it was queued
            ++out_.counts.known_impossible, ++here.impossible;
            say("known");
            return false;
        }
        const Begin begin{list.state.place, impossible_->fastest(list.state.place)};
        if (!solver_.possible(moves, begin)) {
            ++out_.counts.impossible, ++here.impossible;
            say("impossible");
            impossible_->learn_beginning(moves);
            return false;
        }
        if (!options_.repair_lists) return true;
        ListRepair wanted;
        wanted.moves = moves;
        wanted.begin = begin;
        wanted.unfinished = true;
        wanted.tries = kListTries;
        if (const auto shorter = ways_.find({moves.begin() + 1, moves.end()}); shorter != ways_.end()) wanted.way = shorter->second;
        RepairedList repaired = repair(wanted);
        if (!repaired.way.empty()) ways_[moves] = std::move(repaired.way);
        say(repaired.verdict == Verdict::clear ? "clear" : repaired.verdict == Verdict::hits ? "hits" : "undecided", &repaired);
        if (repaired.verdict == Verdict::clear) ++here.clear;
        if (repaired.verdict == Verdict::undecided) ++out_.counts.undecided, ++here.undecided;
        if (repaired.verdict != Verdict::hits) return true;
        ++out_.counts.hits, ++here.hits;
        return false;
    }

    RepairedList repair(const ListRepair& wanted) {
        const Timer timer{out_.repair_seconds};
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
                if (impossible_->begins_impossible(id, list.list.get())) continue;
                const std::int64_t ticks = list.ticks + all_.move(id).ticks;
                const std::int64_t total = ticks + (options_.time_first_moves ? earliest_->begins(state, id) : earliest_->at(state));
                if (total >= kNever) continue;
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
    // given up. That solve is local, so a "no" means not proven, never impossible.
    Finish finish(const std::vector<int>& moves, std::int64_t ticks) {
        if (services_.allowed && !services_.allowed(program_of(moves))) {
            ++out_.counts.routes_not_allowed;
            return Finish::not_allowed;
        }
        std::optional<BackwardRoute> solved;  // the last one
        int ways = 0;
        ListRepair wanted;
        wanted.moves = moves;
        wanted.begin = players_begin(all_);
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
        for (const int id : moves) out = append_choice(out, *all_.move(id).choice).value();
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
    PlaceMoves all_;
    ListSolver solver_;
    std::optional<ImpossibleRuns> impossible_;
    std::optional<EarliestTicks> earliest_;

    // The rows aimed at a face the last time, how many were solved then, and the lists judged before.
    std::int64_t rows_ = 0, last_solved_ = 0, judged_before_ = 0;
    std::priority_queue<Waiting> queue_;
    std::int64_t serial_ = 0;
    std::map<std::pair<PlaceState, std::vector<int>>, bool> judged_;  // whether each list judged stays
    std::map<std::vector<int>, std::vector<ConstraintRow>> ways_;     // of the clear lists that met something (RepairedList::way)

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
};

}  // namespace

BackwardResult search_backward(const Scene& scene, const std::vector<std::string>& anchors, const BackwardOptions& options,
                               const BackwardServices& services, const BackwardEvents& events) {
    const double started = seconds_now();
    PlaceMoves all;
    try {
        all = place_moves(scene, anchors, services.check);
    } catch (const Timeout& stopped) {
        BackwardResult out;
        out.ending = {stopped.termination, stopped.message};
        out.setup_seconds = seconds_now() - started;
        return out;
    }
    const double listed = seconds_now() - started;
    BackwardResult out = Search(scene, std::move(all), options, services, events).run();
    out.setup_seconds += listed;
    return out;
}

}  // namespace pkc::backward
