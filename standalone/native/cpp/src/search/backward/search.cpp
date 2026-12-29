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

namespace pkc::backward {
namespace {

// EarliestTicks gets more rows, this many times those of the last time, once the lists judged since then cost as much as that
// would: a list costs about as much as this many rows (19 on Real11, 70 to 110 where many lists always hit). Too many rows
// cost more than too few: the last batch is the largest and rules out the fewest lists.
constexpr std::int64_t kMoreRows = 4, kRowsPerList = 20;
constexpr int kListTries = 5000;  // an undecided list is made longer, which costs more than settling it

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
        const PlaceState goal{all_.goal, static_cast<int>(all_.anchors.size()) - 1};
        start_over(goal);
        while (!queue_.empty() && !out_.route) {
            services_.check();
            if (wants_more_rows()) {
                make_rows(kMoreRows * rows_);
                start_over(goal);
            }
            const Waiting next = queue_.top();
            queue_.pop();
            out_.total = next.total;
            const std::vector<int> moves = moves_of(next.list);
            const auto [stays, fresh] = judged_.try_emplace({next.state, moves}, moves.empty());
            if (fresh && !moves.empty()) stays->second = judge(next, moves);
            if (stays->second && !out_.route) grow(next);
        }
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
    // From the goal again: the earliest ticks are later now. What became of each list holds, as it never depends on them.
    void start_over(PlaceState goal) {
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
        if (list.state == PlaceState{all_.start, 0} && solver_.possible(moves, players_begin(all_))) {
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

    // Queues every list one move longer of this total. The list itself waits on for the next total one of them has, so the
    // queue never holds more than one entry for each list that stays.
    void grow(const Waiting& list) {
        std::int64_t next = kNever;
        for (const int id : all_.into[static_cast<std::size_t>(list.state.place)])
            for (const PlaceState& state : states_before(all_, all_.move(id), list.state)) {
                if (impossible_->begins_impossible(id, list.list.get())) continue;
                const std::int64_t ticks = list.ticks + all_.move(id).ticks;
                const std::int64_t total = ticks + (options_.time_first_moves ? earliest_->begins(state, id) : earliest_->at(state));
                if (total >= kNever) continue;
                if (total > list.total) next = std::min(next, total);
                if (total > list.total || (list.returned && total < list.total)) continue;
                queue_.push({list.total, ticks, serial_++, longer(id, list.list, ticks), state, false});
            }
        if (next < kNever) queue_.push({next, list.ticks, serial_++, list.list, list.state, true});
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
