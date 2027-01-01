// Whether a list gets past the scene, by the solver's own repair loop (docs/design/BACKWARD_SEARCH.md#repairing-a-list).
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/search/backward/list.hpp"
#include "pkc/search/backward/moves.hpp"

namespace pkc::backward {

// Only `hits` drops a list. `undecided`: the tries ran out, a check failed for another reason than a hit, or the moves don't
// compose, so nobody knows.
enum class Verdict { clear, hits, undecided };

struct RepairedList {
    Verdict verdict = Verdict::hits;
    std::optional<Path> path;  // the clear one
    std::vector<ConstraintRow> way;  // the rows the repair ended with for it, their ticks counted back from the list's end
    std::int64_t checks = 0;  // scene checks
    std::int64_t waited = 0;  // wall hits in the first jump left to the move in front of it
    int tries = 0;            // solves, of ListRepair::tries
    std::set<std::int64_t> short_ticks;  // with ListRepair::proof: the list's ticks that were short on some way (FullPath::short_ticks)
    // Why it is undecided: out_of_tries, moves_dont_compose, or the SceneCheckReason of the check that failed, on that tick of the
    // list (-1: the one in front). Empty when it isn't.
    std::string undecided_by;
    std::optional<std::int64_t> undecided_at;
};

// The repairs that ended undecided and what they cost, for the report: by why, and by their moves without wall hits and weaker presses.
class UndecidedRepairs {
public:
    struct Cost {
        std::int64_t repairs = 0, solves = 0;
        std::optional<std::int64_t> tick;  // the first one's RepairedList::undecided_at
        // The lists judged later that have the moves of one of these repairs in them, and the solves that took. No more than following
        // them cost, as some would have been judged anyway.
        std::int64_t lists = 0, list_solves = 0;
        void add(const Cost& o);
    };
    using By = std::pair<std::string, std::vector<int>>;

    // Counts a repair of `moves`, if it ended undecided.
    void add(const PlaceMoves& all, const std::vector<int>& moves, const RepairedList& repaired);
    void add(const UndecidedRepairs& others);
    // Those with a repair so far whose moves, with the same hits and presses, are in the list in a row. They stay where they are.
    std::vector<Cost*> in(const std::vector<int>& list);
    const std::map<By, Cost>& all() const { return all_; }

private:
    std::map<By, Cost> all_;
    std::map<int, std::map<std::vector<int>, std::set<By>>> runs_;  // by the first move, as repaired
};

// A clear path solved at full strength within the rows its repair ended with, by the program's states; none when that fails.
using FullStrength = std::function<std::optional<Path>(const Path& relaxed, const std::vector<ConstraintRow>& rows)>;

struct ListRepair {
    std::vector<int> moves;
    Begin begin;
    const Arrival* arrival = nullptr;  // set: only this one of the place it begins on
    // Solves before the list counts as undecided. That costs more than settling it: an undecided list is made longer, and an
    // undecided move is in many lists.
    int tries = 5000;
    bool unfinished = false;  // moves come in front of the list, and may settle a wall hit in its first jump
    FullStrength at_full_strength;  // set: a clear path counts only when it is also clear at full strength
    // Set: every path is one at full strength, by this proof. So `hits` says that no way past the walls has one. Where the proof is
    // undecided any path goes on.
    PushProof proof;
    // RepairedList::way of the list without its first move. The repair begins with it, and again without it when that gives
    // no clear path within `way_tries` solves per arrival: the new move may need another way round.
    std::vector<ConstraintRow> way;
    int way_tries = 3;
    // What ListSolver::possible just gave for these moves and this begin, with `arrival` unset: not solved for again. No way to
    // arrive may be added in between.
    std::vector<std::optional<Path>> first_paths;
    // For tests: told at each hit what the path was held to so far and the ways past it, by the list's states (-1: where the
    // tick in front starts).
    std::function<void(const Arrival& arrival, const std::vector<Limit>& held, const std::vector<std::vector<Limit>>& ways)> observe_ways;
};

// Repairs the list from each arrival until one gives a clear path. Every hit is repaired alike, missing floor too: the ways
// past are the sides of what was hit at that tick, and those that move the path least are solved first. `check`, asked before
// each solve, throws a Timeout when the run is out of time or cancelled; it passes through, never a verdict.
RepairedList repair_list(const Scene& scene, const PlaceMoves& all, ListSolver& solver, const ListRepair& list,
                         const std::function<void()>& check);

}  // namespace pkc::backward
