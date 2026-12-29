// What rules a list out, or puts it later in the queue, without a repair (docs/design/BACKWARD_SEARCH.md#limits). Each is a
// proof: none leaves out a list some route needs.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "pkc/scene/scene.hpp"
#include "pkc/search/backward/list.hpp"
#include "pkc/search/backward/moves.hpp"

namespace pkc::backward {

// A list as a move put to a shorter one, which many share.
struct MoveList {
    int move = -1;  // -1: the empty list
    std::shared_ptr<const MoveList> rest;
    std::int64_t ticks = 0;  // of all its moves
};
using MoveListPtr = std::shared_ptr<const MoveList>;
MoveListPtr longer(int move, const MoveListPtr& rest, std::int64_t ticks);
std::vector<int> moves_of(const MoveListPtr& list);

// The moves that always hit even alone, from the fastest start anywhere on their place and past any side of a wall. One
// whose repair is undecided isn't among them.
std::set<int> moves_that_hit_alone(const Scene& scene, const PlaceMoves& all, ListSolver& solver, const std::function<void()>& check);

// The most speed a player can arrive with on each place: no more than the fastest move onto it gives, started no faster than
// the place before allows. Moves `without` are left out.
std::vector<double> fastest_arrivals(const PlaceMoves& all, const std::set<int>& without, const std::function<void()>& check);

// The shortest runs of moves found impossible from the fastest arrival on their place, whatever comes before and after.
class ImpossibleRuns {
public:
    // `known` are single moves ruled out already. `learns` false: nothing more is remembered.
    ImpossibleRuns(const PlaceMoves& all, ListSolver& solver, std::vector<double> fastest, std::set<int> known, bool learns = true)
        : all_(all), solver_(solver), fastest_(std::move(fastest)), known_(std::move(known)), learns_(learns) {}

    // Remembers the shortest impossible run a list found impossible begins with, or ends with.
    void learn_beginning(const std::vector<int>& moves) { learn(moves, true); }
    void learn_ending(const std::vector<int>& moves) { learn(moves, false); }
    // Whether `move` put in front of `list` (a list, first move first) begins with one. Shorter ones were looked for before.
    bool begins_impossible(int move, const MoveList* list) const { return holds(move, list, true); }
    // Whether `move` put behind `list` (a list, last move first) ends with one.
    bool ends_impossible(int move, const MoveList* list) const { return holds(move, list, false); }

    double fastest(int place) const { return fastest_[static_cast<std::size_t>(place)]; }
    const std::set<int>& known() const { return known_; }
    const std::set<std::vector<int>>& runs() const { return runs_; }

private:
    void learn(const std::vector<int>& moves, bool beginning);
    bool holds(int move, const MoveList* list, bool in_front) const;

    const PlaceMoves& all_;
    ListSolver& solver_;
    std::vector<double> fastest_;
    std::set<int> known_;
    std::set<std::vector<int>> runs_;
    bool learns_;
};

// No route gets there.
inline constexpr std::int64_t kNever = 1000000;

// The earliest tick a route can reach each place and begin each move. Rows of moves are made from the player's own start and
// from each anchor on, from the fastest start anywhere on it, without the scene, so no route is earlier. They are aimed at one
// face after another: the row that could get there soonest is made longer first. Only so many are made; whatever they haven't
// reached by then comes no sooner than from where they stopped, every further move taking its own ticks. So fewer rows make a
// tick too early, never too late, wherever they were aimed.
class EarliestTicks {
public:
    EarliestTicks(const PlaceMoves& all, ListSolver& solver, ImpossibleRuns& impossible, std::function<void()> check);

    // Adds rows to those made before: from each anchor at most `rows` aimed at each face behind it. Impossible runs found on
    // the way leave out later rows.
    void make(std::int64_t rows);
    std::int64_t solved() const { return solved_; }  // rows, all together

    std::int64_t at(PlaceState state) const;
    std::int64_t begins(PlaceState state, int move) const;  // the earliest `move` can begin from `state`

    const std::vector<std::int64_t>& anchors() const { return anchors_; }  // no route visits it earlier; also in passing

private:
    // A move from one state to the next, both by their number.
    struct Step {
        int move, from, to;
        std::int64_t ticks;
    };
    struct Row {
        MoveListPtr moves;           // last first; none: standing on the anchor
        std::optional<ListEnd> end;  // none: anywhere on the anchor
    };
    // The rows from one anchor. Ticks count from the earliest visit to it.
    struct Source {
        std::vector<std::map<std::int64_t, std::vector<Row>>> rows;  // by the state they end in and their ticks
        std::vector<std::map<std::int64_t, std::size_t>> tried;      // by step: how many of those it was put behind
        std::vector<std::int64_t> begun;                             // by step: the earliest it was possible behind one
        std::vector<std::int64_t> beyond;                            // by state: the earliest by way of rows not made yet
    };

    void find_steps();
    void begin_on(int anchor);
    void aim(Source& source, int anchor, int target, std::int64_t most);
    bool try_step(Source& source, int anchor, int step, std::int64_t tick);
    std::int64_t waiting(const Source& source, int step) const;  // the least ticks of a row the step wasn't put behind yet
    void look_beyond(Source& source) const;
    void combine(int sources);
    int number_of(PlaceState state) const;  // -1: no route gets there

    const PlaceMoves& all_;
    ListSolver& solver_;
    ImpossibleRuns& impossible_;
    std::function<void()> check_;
    std::vector<PlaceState> states_;  // each one the moves lead to
    std::map<PlaceState, int> numbers_;
    std::vector<Step> steps_;                       // state by state, by their moves
    std::vector<std::vector<int>> leaving_, into_;  // steps, by state
    std::vector<Source> sources_;                   // by anchor
    std::vector<std::int64_t> earliest_, begins_;   // by state, by step: from all anchors together
    std::vector<std::int64_t> anchors_;
    std::int64_t solved_ = 0;
};

}  // namespace pkc::backward
