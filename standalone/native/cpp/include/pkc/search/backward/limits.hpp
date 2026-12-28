// What rules a list out, or puts it later in the queue, without a repair (docs/design/BACKWARD_SEARCH.md#limits). Each is a
// proof: none leaves out a list some route needs.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <queue>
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

// Faster than any player arrives anywhere.
inline constexpr double kFastest = .40;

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
// from each anchor on, from the fastest start anywhere on it, shortest first and without the scene, so no route is earlier.
// Only so many rows are made; whatever they haven't reached by then comes no sooner than where they stopped. So fewer rows
// make a tick too early, never too late.
class EarliestTicks {
public:
    EarliestTicks(const PlaceMoves& all, ListSolver& solver, ImpossibleRuns& impossible, std::function<void()> check);

    // Makes the rows anew, `rows` from each anchor and five times as many from the player's start: that start is one exact
    // place, so its rows reach far past the next anchor. Impossible runs found on the way leave out later rows.
    void make(std::int64_t rows);

    std::int64_t at(PlaceState state) const;
    // The earliest `move` can begin from `state`. Every route passes each anchor before it, so each anchor's rows give a tick
    // of their own: when they first saw the move begin or, if they never did, no sooner than where they stopped.
    std::int64_t begins(PlaceState state, int move);

    const std::map<PlaceState, std::int64_t>& states() const { return states_; }
    const std::vector<std::int64_t>& anchors() const { return anchors_; }  // no route visits it earlier; also in passing

private:
    struct Row;
    struct Source {  // what the rows from one anchor saw
        std::map<PlaceState, std::int64_t> states;
        std::map<std::pair<PlaceState, int>, std::int64_t> moves;  // by when they begin
        std::int64_t beyond = 0;                                   // where the rows stopped
    };
    void make_from(int source, std::int64_t rows);
    void look_beyond(int source, std::priority_queue<Row>& waiting, std::map<int, std::int64_t>& visited);
    void reach(PlaceState state, std::int64_t tick) {
        std::int64_t& at = states_[state];
        at = std::max(at, tick);
    }

    const PlaceMoves& all_;
    ListSolver& solver_;
    ImpossibleRuns& impossible_;
    std::function<void()> check_;
    std::vector<std::optional<int>> on_anchor_;  // the place on each anchor's face; none when no move gets there
    std::vector<Source> sources_;
    std::map<PlaceState, std::int64_t> states_;
    std::vector<std::int64_t> anchors_;
    std::map<std::pair<PlaceState, int>, std::int64_t> begins_;  // asked before
};

}  // namespace pkc::backward
