// The rows of moves from the player's own start that lists meet (docs/design/BACKWARD_SEARCH.md#meeting-in-the-middle).
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

#include "pkc/search/backward/limits.hpp"
#include "pkc/search/backward/list.hpp"
#include "pkc/search/backward/moves.hpp"

namespace pkc::backward {

// Beginnings are made only as far as a request can still use them. A request asks who can be on a place at a tick, the one a
// list begins on, by a move that begins before the cut and so ends at it or later. The rows are one tree, each solved at most
// once, from the exact start and without the scene.
class Beginnings {
public:
    // Moves `without` are left out. They may change and places may get their moves between one total and the next, once the
    // requests are forgotten: a row that can't go on for now waits, and none is lost. `check` is asked before each solve and
    // each new request, and may throw.
    Beginnings(const PlaceMoves& all, ListSolver& solver, const std::set<int>& without, const EarliestTicks& earliest,
               std::function<void()> check);

    struct Request {
        PlaceState state;
        std::int64_t tick = 0;
    };
    // A row that can still be of use to this request may be made longer from now on. Many lists ask for the same: only the
    // first time takes any work.
    void ask(const Request& request, std::int64_t cut);
    // No row is of use any more until something is asked again. The rows made are kept.
    void forget_requests();
    // Makes every row of use longer. False when that takes more than `most` solves: some may be missing then.
    bool make(std::int64_t most);

    // The rows that answer a request, but for those known to be impossible. Complete once `make` returned true.
    std::vector<int> answers(const Request& request, std::int64_t cut) const;
    bool possible(int row);
    std::vector<int> moves(int row) const;  // first move first

    std::int64_t solved() const { return solved_; }

private:
    struct Row {
        int before, move;  // the row it makes longer (-1: none, the player's start) and by which move
        std::int64_t ticks;
        PlaceState at;
        enum class Solved { no, possible, impossible } solved = Solved::no;
    };
    const Row& row(int number) const { return rows_[static_cast<std::size_t>(number)]; }
    void add(Row row);

    const PlaceMoves& all_;
    ListSolver& solver_;
    const std::set<int>& without_;
    const EarliestTicks& earliest_;
    std::function<void()> check_;
    std::vector<Row> rows_;
    std::map<std::pair<PlaceState, std::int64_t>, std::vector<int>> ending_;  // rows by where and when they end
    std::set<std::tuple<PlaceState, std::int64_t, std::int64_t>> asked_;  // each request's state, tick and cut
    std::map<PlaceState, std::int64_t> useful_;     // the last tick at which a row that ends there is of use
    std::map<PlaceState, std::vector<int>> waiting_;  // rows not made longer yet, of no use so far
    std::vector<int> next_;                           // rows to make longer
    std::int64_t solved_ = 0;
};

}  // namespace pkc::backward
