// What rules a list out without a repair, or says how soon it can begin (docs/design/BACKWARD_SEARCH.md#limits). None leaves
// out a list some route needs, as long as what a repair found to always hit does.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "pkc/scene/scene.hpp"
#include "pkc/search/backward/list.hpp"
#include "pkc/search/backward/list_repair.hpp"
#include "pkc/search/backward/moves.hpp"

namespace pkc::backward {

class WallHits;

// A list as a move put to a shorter one, which many share.
struct MoveList {
    int move = -1;  // -1: the empty list
    std::shared_ptr<const MoveList> rest;
    std::int64_t ticks = 0;  // of all its moves
};
using MoveListPtr = std::shared_ptr<const MoveList>;
MoveListPtr longer(int move, const MoveListPtr& rest, std::int64_t ticks);
std::vector<int> moves_of(const MoveListPtr& list);
// The list with its move number `at` put in for another of as many ticks.
MoveListPtr replaced(const MoveListPtr& list, std::size_t at, int with);
// Of trees of lists by their moves: the way on from a node by a move.
inline std::uint64_t tree_key(int node, int move) { return static_cast<std::uint64_t>(node) << 32 | static_cast<std::uint32_t>(move); }

// What moves gave when they were tried alone. It holds for the way the player arrived, so a place that gains one asks for that
// one only.
class TriedAlone {
public:
    std::optional<Verdict> of(int move, const Arrival& arrival) const;
    void add(int move, const Arrival& arrival, Verdict verdict, int tries);
    int tries_left(int move) const;  // ListRepair::tries for all of its ways to arrive together
    UndecidedByReason undecided;     // of those repairs

private:
    struct Tried {
        int tries = 0;
        std::map<int, Verdict> verdicts;  // by Arrival::number
    };
    std::map<int, Tried> moves_;
};

// Those of `moves` that always hit even alone, from the fastest start anywhere on their place and past any side of a wall. One
// whose repair is undecided isn't among them. `tried` is asked first and told after.
std::set<int> moves_that_hit_alone(const Scene& scene, const PlaceMoves& all, const std::vector<int>& moves, ListSolver& solver,
                                   const std::function<void()>& check, TriedAlone& tried);

// The most speed moves left in one direction, by all a solve for it knows. So an answer holds for good, whatever is listed later.
struct SolvedSpeeds {
    // The move, the direction, the start speed, and of the way to arrive what its tick keeps, where it starts and where it ends.
    using Question = std::tuple<int, double, double, double, Rect, Rect>;
    std::map<Question, std::optional<double>> most;  // -1: impossible; none: undecided
};

// The most speed a player can arrive with on each place: no more than the fastest move onto it gives, started no faster than
// the place before allows. Moves `without` are left out. `solved` is asked first and told after.
std::vector<double> fastest_arrivals(const PlaceMoves& all, const std::set<int>& without, const std::function<void()>& check, SolvedSpeeds& solved);

// How many of a failing list's first moves already fail, by halving, as a longer beginning is no easier. `fails` is asked about
// shorter ones than the list only.
std::size_t shortest_beginning(const std::vector<int>& moves, const std::function<bool(const std::vector<int>&)>& fails);

// The shortest runs of moves found to fail from every way to arrive on their place, whatever comes before and after: impossible,
// or always hitting. They hold until that place gains a way to arrive or a faster one.
class FailingRuns {
public:
    // `learns` false: only the moves ruled out are known.
    FailingRuns(const PlaceMoves& all, ListSolver& solver, bool learns = true) : all_(all), solver_(solver), learns_(learns) {}

    // Forgets every run, which hold for the arrivals they were learned with: the most speed on each place from now on (kFastest
    // on the others), and the single moves ruled out.
    void start_over(std::vector<double> fastest, const std::set<int>& known);
    // Forgets the runs and the moves ruled out that begin on these places: there is a new way to arrive there.
    void forget(const std::set<int>& places);
    void rule_out(int move);

    // Remembers the shortest_beginning of a failing list, and gives its length.
    std::size_t learn_beginning(const std::vector<int>& moves, const std::function<bool(const std::vector<int>&)>& fails);
    // Remembers the shortest impossible run a row found impossible ends with.
    void learn_ending(const std::vector<int>& moves);
    void add(const std::vector<int>& run);  // known to fail
    // The length of the shortest one `move` put in front of `list` (a list, first move first) begins with; 0: none. A run that
    // begins later in the list is looked for before.
    std::size_t begins_failing(int move, const MoveList* list) const { return holds(move, list, true); }
    // Of the shortest one `move` put behind `list` (a list, last move first) ends with.
    std::size_t ends_failing(int move, const MoveList* list) const { return holds(move, list, false); }

    double fastest(int place) const { return static_cast<std::size_t>(place) < fastest_.size() ? fastest_[static_cast<std::size_t>(place)] : kFastest; }
    bool known(int move) const { return static_cast<std::size_t>(move) < known_.size() && known_[static_cast<std::size_t>(move)]; }
    const std::set<std::vector<int>>& runs() const { return runs_; }

private:
    std::size_t holds(int move, const MoveList* list, bool in_front) const;

    const PlaceMoves& all_;
    ListSolver& solver_;
    std::vector<double> fastest_;
    std::vector<bool> known_;  // by move
    std::set<std::vector<int>> runs_;
    // The least speed a row's ending was found possible from. It holds for good: more speed or another way to arrive takes no
    // path away.
    std::map<std::vector<int>, double> possible_;
    // The runs as two trees, by their moves from the front and from the back, as they are looked for with every move a list
    // could get: a look ends at the first move no run goes on with. A forgotten run's nodes stay, without its mark.
    struct Trees {
        std::unordered_map<std::uint64_t, int> next;  // by node and move; nodes 0 and 1 are the roots
        std::vector<bool> ends{false, false};         // by node: whether a run ends there
        void mark(const std::vector<int>& run, bool known);
    } trees_;
    bool learns_;
};

// The earliest tick a route can reach each place and begin each move. Rows of moves are made from the player's own start and
// from each anchor on, from the fastest start anywhere on it, without the scene, so no route is earlier. They are aimed at one
// face after another: the row that could get there soonest is made longer first. Only so many are made; whatever they haven't
// reached by then comes no sooner than from where they stopped, every further move taking its own ticks. So fewer rows make a
// tick too early, never too late, wherever they were aimed.
//
// Only routes of at most `limit` ticks count. What can't be on one, with the fewest ticks from there to the goal
// (Place::to_go), comes at kNever, and no row is made for it. The list of moves may grow: take a route within the limit and
// its first place whose moves aren't listed. The route's beginning is among the rows or past them, so the tick known for that
// place is no later than the route's, and with its ticks to go it is within the limit. So once no such place is within it,
// every route within the limit has all its moves listed.
class EarliestTicks {
public:
    // The moves in `all` so far are known. `impossible` may change between two calls of `make`. `hits_alone` is asked about a
    // move each time a possible row would go through it. One that hits is ruled out in `impossible`, and the row isn't kept: it
    // would make ticks too early. Without it no move is asked about. `hits`: a row that is impossible goes on with each planned wall
    // hit that makes it possible, so ticks hold for routes with such hits too.
    EarliestTicks(const PlaceMoves& all, ListSolver& solver, FailingRuns& impossible, std::function<void()> check,
                  std::function<bool(int move)> hits_alone = {}, WallHits* hits = nullptr);

    void limit(std::int64_t ticks);  // kNever - 1 at first: every route
    // The moves off `place` are listed now.
    void listed(int place);
    // There is a new way to arrive on these places, or the fastest one is another: the rows from an anchor that begin there are
    // made again. Those from the player's own start stay for good.
    void arrives_anew(const std::set<int>& places);
    // Adds rows to those made before: from each anchor at most `rows` aimed at each face behind it since the last limit, and at
    // each place whose moves aren't listed. Impossible runs found on the way leave out later rows.
    void make(std::int64_t rows);
    std::int64_t solved() const { return solved_; }  // rows, all together

    std::int64_t at(PlaceState state) const;
    std::int64_t at(int place) const;                       // whatever was reached by then
    std::int64_t begins(PlaceState state, int move) const;  // the earliest `move` can begin from `state`
    std::vector<bool> moves_within() const;                 // by move: whether a route within the limit may have it
    bool ever(int place) const;  // whether moves not ruled out lead there at all, however many ticks they take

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
        std::vector<std::int64_t> aimed;                             // by state: the rows made for it since the last limit
        std::set<std::size_t> passed;                                // which of PlaceMoves::passing it has a row for
    };

    Source no_rows() const;
    int number(PlaceState state);  // of a state, a new one if it has none
    void add_steps(int state);     // the moves off its place
    void begin_on(int anchor);
    void aim(Source& source, int anchor, int target, std::int64_t most);
    bool try_step(Source& source, int anchor, int step, std::int64_t tick);
    // Whether a row from an anchor is possible, its last move first, `before` where the row without that one ends, if known. It is
    // added to the rows of `state`, an impossible one with each hit that makes it possible.
    bool add_row(Source& source, int anchor, int state, const MoveListPtr& row, const std::optional<ListEnd>& before);
    bool ruled_out_now(int move);  // asks `hits_alone_`
    // The least ticks of a row the step wasn't put behind yet; kNever past the limit.
    std::int64_t waiting(const Source& source, int anchor, int step) const;
    // Whether the step may be on a route within the limit when it begins at `tick`, counted from the anchor's visit.
    bool within(int anchor, int step, std::int64_t tick) const;
    void look_beyond(Source& source, int anchor) const;
    void combine(int sources);
    int number_of(PlaceState state) const;  // -1: no route gets there

    const PlaceMoves& all_;
    ListSolver& solver_;
    FailingRuns& failing_;
    std::function<void()> check_;
    std::function<bool(int)> hits_alone_;
    WallHits* hits_;
    std::vector<PlaceState> states_;  // each one the moves lead to
    std::map<PlaceState, int> numbers_;
    std::vector<std::vector<int>> states_on_;       // by place
    std::vector<bool> listed_;                      // by place
    std::vector<Step> steps_;
    std::vector<std::vector<int>> leaving_, into_;  // steps, by state; those leaving one in the order of their moves
    std::vector<Source> sources_;                   // by anchor
    std::vector<std::int64_t> earliest_, begins_;   // by state, by step: from all anchors together
    std::vector<std::int64_t> anchors_;
    std::int64_t limit_ = kNever - 1, solved_ = 0;
};

// Why lists can't begin sooner. Once everything in front of a list has failed, no list of its state that begins with the same
// few moves can begin before some tick either: as many moves as those failures needed, often none. As sure as they are: "always
// hits" and a whole route that fails at full strength are no proof.
class Reasons {
public:
    // `first_moves` false: the earliest ticks count for places only, not for the moves off them.
    Reasons(const PlaceMoves& all, const EarliestTicks& earliest, bool first_moves = true)
        : all_(all), earliest_(earliest), first_moves_(first_moves) {}

    struct Known {
        std::int64_t tick;  // no such list begins before it; kNever: none does within the limit
        std::size_t moves;  // of its first ones that it holds for
        bool later;         // of kNever: one may within a greater limit
    };
    // Of `move` put in front of `list` (-1: the list alone), to begin in `state`: what fewest of its first moves say, once that
    // is later than `tick`; else the latest anything says.
    Known of(PlaceState state, int move, const MoveList* list, std::int64_t tick) const;
    // `why` holds for the lists that begin in `state` with the first `why.moves` moves of `list`.
    void add(PlaceState state, const MoveList* list, const Known& why);
    // The limit was `old`. What was said within it holds up to where a route it left out could come there, `old` and a tick less
    // the ticks to go; for good only if nothing `gained` a way to arrive and none was left out.
    void limit_rose(std::int64_t old, bool gained);

private:
    bool ever(int place) const;  // EarliestTicks::ever, asked once within a limit

    const PlaceMoves& all_;
    const EarliestTicks& earliest_;
    bool first_moves_;
    struct Node {  // the lists of a state that begin with the moves down to here
        int place;
        std::int64_t tick = 0;
        bool later = false;
    };
    std::vector<Node> nodes_;
    std::map<PlaceState, int> roots_;
    std::unordered_map<std::uint64_t, int> next_;  // by node and move
    mutable std::map<int, bool> ever_;
};

}  // namespace pkc::backward
