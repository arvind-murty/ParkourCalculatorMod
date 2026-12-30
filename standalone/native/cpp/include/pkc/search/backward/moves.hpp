// What the backward search is made of: the places a move can end on and every move between two of them
// (docs/design/BACKWARD_SEARCH.md).
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "pkc/numerics/tick_solver.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/search/backward/place_map.hpp"
#include "pkc/spatial/cells.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc::backward {

inline constexpr double kOpen = TickProblem::kOpen;
inline constexpr Rect kAnywhere{-kOpen, -kOpen, kOpen, kOpen};

// A position limit at a state counted from the start of its move.
struct Limit {
    int axis = 0;  // 0: x, 1: z
    std::int64_t state = 0;
    double low = -kOpen, high = kOpen;
};

// A way for a row of moves to begin on a place: behind the last tick of a move that arrives there (a run tick, a landing,
// a step or a blip). That tick starts anywhere in `stood` and ends anywhere in `begin`, at any speed up to a limit. It is
// in the row's program too, so the scene check and the repair see it.
struct Arrival {
    Rect stood = kAnywhere, begin = kAnywhere;
    double keeps = 0;  // the share of its movement that tick leaves as speed
    bool run = false;
    std::optional<MovementCase> movement_case;    // of that tick
    std::string over;                             // the face it starts over
    std::shared_ptr<const Program> program;       // the program before it
    std::shared_ptr<const MovementChoice> front;  // the tick itself; none when the program begins after it
    int number = 0;  // in every search of a run the same for ways that are alike (CourseMoves); 0: the player's own start
    std::int64_t lead() const { return front ? 1 : 0; }
};

// Where a move can end and the next one begin: a face, or a pretend face at one height (Launch), which the next input
// leaves. The height counts to every bit: a move only goes on from the exact height it was made at.
struct Place {
    Launch launch;
    int anchor = -1;           // which of the anchors its face is; -1: none
    std::int64_t to_go = 0;    // no route from here to the goal has fewer ticks (PlaceMap::to_go)
    std::vector<Arrival> arrivals;  // run ticks first; none on the goal

    bool pretend() const { return !launch.supported; }
    std::string name() const;  // for people
};

struct FaceVisit {
    std::int64_t tick;  // from the start of its move
    std::string face;
};

// What a move is whichever goal a search has and whichever anchors it asks for. Made once a run (CourseMoves).
struct MadeMove {
    Launch end;  // a pretend face over a search's goal counts as the goal there
    std::int64_t ticks = 0;
    bool run = false;  // a run tick, or its step over a notch of the face
    std::vector<double> pushes, frictions;  // the strongest push and what each tick keeps of its movement
    std::vector<Limit> limits;
    // Its rectangle rows hold the box around the rectangles it may stand in.
    std::shared_ptr<const MovementChoice> choice;
    std::vector<FaceVisit> visits;  // the faces it visits after the one it leaves, as AnchorScene counts them
    std::string name;               // for people
    // The way it lets the next move begin. None when another move off there with the same end allows all of it.
    std::shared_ptr<const Arrival> arrival;
};

// A move between two places of one search.
struct PlaceMove {
    int from = 0, to = 0;  // places
    std::int64_t ticks = 0;
    bool run = false;
    std::shared_ptr<const MadeMove> made;
    std::vector<int> anchors;  // by visit: which of the anchors its face is; -1: none
};

// The place stood on and the last anchor reached by then.
struct PlaceState {
    int place = 0, reached = 0;
    bool operator==(const PlaceState& o) const { return place == o.place && reached == o.reached; }
    bool operator<(const PlaceState& o) const { return std::tie(place, reached) < std::tie(o.place, o.reached); }
};

// A move that visits an anchor on the way, not at its end.
struct Passing {
    int move, before, after;  // `before`, `after`: the last anchor reached before the move and after it
    std::int64_t tick;        // of the visit, from the move's start
};

struct PlaceMoves {
    std::vector<std::string> anchors;  // the first is the start face, the last the goal
    std::vector<Place> places;         // the start, the goal, then the others in the order they were found
    std::vector<PlaceMove> moves;      // place by place, in the generator's order: ties between rows go by it
    std::vector<std::vector<int>> into, out_of;  // the moves onto and off each place
    std::vector<std::vector<Passing>> passing;   // by the anchor passed
    int start = 0, goal = 0;                     // places
    Arrival player_start;     // the player's own: one place and one speed
    double player_speed = 0;  // its speed

    const PlaceMove& move(int id) const { return moves[static_cast<std::size_t>(id)]; }
    const Place& place(int id) const { return places[static_cast<std::size_t>(id)]; }
};

// The moves of a course and where its transfers lead, each worked out when first asked for and kept: the searches of a run go
// to different faces from the same start and share them. A move holds from anywhere on its launch at any speed
// (choices_from_anywhere). Moves that differ in nothing but their rectangles are one move, held to the box around them: the
// parts of the box with no floor are the repair's to go round (missing_floor).
class CourseMoves {
public:
    // `start` is the face the player starts on. `scene` has its face table and outlives this.
    CourseMoves(const Scene& scene, std::string start);
    ~CourseMoves();

    const Scene& scene() const;
    const std::string& start() const;
    // The launches a transfer off `launch` ends on, by the fewest ticks (TransferTargets), at the most speed anyone leaves it with.
    const std::vector<std::pair<const Launch*, std::int64_t>>& targets(const Launch& launch);
    // Every move off `launch`, in the generator's order: a face, or a pretend face some move made before ends on. `check` is
    // asked all along and may throw to stop; then none of them is kept.
    const std::vector<std::shared_ptr<const MadeMove>>& off(const Launch& launch, const std::function<void()>& check);

private:
    class Maker;
    std::unique_ptr<Maker> maker_;
};

// Lists a search's moves, off one place at a time, so that a large map's are only made where a route may go.
class MoveLister {
public:
    // Only the start and the goal face are places yet. `map` is of the same goal, the last anchor; it and `moves` outlive this.
    // `check` is asked all along and may throw to stop.
    MoveLister(CourseMoves& moves, const std::vector<std::string>& anchors, const PlaceMap& map, std::function<void()> check);
    ~MoveLister();

    // Numbers never change: new moves and places come behind the others.
    const PlaceMoves& all() const;
    bool listed(int place) const;  // whether its moves are made; the goal has none
    // Adds every move off `place`, and the places they end on. Returns the places that gained a way to arrive.
    std::set<int> list(int place);
    PlaceMoves take();  // the moves listed; nothing can be listed any more

private:
    class Lister;
    std::unique_ptr<Lister> lister_;
};

// `scene` with the player standing on `face` at (x, z) `at`, moving at `speed`.
Scene scene_from(const Scene& scene, const std::string& face, std::array<double, 2> at, std::array<double, 2> speed = {0., 0.});

// The last anchor reached after `move` when `reached` was the last before it; none when it breaks the anchors' order: it
// leaves another anchor than that one, or visits one too early or again.
std::optional<int> anchor_after(const PlaceMoves& all, const PlaceMove& move, int reached);
// Every state `move` can begin in to end in `after`, the most anchors reached first.
std::vector<PlaceState> states_before(const PlaceMoves& all, const PlaceMove& move, PlaceState after);

// A row of moves for people, run ticks counted together, cut after `most` other moves.
std::string in_words(const PlaceMoves& all, const std::vector<int>& moves, std::size_t most = 40);

}  // namespace pkc::backward
