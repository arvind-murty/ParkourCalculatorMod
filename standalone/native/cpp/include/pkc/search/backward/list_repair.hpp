// Whether a list gets past the scene, by the solver's own repair loop (docs/design/BACKWARD_SEARCH.md#repairing-a-list).
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <vector>

#include "pkc/debug.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/search/backward/list.hpp"
#include "pkc/search/backward/moves.hpp"

namespace pkc::backward {

// Only `hits` drops a list. `undecided`: the tries ran out, a check failed for another reason than a hit, or the moves don't
// compose, so nobody knows.
enum class Verdict { clear, hits, undecided };

// What one arrival's repair asked for.
struct ArrivalSolves {
    std::int64_t solves = 0, no_path = 0, hits = 0;
    // Of `solves`, with ListRepair::proofs: those really solved, skipped by a proof, and at odds before any solve. Then the
    // impossible ones without a proof, and the skipped ones that are possible after all.
    std::int64_t solved = 0, skipped = 0, at_odds = 0, unproven = 0, wrong = 0;
    std::int64_t extra = 0, sets = 0, limits = 0, given = 0, passed_on = 0;  // KnownClashes'
    std::int64_t needed = 0;  // on the way to the clear path alone: the first solve and one per hit gone round
    bool clear = false;
    bool reused = false;                    // begun with the shorter list's way through
    std::optional<std::int64_t> first_hit;  // the tick of the first solve's hit
};

// Each clear list's way through: the rows its repair ended with, their states counted back from the list's end.
using WaysThrough = std::map<std::vector<int>, std::vector<ConstraintRow>>;

struct RepairedList {
    std::vector<ArrivalSolves> arrivals;  // those possible at all, in order
    Verdict verdict = Verdict::hits;
    std::optional<Path> path;  // the clear one
    // The climbs left ticks out that weren't competitive, so `hits` is as good as the forward search's, no proof.
    bool ticks_left_out = false;
    std::int64_t checks = 0;  // scene checks
    std::int64_t waited = 0;  // wall hits in the first jump left to the move in front of it
};

// A clear path solved at full strength within the rows its repair ended with, by the program's states; none when that fails.
using FullStrength = std::function<std::optional<Path>(const Path& relaxed, const std::vector<ConstraintRow>& rows)>;

struct ListRepair {
    std::vector<int> moves;
    Begin begin;
    int tries = 400;  // solves before the list counts as undecided
    // Set for an unfinished list (way_back): every way past a hit is climbed from the hit's tick with its best 3 ticks kept,
    // ranked by how far this way the list can start. A lone move and a whole route have none: nothing ranks their ticks, so
    // every one is tried.
    std::optional<std::array<double, 2>> aim;
    FullStrength at_full_strength;  // set: a clear path counts only when it is also clear at full strength
    DebugSink debug;                // the repair loop's events; empty emits none
    bool proofs = false;            // skip a way that holds limits known to clash (KnownClashes)
    bool check_proofs = false;      // and solve it anyway, to count the wrong ones
    bool smallest_proofs = false;   // KnownClashes::smallest
    bool plain_proofs = false;      // KnownClashes::plain
    bool cheapest_first = false;    // RepairOptions::cheapest_first
    int ways_at_once = 0;
    bool any_path = false;          // solve the ways without the aim, for any path
    int alone_proofs = 0;           // KnownClashes::alone
    KnownClashes::Shared* shared = nullptr;
    // Set: begin with the way through of the list without its first move, then from scratch when that isn't clear within
    // `reuse_tries` solves per arrival.
    WaysThrough* ways = nullptr;
    int reuse_tries = 1;
};

// Repairs the list from each arrival until one gives a clear path. A wall hit and missing floor are repaired alike. `check`,
// asked before each solve, throws a Timeout when the run is out of time or cancelled; it passes through, never a verdict.
RepairedList repair_list(const Scene& scene, const PlaceMoves& all, ListSolver& solver, const ListRepair& list,
                         const std::function<void()>& check);

// The way back from a place, toward the last anchor before it (the player's start before the first): how the lists there
// are ranked, as the forward search ranks its solves by how far they get toward the next anchor.
std::array<double, 2> way_back(const Scene& scene, const PlaceMoves& all, PlaceState from);

}  // namespace pkc::backward
