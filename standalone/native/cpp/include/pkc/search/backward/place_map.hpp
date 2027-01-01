// Every place a player could get to on a course and the fewest ticks from it to the goal, before any move is made: what tells
// the backward search which places are worth their moves (docs/design/BACKWARD_SEARCH.md#places-and-moves).
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <string>

#include "pkc/scene/scene.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc::backward {

// No route gets there.
inline constexpr std::int64_t kNever = 1000000;

// Places are the faces and the pretend faces (Launch) that transfers lead to from the start face on, each by the fewest ticks
// a transfer between the two takes (TransferTargets), whatever it hits. Pretend faces only lead on to real ones and to those
// some real face leads to as well: at most one in a row (owner, 2026-12-26).
class PlaceMap {
public:
    // From the face `start`, where the player starts, to the face `goal`. `scene` has its face table. `check` is asked all along
    // and may throw to stop.
    PlaceMap(const Scene& scene, const std::string& start, const std::string& goal, const std::function<void()>& check);

    bool has(const Launch& place) const { return to_go_.count(place); }
    // No route from there is shorter: its transfers take this many ticks, or the distance does. kNever when there is none.
    std::int64_t to_go(const Launch& place) const { return to_go_.at(place).least; }
    // Why a move `from` one place `to` another in `ticks` can't be on this map: it leads to a place the map doesn't have, or gets to
    // the goal in fewer ticks than the map says any move does. Empty: it fits. A move that doesn't shows that the lister knows a way the
    // map's lookup doesn't, and then the map may leave out a route.
    std::string contradicts(const Launch& from, const Launch& to, std::int64_t ticks) const;

private:
    struct Ticks {
        std::int64_t by_moves, least;  // the transfers' alone; those or the distance's
    };
    std::map<Launch, Ticks> to_go_;
};

// The most speed a player leaves `launch` with: kFastest, but for their own start on `start`.
double fastest_off(const Scene& scene, const std::string& start, const Launch& launch);

}  // namespace pkc::backward
