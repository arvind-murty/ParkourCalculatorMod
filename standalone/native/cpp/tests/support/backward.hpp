// Small courses for the backward search's tests.
#pragma once

#include <array>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "pkc/scene/normalize.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/search/backward/limits.hpp"
#include "pkc/search/backward/moves.hpp"
#include "support/values.hpp"

namespace pkc::test {

// The request of a course of named boxes [x0, y0, z0, x1, y1, z1]: from block `start`, whose top is 1, to block `goal`. The
// player begins at (at[0], at[1]) on `start` with `speed` in x and z.
inline Value course_request(const std::vector<std::pair<std::string, std::array<double, 6>>>& blocks, std::array<double, 2> at = {0., 0.},
                            std::array<double, 2> speed = {0., 0.}) {
    Named named;
    for (const auto& [id, box] : blocks) {
        Array corners;
        for (const double v : box) corners.push_back(real(v));
        named.emplace_back(id, array(corners));
    }
    Object request = fields(boxes_request(array({real(at[0]), real(1.), real(at[1])}),
                                          array({real(speed[0]), real(-0.0784000015258789), real(speed[1])}), -90, named));
    put(request, "geometryBounds", json("[-20, -32, -20, 40, 12, 20]"));
    return object(request);
}

inline Scene course(const std::vector<std::pair<std::string, std::array<double, 6>>>& blocks, std::array<double, 2> at = {0., 0.},
                    std::array<double, 2> speed = {0., 0.}) {
    return prepare_scene(course_request(blocks, at, speed));
}

// From `start` to `goal` over a step: `high` is half a block taller than `low` and flush with it. A flight that meets a
// corner of `high` keeps its height over `low`: a corner blip, which ends on a pretend face.
inline Scene stairs() {
    return course({{"start", {-2, 0, -2, 2, 1, 2}}, {"low", {4, 0, -2, 5, 1, 2}}, {"high", {5, 0, -2, 7, 1.5, 2}}, {"goal", {9, 0, -2, 11, 1.5, 2}}});
}

// Every place a player can get to and every move between them. The search itself only lists what a route within its limit may
// need.
inline backward::PlaceMoves every_move(const Scene& scene, const std::vector<std::string>& anchors, const std::function<void()>& check = [] {}) {
    backward::CourseMoves moves(scene, anchors.front());
    const backward::PlaceMap map(moves, anchors.back(), check);
    backward::MoveLister lister(moves, anchors, map, check);
    for (std::size_t place = 0; place < lister.all().places.size(); ++place) lister.list(static_cast<int>(place));
    return lister.take();
}

// moves_that_hit_alone of a search that knows no answer of another.
inline std::set<int> hitting_alone(const Scene& scene, const backward::PlaceMoves& all, const std::vector<int>& moves, backward::ListSolver& solver,
                                   const std::function<void()>& check = [] {}, bool touch_ends = false) {
    backward::TriedAlone tried;
    return backward::moves_that_hit_alone(scene, all, moves, solver, check, tried, touch_ends);
}

// Gives `move` a changed copy of what searches share.
template <class Change>
void remake(backward::PlaceMove& move, const Change& change) {
    backward::MadeMove made = *move.made;
    change(made);
    move.made = std::make_shared<const backward::MadeMove>(std::move(made));
}

// The place that is face `name`.
inline int face_place(const backward::PlaceMoves& all, const std::string& name) {
    for (std::size_t i = 0; i < all.places.size(); ++i)
        if (!all.places[i].pretend() && all.places[i].launch.face == name) return static_cast<int>(i);
    throw std::out_of_range("no place on " + name);
}

// The moves from one place to another, in their order.
inline std::vector<int> moves_between(const backward::PlaceMoves& all, int from, int to) {
    std::vector<int> out;
    for (const int id : all.out_of.at(static_cast<std::size_t>(from)))
        if (all.move(id).to == to) out.push_back(id);
    return out;
}

// The plain run tick on a place.
inline int run_tick(const backward::PlaceMoves& all, int place) {
    for (const int id : moves_between(all, place, place))
        if (all.move(id).run && all.move(id).made->choice->profile.case_events.empty()) return id;
    throw std::out_of_range("no run tick on " + all.place(place).name());
}

}  // namespace pkc::test
