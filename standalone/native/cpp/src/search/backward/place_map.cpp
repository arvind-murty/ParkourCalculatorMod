#include "pkc/search/backward/place_map.hpp"

#include <algorithm>
#include <cmath>
#include <queue>
#include <utility>
#include <vector>

#include "pkc/movement/transfer_targets.hpp"
#include "pkc/search/backward/moves.hpp"

namespace pkc::backward {
namespace {

// Nobody gets farther than by jumping on every other tick, a jump tick and an air tick in turn. The spare covers a first tick
// that is the jump's, and a pretend face, whose player stands beside it by up to a tick's move.
constexpr double kMostATick = (kMostInJump + kMostInAir) / 2, kSpare = 1.;
constexpr double kAirKeeps = .91001;  // of a tick's movement

}  // namespace

double fastest_off(const Scene& scene, const std::string& start, const Launch& launch) {
    const std::array<double, 3>& speed = scene.initial.velocity;
    return launch.face == start ? std::max(kFastest, std::hypot(speed[0], speed[2])) : kFastest;
}

PlaceMap::PlaceMap(const Scene& scene, const std::string& start, const std::string& goal, const std::function<void()>& check) {
    const SceneGeometry& geometry = scene_geometry(scene);
    TransferTargets transfers(scene);
    const Launch first = geometry.launch_on(start), last = geometry.launch_on(goal);
    std::vector<Launch> places{first};
    std::map<Launch, std::size_t> numbers{{first, 0}};
    const auto number = [&](const Launch& place) {
        const auto [known, fresh] = numbers.try_emplace(place, places.size());
        if (fresh) places.push_back(place);
        return known->second;
    };
    struct Way {
        std::size_t from;
        std::int64_t ticks;
    };
    std::map<std::size_t, std::vector<Way>> into;                // by place
    std::vector<std::pair<Launch, Way>> onto_pretend;            // off pretend faces: places only if a real face leads there
    for (std::size_t from = 0; from < places.size(); ++from) {
        check();
        const Launch here = places[from];  // a copy: more are added on the way
        if (here == last) continue;
        for (const auto& [target, ticks] : transfers.of(here, fastest_off(scene, start, here))) {
            const Launch& to = target.face == goal ? last : target;  // over the goal counts as on it (goal_arrival)
            if (here.supported || to.supported) into[number(to)].push_back({from, ticks});
            else onto_pretend.push_back({to, {from, ticks}});
        }
    }
    for (const auto& [to, way] : onto_pretend)
        if (const auto known = numbers.find(to); known != numbers.end()) into[known->second].push_back(way);

    std::vector<std::int64_t> to_go(places.size(), kNever);
    using Next = std::pair<std::int64_t, std::size_t>;
    std::priority_queue<Next, std::vector<Next>, std::greater<Next>> queue;
    if (const auto known = numbers.find(last); known != numbers.end()) queue.push({to_go[known->second] = 0, known->second});
    while (!queue.empty()) {
        const auto [ticks, at] = queue.top();
        queue.pop();
        if (ticks > to_go[at]) continue;
        for (const Way& way : into[at])
            if (ticks + way.ticks < to_go[way.from]) queue.push({to_go[way.from] = ticks + way.ticks, way.from});
    }
    // What the player's own start has over kFastest carries them so much farther in all.
    const double own = (fastest_off(scene, start, first) - kFastest) / (1. - kAirKeeps);
    const std::vector<Region>& there = geometry.face(goal).regions;
    for (std::size_t i = 0; i < places.size(); ++i) {
        Ticks ticks{to_go[i], to_go[i]};
        if (to_go[i] < kNever) {
            const double far = gap(geometry.face(places[i].face).regions, there) - kSpare - own;
            ticks.least = std::max(to_go[i], static_cast<std::int64_t>(std::max(0., far) / kMostATick));
        }
        to_go_.emplace(places[i], ticks);
    }
    to_go_.emplace(last, Ticks{0, 0});
}

std::string PlaceMap::contradicts(const Launch& from, const Launch& to, std::int64_t ticks) const {
    const auto a = to_go_.find(from), b = to_go_.find(to);
    if (a == to_go_.end()) return "the map has no place to start from";
    if (b == to_go_.end()) return "the map has no place to end on";
    if (b->second.by_moves >= kNever || ticks + b->second.by_moves >= a->second.by_moves) return "";
    return "the map says " + std::to_string(a->second.by_moves) + " ticks to go, the move and the rest take " + std::to_string(ticks) + " and " +
           std::to_string(b->second.by_moves);
}

}  // namespace pkc::backward
