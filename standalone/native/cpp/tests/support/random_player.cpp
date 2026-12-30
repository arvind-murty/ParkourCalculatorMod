#include "support/random_player.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <random>
#include <stdexcept>
#include <utility>

#include "../../src/scene/static_collision_internal.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/program.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/vertical.hpp"

namespace pkc::test {
namespace {

constexpr int kLongest = 120;  // ticks of a play

// How one play goes about one top it wants to reach.
struct Way {
    bool skipped = false;             // passed over; not an anchor
    int runs = 0;                     // ticks on the ground before it jumps
    bool jumps = true;                // else it walks off
    double x = .5, z = .5;            // where on the top it aims, as a share of its box
    std::array<double, 3> turned{};   // off that aim: running, in the first half of the flight, in the second
};
using Ways = std::vector<Way>;

struct Target {
    const Face* top;
    std::array<double, 6> box;
    bool anchor;
};

struct Tried {
    Play play;
    bool arrived = false;
    double progress = 0;  // the tops reached, less a share for the way to the next
};

class Player {
public:
    Player(const RandomCourse& course, const Scene& scene)
        : scene_(scene), geometry_(scene_geometry(scene)), world_(geometry_, scene.collision_scene.value()) {
        for (const auto& [name, box] : course.blocks) {
            const bool anchor = std::find(course.anchors.begin(), course.anchors.end(), name) != course.anchors.end();
            if (name != course.anchors.front() && (anchor || name.front() == 'p')) targets_.push_back({&geometry_.block_top(name), box, anchor});
        }
    }

    const std::vector<Target>& targets() const { return targets_; }

    Tried play(const Ways& ways) {
        Tried out;
        Play& play = out.play;
        const auto& start = scene_.initial.position;
        const auto& speed = scene_.initial.velocity;
        Vector at{start[0], start[1], start[2]}, velocity{speed[0], speed[1], speed[2]};
        play.positions = {at}, play.grounded = {true};
        std::size_t next = 0;
        int run = 0, flight = 0;
        bool over_nothing = false;
        const auto pass_skipped = [&] {
            while (next < targets_.size() && ways[next].skipped) ++next;
        };
        pass_skipped();
        while (next < targets_.size() && play.ticks() < kLongest) {
            const Way& way = ways[next];
            const std::array<double, 6>& box = targets_[next].box;
            // A key held since the tick before doesn't jump again.
            const bool on_ground = play.grounded.back(), jump = on_ground && way.jumps && run >= way.runs && (play.jumps.empty() || !play.jumps.back());
            const std::array<double, 2> aim{box[0] + way.x * (box[3] - box[0]), box[2] + way.z * (box[5] - box[2])};
            const double push = std::atan2(aim[1] - at[2], aim[0] - at[0]) + way.turned[on_ground ? 0 : flight < 6 ? 1 : 2];
            play.jumps.push_back(jump), play.pushes.push_back(push);
            const auto [strength, friction] = coefficients(play);
            velocity[0] += strength * std::cos(push), velocity[2] += strength * std::sin(push);
            velocity[1] = vertical_move(kVerticalThreshold, jump ? std::optional(kJumpVelocity) : std::nullopt, false, velocity[1], false);
            Motion moved;
            try {
                moved = world_.move(at, velocity, on_ground, false, world_.every_face());
            } catch (const std::invalid_argument&) {
                return out;  // out of the course's bounds
            }
            if (moved.blocked_x || moved.blocked_z) return out;
            at = moved.position;
            velocity = {moved.velocity[0] * friction, vertical_carry(moved.velocity[1], false, false), moved.velocity[2] * friction};
            play.positions.push_back(at), play.grounded.push_back(moved.on_ground);
            run = moved.on_ground ? run + 1 : 0, flight = moved.on_ground ? 0 : flight + 1;
            if (moved.on_ground) {
                const Face* top = world_.top_under(at);
                if (!top && over_nothing) return out;
                over_nothing = !top;
                if (top == targets_[next].top) ++next, run = 0, pass_skipped();
            }
            if (next < targets_.size()) {
                const std::array<double, 6>& to = targets_[next].box;
                const double away = std::hypot((to[0] + to[3]) / 2 - at[0], (to[2] + to[5]) / 2 - at[2]);
                out.progress = std::max(out.progress, static_cast<double>(next) + 1 / (1 + away));
            }
        }
        out.arrived = next == targets_.size();
        return out;
    }

private:
    // The last tick's push and what is left of the speed after it, as the gate asks the tables for a program's.
    std::pair<double, double> coefficients(const Play& play) {
        std::vector<bool> key = play.grounded;
        key.insert(key.end(), play.jumps.begin(), play.jumps.end());
        const auto known = known_.find(key);
        if (known != known_.end()) return known->second;
        const Coefficients found = compile_coefficients({play.grounded, play.jumps, scene_.inputs, true, {}, {}, false});
        return known_[key] = {found.magnitude.back(), found.friction.back()};
    }

    const Scene& scene_;
    const SceneGeometry& geometry_;
    StaticScene world_;
    std::vector<Target> targets_;
    std::map<std::vector<bool>, std::pair<double, double>> known_;
};

bool better(const Tried& a, const Tried& b) {
    if (a.arrived != b.arrived) return a.arrived;
    return a.arrived ? a.play.ticks() < b.play.ticks() : a.progress > b.progress;
}

}  // namespace

std::string to_text(const Play& play) {
    std::string out = std::to_string(play.ticks()) + " ticks:";
    for (std::size_t s = 0; s < play.positions.size(); ++s) {
        char state[160];
        const auto& p = play.positions[s];
        std::snprintf(state, sizeof state, " %zu%s (%.4f, %.4f, %.4f)", s, play.grounded[s] ? s < play.jumps.size() && play.jumps[s] ? "J" : "G" : "", p[0], p[1], p[2]);
        out += state;
    }
    return out;
}

std::optional<Play> fastest_play(const RandomCourse& course, const Scene& scene, int tries) {
    Player player(course, scene);
    std::mt19937 random(5);
    const auto below = [&](std::uint32_t n) { return static_cast<std::uint32_t>(random() % n); };
    const auto share = [&] { return below(1001) / 1000.; };
    const auto any_way = [&](const Target& target) {
        Way way;
        way.skipped = !target.anchor && below(4) == 0;
        way.runs = static_cast<int>(below(14)), way.jumps = below(8) != 0;
        way.x = share(), way.z = share();
        for (double& turned : way.turned) turned = (share() - .5) * (below(3) ? .6 : 3.);
        return way;
    };
    Ways ways;
    for (const Target& target : player.targets()) ways.push_back(any_way(target));
    Tried best = player.play(ways);
    for (int i = 1; i < tries; ++i) {
        Ways other = ways;
        // Now and then a new start; else one top another way, or one thing about it a little.
        const std::size_t changed = below(static_cast<std::uint32_t>(ways.size()));
        Way& way = other[changed];
        switch (below(best.arrived ? 5 : 3)) {
            case 0: way = any_way(player.targets()[changed]); break;
            case 1: way.runs = std::max(0, way.runs + static_cast<int>(below(3)) - 1); break;
            case 2: way.turned[below(3)] += (share() - .5) * .4; break;
            case 3: way.x = std::clamp(way.x + (share() - .5) * .3, 0., 1.); break;
            default: way.z = std::clamp(way.z + (share() - .5) * .3, 0., 1.); break;
        }
        Tried tried = player.play(other);
        // An even one goes on from there, so it isn't stuck among plays that are all alike.
        if (!better(best, tried)) best = std::move(tried), ways = std::move(other);
    }
    return best.arrived ? std::optional(std::move(best.play)) : std::nullopt;
}

}  // namespace pkc::test
