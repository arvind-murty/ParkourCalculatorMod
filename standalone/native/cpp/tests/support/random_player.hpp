// A player who presses random keys on a course until they get somewhere: a route that owes nothing to the search. Every tick is
// the solver's own simulation (the push the tables give, the vertical move, StaticScene::move), joined one after another.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/scene/scene.hpp"
#include "support/random_courses.hpp"

namespace pkc::test {

struct Play {
    std::vector<std::array<double, 3>> positions;  // the start's first
    std::vector<bool> grounded, jumps;             // by state, by tick
    std::vector<double> pushes;                    // the way each tick pushes, in radians from +X to +Z
    std::int64_t ticks() const { return static_cast<std::int64_t>(jumps.size()); }
};
std::string to_text(const Play& play);

// The fastest of `tries` plays that visits the course's anchors in order and stands on its goal; none when none gets there. Only
// what a route of the search may do too: a full push every tick, no wall hit, and never twice in a row a top the player isn't over
// (a pretend face).
std::optional<Play> fastest_play(const RandomCourse& course, const Scene& scene, int tries);

}  // namespace pkc::test
