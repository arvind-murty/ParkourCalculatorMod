// The Infinite Parkour tier: full-block courses whose hops follow IP-Reborn's jump placement
// (src/main/resources/generation.yml and generator/ParkourGenerator.selectNext at 32de1930),
// extended with runway blocks longer than one and occasional 90 degree turns.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "make_case.hpp"

namespace learned_search {

// splitmix64 with our own weighted pick, so a seed gives the same course on every standard library.
class Rng {
public:
    explicit Rng(std::uint64_t seed) : state_(seed) {}
    std::uint64_t next();
    double uniform();
    std::size_t pick(const std::vector<double>& weights);

private:
    std::uint64_t state_;
};

struct Heading {
    int x;
    int z;
};

// A full-block strip of `length` cells along `heading`, starting at the cell (x, y, z), y being its bottom.
struct CourseBlock {
    std::int64_t x;
    std::int64_t y;
    std::int64_t z;
    Heading heading;
    int length;
};

struct Hop {
    int distance;  // empty cells between launch and landing, after the upward adjustment
    int height;
    int offset;    // sideways cells, right of the heading
    int runway;    // landing block length along the heading
    int turn;      // -1 left, 0 straight, 1 right
};

struct IpWeights {
    std::vector<int> distances{1, 2, 3, 4};
    std::vector<double> distance_weights{10, 55, 34, 1};
    std::vector<int> heights{1, 0, -1, -2};
    std::vector<double> height_weights{20, 65, 10, 5};
    std::vector<double> runway_weights{1, 1, 1, 1, 1};  // lengths 1..5
    double turn_probability = .1;
};

Hop propose(Rng& rng, const IpWeights& weights);
CourseBlock place(const CourseBlock& from, const Hop& hop);
// True when `block` shares a column with an existing block within the player's standing headroom.
bool collides(const std::vector<CourseBlock>& course, const CourseBlock& block);

struct CourseSettings {
    std::vector<std::string> movement_types{"normal"};
    std::int64_t seconds = 30;
    std::int64_t max_solver_calls = 1024;
    std::int64_t max_inputs = 200;
};

// Every block after the start and before the goal is an anchor when `anchored`.
CaseSpec course_case(const std::vector<CourseBlock>& course, bool anchored, const CourseSettings& settings,
                     pkc::Value provenance);

}  // namespace learned_search
