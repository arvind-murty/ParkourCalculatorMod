#include "ip_generator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "value_ops.hpp"

namespace learned_search {

std::uint64_t Rng::next() {
    std::uint64_t z = (state_ += 0x9e3779b97f4a7c15ULL);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
}

double Rng::uniform() { return static_cast<double>(next() >> 11) * 0x1.0p-53; }

std::size_t Rng::pick(const std::vector<double>& weights) {
    double total = 0;
    for (double w : weights) total += w;
    double target = uniform() * total;
    for (std::size_t i = 0; i < weights.size(); ++i) {
        if (target < weights[i]) return i;
        target -= weights[i];
    }
    return weights.size() - 1;
}

namespace {

// JumpOffsetGenerator's widest sideways offset per height and (adjusted) distance.
int max_offset(int height, int distance) {
    switch (height) {
        case 1: return distance == 1 ? 4 : distance == 2 ? 3 : 2;
        case 0: return distance <= 2 ? 4 : distance == 3 ? 3 : 2;
        case -1: return distance <= 2 ? 5 : distance == 3 ? 4 : 3;
        case -2: return distance <= 2 ? 5 : 4;
    }
    throw std::invalid_argument("unknown jump height " + std::to_string(height));
}

Heading turned(Heading h, int turn) {
    if (turn == 0) return h;
    return turn > 0 ? Heading{-h.z, h.x} : Heading{h.z, -h.x};
}

std::int64_t last_x(const CourseBlock& b) { return b.x + static_cast<std::int64_t>(b.length - 1) * b.heading.x; }
std::int64_t last_z(const CourseBlock& b) { return b.z + static_cast<std::int64_t>(b.length - 1) * b.heading.z; }

bool covers(const CourseBlock& b, std::int64_t x, std::int64_t z) {
    return std::min(b.x, last_x(b)) <= x && x <= std::max(b.x, last_x(b)) &&
           std::min(b.z, last_z(b)) <= z && z <= std::max(b.z, last_z(b));
}

pkc::Box box(const CourseBlock& b) {
    auto d = [](std::int64_t v) { return static_cast<double>(v); };
    return {d(std::min(b.x, last_x(b))), d(b.y), d(std::min(b.z, last_z(b))),
            d(std::max(b.x, last_x(b)) + 1), d(b.y + 1), d(std::max(b.z, last_z(b)) + 1)};
}

}  // namespace

Hop propose(Rng& rng, const IpWeights& weights) {
    Hop hop{};
    hop.distance = weights.distances[rng.pick(weights.distance_weights)];
    hop.height = weights.heights[rng.pick(weights.height_weights)];
    if (hop.height > 0) hop.distance = std::max(hop.distance - hop.height, 1);
    int widest = max_offset(hop.height, hop.distance);
    std::vector<double> normal;
    for (int offset = -widest; offset <= widest; ++offset) normal.push_back(std::exp(-.5 * offset * offset));
    hop.offset = static_cast<int>(rng.pick(normal)) - widest;
    hop.runway = static_cast<int>(rng.pick(weights.runway_weights)) + 1;
    hop.turn = rng.uniform() < weights.turn_probability ? (rng.uniform() < .5 ? -1 : 1) : 0;
    return hop;
}

CourseBlock place(const CourseBlock& from, const Hop& hop) {
    Heading h = turned(from.heading, hop.turn);
    Heading right = turned(h, 1);
    return {last_x(from) + h.x * (hop.distance + 1) + right.x * hop.offset, from.y + hop.height,
            last_z(from) + h.z * (hop.distance + 1) + right.z * hop.offset, h, hop.runway};
}

bool collides(const std::vector<CourseBlock>& course, const CourseBlock& block) {
    for (const auto& other : course) {
        if (std::llabs(other.y - block.y) > 2) continue;
        for (int i = 0; i < block.length; ++i)
            if (covers(other, block.x + static_cast<std::int64_t>(i) * block.heading.x,
                       block.z + static_cast<std::int64_t>(i) * block.heading.z))
                return true;
    }
    return false;
}

CaseSpec course_case(const std::vector<CourseBlock>& course, bool anchored, const CourseSettings& settings,
                     pkc::Value provenance) {
    CaseSpec spec;
    std::int64_t x0 = course[0].x, x1 = x0, z0 = course[0].z, z1 = z0, top = course[0].y + 1;
    for (std::size_t i = 0; i < course.size(); ++i) {
        pkc::Box b = box(course[i]);
        spec.blocks.push_back({"b" + std::to_string(i + 1), {b}});
        x0 = std::min<std::int64_t>(x0, static_cast<std::int64_t>(b[0]));
        z0 = std::min<std::int64_t>(z0, static_cast<std::int64_t>(b[2]));
        x1 = std::max<std::int64_t>(x1, static_cast<std::int64_t>(b[3]));
        z1 = std::max<std::int64_t>(z1, static_cast<std::int64_t>(b[5]));
        top = std::max<std::int64_t>(top, static_cast<std::int64_t>(b[4]));
    }
    spec.start = spec.blocks.front().id;
    spec.goal = spec.blocks.back().id;
    if (anchored)
        for (std::size_t i = 1; i + 1 < spec.blocks.size(); ++i) spec.anchors.push_back(spec.blocks[i].id);
    const CourseBlock& start = course.front();
    spec.position = {start.x + .5, static_cast<double>(start.y + 1), start.z + .5};
    spec.velocity = {0, -0.0784000015258789, 0};
    spec.yaw = 0;
    spec.geometry_bounds = {static_cast<double>(x0 - 8), -200, static_cast<double>(z0 - 8), static_cast<double>(x1 + 8),
                            static_cast<double>(std::max<std::int64_t>(24, top + 8)), static_cast<double>(z1 + 8)};
    Heading last = course.back().heading;
    spec.objective_axis = last.x != 0 ? "X" : "Z";
    spec.objective_sense = (last.x + last.z) > 0 ? "MAX" : "MIN";
    spec.movement_types = settings.movement_types;
    spec.seconds = settings.seconds;
    spec.max_solver_calls = settings.max_solver_calls;
    spec.max_inputs = settings.max_inputs;
    spec.provenance = std::move(provenance);
    return spec;
}

}  // namespace learned_search
