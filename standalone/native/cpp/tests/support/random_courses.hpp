// Small random courses for the backward search. A seed names its course in notes and tests, so a seed's course never changes:
// a new kind of course gets seeds of its own.
#pragma once

#include <array>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/scene/scene.hpp"
#include "pkc/value.hpp"

namespace pkc::test {

struct RandomCourse {
    std::vector<std::pair<std::string, std::array<double, 6>>> blocks;  // as test::course takes them
    std::vector<std::string> anchors;                                   // blocks, the start first and the goal last
    std::array<double, 2> at{0., 0.};                                   // where the player begins on it
    // The share of a push the stand-in for the full-strength solve has (test::weakened). Below 1 some whole routes fail, as they
    // do at real full strength on courses too long for a test.
    double strength = 1.;
    std::array<double, 2> speed{0., 0.};  // the player's at the start

    Scene scene() const;
    std::vector<std::string> faces(const Scene& scene) const;  // of the anchors: a merged face has another name than its block
    Value fixture() const;                                     // the task as a case file holds it
};

// Two to four hops with walls, blocks to the side and half-block steps.
RandomCourse random_course(int seed);
// Seeds from here on also have ceilings 2 to 3 blocks up, and tops half a block or a block apart that touch.
inline constexpr int kWithCeilings = 100000;

// One jump past two to four posts, for the repair: `tall` ones, `joined` into one wall, some over the `floor` it starts from, or
// `low` enough to step on, some with a roof. None when the seed gives no course: a box without a size, a post in the player's
// place, or one that cuts the goal's top in two.
enum class Posts { tall, joined, floor, low };
inline constexpr std::array<Posts, 4> kPosts{Posts::tall, Posts::joined, Posts::floor, Posts::low};
std::optional<RandomCourse> random_posts(Posts kind, int seed);

}  // namespace pkc::test
