// The backward search on whole courses, as pkc_backward_courses checks many of them: these are the quick ones that have found
// something, and the real ones with an answer from elsewhere (docs/TESTING.md#many-courses).
#include <algorithm>
#include <array>
#include <cstdint>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "support/backward.hpp"
#include "support/backward_checks.hpp"
#include "support/numerics.hpp"
#include "support/random_courses.hpp"

namespace pkc {
namespace {

using namespace test;

constexpr int kSolves = 100000;

std::string in_lines(const std::vector<std::string>& wrong) {
    std::string out;
    for (const std::string& line : wrong) out += "\n" + line;
    return out;
}

Value linkcraft(const std::string& name) {
    std::ifstream in(PKC_TEST_FIXTURES "/../../cases/linkcraft2/" + name + ".json", std::ios::binary);
    std::stringstream text;
    text << in.rdbuf();
    return loads(text.str());
}

TEST(BackwardCoursesTests, ASeedKeepsItsCourse) {
    // Notes and tests name courses by their seeds.
    const RandomCourse course = random_course(100025);
    const std::vector<std::pair<std::string, std::array<double, 6>>> blocks{
        {"start", {-1.5, 0, -1, 1, 1, 1}}, {"p0", {3.5, 0, -.5, 4, 1, .5}},          {"low0", {3, 0, -.5, 3.5, .5, .5}},
        {"p1", {6, 0, -.5, 7.5, 1, .5}},   {"wall1", {4.75, 0, -2, 5, 4, .5}},       {"p2", {10.5, -.5, .25, 12, .5, 1.75}},
        {"wall2", {9.25, -.5, .5, 9.5, 3.5, 1.5}}, {"low2", {9.5, -.5, .25, 10.5, 0, 1.75}}, {"high2", {12, -.5, .25, 13, 1.5, 1.75}},
        {"goal", {15, 0, 2, 17, 1, 3}}};
    EXPECT_EQ(blocks, course.blocks);
    EXPECT_EQ((std::vector<std::string>{"start", "goal"}), course.anchors);
}

TEST(BackwardCoursesTests, TheSearchAgreesWithItselfWithoutItsShortcuts) {
    std::int64_t faces = 0, open = 0, learned = 0;
    for (const int seed : {95, 175, 215, 100025, 100390}) {  // the last four were wrong once
        const RandomCourse course = random_course(seed);
        const Compared compared = compare_with_plain(course, course.strength, kSolves);
        EXPECT_TRUE(compared.finished) << seed;
        EXPECT_TRUE(compared.wrong.empty()) << seed << in_lines(compared.wrong);
        faces += compared.faces, open += compared.open, learned += compared.learned;
    }
    // Faces on the way were solved to, and whole routes failed at full strength, of which the search learned something.
    EXPECT_GT(faces, 0);
    EXPECT_GT(open, 0);
    EXPECT_GT(learned, 0);
}

TEST(BackwardCoursesTests, SoItDoesWithPlannedWallHits) {
    std::vector<RandomCourse> courses;
    for (const int seed : {0, 6, 9, 95, 100002, 100017}) courses.push_back(random_course(seed));
    // Hits are asked for on those, but no route of theirs has one. On these each does: in the air, on the first tick, past a corner and
    // into an inner corner (the scenes of BackwardWallHitTests.AHitSavesTicks).
    const std::size_t random = courses.size();
    courses.push_back({{{"start", {0, -2, 0, 1, 1, 1}}, {"aside", {-4, .5, 0, -3, 1.5, 1}}, {"up", {-1, 1.5, 1, 0, 2, 2}}, {"goal", {-2, 1, 3, -1, 1.5, 4}},
                        {"wall", {-2, 3, 1, -1, 6, 2}}, {"tall", {0, 1.5, 1, 1, 4.5, 2}}},
                       {"start", "goal"}, {.6587841469990847, .41351302922153355}});
    courses.push_back({{{"start", {0, 0, 0, 1, 1, 1}}, {"beside", {1, .5, 0, 2, 1, 1}}, {"step", {2, -1.5, 4, 3, 1.5, 5}}, {"goal", {3, -1, 4, 4, 2, 5}},
                        {"behind", {0, 1, -1, 1, 3, 0}}, {"over", {4, 3, 4, 5, 3.5, 5}}, {"before", {4, .5, 3, 5, 2, 4}}},
                       {"start", "goal"}, {.4033176462900448, .3247586274768112}, 1., {-.08651217288803363, -.180525189695055}});
    courses.push_back({{{"start", {0, -2, 0, 1, 1, 1}}, {"up", {-4, 1, -1, -3, 2, 0}}, {"goal", {-3, 2.5, 2, -2, 3, 3}}, {"taller", {-4, 1.5, 2, -3, 3.5, 3}}, {"over", {-3, 3, 0, -2, 5, 1}}},
                       {"start", "goal"}, {.7426135784713424, .6127518950587711}, 1., {-.10023550545650294, -.01613672894676892}});
    courses.push_back({{{"start", {0, 0, 0, 1, 1, 1}}, {"wallx", {1, 1, -1, 2, 4, 2}}, {"wallz", {-1, 1, 1, 1, 4, 2}}, {"goal", {-3, 0, -3, -2, 1, -2}}}, {"start", "goal"}, {.65, .65}, 1., {.3, .2}});
    for (std::size_t n = 0; n < courses.size(); ++n) {
        const RandomCourse& course = courses[n];
        const std::optional<std::int64_t> without = compare_with_plain(course, course.strength, kSolves).ticks;
        const Compared compared = compare_with_plain(course, course.strength, kSolves, true);
        EXPECT_TRUE(compared.finished) << n;
        EXPECT_TRUE(compared.wrong.empty()) << n << in_lines(compared.wrong);
        if (without) EXPECT_LE(compared.ticks.value(), *without) << n;
        if (n >= random) EXPECT_GT(compared.hits, 0u) << n;
    }
}

TEST(BackwardCoursesTests, SoItDoesWithWeakerPresses) {
    // Random courses hardly ever need one, so these are small scenes that do, each begun from several places. The plain search asks
    // every tick on the ground, not only those that lack push.
    struct Tight {
        std::vector<std::pair<std::string, std::array<double, 6>>> blocks;
        std::vector<std::array<double, 2>> starts;
        std::array<double, 2> speed;
    };
    const std::vector<Tight> scenes{
        {{{"start", {0, -2, 0, 1, 1, 1}}, {"goal", {-1, -.5, 0, 0, 2.5, 1}}, {"b1", {-1, -1, -4, 0, 2, -3}}, {"b3", {0, 1.5, -1, 1, 2, 0}}}, {{.365, .434}, {.445, .334}}, {.19804, -.01958}},
        {{{"start", {0, -2, 0, 1, 1, 1}}, {"b2", {-1, -1, 0, 0, 2, 1}}, {"goal", {-1, 2, 2, 0, 2.5, 3}}, {"b1", {3, 1.5, 2, 4, 2, 3}}}, {{.539, .698}, {.419, .848}, {.739, .648}}, {0., 0.}},
        {{{"start", {0, -2, 0, 1, 1, 1}}, {"b1", {1, -1.5, -4, 2, 1.5, -3}}, {"b2", {0, -1, -1, 1, 2, 0}}, {"goal", {1, 1, 3, 2, 1.5, 4}}, {"b4", {1, 1.5, 2, 2, 3, 3}}, {"b5", {0, 1.5, 2, 1, 4, 3}}},
         {{.746, .567}, {.706, .317}}, {0., 0.}}};
    int with_press = 0;
    for (std::size_t n = 0; n < scenes.size(); ++n)
        for (const std::array<double, 2>& at : scenes[n].starts) {
            const RandomCourse course{scenes[n].blocks, {"start", "goal"}, at, 1., scenes[n].speed};
            const Compared compared = compare_with_plain(course, 1., kSolves, false, true);
            const std::string name = std::to_string(n) + " from " + std::to_string(at[0]) + " " + std::to_string(at[1]);
            EXPECT_TRUE(compared.finished) << name;
            EXPECT_TRUE(compared.wrong.empty()) << name << in_lines(compared.wrong);
            with_press += compared.presses > 0;
            const Compared both = compare_with_plain(course, 1., kSolves, true, true);
            EXPECT_TRUE(both.finished) << name;
            EXPECT_TRUE(both.wrong.empty()) << name << " with wall hits" << in_lines(both.wrong);
        }
    EXPECT_GE(with_press, 5);
}

TEST(BackwardCoursesTests, MovesImpossibleAtFullStrengthFromAnywhereAreLearnedAndPressed) {
    // Eleven blocks of Real11, b18 to b21. With wall hits the search is a tick faster, and on the way it learns moves in a row that are
    // impossible at full strength from anywhere, which a press makes work.
    const std::vector<std::pair<std::string, std::array<double, 6>>> blocks{
        {"b8", {-1, 2.5, -4, 0, 5, -3}},  {"b9a", {-1, 3, -3, 0, 4.5, -2}}, {"b9b", {-1, 3, -2, 0, 3.5, -1}}, {"b10", {-1, 3, -1, 0, 4, 0}},     {"b14", {-1, -5, 0, 0, 12, 1}},  {"b15", {0, 4, 0, 2, 5, 1}},
        {"start", {0, .5, 0, 1, 1, 1}},   {"b19", {1, .5, 0, 2, 1.5, 1}},   {"b20", {2, 1.5, 0, 3, 2, 2}},    {"goal", {1.875, 5, -3, 3, 6, -2}}, {"b22", {0, 2.5, -5, 3, 3, -4}}};
    const Scene scene = course(blocks, {.3425671960482, .480783404218}, {-.008785441498787922, -.015006912528884414});
    for (const auto& [hits, ticks] : std::vector<std::pair<bool, std::int64_t>>{{false, 53}, {true, 52}}) {
        backward::BackwardOptions options;
        options.weaker_presses = true, options.wall_hits = hits;
        options.solve_to_faces = false;  // else a search on the way learns it, whose counts aren't the result's
        int left = kSolves;
        backward::BackwardServices services;
        services.full_strength = [](const Problem& p) { return prove_full_strength(p, [] {}); };
        services.pushes = [](const TickProblem& p, const std::vector<double>& full) { return prove_full_strength(p, full, [] {}); };
        services.check = [] {};
        services.before_solve = [&] {
            if (--left < 0) throw Timeout(Termination::deadline, "out of solves");
        };
        const backward::BackwardResult out = backward::search_backward(scene, {scene_geometry(scene).start_face(scene).name, "goal"}, options, services);
        ASSERT_TRUE(out.route) << hits;
        EXPECT_EQ(ticks, out.route->ticks);
        EXPECT_EQ(hits, out.counts.runs_at_full_strength > 0);  // without hits no route of 53 ticks or fewer needs those moves
        EXPECT_EQ(hits, out.counts.presses > 0);
        EXPECT_TRUE(replays(scene, *out.route));
    }
}

TEST(BackwardCoursesTests, NoPlayOfRandomKeysIsFasterThanTheSearch) {
    int as_fast = 0;
    for (const int seed : {0, 6, 9, 12, 15, 100002, 100017}) {
        const Played compared = compare_with_plays(random_course(seed), 5000, kSolves);
        EXPECT_TRUE(compared.finished) << seed;
        EXPECT_TRUE(compared.wrong.empty()) << seed << in_lines(compared.wrong);
        as_fast += compared.played && compared.played == compared.ticks;
    }
    EXPECT_GT(as_fast, 0);  // else the player is too slow to show anything
}

TEST(BackwardCoursesTests, AStepOntoTheGoalMayMeetALowerBlocksSideFirst) {
    // The feet fall by 0.0784 in a tick that starts over no floor, below the top of a block a little lower than the start. Its side
    // is in front of the goal's, and starts the step onto the goal as well (owner, 2026-12-30).
    const auto ticks = [](RandomCourse course) {
        course.anchors = {"start", "goal"};
        const Played compared = compare_with_plays(course, 20000, kSolves);
        EXPECT_TRUE(compared.finished);
        EXPECT_TRUE(compared.wrong.empty()) << in_lines(compared.wrong);
        EXPECT_EQ(compared.played, compared.ticks);
        return compared.ticks;
    };
    for (const double top : {.9, .925, .9375, .96875, 1.})  // the first is below the fall, the last as high as the start
        EXPECT_EQ(7, ticks({{{"start", {0, 0, -.625, 2, 1, .375}}, {"low", {-1.2875, 0, -.125, -.9125, top, .125}}, {"goal", {-1.5375, 0, -1, -1.0375, 1.375, 0}}}, {}, {.75, -.125}})) << top;
    EXPECT_EQ(4, ticks({{{"start", {-1, 0, 0, 1, 1, 3}}, {"lip", {-1, 0, -.9, 1, .95, -.8}}, {"goal", {-1, 0, -2.9, 1, 1, -.9}}}, {}}));
}

TEST(BackwardCoursesTests, ALowerBlockCoversTheGoalsSideAndStartsTheStep) {
    // At the feet's height the goal's side is covered by a block between the two in height, whose own side starts the step onto the
    // goal. Each route is one tick faster than any without that step, and the final replay, which knows nothing of the edges listed,
    // ends on the goal.
    const auto ticks = [](RandomCourse course, bool turned) {  // with x and z swapped: the game moves in x first
        course.anchors = {"start", "goal"};
        if (turned) {
            for (auto& [name, box] : course.blocks) std::swap(box[0], box[2]), std::swap(box[3], box[5]);
            std::swap(course.at[0], course.at[1]);
        }
        const Solved solved = solve_backward(course.fixture(), kSolves, worker());
        EXPECT_TRUE(solved.finished);
        EXPECT_TRUE(solved.replays);
        return solved.ticks;
    };
    for (const bool turned : {false, true})
        for (const double top : {1.0625, 1.25}) {
            // Beside the goal: the last tick's x move meets it, the z move goes on round the goal's corner.
            EXPECT_EQ(6, ticks({{{"start", {-3, 0, -4, 2, 1, 6}}, {"goal", {2, 0, 0, 3, 1.5, 1}}, {"low", {2, 0, 1, 3, top, 6}}}, {}, {.5, 1.9}}, turned)) << top << turned;
            // In front of all of the goal, thinner than a tick's move: over it in one.
            EXPECT_EQ(9, ticks({{{"start", {-4, 0, -3, 1.875, 1, 4}}, {"goal", {2, 0, -3, 3, 1.5, 4}}, {"low", {1.875, 0, -3, 2, top, 4}}}, {}, {-.5, .5}}, turned)) << top << turned;
        }
}

TEST(BackwardCoursesTests, TheRepairLosesNoClearPathFromElsewhere) {
    int hit = 0, passed = 0;
    for (const Posts kind : kPosts)
        for (int seed = 0; seed < 40; ++seed)
            if (const std::optional<RandomCourse> course = random_posts(kind, seed)) {
                const Attacked attacked = attack_jumps(*course, 20);
                EXPECT_TRUE(attacked.wrong.empty()) << seed << in_lines(attacked.wrong);
                hit += attacked.hit, passed += attacked.passed;
            }
    EXPECT_GT(hit, 0);
    EXPECT_GT(passed, 0);
}

TEST(BackwardCoursesTests, ItIsAsFastAsOtherSolversOnRealStretches) {
#ifndef PKC_NUMERICS_WORKER
    GTEST_FAIL() << "pkc_numerics_worker is not built (PKC_CASADI_ROOT)";
#endif
    // Routes the parkour mod's own route search found on the whole map, from the same start (2026-12-29).
    for (const auto& [name, ticks] : std::vector<std::pair<std::string, int>>{{"209-to-280", 71}, {"706-to-792", 86}, {"449-to-534", 82}}) {
        const Solved solved = solve_backward(linkcraft(name), kSolves, worker());
        ASSERT_TRUE(solved.ticks) << name;
        EXPECT_LE(*solved.ticks, ticks) << name;
        EXPECT_TRUE(solved.replays) << name;
    }
}

}  // namespace
}  // namespace pkc
