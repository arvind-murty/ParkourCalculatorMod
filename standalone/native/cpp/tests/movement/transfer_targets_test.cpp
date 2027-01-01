// TransferTargets against the transfer table itself, within the same reach.
#include "pkc/movement/transfer_targets.hpp"

#include <algorithm>
#include <array>
#include <map>
#include <random>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "movement/travel.hpp"
#include "pkc/movement/transfer_table.hpp"
#include "support/backward.hpp"

namespace pkc {
namespace {

using test::course;

// What the table's own rows allow: every target with its fewest ticks. `kinds`: what it met.
std::map<Launch, std::int64_t> by_the_table(const Scene& scene, const Launch& launch, double fastest, std::set<std::string>& kinds) {
    const SceneGeometry& geometry = scene_geometry(scene);
    const Face& from = geometry.face(launch.face);
    const Travel jumps(fastest, true), walks(fastest, false);
    const TransferReach reach{
        [&](bool jumping, const HeldRegions& held) { return (jumping ? jumps : walks).from_launch(from, held); },
        [&](bool jumping, const HeldRegions& held) { return (jumping ? jumps : walks).all_along(held); }};
    std::map<Launch, std::int64_t> out;
    const auto add = [&](const Launch& target, std::int64_t ticks) {
        const auto [known, fresh] = out.emplace(target, ticks);
        if (!fresh) known->second = std::min(known->second, ticks);
    };
    const TransferTable table = transfer_table(scene, geometry, launch, reach, [&](const AirborneStart& start) {
        kinds.insert("start " + std::to_string(static_cast<int>(start.kind)));
        for (const FlightEnding& ending : start.endings) {
            kinds.insert("ending " + std::to_string(static_cast<int>(ending.kind)));
            add(ending.target, ending.airtime);
        }
    });
    for (const GroundMove& move : table.ground) {
        kinds.insert("ground " + std::to_string(static_cast<int>(move.kind)));
        add(move.target, move.airtime);
    }
    if (table.run_tick) add(launch, 1);
    return out;
}

std::string text_of(const std::map<Launch, std::int64_t>& targets) {
    std::string out;
    for (const auto& [launch, ticks] : targets)
        out += launch.face + (launch.supported ? " " : "^") + std::to_string(launch.feet) + " in " + std::to_string(ticks) + "\n";
    return out;
}

TEST(TransferTargetsTests, TheTargetsAreTheTablesOwn) {
    const std::vector<Scene> scenes{
        test::stairs(),
        // Steps up and down, a lid to hit and one to grind along, and tops around an L-shaped floor with a hole.
        course({{"start", {-3, 0, -3, 1, 1, 3}}, {"arm", {1, 0, 1, 5, 1, 3}}, {"half", {1, 0, -1, 2, 1.5, 0}}, {"step", {-4, 0, -1, -3, 1.55, 1}},
                {"lid", {-2, 3.2, -2, 0, 4, 0}}, {"lowlid", {2, 3, 1, 4, 4, 3}}, {"tall", {5, 0, 0, 6, 2, 3}}, {"goal", {8, 0, 0, 10, 2, 2}}}),
        course({{"start", {-2, 0, -2, 2, 1, 2}}, {"under", {-6, -1, -6, 8, 0, 6}}, {"slab", {2, 0, -2, 4, 1.5, 0}}, {"level", {2.7, 0, .7, 4, 1, 2}},
                {"sunk", {-2, 0, 2.6, 0, .95, 4}}, {"post", {4.5, 0, -1, 5, 3, 1}}, {"goal", {6, 0, -2, 8, 1.2, 2}}}),
        // Lower blocks that cover the side a step or a slab boost goes over, in front of it and beside it: theirs starts it as well.
        course({{"start", {-3, 0, -4, 1.875, 1, 4}}, {"stair", {1.875, 0, -4, 2, 1.25, 0}}, {"half", {2, 0, -4, 4, 1.5, 0}}, {"third", {2, 0, 1, 3, 1.375, 2}},
                {"beside", {2, 0, 2, 3, 1.0625, 4}}, {"low", {-5, 0, -4, -3, .5625, 4}}, {"edge", {2, 1.5, -5, 4, 2, -4}}, {"goal", {6, 0, -4, 8, 2, 0}}}),
        // Corners to clip, from a tenth of a block to more than a jump above the floor beside them.
        course({{"start", {-2, 0, -2, 1, 1, 2}}, {"floor", {1, 0, -4, 9, .5, 4}}, {"tenth", {3, 0, 2, 4, .6, 3}}, {"half", {5, 0, 2, 6, 1, 3}},
                {"one", {3, 0, -2, 4, 1.5, -1}}, {"most", {5, 0, -2, 6, 1.7, -1}}, {"more", {7, 0, -2, 8, 2, -1}}, {"goal", {7, 0, 2, 8, 1.25, 3}}}),
        // Lids at two heights, each height on both sides of the start: which landing goes with which lid is asked of all at once.
        course({{"start", {-1, 0, -1, 1, 1, 1}}, {"right", {1.5, 3.2, -1, 2, 4, 1}}, {"left", {-2, 3.2, -1, -1.5, 4, 1}}, {"rail", {1, 3, -3, 2, 3.5, -2}},
                {"other", {-2, 3, 2, -1, 3.5, 3}}, {"goal", {4, 0, -1, 6, 1, 1}}, {"behind", {-6, 0, -1, -4, 1.4, 1}}, {"aside", {0, 0, 3.5, 2, .8, 5}}})};
    std::set<std::string> kinds;
    int pretend = 0, launches = 0;
    for (const Scene& scene : scenes) {
        TransferTargets targets(scene);
        // Every launch from the start on, pretend faces among them, asked of the one object.
        std::vector<Launch> known{scene_geometry(scene).launch_on(scene_geometry(scene).block_top("start").name)};
        for (std::size_t i = 0; i < known.size() && i < 60; ++i) {
            const Launch from = known[i];
            const auto expected = by_the_table(scene, from, kFastest, kinds), found = targets.of(from, kFastest);
            ASSERT_EQ(text_of(expected), text_of(found)) << "from " << from.face << " at " << from.feet;
            for (const auto& [to, ticks] : found)
                if (std::find(known.begin(), known.end(), to) == known.end()) known.push_back(to);
            ++launches, pretend += !from.supported;
        }
        // A faster start reaches at least as much, as the table has it too.
        EXPECT_EQ(text_of(by_the_table(scene, known.front(), 1., kinds)), text_of(targets.of(known.front(), 1.)));
    }
    EXPECT_GT(launches, 60);
    EXPECT_GT(pretend, 20);
    for (const std::string kind : {"start 0", "start 1", "start 2", "start 3", "start 4", "start 5", "ending 0", "ending 1", "ending 2",
                                   "ending 3", "ending 4", "ground 0", "ground 1", "ground 2", "ground 3"})
        EXPECT_TRUE(kinds.count(kind)) << kind;
}

TEST(TransferTargetsTests, NoPlaceIsMissingOrTooFarOnAnyOfManyCourses) {
    // The search checks each move it lists against the map, but a place the map puts too far away may never get its moves listed. So here
    // every place is asked. Blocks beside each other that cover parts of each other's sides, on a quarter block grid: for each kind of
    // move there are edges that are open, covered by a lower block, or closed.
    std::mt19937 random(1);
    const auto pick = [&](std::initializer_list<double> of) { return *(of.begin() + static_cast<std::ptrdiff_t>(random() % of.size())); };
    std::map<std::string, int> kinds;
    int launches = 0;
    for (int n = 0; n < 400; ++n) {
        std::vector<std::pair<std::string, std::array<double, 6>>> blocks{{"start", {0, 0, 0, 1, 1, 1}}, {"goal", {-8, 0, -8, -7, 1, -7}}};
        for (std::size_t k = 0, many = 2 + random() % 4; k < many; ++k) {
            const double x = pick({-.75, -.25, 0., .25, .75, 1., 1.25, 1.5, 2.}), z = pick({-1., -.5, -.25, 0., .25, .5, .75, 1.}), w = pick({.25, .25, .5, 1.}), d = pick({.25, .5, 1., 1.});
            const double low = pick({0., 0., 0., 0., 0., 2.8, 3.}), top = low > 0 ? low + .5 : pick({.5, .75, .9375, .9375, 1., 1., 1.1875, 1.25, 1.5, 1.5, 1.5625, 2., 4.});
            if (low == 0. && x < 1 && x + w > 0 && z < 1 && z + d > 0) continue;  // in the start
            blocks.push_back({"b" + std::to_string(k), {x, low, z, x + w, top, z + d}});
        }
        const Scene scene = course(blocks);
        const SceneGeometry& geometry = scene_geometry(scene);
        TransferTargets targets(scene);
        std::vector<Launch> known;
        for (const Face* top : geometry.contact_faces(1, 1)) known.push_back(geometry.launch_on(top->name));
        for (std::size_t i = 0; i < known.size() && i < 20; ++i, ++launches) {
            const Launch from = known[i];
            std::set<std::string> met;
            const auto expected = by_the_table(scene, from, kFastest, met), found = targets.of(from, kFastest);
            for (const std::string& kind : met) ++kinds[kind];
            for (const auto& [to, ticks] : expected) {
                const auto there = found.find(to);
                ASSERT_TRUE(there != found.end()) << "course " << n << ": no " << to.face << " at " << to.feet << " from " << from.face << " at " << from.feet;
                ASSERT_LE(there->second, ticks) << "course " << n << ": " << to.face << " at " << to.feet << " from " << from.face << " at " << from.feet;
                if (std::find(known.begin(), known.end(), to) == known.end()) known.push_back(to);
            }
        }
    }
    EXPECT_GT(launches, 4000);
    for (const std::string kind : {"start 0", "start 1", "start 2", "start 3", "start 4", "start 5", "ending 0", "ending 1", "ending 2",
                                   "ending 3", "ending 4", "ground 0", "ground 1", "ground 2", "ground 3"})
        EXPECT_GT(kinds[kind], 20) << kind;
}

}  // namespace
}  // namespace pkc
