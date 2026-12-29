// choices_from_anywhere against the open generators asked in each rectangle of the launch by itself.
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/program.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/vertical.hpp"
#include "support/backward.hpp"
#include "support/generation.hpp"

namespace pkc {
namespace {

using test::course;
using test::stairs;

std::string text_of(const Profile& profile, const std::optional<std::string>& support) {
    return dumps(to_value(profile), true, true) + support.value_or("-");
}

// A scene with the player at a point of `face` that the generators take to be in rectangle `r`; none where every point of
// it is in a larger one too.
std::optional<Scene> standing_in(const Scene& scene, const Face& face, const Region& r) {
    for (const double u : {.5, .05, .95})
        for (const double v : {.5, .05, .95}) {
            const Scene at = backward::scene_from(scene, face.name, {r[0] + u * (r[2] - r[0]), r[1] + v * (r[3] - r[1])});
            GenerationContext c;
            c.program = std::make_shared<const Program>(test::empty_program(to_value(at.initial)));
            c.state = c.program->initial;
            c.scene = std::make_shared<const GenerationScene>(at);
            if (last_held_rectangle(c, face) == r) return at;
        }
    return std::nullopt;
}

// Every move the open generators give on `launch`, asked standing in each rectangle and after each run tick there, with
// those that differ in nothing but their rectangles as one, held to the box around them.
std::set<std::string> asked_one_by_one(const Scene& scene, const Launch& launch) {
    const Face& face = scene_geometry(scene).face(launch.face);
    std::vector<GenerationContext> asks;
    for (const Region& r : face.regions) {
        const std::optional<Scene> at = standing_in(scene, face, r);
        if (!at) continue;
        GenerationContext c;
        Program program = test::empty_program(to_value(at->initial));
        if (launch.supported) program.terminal_support = face.name;
        c.program = std::make_shared<const Program>(std::move(program));
        c.state = rest_state(launch.feet);
        c.scene = std::make_shared<const GenerationScene>(*at);
        c.any_start = true;
        c.launch = launch;
        asks.push_back(std::move(c));
    }
    struct Alike {
        MovementChoice first;
        std::map<std::int64_t, Region> box;
    };
    std::map<std::string, Alike> made;
    const std::size_t standing = asks.size();
    for (std::size_t n = 0; n < asks.size(); ++n)
        for (const MovementType kind : {MovementType::normal, MovementType::stepping, MovementType::ceiling})
            for (const MovementChoice& choice : generate_choices(kind, asks[n])) {
                if (n < standing && launch.supported && choice.profile.duration == 1 && !choice.profile.jump.at(0) &&
                    choice.terminal_support == face.name) {
                    GenerationContext later = asks[n];
                    later.program = std::make_shared<const Program>(append_choice(*later.program, choice).value());
                    asks.push_back(std::move(later));
                }
                Profile rest = choice.profile;
                for (ConstraintRow& r : rest.position_constraints)
                    if (holds_rectangle(rest.case_events, r)) r.rhs = 0.;
                const std::map<std::int64_t, Region> held = split_rectangles(choice.profile).held;
                const auto [one, fresh] = made.try_emplace(text_of(rest, choice.terminal_support), Alike{choice, held});
                if (!fresh)
                    for (auto& [state, box] : one->second.box) box = bounding_region({box, held.at(state)});
            }
    std::set<std::string> out;
    for (auto& [_, one] : made) {
        Profile& p = one.first.profile;
        for (ConstraintRow& r : p.position_constraints)
            if (holds_rectangle(p.case_events, r))
                r.rhs = one.box.at(*r.t1)[(r.mode == ConstraintMode::x ? 0 : 1) + (r.cmp == Comparison::less_equal ? 2 : 0)];
        out.insert(text_of(p, one.first.terminal_support));
    }
    return out;
}

constexpr double kNoLimit = 100.;  // a speed that reaches every rectangle in time: the open generators know no reach

std::set<std::string> asked_once(const Scene& scene, const Launch& launch) {
    std::set<std::string> out;
    for (const MovementChoice& choice : choices_from_anywhere(scene, launch, kNoLimit, [] {}))
        EXPECT_TRUE(out.insert(text_of(choice.profile, choice.terminal_support)).second);  // none twice
    return out;
}

// An L of two rectangles beside a taller step in its corner, under a low ceiling at one end, with faces below.
Scene ell() {
    return course({{"start", {0, 0, 0, 5, 1, 1}}, {"arm", {0, 0, 1, 1, 1, 5}}, {"step", {1, 0, 1, 2, 1.5, 2}},
                   {"roof", {3, 2.9, 0, 5, 4, 1}}, {"low", {2, 0, 4, 4, .5, 5}}, {"goal", {7, 0, 0, 9, 1, 2}}},
                  {.5, .5});
}
// A face with a notch in one side, 0.9 wide and so 0.3 for the player: a run tick steps over it.
Scene notched() {
    return course({{"start", {0, 0, 0, 2, 1, 2}}, {"far", {2.9, 0, 0, 4, 1, 2}}, {"back", {0, 0, 2, 4, 1, 3}},
                   {"goal", {6, 0, 0, 8, 1.25, 2}}},
                  {.5, .5});
}

TEST(GenerationAnywhereTests, OneAskGivesWhatEveryRectangleGives) {
    std::size_t several = 0, moves = 0, over_a_notch = 0;
    for (const Scene& scene : {stairs(), ell(), notched()})
        for (const Face* face : scene_geometry(scene).contact_faces(1, 1)) {
            const Launch launch = scene_geometry(scene).launch_on(face->name);
            for (const MovementChoice& choice : choices_from_anywhere(scene, launch, kNoLimit, [] {}))
                over_a_notch += choice.terminal_support == face->name && !choice.profile.case_events.empty() &&
                                choice.profile.case_events.back().movement_case == MovementCase::normal_step;
            const std::set<std::string> once = asked_once(scene, launch);
            EXPECT_EQ(asked_one_by_one(scene, launch), once) << face->name;
            several += face->regions.size() > 1;
            moves += once.size();
        }
    EXPECT_GT(several, 1u);
    EXPECT_GT(over_a_notch, 0u);
    EXPECT_GT(moves, 100u);
}

TEST(GenerationAnywhereTests, APretendFaceToo) {
    const Scene scene = ell();
    for (const Face* face : scene_geometry(scene).contact_faces(1, 1)) {
        const Launch launch{face->name, face->plane + .2, false};
        const std::set<std::string> once = asked_once(scene, launch);
        EXPECT_FALSE(once.empty()) << face->name;
        EXPECT_EQ(asked_one_by_one(scene, launch), once) << face->name;
    }
}

TEST(GenerationAnywhereTests, ACheckThatThrowsStopsIt) {
    const Scene scene = ell();
    const Launch launch = scene_geometry(scene).launch_on(scene_geometry(scene).start_face(scene).name);
    int asked = 0;
    EXPECT_THROW(choices_from_anywhere(scene, launch, kFastest, [&] { if (++asked == 3) throw std::runtime_error("stop"); }),
                 std::runtime_error);
    EXPECT_EQ(3, asked);
}

TEST(GenerationAnywhereTests, ARectangleOutOfReachIsNoPartOfTheBox) {
    // The goal face is an L: one rectangle along z beside the start, and one along x at its far end, 5.4 from the start in z.
    const Scene scene = course({{"start", {-2, 0, -2, 2, 1, 2}}, {"near", {5, 0, -2, 6, 1, 10}}, {"far", {6, 0, 8, 14, 1, 10}},
                                {"goal", {5, 0, -20, 6, 1, -18}}});
    const SceneGeometry& geometry = scene_geometry(scene);
    const auto furthest = [&](double fastest) {  // in x, of the jumps that land on it
        double out = -INFINITY;
        for (const MovementChoice& choice : choices_from_anywhere(scene, geometry.launch_on("start"), fastest, [] {}))
            if (choice.terminal_support == geometry.block_top("near").name && choice.profile.jump.at(0))
                for (const auto& [state, box] : split_rectangles(choice.profile).held) out = std::max(out, box[2]);
        return out;
    };
    EXPECT_NEAR(14.3, furthest(kNoLimit), 1e-3);  // less the rows' margin
    EXPECT_NEAR(6.3, furthest(kFastest), 1e-3);
}

}  // namespace
}  // namespace pkc
