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
#include "pkc/scene/static_collision.hpp"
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

// Whether a move goes up over an edge from below: a step, a slab boost, a blip or a blip up. From anywhere they are one per
// edge (AWayUpOverAnEdgeIsWhatTheReplayTakesForAStep). Not a level step, which crosses a gap.
bool up_an_edge(const Scene& scene, const Launch& launch, const Profile& profile) {
    return std::any_of(profile.case_events.begin(), profile.case_events.end(), [&](const CaseEvent& e) {
        return e.movement_case == MovementCase::slab_boost || e.movement_case == MovementCase::blip || e.movement_case == MovementCase::blip_up ||
               (e.movement_case == MovementCase::normal_step && scene_geometry(scene).face(*e.face).plane > launch.feet);
    });
}

// Every other move the open generators give on `launch`, asked standing in each rectangle and after each run tick there, with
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
                if (up_an_edge(scene, launch, choice.profile)) continue;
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
    std::set<std::string> out, up;
    for (const MovementChoice& choice : choices_from_anywhere(scene, launch, kNoLimit, [] {}))
        EXPECT_TRUE((up_an_edge(scene, launch, choice.profile) ? up : out).insert(text_of(choice.profile, choice.terminal_support)).second);  // none twice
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

TEST(GenerationAnywhereTests, AWayUpOverAnEdgeIsWhatTheReplayTakesForAStep) {
    // A top shaped like a U on the start face: its line at x 1.7 is two edges with a gap between them. For random places on the
    // tick up onto it, a move allows them exactly when the replay takes the tick for that step.
    const auto holds = [](const std::vector<ConstraintRow>& rows, std::int64_t state, const std::array<double, 2>& at, double slack) {
        return std::all_of(rows.begin(), rows.end(), [&](const ConstraintRow& r) {
            const double v = at[r.mode == ConstraintMode::x ? 0 : 1];
            return r.t1 != state || (r.cmp == Comparison::less_equal ? v <= r.rhs + slack : v >= r.rhs - slack);
        });
    };
    std::map<MovementCase, int> steps;
    int held = 0;
    unsigned seed = 1;
    const auto random = [&](double lo, double hi) {
        seed = seed * 1103515245u + 12345u;
        return lo + (hi - lo) * static_cast<double>(seed >> 8) / static_cast<double>(1u << 24);
    };
    for (const double height : {1.5, 1.1}) {
        const Scene scene = course({{"start", {-6, 0, -8, 10, 1, 9}}, {"spine", {3.6, 1, -3, 5, height, 5}}, {"arm1", {2, 1, -2, 3.6, height, 1}},
                                    {"arm2", {2, 1, 2.2, 3.6, height, 4}}, {"goal", {14, 0, 0, 15, 1, 1}}});
        const SceneGeometry& geometry = scene_geometry(scene);
        const Face& top = geometry.block_top("spine");
        const Launch launch = geometry.launch_on(geometry.block_top("start").name);
        const auto over = [&](const std::array<double, 2>& p, double slack) {
            return std::any_of(top.regions.begin(), top.regions.end(), [&](const Region& r) {
                return r[0] - slack <= p[0] && p[0] <= r[2] + slack && r[1] - slack <= p[1] && p[1] <= r[3] + slack;
            });
        };
        // Whether the tick meets a side of the top between the ends of its edge: X moves first, then Z.
        const auto meets_an_edge = [&](const std::array<double, 2>& from, const std::array<double, 2>& to) {
            return std::any_of(top.edges.begin(), top.edges.end(), [&](const Edge& e) {
                const std::size_t across = e.axis == 0 ? 0 : 1;
                const double sign = static_cast<double>(e.sign), along = e.axis == 0 ? from[1] : to[0];
                return sign * (from[across] - e.coordinate) > 0 && sign * (to[across] - e.coordinate) < 0 && e.lo < along && along < e.hi;
            });
        };
        // The moves off the floor that go up onto it, by the case and the tick, and their feet there.
        std::map<std::tuple<MovementCase, std::int64_t, double>, std::vector<MovementChoice>> moves;
        for (MovementChoice& m : choices_from_anywhere(scene, launch, kNoLimit, [] {}))
            for (const CaseEvent& e : m.profile.case_events)
                if (m.profile.case_events.size() == 1 && e.face == top.name && up_an_edge(scene, launch, m.profile)) {
                    moves[{e.movement_case, e.input, m.profile.position.at(static_cast<std::size_t>(e.input))}].push_back(std::move(m));
                    break;
                }
        for (const auto& [key, choices] : moves) {
            const auto& [kind, input, feet] = key;
            const Profile& p = choices.front().profile;
            const auto t = static_cast<std::size_t>(input);
            for (int i = 0; i < 20000; ++i) {
                const std::array<double, 2> move{random(-.68, .68), random(-.68, .68)}, from{random(1., 6.), random(-4., 6.)}, to{from[0] + move[0], from[1] + move[1]};
                if (over(from, 1e-3)) continue;
                SceneCheckRequest request;
                request.positions = {{from[0], feet, from[1]}, {to[0], p.position.at(t + 1), to[1]}};
                request.movement = {{move[0], p.jump.at(t) ? kJumpVelocity : p.velocity.at(t), move[1]}};
                request.expected_ground = {p.grounded.at(t), p.grounded.at(t + 1)};
                SceneContact contact;
                contact.state = 1, contact.axis = 1, contact.direction = -1, contact.plane = p.position.at(t + 1);
                contact.face = top.name, contact.movement_case = kind;
                request.contacts = {contact};
                const bool stepped = check_scene(geometry, *scene.collision_scene, request, std::nullopt).feasible;
                const auto allowed = [&](double slack) {
                    return std::any_of(choices.begin(), choices.end(), [&](const MovementChoice& c) {
                        return holds(c.profile.position_constraints, input, from, slack) && holds(c.profile.position_constraints, input + 1, to, slack);
                    });
                };
                steps[kind] += stepped;
                if (stepped && over(to, 0.)) EXPECT_TRUE(allowed(2e-4)) << from[0] << ' ' << from[1] << " to " << to[0] << ' ' << to[1];
                if (!allowed(0.)) continue;
                EXPECT_TRUE(meets_an_edge(from, to)) << from[0] << ' ' << from[1] << " to " << to[0] << ' ' << to[1];
                if (over(to, 0.)) EXPECT_TRUE(stepped) << from[0] << ' ' << from[1] << " to " << to[0] << ' ' << to[1];
                ++held;
            }
            EXPECT_EQ(top.edges.size(), choices.size());  // one move for each edge, however many rectangles lie behind it
        }
    }
    EXPECT_EQ(4u, steps.size());
    for (const auto& [kind, n] : steps) EXPECT_GT(n, 500);
    EXPECT_GT(held, 2000);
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
