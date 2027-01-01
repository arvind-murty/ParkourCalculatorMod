#include "pkc/constraints/contacts.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/envelopes.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/io/store.hpp"
#include "pkc/movement/cases.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/movement/transfer_table.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/node.hpp"
#include "pkc/vertical.hpp"
#include "gate_internal.hpp"
#include "program_records.hpp"
#include "search/application_internal.hpp"
#include "schema.hpp"
#include "support/generation.hpp"
#include "support/movement.hpp"
#include "support/random.hpp"
#include "support/spatial.hpp"
#include "support/values.hpp"
#include "screen_records.hpp"

namespace pkc {
namespace {

using test::case_contact;
using test::ChoiceParts;
using test::event_choice;
using test::named_choice;
using test::faces_of;
using test::json;
using test::key;
using test::json_eq;
using test::empty_program;
using test::generated;
using test::nodes;
using test::random_box_request;
using test::real11_inputs;
using test::standalone_json;

const double kBodyHeight = f32(1.8);     // the player's height
const double kHalfWidth = f32(0.6) / 2;  // half the player's width

using Named = std::vector<std::pair<std::string, Value>>;

Scene box_scene(const Value& solids, const Named& tops) {
    Scene scene;
    scene.collision_scene.emplace().solids = test::boxes_of(solids);
    for (std::size_t i = 0; i < tops.size(); ++i) {
        const Box& box = scene.collision_scene->solids.at(i);
        scene.blocks.push_back({tops[i].first, static_cast<std::int64_t>(i), {box[0], box[3], box[2], box[5]},
                                num(tops[i].second)});
    }
    scene.geometry = build_scene_geometry(scene);
    return scene;
}

const double kRestCarry = -kGravity * kYDrag;  // the vertical carry at rest

// ExposedTopTests' state: at rest on the ground at `feet` (1.2 by default, a pretend face over the scenes' floors).
Value landing_state(double feet) {
    return object({{"position", real(feet)}, {"velocity", real(kRestCarry)}, {"onGround", boolean(true)},
                   {"previousHorizontalCollision", boolean(false)}});
}

using test::scalar_program;

// A context for the normal choices from rest at `feet` (no gate), launching from the face there (a
// pretend face over the one under it when no top is at that height).
GenerationContext landing_context(const Scene& scene, double feet = 1.2) {
    GenerationContext c;
    c.program = std::make_shared<const Program>(scalar_program(landing_state(feet)));
    c.state = ScalarState{true, feet, false, kRestCarry};
    c.launch = test::launch_at(scene, feet);
    // The empty program stands where the scene starts: on a supported launch, the middle of its first rectangle (a
    // walk-off leaves from the rectangle holding it).
    Scene started = scene;
    if (c.launch && c.launch->supported) {
        const Region& r = scene_geometry(scene).face(c.launch->face).regions.at(0);
        started.start_face = c.launch->face;
        started.initial.position = {(r[0] + r[2]) / 2, feet, (r[1] + r[3]) / 2};
    }
    c.scene = std::make_shared<const GenerationScene>(started);
    c.any_start = true;
    return c;
}

std::vector<MovementChoice> floor_landings(GenerationContext c) {
    std::vector<MovementChoice> out;
    for (MovementChoice& choice : generate_choices(MovementType::normal, c))
        if (choice.terminal_support == std::string("floor")) out.push_back(std::move(choice));
    return out;
}

// ExposedTopTests.landings with no extra context keys.
std::vector<MovementChoice> landings(const Scene& scene) {
    return floor_landings(landing_context(scene));
}

Scene l_scene() {
    return box_scene(json("[[0, 0, 0, 2, 1, 2], [2, 0, 1, 3, 3, 2]]"), {{"floor", integer_value(1)}, {"pillar", integer_value(3)}});
}

TEST(ExposedTopTests, AMergedFaceGetsOneLandingPerApproach) {
    // floor and pad are flush at one height: one face, named for both, which the landings name.
    const Scene scene = box_scene(json("[[0, 0, 0, 2, 1, 2], [2, 0, 0, 4, 1, 2]]"), {{"floor", integer_value(1)}, {"pad", integer_value(1)}});
    const std::vector<MovementChoice> choices = generate_choices(MovementType::normal, landing_context(scene));
    Array supports;
    for (const MovementChoice& c : choices) supports.push_back(c.terminal_support ? text(*c.terminal_support) : kNull);
    EXPECT_TRUE(json_eq(json(R"(["floor+pad", "floor+pad"])"), array(supports)));
    bool all = true;
    for (const MovementChoice& c : choices) {
        const Value profile = to_value(c.profile);
        for (const Value& e : items(key(profile, "contactEvents")))
            all = all && json_equal(key(e, "face"), text("floor+pad")) && !get(fields(e), "boxes");
    }
    EXPECT_TRUE(all);
}

// The floor next to the taller pillar is an L of two rectangles: each landing on it is one choice per rectangle, whose
// own rows hold that rectangle at the landing's state and whose event carries no regions.
TEST(ExposedTopTests, ALandingOnTheClippedLIsOneChoicePerRectangle) {
    const Scene scene = l_scene();
    const Face& floor = scene_geometry(scene).face("floor");
    ASSERT_EQ(2u, floor.regions.size());
    const std::vector<MovementChoice> walk = landings(scene);
    EXPECT_FALSE(walk.empty());
    std::set<Region> held;
    for (const MovementChoice& choice : walk) {
        const Profile& profile = choice.profile;
        ASSERT_EQ(1u, profile.contact_events.size());
        const ContactEvent& event = profile.contact_events[0];
        EXPECT_TRUE(json_eq(json(R"(["floor", "landing"])"),
                            array({key(to_value(event), "face"), key(to_value(event), "role")})));
        EXPECT_FALSE(event.regions);
        const std::optional<Region> rectangle =
            contact_rectangle(profile.position_constraints, profile.case_events, event);
        ASSERT_TRUE(rectangle);
        // The rectangle's rows, a choice's: variant rows.
        EXPECT_TRUE(json_eq(
            to_value(with_part(finite_rows(1, *rectangle, contact_region_offset(event)), RowPart::variant)),
            to_value(profile.position_constraints)));
        held.insert(*rectangle);
    }
    EXPECT_EQ(std::set<Region>(floor.regions.begin(), floor.regions.end()), held);
    // The rectangles of one landing (same inputs) are variants of one move: one sibling key, one program each.
    const Program start = *landing_context(scene).program;
    const AnchorScene anchors(scene);
    std::map<std::string, std::set<std::string>> landings;  // sibling key -> program keys
    for (const MovementChoice& choice : walk) {
        const std::optional<Program> program = append_choice(start, choice);
        ASSERT_TRUE(program);
        landings[sibling_key(anchors, *program)].insert(program_key(*program));
    }
    EXPECT_TRUE(std::any_of(landings.begin(), landings.end(), [](const auto& l) { return l.second.size() == 2; }));
}

TEST(ExposedTopTests, ALandingBehindAnOrdinaryDecisionIsNotHeldForItsPosition) {
    // The leg runs +Z; the L's short rectangle ends at z 0.7, 0.8 behind a decision point at z 1.5, and at z 3 the
    // whole face is behind. With the landing rules off nothing is backward: each rectangle's landing is kept, a hop
    // back onto the launch face included (O11's fit, not O10, governs those): from the pretend face over the floor
    // and from the floor itself (a supported launch).
    const Scene scene = l_scene();
    for (const std::array<double, 2> point : {std::array<double, 2>{1., 1.5}, std::array<double, 2>{1., 3.}})
        for (const double feet : {1.2, 1.}) {
            const std::vector<MovementChoice> plain = floor_landings(landing_context(scene, feet));
            ASSERT_FALSE(plain.empty());
            GenerationContext c = landing_context(scene, feet);
            c.forward = Forward{point, leg_class(0., 1.).allowed};
            const std::vector<MovementChoice> found = floor_landings(c);
            ASSERT_EQ(plain.size(), found.size());
            for (std::size_t i = 0; i < found.size(); ++i) {
                EXPECT_FALSE(found[i].backward_verdict.has_value());
                EXPECT_TRUE(json_eq(to_value(plain[i].profile), to_value(found[i].profile)));
            }
        }
}

// A landing context whose decision at `d` heads to the target point `t` under `rules` (no gate: no reach clip).
GenerationContext rule_context(const Scene& scene, std::array<double, 2> d, std::array<double, 2> t,
                               BackwardRules rules) {
    GenerationContext c = landing_context(scene);
    c.forward = Forward{d, leg_class(t[0] - d[0], t[1] - d[1]).allowed, {{t[0], 1., t[1], t[0], 1., t[1]}}, "goal",
                        rules};
    return c;
}

Region floor_region(const MovementChoice& choice) {
    const Profile& p = choice.profile;
    return contact_rectangle(p.position_constraints, p.case_events, p.contact_events.at(0)).value();
}

TEST(ExposedTopTests, LandingRulesMeasureAgainstTheTargetAndReserveOnlyWhenOn) {
    // The player stands on a perch at 1.2 along the floor's +X side (the launch face), so a landing on the floor is
    // judged; the perch clips only the floor's +X side, which no measure below reads.
    const Scene scene = box_scene(json("[[0, 0, 0, 2, 1, 2], [2, 0, 0, 3, 1.2, 2]]"),
                                  {{"floor", integer_value(1)}, {"perch", real(1.2)}});
    const BackwardRules count{RuleMode::count, RuleMode::count, 0., 0.};
    // From (-3, 1) toward (-3, 3) the floor lies to the +X side; its corner nearest the target is (x0, z1), farther from
    // the target than the decision point and before the target's line.
    const std::vector<MovementChoice> sideways = floor_landings(rule_context(scene, {-3., 1.}, {-3., 3.}, count));
    ASSERT_FALSE(sideways.empty());
    for (const MovementChoice& m : sideways) {
        const Region r = floor_region(m);
        ASSERT_EQ(1u, m.backward.size());
        EXPECT_EQ(std::hypot(-3. - r[0], 3. - r[3]) - 2., m.backward[0].closer);
        EXPECT_EQ(((r[0] - -3.) * 0. + (r[3] - 3.) * 2.) / 2., m.backward[0].arrives_away);
        EXPECT_GT(*m.backward[0].closer, .5);
        EXPECT_LT(*m.backward[0].arrives_away, 0.);
        EXPECT_FALSE(m.backward_verdict.has_value());  // count only measures
    }
    // closer on makes it a backward variant above its margin only (its one region: the move has no other choice);
    // arrives away on keeps it forward.
    const auto verdicts = [&](std::array<double, 2> d, std::array<double, 2> t, BackwardRules rules) {
        std::vector<std::optional<BackwardReason>> out;
        for (const MovementChoice& m : floor_landings(rule_context(scene, d, t, rules))) {
            out.push_back(m.backward_verdict ? std::optional(m.backward_verdict->reason) : std::nullopt);
            if (m.backward_verdict)  // its need is the rule's measure
                EXPECT_EQ(m.backward_verdict->reason == BackwardReason::closer ? m.backward.at(0).closer
                                                                               : m.backward.at(0).arrives_away,
                          m.backward_verdict->need);
        }
        return out;
    };
    const std::size_t n = sideways.size();
    EXPECT_EQ(std::vector<std::optional<BackwardReason>>(n, BackwardReason::closer),
              verdicts({-3., 1.}, {-3., 3.}, {RuleMode::on, RuleMode::off, .5, {}}));
    EXPECT_EQ(std::vector<std::optional<BackwardReason>>(n), verdicts({-3., 1.}, {-3., 3.}, {RuleMode::on, RuleMode::off, 1., {}}));
    EXPECT_EQ(std::vector<std::optional<BackwardReason>>(n), verdicts({-3., 1.}, {-3., 3.}, {RuleMode::off, RuleMode::on, {}, 0.}));

    // From (1, -3) toward (1, -1) the floor lies past the target: its nearest point (1, z0) is z0 + 1 past its line.
    const std::vector<MovementChoice> past = floor_landings(rule_context(scene, {1., -3.}, {1., -1.}, count));
    ASSERT_FALSE(past.empty());
    for (const MovementChoice& m : past) {
        const Region r = floor_region(m);
        EXPECT_EQ(std::hypot(0., -1. - r[1]) - 2., m.backward.at(0).closer);
        EXPECT_EQ(((1. - 1.) * 0. + (r[1] - -1.) * 2.) / 2., m.backward.at(0).arrives_away);
    }
    EXPECT_EQ(std::vector<std::optional<BackwardReason>>(past.size(), BackwardReason::arrives_away),
              verdicts({1., -3.}, {1., -1.}, {RuleMode::off, RuleMode::on, {}, .5}));
    EXPECT_EQ(std::vector<std::optional<BackwardReason>>(past.size()),
              verdicts({1., -3.}, {1., -1.}, {RuleMode::off, RuleMode::on, {}, .8}));

    // A landing on the target fires neither rule, even at margin 0.
    const BackwardRules strict{RuleMode::on, RuleMode::on, 0., 0.};
    const std::vector<MovementChoice> on_target = floor_landings(rule_context(scene, {1., -3.}, {1., 1.}, strict));
    ASSERT_FALSE(on_target.empty());
    for (const MovementChoice& m : on_target) {
        EXPECT_LT(*m.backward.at(0).closer, 0.);
        EXPECT_EQ(0., m.backward.at(0).arrives_away);
    }

    // A landing back on the launch face or on the target's face (here past the target's guide point, as when its guide
    // edge faces the approach), or with every rule off, gets no measures and is never dropped.
    GenerationContext launch = rule_context(scene, {1., -3.}, {1., -1.}, {RuleMode::off, RuleMode::on, {}, .5});
    launch.launch = Launch{"floor", 1.2, false};  // over the floor at the feet's height: its landings are hops
    const std::vector<MovementChoice> hops = floor_landings(launch);
    EXPECT_FALSE(hops.empty());
    for (const MovementChoice& m : hops) EXPECT_TRUE(m.backward.empty());
    GenerationContext anchor = rule_context(scene, {1., -3.}, {1., -1.}, {RuleMode::off, RuleMode::on, {}, .5});
    anchor.forward->target_face = "floor";
    const std::vector<MovementChoice> arrivals = floor_landings(anchor);
    EXPECT_EQ(past.size(), arrivals.size());
    for (const MovementChoice& m : arrivals) EXPECT_TRUE(m.backward.empty());
    for (const MovementChoice& m : floor_landings(rule_context(scene, {1., -3.}, {1., -1.}, {})))
        EXPECT_TRUE(m.backward.empty());
}

TEST(ExposedTopTests, ADepartedBlockGetsNoLanding) {
    const Scene scene = l_scene();
    EXPECT_FALSE(landings(scene).empty());
    GenerationContext no_floor = landing_context(scene);
    no_floor.feet_allowed_fn = [](const std::string& name) { return name != "floor"; };
    EXPECT_TRUE(floor_landings(no_floor).empty());
    GenerationContext no_pillar = landing_context(scene);
    no_pillar.feet_allowed_fn = [](const std::string& name) { return name != "pillar"; };
    EXPECT_FALSE(floor_landings(no_pillar).empty());
}

// A context at the program's boundary state; a null `gate` means no gate, reading `scene`.
GenerationContext program_context(const Program& program, InteractionGate* gate, const Scene& scene) {
    GenerationContext c;
    c.program = std::make_shared<const Program>(program);
    c.state = boundary_state(program);
    c.gate = gate;
    if (!gate) c.scene = std::make_shared<const GenerationScene>(scene);
    c.any_start = !gate;
    c.launch = AnchorScene(scene).launch_of(program);
    return c;
}

TEST(ExposedTopTests, Real11RunTickLandingKeepsAWholeRectanglePartlyInReach) {
    // b1's top is an L of two rectangles: a band from x 741.7 and an arm from x 742.3, overlapping where the player
    // starts, so the first run tick is on the larger, the arm, alone, with a gate or none. Its landing reaches only
    // part of the arm; the choice holds the whole rectangle.
    const Scene scene = prepare_scene(key(standalone_json("cases/real11/physical-anchors.json"), "request"));
    const Program program = empty_program(to_value(scene.initial));
    auto b1 = [&](InteractionGate* gate) {
        GenerationContext c = program_context(program, gate, scene);
        std::set<Region> held;
        for (const MovementChoice& choice : generate_choices(MovementType::normal, c)) {
            if (choice.terminal_support != std::string("b1") || choice.profile.jump.at(0)) continue;
            const Profile& p = choice.profile;
            if (p.contact_events.size() != 1) throw std::invalid_argument("expected one contact event");
            held.insert(contact_rectangle(p.position_constraints, p.case_events, p.contact_events[0]).value());
        }
        return held;
    };
    InteractionGate gate(scene);
    const std::vector<Region>& regions = gate.geometry().face("b1").regions;
    ASSERT_EQ(2u, regions.size());
    const auto arm = std::find_if(regions.begin(), regions.end(), [](const Region& r) { return r[0] > 742.3; });
    ASSERT_NE(regions.end(), arm);
    EXPECT_EQ((std::set<Region>{*arm}), b1(nullptr));
    EXPECT_EQ((std::set<Region>{*arm}), b1(&gate));
}

TEST(ExposedTopTests, TheApproachRunsUntilItFallsThroughTheLaunchFacesLowestLandingTop) {
    // `deep` (top -20) is the scene's lowest top but far outside the start's table, so generation never asks about it:
    // the approach stops two ticks after its trace falls through `near` (top 1), the lowest top it can land on.
    Scene scene = box_scene(json("[[0, 1, 0, 1, 2, 1], [2, 0, 0, 3, 1, 1], [100, -21, 0, 101, -20, 1]]"),
                            {{"start", integer_value(2)}, {"near", integer_value(1)}, {"deep", integer_value(-20)}});
    scene.initial.position = {0.5, 2., 0.5};
    scene.initial.velocity = {0., -kGravity * kYDrag, 0.};
    scene.start_block = "start";
    scene.goal_block = "near";
    InteractionGate gate(scene);
    const Program root = empty_program(to_value(scene.initial));
    std::map<bool, std::size_t> jump_states;
    for (const bool launched : {true, false}) {
        SCOPED_TRACE(launched);
        GenerationContext c = test::context(root, gate);
        if (launched) c.launch = gate.geometry().launch_on("start");
        else c.launch.reset();  // as after a ladder tick
        for (const test::Replay& a : test::approach_replays(c)) {
            SCOPED_TRACE(a.jumping);
            const std::optional<std::int64_t> through = first_descent(a.trace, launched ? 1. : -20.);
            const std::int64_t horizon = through ? std::min(*through + 2, kMaxMoveInputs) : kMaxMoveInputs;
            const std::size_t states = gate.approach(c, 0, a.jumping)->states.size();
            EXPECT_EQ(static_cast<std::size_t>(horizon + 1), states);
            if (a.jumping) jump_states[launched] = states;
        }
    }
    // After a ladder tick (no launch face) every top is a candidate, so the jump approach runs down to `deep`.
    EXPECT_LT(jump_states.at(true), jump_states.at(false));
}

TEST(ExposedTopTests, OneLongApproachAnswersEveryShorterApproachExactly) {
    const Scene scene = prepare_scene(key(standalone_json("cases/real11/physical-anchors.json"), "request"));
    const Program root = empty_program(to_value(scene.initial));
    const std::int64_t horizon = 24;
    InteractionGate gate(scene);
    std::optional<MovementChoice> landed;
    for (MovementChoice& c : generate_choices(MovementType::normal, program_context(root, nullptr, scene)))
        if (c.terminal_support == std::string("b1")) {
            landed = std::move(c);
            break;
        }
    ASSERT_TRUE(landed.has_value());
    const std::optional<Program> first = append_choice(root, *landed);
    ASSERT_TRUE(first.has_value());
    for (const Program& prefix : {root, *first}) {
        const std::int64_t start = prefix.profile.duration;
        for (const bool jumping : {false, true}) {
            const GenerationContext ctx = program_context(prefix, nullptr, scene);
            auto envelope = [&](std::int64_t inputs) {
                const auto choice = event_choice(ctx, MovementType::normal, ctx.state, inputs, jumping, {});
                if (!choice) throw std::invalid_argument("no normal choice to append");
                std::optional<Program> child = append_choice(prefix, *choice);
                if (!child) throw std::invalid_argument("append_choice returned no program");
                const auto analysis = gate.analysis(std::make_shared<const Program>(std::move(*child)));
                if (!analysis) throw std::invalid_argument("no analysis");
                return analysis->envelopes;
            };
            auto prefix_of = [](const Value& list, std::int64_t n) {
                const Array& all = items(list);
                return array(Array(all.begin(), all.begin() + std::min<std::int64_t>(n, static_cast<std::int64_t>(all.size()))));
            };
            const Value long_envelope = to_value(envelope(horizon));
            for (const std::int64_t inputs : std::vector<std::int64_t>{1, 5, 12, horizon - 1}) {
                const Value short_envelope = to_value(envelope(inputs));
                const std::int64_t end = start + inputs;
                EXPECT_TRUE(json_eq(prefix_of(key(long_envelope, "states"), end + 1), key(short_envelope, "states")));
                EXPECT_TRUE(json_eq(prefix_of(key(long_envelope, "phases"), end), key(short_envelope, "phases")));
                EXPECT_TRUE(json_eq(prefix_of(key(long_envelope, "radii"), end + 1), key(short_envelope, "radii")));
            }
        }
    }
    const Box far{10000., 0., 10000., 10001., 1., 10001.};
    const GateLabel label{"far", "test"};
    const std::vector<MovementPhase> phases{MovementPhase::y, MovementPhase::x, MovementPhase::z};
    const GenerationContext ctx = program_context(root, &gate, scene);
    EXPECT_TRUE(gate.query_many(ctx, {far}, 3, label, true, phases).at(0).ruled_out);
    const std::int64_t* built = gate.metrics().counts.find("approachBuilds");
    ASSERT_NE(nullptr, built);
    const std::int64_t builds = *built;
    const GenerationContext other = program_context(root, &gate, scene);
    EXPECT_TRUE(gate.query_many(other, {far}, 5, label, true, phases).at(0).ruled_out);
    EXPECT_EQ(builds, *gate.metrics().counts.find("approachBuilds"));
    // A motion question at the horizon is a bug in what generation asks, and so is an approach that can't be built (the
    // gate's approach-choice seam refuses long approaches).
    const std::int64_t reach = gate.approach(ctx, 0, true)->states.size() - root.profile.duration - 1;
    EXPECT_THROW(gate.query_many(ctx, {far}, reach, label, true, phases), std::invalid_argument);
    InteractionGate fresh_gate(scene);
    fresh_gate.approach_choice = [](const GenerationContext& context, std::int64_t inputs, bool jumping) {
        return inputs == 4 ? event_choice(context, MovementType::normal, context.state, inputs, jumping, {})
                           : std::nullopt;
    };
    const GenerationContext fresh = program_context(root, &fresh_gate, scene);
    EXPECT_THROW(fresh_gate.query_many(fresh, {far}, 3, label, true, phases), std::invalid_argument);
}

TEST(ExposedTopTests, AnApproachAnswersItsLastStateButNoMotionAfterIt) {
    // A move can end on the approach's last state: a position question there reads that state from the same build. A
    // motion phase of the input after it, or a later state, is still a question the approach can't answer.
    const Scene scene = prepare_scene(key(standalone_json("cases/real11/physical-anchors.json"), "request"));
    const Program root = empty_program(to_value(scene.initial));
    InteractionGate gate(scene);
    const GenerationContext ctx = program_context(root, &gate, scene);
    const GateLabel label{"last", "test"};
    const std::shared_ptr<const Envelopes> envelope = gate.approach(ctx, 0, true);
    const std::int64_t last = static_cast<std::int64_t>(envelope->states.size()) - root.profile.duration - 1;
    const SpaceBox end = envelope->states.back();
    const std::int64_t builds = *gate.metrics().counts.find("approachBuilds");
    const std::optional<SpaceBox> read = approach_state(ctx, last, true);
    ASSERT_TRUE(read);
    EXPECT_EQ(end.x, read->x);
    EXPECT_EQ(end.y, read->y);
    EXPECT_EQ(end.z, read->z);
    const Box around{end.x[0], 0., end.z[0], end.x[1], 1., end.z[1]};
    const Box far{10000., 0., 10000., 10001., 1., 10001.};
    const std::vector<ReachVerdict> verdicts =
        gate.query_many(ctx, {around, far}, last, label, true, {MovementPhase::state});
    EXPECT_FALSE(verdicts.at(0).ruled_out);
    EXPECT_TRUE(verdicts.at(1).ruled_out);
    EXPECT_EQ(builds, *gate.metrics().counts.find("approachBuilds"));
    for (const MovementPhase phase : {MovementPhase::y, MovementPhase::x, MovementPhase::z})
        EXPECT_THROW(gate.query_many(ctx, {around}, last, label, true, {phase}), std::invalid_argument);
    EXPECT_THROW(gate.query_many(ctx, {around}, last + 1, label, true, {MovementPhase::state}), std::invalid_argument);
    EXPECT_THROW(approach_state(ctx, last + 1, true), std::invalid_argument);
}

TEST(ExposedTopTests, ExactHeightSlotKeepsItsFloor) {
    const Scene scene = box_scene(array({json("[0, 0, 0, 1, 1, 1]"),
                                         array({integer_value(0), real(1 + kBodyHeight), integer_value(0), integer_value(1),
                                                integer_value(3), integer_value(1)})}),
                                  {{"floor", integer_value(1)}, {"roof", integer_value(3)}});
    const SceneGeometry& geometry = scene_geometry(scene);
    const std::vector<const Face*> floors = faces_of(geometry, 0, 1, 1);
    ASSERT_EQ(1u, floors.size());
    EXPECT_EQ(1u, floors[0]->regions.size());
}

using test::boxes_request;

// Each way off as its rows' "X GE"-style forms, sorted and joined by " & "; the ways as a multiset (the order within a
// leave set is not a decision).
using Ways = std::multiset<std::string>;

struct Faces {
    std::vector<std::vector<ConstraintRow>> options;  // each taken way's rows
    Ways ways;
    std::string launch;  // the launch face
};

// The walk-off ways a transfer from `start`'s top face (plane 1) to the first rectangle of `landing`'s top face takes:
// the transfer table's walk-off start and that landing variant's landing groups, the drop rule (open_ways) over them
// with each way's rows' reach against a box envelope at the walk-off input's state 0 (interaction_reachability);
// `blocks` follow start and goal in order. The player leaves from the launch rectangles holding `stand` (every
// rectangle of the face without it), each way's rows listed once though two rectangles leave by it. No transfer
// there: no way.
std::optional<Faces> faces(const std::string& landing, const Named& blocks, std::pair<double, double> x = {-9., 9.},
                           std::pair<double, double> z = {-9., 9.},
                           std::optional<std::array<double, 2>> stand = std::nullopt) {
    Named all{{"start", json("[0, 0, 0, 2, 1, 2]")}, {"goal", json("[8, -1, 8, 9, 0, 9]")}};
    all.insert(all.end(), blocks.begin(), blocks.end());
    const Scene scene = prepare_scene(boxes_request(json("[1, 1, 1]"), json("[0, -0.0784000015258789, 0]"), 0, all));
    const SceneGeometry& geometry = scene_geometry(scene);
    const std::string launch = geometry.block_top("start").name;
    const double inf = std::numeric_limits<double>::infinity();
    const Interval open{-inf, inf};
    const SpaceBox state{{x.first, x.second}, open, {z.first, z.second}};
    const SpaceBox unknown{open, open, open};
    Envelopes envelopes;
    envelopes.states = {state, state};
    envelopes.phases = {{state, unknown, unknown}, {state, unknown, unknown}};
    const Face& onto = geometry.block_top(landing);
    Faces out{{}, {}, launch};
    for (const AirborneStart& start : transfer_table(scene, geometry, geometry.launch_on(launch)).starts) {
        if (start.kind != StartKind::walk_off) continue;
        for (const FlightEnding& ending : start.endings) {
            if (ending.kind != EndingKind::land || ending.target.face != onto.name) continue;
            for (const EndingVariant& variant : ending.variants) {
                if (variant.judged != onto.regions.at(0)) continue;
                const auto standing = [&](std::vector<std::size_t> group) {
                    if (!stand) return group;
                    group.erase(std::remove_if(group.begin(), group.end(),
                                               [&](std::size_t i) {
                                                   const Region& r = start.variants[i].launch.value();
                                                   return !(r[0] <= (*stand)[0] && (*stand)[0] <= r[2] &&
                                                            r[1] <= (*stand)[1] && (*stand)[1] <= r[3]);
                                               }),
                                group.end());
                    return group;
                };
                std::vector<std::size_t> ahead = standing(variant.forward);
                const std::vector<std::size_t> side = standing(variant.side), behind = standing(variant.backward);
                ahead.insert(ahead.end(), side.begin(), side.end());
                std::vector<std::vector<std::size_t>> groups;
                if (!ahead.empty()) groups.push_back(ahead);
                if (!behind.empty()) groups.push_back(behind);
                for (std::size_t i : open_ways(groups, [&](std::size_t way) {
                         return !interaction_reachability(envelopes, Interaction{start.variants[way].rows, {}, {}})
                                     .ruled_out;
                     }))
                    if (std::find(out.options.begin(), out.options.end(), start.variants[i].rows) == out.options.end())
                        out.options.push_back(start.variants[i].rows);
            }
        }
    }
    for (const std::vector<ConstraintRow>& way : out.options) {
        std::vector<std::string> forms;
        for (const ConstraintRow& r : way)
            forms.push_back(as_text(codec::encode(r.mode)) + " " + as_text(codec::encode(r.cmp)));
        std::sort(forms.begin(), forms.end());
        std::string text;
        for (const std::string& f : forms) text += (text.empty() ? "" : " & ") + f;
        out.ways.insert(text);
    }
    return out;
}

using WaySets = std::vector<std::vector<std::vector<std::string>>>;

// Each set's ways sorted: the order within a set is not a decision.
WaySets sorted_sets(WaySets sets) {
    for (auto& set : sets) {
        for (auto& way : set) std::sort(way.begin(), way.end());
        std::sort(set.begin(), set.end());
    }
    return sets;
}

// The per-way leave sets of `face`'s ways off toward `next`, each way as its bounds' text.
WaySets way_sets(const Face& face, const std::optional<Region>& next) {
    const std::vector<FaceSide> ways = ways_off(face);
    WaySets out;
    for (const std::vector<std::size_t>& set : leave_sets(face, ways, next, {0., 0.})) {
        out.emplace_back();
        for (std::size_t i : set) out.back().push_back(test::way_text(ways.at(i)));
    }
    return sorted_sets(out);
}

TEST(LeaveSetsTests, AConvexTopFollowsTheLandingDirection) {
    // A top x, z -.3..1.3 and a landing ahead (+z), diagonal (+x, +z), none or overlapping.
    const SceneGeometry geometry = test::named(json("[[0, 0, 0, 1, 1, 1]]"));
    const Face& top = geometry.face("b0");
    EXPECT_EQ(sorted_sets({{{"Z >= 1.3000"}, {"X >= 1.3000"}, {"X <= -0.3000"}}, {{"Z <= -0.3000"}}}),
              way_sets(top, Region{.5, 2., 1.5, 3.}));
    EXPECT_EQ(sorted_sets({{{"X >= 1.3000"}, {"Z >= 1.3000"}}, {{"X <= -0.3000"}, {"Z <= -0.3000"}}}),
              way_sets(top, Region{4., 1.5, 5., 2.5}));
    const WaySets all = sorted_sets({{{"X <= -0.3000"}, {"X >= 1.3000"}, {"Z <= -0.3000"}, {"Z >= 1.3000"}}});
    EXPECT_EQ(all, way_sets(top, std::nullopt));
    EXPECT_EQ(all, way_sets(top, Region{.2, .2, .8, .8}));
}

TEST(LeaveSetsTests, OnlyWaysTheWholeFaceLiesBehindAreReserved) {
    // L: cover x -.3..3.3 by z -.3..1.3 and x -.3..1.3 by z -.3..3.3; notch x >= 1.3, z >= 1.3.
    const SceneGeometry l = test::named(json("[[0, 0, 0, 3, 1, 1], [0, 0, 1, 1, 1, 3]]"));
    const Face& ell = l.face("b0+b1");
    const std::vector<std::string> notch{"X >= 1.3000", "Z >= 1.3000"};
    // Landing in the notch: nothing lies past the whole face, so every way is in the one set.
    EXPECT_EQ(sorted_sets({{notch, {"X >= 3.3000"}, {"Z >= 3.3000"}, {"X <= -0.3000"}, {"Z <= -0.3000"}}}),
              way_sets(ell, Region{1.5, 1.5, 2.5, 2.5}));
    // Past -x beside the upright arm: -z and +z stay side ways; +x and the notch lie behind the face.
    EXPECT_EQ(sorted_sets({{{"X <= -0.3000"}, {"Z <= -0.3000"}, {"Z >= 3.3000"}}, {{"X >= 3.3000"}, notch}}),
              way_sets(ell, Region{-3., 1.5, -2., 2.5}));
    // Past +x beyond the lower arm: the notch's +x edge is passed too.
    EXPECT_EQ(sorted_sets({{{"X >= 3.3000"}, notch, {"Z <= -0.3000"}, {"Z >= 3.3000"}}, {{"X <= -0.3000"}}}),
              way_sets(ell, Region{4., 0., 5., 1.}));
    // U with a one-block gap (arms x -.3..1.3 and 1.7..3.3): beyond +x the right arm lies between the notch and the
    // landing; beyond +z above the left arm the notch is not reserved.
    const SceneGeometry u = test::named(json("[[0, 0, 0, 3, 1, 1], [0, 0, 1, 1, 1, 3], [2, 0, 1, 3, 1, 3]]"));
    const Face& you = u.face("b0+b1+b2");
    const std::vector<std::string> gap{"X <= 1.7000", "X >= 1.3000", "Z >= 1.3000"};
    EXPECT_EQ(sorted_sets({{{"X >= 3.3000"}, {"Z <= -0.3000"}, {"Z >= 3.3000"}}, {{"X <= -0.3000"}, gap}}),
              way_sets(you, Region{4., 2., 5., 3.}));
    EXPECT_EQ(sorted_sets({{{"Z >= 3.3000"}, gap, {"X <= -0.3000"}, {"X >= 3.3000"}}, {{"Z <= -0.3000"}}}),
              way_sets(you, Region{0., 4., 1., 5.}));
    // A top with a taller block closing part of its +x edge (WaysOffTests.AWayEndsWhereAWallBeginsAlongItsEdge): the cut
    // way still leads past +x.
    const SceneGeometry beside = test::named(json("[[0, 0, 0, 1, 1, 1], [1.6, 0, 0.5, 2.6, 3, 2]]"));
    EXPECT_EQ(sorted_sets({{{"X >= 1.3000", "Z <= 0.2000"}, {"Z <= -0.3000"}, {"Z >= 1.3000"}}, {{"X <= -0.3000"}}}),
              way_sets(beside.face("b0"), Region{4., -1., 5., 0.}));
}

TEST(LeaveSetsTests, AWayCutBackAtAWallIsJudgedByTheEdgeItCrosses) {
    // A top x, z -.3..1.3 and a taller pole (x 1.3..2.1, z .8..1.6) walling its +x edge above z .8: the +x way is
    // X >= 1.3, Z <= .8. Toward a landing past +x and +z the player leaves +x and moves +z around the pole, never -z, so
    // the cut-back bound Z <= .8 is not read as a crossing and the way is forward, beside +z.
    const SceneGeometry geometry = test::named(json("[[0, 0, 0, 1, 1, 1], [1.6, 0, 1.1, 1.8, 3, 1.3]]"));
    const Face& top = geometry.face("b0");
    EXPECT_EQ(sorted_sets({{{"X >= 1.3000", "Z <= 0.8000"}, {"Z >= 1.3000"}}, {{"X <= -0.3000"}, {"Z <= -0.3000"}}}),
              way_sets(top, Region{2., 2., 3., 3.}));
    // Past -x the line it crosses still puts it behind the face.
    EXPECT_EQ(sorted_sets({{{"X <= -0.3000"}, {"Z <= -0.3000"}, {"Z >= 1.3000"}}, {{"X >= 1.3000", "Z <= 0.8000"}}}),
              way_sets(top, Region{-3., .2, -2., .8}));
}

TEST(LeaveSetsTests, AWalledForwardSideKeepsTheBackwardOneReserved) {
    // A taller block along the whole +x side (top x -.3..1.7, z -.3..2.3) leaves no way toward a landing past +x;
    // -x still lies behind the face, so it stays last.
    const SceneGeometry geometry = test::named(json("[[0, 0, 0, 2, 1, 2], [2, 0, 0, 3, 3, 2]]"));
    const Face& top = geometry.face("b0");
    EXPECT_EQ(sorted_sets({{{"Z <= -0.3000"}, {"Z >= 2.3000"}}, {{"X <= -0.3000"}}}),
              way_sets(top, Region{3.7, .7, 6.3, 3.3}));
}

TEST(LeaveSetsTests, EveryLayoutFollowsTheRule) {
    // On every grid layout (WaysOffTests' tops and ceilings), each way's class is recomputed from the cover alone, over
    // the bounds that border a cover rectangle (the way is entered there; a cut-back bound is not): backward when past
    // one of them `next` lies entirely past the cover's extent; else forward when `next` lies entirely past one of
    // their lines; else side.
    std::size_t checked = 0, reserved = 0, unforwarded = 0;
    auto check = [&](const std::string& solids, const Face& face) {
        const std::vector<FaceSide> ways = ways_off(face);
        Rect span = face.cover.at(0);
        for (const Rect& r : face.cover)
            span = {std::min(span[0], r[0]), std::min(span[1], r[1]), std::max(span[2], r[2]), std::max(span[3], r[3])};
        std::vector<std::optional<Region>> nexts{std::nullopt};
        const std::array<double, 2> xs[3] = {{span[0] - 3, span[0] - 2}, {span[0] + .1, span[2] - .1},
                                             {span[2] + 2, span[2] + 3}};
        const std::array<double, 2> zs[3] = {{span[1] - 3, span[1] - 2}, {span[1] + .1, span[3] - .1},
                                             {span[3] + 2, span[3] + 3}};
        for (const auto& x : xs)
            for (const auto& z : zs) nexts.push_back(Region{x[0], z[0], x[1], z[1]});
        for (const FaceSide& w : ways) {  // a small square inside each way, near the face
            const double x = (std::max(w.region[0], span[0] - 1) + std::min(w.region[2], span[2] + 1)) / 2;
            const double z = (std::max(w.region[1], span[1] - 1) + std::min(w.region[3], span[3] + 1)) / 2;
            nexts.push_back(Region{x - .05, z - .05, x + .05, z + .05});
        }
        for (const std::optional<Region>& next : nexts) {
            std::vector<std::size_t> forward, side, backward;
            for (std::size_t i = 0; i < ways.size(); ++i) {
                bool behind = false, ahead = false;
                for (const SideBound& b : ways[i].bounds) {
                    if (!next) break;
                    const std::size_t k = b.axis == Axis::x ? 0 : 1, a = 1 - k;
                    const Region& n = *next;
                    const bool borders = std::any_of(face.cover.begin(), face.cover.end(), [&](const Rect& r) {
                        return std::fabs(r[b.direction > 0 ? k + 2 : k] - b.plane) <= kEdgeTolerance &&
                               std::min(ways[i].region[a + 2], r[a + 2]) - std::max(ways[i].region[a], r[a]) >
                                   kEdgeTolerance;
                    });
                    if (!borders) continue;
                    behind = behind || (b.direction > 0 ? n[k + 2] <= span[k] : n[k] >= span[k + 2]);
                    ahead = ahead || (b.direction > 0 ? n[k] >= b.plane : n[k + 2] <= b.plane);
                }
                (behind ? backward : ahead ? forward : side).push_back(i);
            }
            const std::vector<std::vector<std::size_t>> sets = leave_sets(face, ways, next, {span[0], span[1]});
            const std::string at = solids + " " + face.name +
                                   (next ? " next " + std::to_string((*next)[0]) + " " + std::to_string((*next)[1])
                                         : std::string(" no next"));
            auto sorted_copy = [](std::vector<std::size_t> v) {
                std::sort(v.begin(), v.end());
                return v;
            };
            ++checked;
            // Forward then side ways, then backward ones, an empty set left out.
            std::vector<std::size_t> first = forward;
            first.insert(first.end(), side.begin(), side.end());
            std::vector<std::vector<std::size_t>> expected;
            if (!first.empty()) expected.push_back(sorted_copy(first));
            if (!backward.empty()) expected.push_back(backward);
            ASSERT_EQ(expected.size(), sets.size()) << at;
            for (std::size_t s = 0; s < sets.size(); ++s) EXPECT_EQ(expected[s], sorted_copy(sets[s])) << at;
            if (!first.empty())
                EXPECT_EQ(sorted_copy(forward),
                          sorted_copy(std::vector<std::size_t>(
                              sets[0].begin(), sets[0].begin() + static_cast<std::ptrdiff_t>(forward.size()))))
                    << at;
            if (!backward.empty()) ++reserved;
            if (!backward.empty() && forward.empty()) ++unforwarded;  // a wall closes every way toward `next`
        }
    };
    for (const std::string& solids : test::grid_layouts({{0, 1}, {0, 3}})) {
        const SceneGeometry geometry = test::named(json(solids));
        for (const Face& face : geometry.faces(1, 1))
            if (face.plane == 1.) check(solids, face);
    }
    for (const std::string& solids : test::grid_layouts({{3, 4}, {0, 4}, {2, 3}})) {
        const SceneGeometry geometry = test::named(json(solids));
        for (const Face& face : geometry.faces(1, -1))
            if (face.plane > 1. && face.plane < 1.5) check(solids, face);
    }
    EXPECT_GT(checked, 0u);
    EXPECT_GT(reserved, 0u);
    EXPECT_GT(unforwarded, 0u);
}

TEST(LeaveSetsTests, WithNoForwardWayTheWayNearestTheMidpointIsFirst) {
    // The repair's order (owner: any order would do; this one is kept so the order is fixed).
    const SceneGeometry geometry = test::named(json("[[0, 0, 0, 1, 1, 1]]"));
    const Face& top = geometry.face("b0");
    const std::vector<FaceSide> ways = ways_off(top);
    for (const std::array<double, 2>& midpoint :
         {std::array<double, 2>{-.2, .5}, std::array<double, 2>{1.2, .5}, std::array<double, 2>{.5, 1.25}}) {
        const std::vector<std::vector<std::size_t>> sets = leave_sets(top, ways, Region{.2, .2, .8, .8}, midpoint);
        ASSERT_EQ(1u, sets.size());
        ASSERT_EQ(4u, sets[0].size());
        // The distance from the midpoint to a side's line (each way here is one side).
        auto gap = [&](const FaceSide& w) {
            return std::fabs(midpoint[w.bounds.at(0).axis == Axis::x ? 0 : 1] - w.bounds.at(0).plane);
        };
        for (const FaceSide& w : ways) EXPECT_LE(gap(ways.at(sets[0][0])), gap(w)) << midpoint[0] << ", " << midpoint[1];
    }
}

TEST(WalkOffFaceTests, FacesFollowTheLandingDirectionAndSkipBlockedOnes) {
    const Named beyond{{"low", json("[4, -1, 1, 6, 0, 3]")}};
    auto with_blocks = [](Named first, const Named& rest) {
        first.insert(first.end(), rest.begin(), rest.end());
        return first;
    };
    EXPECT_EQ((Ways{"X GE", "Z GE", "Z LE"}), faces("low", beyond).value().ways);
    // A taller block along all of +x: no way toward the landing, and -x stays reserved behind the z sides.
    EXPECT_EQ((Ways{"Z GE", "Z LE"}), faces("low", with_blocks({{"wall", json("[2, 0, 0, 3, 3, 2]")}}, beyond)).value().ways);
    EXPECT_EQ((Ways{"X GE", "Z GE", "Z LE"}),
              faces("low", with_blocks({{"wall", json("[2, 0, 0, 3, 3, 1]")}}, beyond)).value().ways);
    const Named walls{{"east", json("[2, 0, -1, 3, 3, 3]")}, {"north", json("[-1, 0, 2, 3, 3, 3]")},
                      {"south", json("[-1, 0, -1, 3, 3, 0]")}};
    EXPECT_EQ((Ways{"X LE"}), faces("low", with_blocks(walls, beyond)).value().ways);
    EXPECT_EQ(Ways{}, faces("low", with_blocks(with_blocks({{"west", json("[-1, 0, -1, 0, 3, 3]")}}, walls), beyond)).value().ways);
    const Named diagonal{{"low", json("[3, -1, 3, 5, 0, 5]")}};
    EXPECT_EQ((Ways{"X GE", "Z GE"}), faces("low", diagonal).value().ways);
    // The walls clip low's top into two rectangles; the landing is one of them (faces lands on its first).
    EXPECT_EQ((Ways{"Z LE", "X LE"}), faces("low", with_blocks({walls[0], walls[1]}, diagonal)).value().ways);
    // The start and goal clip floor's top into several rectangles; the landing is its first.
    EXPECT_EQ((Ways{"X LE", "Z GE", "Z LE"}),
              faces("floor", {{"floor", json("[-2, -1, -2, 4, 0, 4]")}}, {-1., 3.2}, {-1., 2.6}).value().ways);
    EXPECT_EQ(Ways{}, faces("low", beyond, {.5, 1.5}, {.5, 1.5}).value().ways);
}

TEST(WalkOffFaceTests, ALaterLeaveSetIsTakenWhenThePreferredSidesAreOutOfReach) {
    // Start's player-space top is x, z -.3..2.3. From x -1..0, z .5..1.5 a landing beyond +x prefers +x and the z sides,
    // all out of reach, so the walk-off leaves by -x. Diagonal beyond +x+z from x .5..1.5, z -1..0: +x and +z, then -x
    // and -z, of which only -z is in reach.
    EXPECT_EQ((Ways{"X LE"}), faces("low", {{"low", json("[4, -1, 1, 6, 0, 3]")}}, {-1., 0.}, {.5, 1.5}).value().ways);
    EXPECT_EQ((Ways{"Z LE"}), faces("low", {{"low", json("[3, -1, 3, 5, 0, 5]")}}, {.5, 1.5}, {-1., 0.}).value().ways);
}

TEST(WalkOffFaceTests, TheSupportIsTheLaunchComponent) {
    const Value north = json("[0, -1, 3, 2, 0, 5]");
    EXPECT_EQ("start", faces("low", {{"far", json("[3, 0, 0, 4, 1, 2]")}, {"low", north}}).value().launch);
    // ext merges into start's top (x -.3..3.3); its +x way's row lies past x 3.3.
    const Faces f = faces("low", {{"ext", json("[2, 0, 0, 3, 1, 2]")}, {"low", north}}).value();
    EXPECT_EQ("ext+start", f.launch);
    EXPECT_EQ((Ways{"X GE", "X LE", "Z GE"}), f.ways);
    for (const std::vector<ConstraintRow>& way : f.options)
        if (way.at(0).mode == ConstraintMode::x && way.at(0).cmp == Comparison::greater_equal)
            EXPECT_EQ(3 + kHalfWidth + kSolverMargin, way.at(0).rhs);
    // A shorter ext makes an L (notch x >= 2.3, z >= 1.3). Landing past +z: +z and the notch (past its z 1.3 edge) are
    // forward, +x and -x side; -z lies behind the whole face.
    EXPECT_EQ((Ways{"X GE & Z GE", "Z GE", "X GE", "X LE"}),
              faces("low", {{"ext", json("[2, 0, 0, 3, 1, 1]")}, {"low", north}}).value().ways);
}

TEST(WalkOffFaceTests, AnLLaunchLeavesByItsNotch) {
    // start + ext: x -.3..3.3 by z -.3..1.3 and x -.3..2.3 by z -.3..2.3; notch x >= 2.3, z >= 1.3.
    const Named ext{{"ext", json("[2, 0, 0, 3, 1, 1]")}};
    auto with = [&](const char* low) {
        Named out = ext;
        out.emplace_back("low", json(low));
        return out;
    };
    // Landing toward the notch (x 2.7..5.3, z 1.7..4.3): the notch is forward, every other way side.
    const char* notch = "[3, -1, 2, 5, 0, 4]";
    EXPECT_EQ((Ways{"X GE & Z GE", "X GE", "X LE", "Z GE", "Z LE"}), faces("low", with(notch)).value().ways);
    // Reach only near the inner corner: the notch alone, its two rows past its two edges at the walk-off state.
    const Faces corner = faces("low", with(notch), {2., 3.}, {1., 2.}).value();
    EXPECT_EQ((Ways{"X GE & Z GE"}), corner.ways);
    std::set<std::pair<ConstraintMode, double>> rows;
    for (const ConstraintRow& r : corner.options.at(0)) {
        EXPECT_EQ("walk_off:ext+start", r.name);
        EXPECT_EQ(0, r.t1.value());  // the transfer's state 0, its walk-off input's
        EXPECT_EQ(Comparison::greater_equal, r.cmp);
        rows.insert({r.mode, r.rhs});
    }
    EXPECT_EQ((std::set<std::pair<ConstraintMode, double>>{{ConstraintMode::x, 2 + kHalfWidth + kSolverMargin},
                                                           {ConstraintMode::z, 1 + kHalfWidth + kSolverMargin}}),
              rows);
    // Past +x and +z (x, z 3.7..6.3, within the face table's reach of a walk-off): the notch, +x and +z; -x and -z only
    // when none of those is in reach.
    const char* far = "[4, -1, 4, 6, 0, 6]";
    EXPECT_EQ((Ways{"X GE & Z GE", "X GE", "Z GE"}), faces("low", with(far)).value().ways);
    EXPECT_EQ((Ways{"X LE", "Z LE"}), faces("low", with(far), {-1., 0.}, {-1., 0.}).value().ways);
}

TEST(WalkOffFaceTests, AnLsNotchIsJudgedByTheEdgeItsArmCrosses) {
    // start + ext: the wide arm x -.3..3.3 by z -.3..1.3 and the tall arm x -.3..2.3 by z -.3..2.3 (the face's
    // rectangles); notch x >= 2.3, z >= 1.3. low (x 2.7..5.3, z -3.3..-.7) lies ahead of x = 2.3 and behind the whole
    // face on z. From the tall arm the player crosses only x = 2.3 into the notch, so it is forward; from the wide arm
    // only z = 1.3, so it is behind and waits.
    const Named l{{"ext", json("[2, 0, 0, 3, 1, 1]")}, {"low", json("[3, -1, -3, 5, 0, -1]")}};
    const std::pair<double, double> anywhere{-9., 9.};
    EXPECT_EQ((Ways{"X LE", "Z LE", "X GE & Z GE"}), faces("low", l, anywhere, anywhere, {{1., 2.}}).value().ways);
    EXPECT_EQ((Ways{"X GE", "X LE", "Z LE"}), faces("low", l, anywhere, anywhere, {{3., .5}}).value().ways);
    // From anywhere on the face: each arm's ways, the notch taken from the tall arm.
    EXPECT_EQ((Ways{"X GE", "X LE", "Z LE", "X GE & Z GE"}), faces("low", l).value().ways);
}

TEST(WalkOffFaceTests, AWayCutBackAtAWallIsJudgedByTheEdgeItCrosses) {
    // start's top is x, z -.3..2.3. A taller wall whose -x side stands on start's +x edge line (x 2.3) for z -.3..1.3
    // leaves that edge open only past z 1.3, so the +x way is cut back there: a bound z >= 1.3 that is no edge of the
    // face, which the player never crosses. low lies past +z (x -.3..2.3, z 2.7..5.3): past that cut line but not past
    // x = 2.3, so the way is to the side, never forward (judged by its bounds it would be forward).
    const Scene scene = prepare_scene(
        boxes_request(json("[1, 1, 1]"), json("[0, -0.0784000015258789, 0]"), 0,
                      {{"start", json("[0, 0, 0, 2, 1, 2]")}, {"goal", json("[8, -1, 8, 9, 0, 9]")},
                       {"wall", json("[2.6, 0, 0, 3.6, 3, 1]")}, {"low", json("[0, -1, 3, 2, 0, 5]")}}));
    const SceneGeometry& geometry = scene_geometry(scene);
    const Face& from = geometry.block_top("start");
    const Face& low = geometry.block_top("low");
    const FaceSide* cut = nullptr;
    const std::vector<FaceSide> ways = ways_off(from);
    for (const FaceSide& w : ways) {
        const bool plus_x = std::any_of(w.bounds.begin(), w.bounds.end(),
                                        [](const SideBound& b) { return b.axis == Axis::x && b.direction > 0; });
        if (plus_x && w.bounds.size() > touched_edges(from, w.region).size()) cut = &w;
    }
    ASSERT_TRUE(cut);  // the +x way, with its cut bound
    // Judged by every bound it would be forward; judged by the edge it crosses, side.
    EXPECT_EQ(LeaveClass::forward, leave_class(from, cut->bounds, cut->bounds, low.regions.at(0)));
    const std::vector<ConstraintRow> rows = with_part(way_rows(*cut, 0, "walk_off:" + from.name), RowPart::variant);
    std::size_t side = 0;
    for (const AirborneStart& start : transfer_table(scene, geometry, geometry.launch_on(from.name)).starts) {
        if (start.kind != StartKind::walk_off) continue;
        for (const FlightEnding& ending : start.endings) {
            if (ending.kind != EndingKind::land || ending.target.face != low.name) continue;
            for (const EndingVariant& v : ending.variants) {
                for (std::size_t i : v.forward) EXPECT_NE(rows, start.variants[i].rows);
                for (std::size_t i : v.side) side += start.variants[i].rows == rows;
            }
        }
    }
    EXPECT_GT(side, 0u);
}

TEST(WalkOffFaceTests, AUGapIsOneWayWithThreeBounds) {
    // start (x, z -.3..2.3) with arms up +z: left x -.3..1.3, right x 1.7..3.3, both to z 4.3; the gap between them,
    // x 1.3..1.7 past z 2.3, is one way bounded on three sides. A landing below the gap, reach over the left arm and gap.
    const Faces u = faces("low", {{"left", json("[0, 0, 2, 1, 1, 4]")}, {"right", json("[2, 0, 1, 3, 1, 4]")},
                                  {"low", json("[1, -3, 3, 2, -2, 5]")}},
                          {1.2, 1.6}, {2.5, 3.}).value();
    EXPECT_EQ((Ways{"X GE & X LE & Z GE"}), u.ways);
}

// The gate's proof for the program.
Value check_program(InteractionGate& gate, const Program& program) {
    const std::optional<ProgramProof> proof = gate.check_program(std::make_shared<const Program>(program));
    return proof ? codec::encode(*proof) : kNull;
}

// [mode, cmp, t1] of each row of the program that holds a walk-off state off `face`.
Value walk_off_rows(const Program& program, const std::string& face) {
    Array out;
    for (const ConstraintRow& row : program.profile.position_constraints)
        if (row.name == "walk_off:" + face) {
            const Value r = codec::encode(row);
            out.push_back(array({key(r, "mode"), key(r, "cmp"), key(r, "t1")}));
        }
    return array(out);
}

std::vector<std::int64_t> excluded_inputs(const InteractionGate& gate, const std::optional<std::string>& owner = std::nullopt) {
    std::vector<std::int64_t> out;
    for (const GateExclusion& e : gate.exclusions) {
        if (e.proof.reason == ProofReason::launch_support_not_left && (!owner || e.owner == *owner))
            out.push_back(e.input);
    }
    return out;
}

TEST(WalkOffFaceTests, RunoffSceneWalksOffOnceTheEdgeIsReachable) {
    const Scene scene = prepare_scene(boxes_request(json("[0.5, 1, 0.5]"), json("[0.25, -0.0784000015258789, 0]"), -90,
                                                    {{"start", json("[-2, 0, -2, 1, 1, 2]")}, {"middle", json("[1, -1, -2, 4, 0, 2]")},
                                                     {"goal", json("[6, -1, -1, 7, 0, 1]")}}));
    InteractionGate gate(scene);
    auto choices = [&](const Program& program, bool gated, const std::string& support) {
        std::vector<MovementChoice> out;
        for (MovementChoice& c :
             generate_choices(MovementType::normal, program_context(program, gated ? &gate : nullptr, scene)))
            if (c.terminal_support == support && !c.profile.jump.at(0)) out.push_back(std::move(c));
        return out;
    };
    Program program = empty_program(to_value(scene.initial));
    std::vector<std::vector<std::optional<Program>>> generated;
    for (int k = 0; k < 4; ++k) {
        std::vector<std::optional<Program>> level;
        for (const MovementChoice& c : choices(program, true, "middle")) level.push_back(append_choice(program, c));
        generated.push_back(level);
        program = append_choice(program, choices(program, false, "start").at(0)).value();
    }
    std::vector<std::size_t> sizes;
    for (const auto& g : generated) sizes.push_back(g.size());
    EXPECT_EQ((std::vector<std::size_t>{0, 0, 0, 1}), sizes);
    std::vector<std::int64_t> inputs = excluded_inputs(gate);
    std::sort(inputs.begin(), inputs.end());
    EXPECT_EQ((std::vector<std::int64_t>{0, 1, 2}), inputs);
    ASSERT_EQ(1u, generated[3].size());
    const Program runoff = generated[3][0].value();
    EXPECT_TRUE(is_null(check_program(gate, runoff)));
    EXPECT_TRUE(json_eq(json(R"([["X", "GE", 3]])"), walk_off_rows(runoff, "start")));
}

TEST(WalkOffFaceTests, InputZeroCannotLeaveAnInitialSupportOfAnyShape) {
    // Standing on start and ext, an L: state 0 is the initial position, still on it, whatever ways off it has.
    const Scene scene = prepare_scene(boxes_request(json("[0.5, 1, 1.9]"), json("[0.25, -0.0784000015258789, 0]"), -90,
                                                    {{"start", json("[-2, 0, -2, 1, 1, 2]")}, {"ext", json("[0, 0, 2, 1, 1, 3]")},
                                                     {"middle", json("[1, -1, -2, 4, 0, 2]")}, {"goal", json("[6, -1, -1, 7, 0, 1]")}}));
    InteractionGate gate(scene);
    const Program program = empty_program(to_value(scene.initial));
    auto runoffs = [&](InteractionGate* g) {
        std::vector<std::optional<Program>> out;
        for (const MovementChoice& c : generate_choices(MovementType::normal, program_context(program, g, scene)))
            if (c.terminal_support == std::string("middle") && !c.profile.jump.at(0))
                out.push_back(append_choice(program, c));
        return out;
    };
    EXPECT_TRUE(runoffs(&gate).empty());
    EXPECT_EQ((std::vector<std::int64_t>{0}), excluded_inputs(gate));
    for (const GateExclusion& e : gate.exclusions)
        if (e.proof.reason == ProofReason::launch_support_not_left) EXPECT_EQ("ext+start", e.proof.face.value_or(""));
}

TEST(WalkOffFaceTests, SteppingFlightCasesFromARunOffWaitForTheEdgeToo) {
    Object request = fields(boxes_request(json("[0.5, 1, 0.5]"), json("[0.25, -0.0784000015258789, 0]"), -90,
                                          {{"start", json("[-2, 0, -2, 1, 1, 2]")}, {"middle", json("[1, -1, -2, 2, 0, 2]")},
                                           {"slab", json("[2, -1, -2, 3, 0.5, 2]")}, {"goal", json("[8, -1, -1, 9, 0, 1]")}}));
    put(request, "movementSearch", json(R"({"types": ["normal", "stepping"]})"));
    const Scene scene = prepare_scene(object(request));
    InteractionGate gate(scene);
    Program program = empty_program(to_value(scene.initial));
    std::vector<std::vector<bool>> offered;
    for (int k = 0; k < 4; ++k) {
        std::vector<bool> row;
        for (InteractionGate* g : {static_cast<InteractionGate*>(nullptr), &gate}) {
            bool any = false;
            for (const MovementChoice& c :
                 generate_choices(MovementType::stepping, program_context(program, g, scene)))
                any = any || !c.profile.jump.at(0);
            row.push_back(any);
        }
        offered.push_back(row);
        std::optional<MovementChoice> next;
        for (MovementChoice& c : generate_choices(MovementType::normal, program_context(program, nullptr, scene)))
            if (c.terminal_support == std::string("start") && c.profile.duration == 1) {
                next = std::move(c);
                break;
            }
        program = append_choice(program, next.value()).value();
    }
    EXPECT_EQ((std::vector<std::vector<bool>>{{true, false}, {true, false}, {true, false}, {true, true}}), offered);
    std::vector<std::int64_t> inputs = excluded_inputs(gate, std::string("middle"));
    std::sort(inputs.begin(), inputs.end());
    EXPECT_EQ((std::vector<std::int64_t>{0, 1, 2}), inputs);
}

TEST(WalkOffFaceTests, ARunOffLeavesByAReachableSideAwayFromItsLanding) {
    // `deep` lies far below, diagonal to start past its +x+z corner, and the player starts near start's -z edge moving
    // -z. A walk-off on input 1 reaches neither side facing deep (+x, +z), so it leaves by -z, the side of the opposite
    // pair it reaches, and goes around start as it falls: generation offers it with that side's row and the screen
    // passes it.
    Object request = fields(boxes_request(json("[-0.5, 1, -2.2]"), json("[0, -0.0784000015258789, -0.25]"), 180,
                                          {{"start", json("[-2, 0, -2, 1, 1, 2]")}, {"deep", json("[3, -31, 3, 6, -30, 6]")},
                                           {"goal", json("[12, -31, 8, 13, -30, 9]")}}));
    put(request, "geometryBounds", json("[-10, -32, -10, 20, 12, 10]"));
    const Scene scene = prepare_scene(object(request));
    InteractionGate gate(scene);
    auto choices = [&](const Program& from, InteractionGate* g, const std::string& support) {
        std::vector<MovementChoice> out;
        for (MovementChoice& c : generate_choices(MovementType::normal, program_context(from, g, scene)))
            if (c.terminal_support == support && !c.profile.jump.at(0)) out.push_back(std::move(c));
        return out;
    };
    Program program = empty_program(to_value(scene.initial));
    std::optional<MovementChoice> stay;  // one grounded tick on start: input 0 cannot leave the initial support
    for (MovementChoice& c : choices(program, nullptr, "start"))
        if (c.profile.duration == 1) {
            stay = std::move(c);
            break;
        }
    program = append_choice(program, stay.value()).value();
    const std::vector<MovementChoice> gated = choices(program, &gate, "deep");
    ASSERT_EQ(1u, gated.size());
    EXPECT_TRUE(excluded_inputs(gate).empty());
    const Program runoff = append_choice(program, gated[0]).value();
    const Value proof = check_program(gate, runoff);
    EXPECT_TRUE(is_null(proof)) << dumps(proof, true, false);
    EXPECT_TRUE(json_eq(json(R"([["Z", "LE", 1]])"), walk_off_rows(runoff, "start")));
}

TEST(WalkOffFaceTests, ARunOffLeavesAnLByItsNotch) {
    // start + arm, an L (x -2.3..1.3 by z -2.3..0.3 and x -2.3..-.7 by z -.3..2.3; notch x >= -.7, z >= .3), with `deep`
    // far below the notch. The player runs +z, .1 from the notch: a walk-off on input 1 leaves by the notch, its two rows
    // at one state, and the screen passes it.
    Object request = fields(boxes_request(json("[0.5, 1, 0.2]"), json("[0, -0.0784000015258789, 0.25]"), 0,
                                          {{"start", json("[-2, 0, -2, 1, 1, 0]")}, {"arm", json("[-2, 0, 0, -1, 1, 2]")},
                                           {"deep", json("[0, -31, 1, 8, -30, 12]")},
                                           {"goal", json("[12, -31, 8, 13, -30, 9]")}}));
    put(request, "geometryBounds", json("[-10, -32, -10, 20, 12, 14]"));
    const Scene scene = prepare_scene(object(request));
    const std::string launch = scene_geometry(scene).block_top("start").name;
    InteractionGate gate(scene);
    auto choices = [&](const Program& from, InteractionGate* g, const std::string& support) {
        std::vector<MovementChoice> out;
        for (MovementChoice& c : generate_choices(MovementType::normal, program_context(from, g, scene)))
            if (c.terminal_support == support && !c.profile.jump.at(0)) out.push_back(std::move(c));
        return out;
    };
    Program program = empty_program(to_value(scene.initial));
    // One grounded tick on the L, in the rectangle holding the player (input 0 cannot leave the initial support).
    std::optional<Program> stay;
    for (const MovementChoice& c : choices(program, nullptr, launch))
        if (c.profile.duration == 1)
            if (std::optional<Program> p = append_choice(program, c); p && is_null(check_program(gate, *p))) {
                stay = std::move(p);
                break;
            }
    program = stay.value();
    std::vector<Program> notched;
    for (const MovementChoice& c : choices(program, &gate, "deep")) {
        const Program runoff = append_choice(program, c).value();
        if (json_eq(json(R"([["X", "GE", 1], ["Z", "GE", 1]])"), walk_off_rows(runoff, launch)) ||
            json_eq(json(R"([["Z", "GE", 1], ["X", "GE", 1]])"), walk_off_rows(runoff, launch)))
            notched.push_back(runoff);
    }
    ASSERT_FALSE(notched.empty());
    EXPECT_TRUE(excluded_inputs(gate).empty());
    for (const Program& runoff : notched) {
        const Value proof = check_program(gate, runoff);
        EXPECT_TRUE(is_null(proof)) << dumps(proof, true, false);
    }
}

std::vector<std::pair<Region, MovementChoice>> run_ticks(const Scene& scene, const Program& program,
                                                         const std::string& face);

TEST(WalkOffFaceTests, AWalkOffLeavesItsRectangleOrOneItsTickCanCrossInto) {
    // The L above (the wide rectangle x -2.3..1.3 by z -2.3..0.3, the tall one x -2.3..-.7 by z -2.3..2.3), the player
    // starting in the wide one only (x .8, z 0). `deep` lies below, past x -.7 but behind the whole face on z. The
    // walk-off is the last run tick's move off the face, so after a run tick in the wide rectangle it leaves by the
    // ways of the wide one or of the tall one (overlapping it, not yet held): the notch once, forward as the tall one
    // crosses it (x = -.7), not behind as the wide one would (z = .3); +x (the wide one's), -x and -z. After a later
    // run tick in the tall one, the wide one is held: its +x way is gone. No gate: every way of the first group is
    // taken.
    Object request = fields(boxes_request(json("[0.8, 1, 0]"), json("[0, -0.0784000015258789, 0.25]"), 0,
                                          {{"start", json("[-2, 0, -2, 1, 1, 0]")},
                                           {"arm", json("[-2, 0, 0, -1, 1, 2]")},
                                           {"deep", json("[0, -31, -12, 8, -30, -3]")},
                                           {"goal", json("[12, -31, 8, 13, -30, 9]")}}));
    put(request, "geometryBounds", json("[-10, -32, -14, 20, 12, 14]"));
    const Scene scene = prepare_scene(object(request));
    const SceneGeometry& geometry = scene_geometry(scene);
    const std::string launch = geometry.block_top("start").name;
    const Face& face = geometry.face(launch);
    ASSERT_EQ(2u, face.regions.size());
    const Region wide = face.regions[0][3] < 1. ? face.regions[0] : face.regions[1];
    const Region tall = face.regions[0][3] < 1. ? face.regions[1] : face.regions[0];
    // The run tick from `from` holding `rectangle`, appended.
    const auto run_in = [&](const Program& from, const Region& rectangle) {
        for (const auto& [r, c] : run_ticks(scene, from, launch))
            if (r == rectangle) return append_choice(from, c);
        return std::optional<Program>{};
    };
    // The ways of the walk-offs onto deep generated from `from`, each as its rows' text ("X GE & Z GE").
    const auto ways_onto_deep = [&](const Program& from) {
        Ways out;
        for (const MovementChoice& c :
             generate_choices(MovementType::normal, program_context(from, nullptr, scene))) {
            if (c.terminal_support != std::string("deep")) continue;
            std::vector<std::string> forms;
            for (const ConstraintRow& r : c.profile.position_constraints)
                if (r.name == "walk_off:" + launch)
                    forms.push_back(as_text(codec::encode(r.mode)) + " " + as_text(codec::encode(r.cmp)));
            std::sort(forms.begin(), forms.end());
            std::string text;
            for (const std::string& f : forms) text += (text.empty() ? "" : " & ") + f;
            if (!text.empty()) out.insert(text);
        }
        return out;
    };
    const std::optional<Program> in_wide = run_in(empty_program(to_value(scene.initial)), wide);
    ASSERT_TRUE(in_wide);
    EXPECT_EQ((Ways{"X GE", "X LE", "Z LE", "X GE & Z GE"}), ways_onto_deep(*in_wide));
    const std::optional<Program> in_tall = run_in(*in_wide, tall);
    ASSERT_TRUE(in_tall);
    EXPECT_EQ((Ways{"X LE", "Z LE", "X GE & Z GE"}), ways_onto_deep(*in_tall));
}

// The names of the faces of the given blocks in one direction, or in all six without `axis`.
std::set<std::string> faces_of_blocks(const SceneGeometry& geometry, const Scene& scene, const std::set<std::string>& blocks,
                                      std::optional<std::pair<int, std::int64_t>> direction = std::nullopt) {
    std::set<std::string> out;
    for (const Support& b : scene.blocks)
        if (blocks.count(b.id))
            for (int axis = 0; axis < 3; ++axis)
                for (std::int64_t sign : {-1, 1})
                    if (!direction || *direction == std::pair<int, std::int64_t>{axis, sign})
                        for (const Face* f : faces_of(geometry, b.solid_index.value(), axis, sign)) out.insert(f->name);
    return out;
}

TEST(FaceTableTests, FarBlockIsExcludedAndAnAdjacentOneKept) {
    const Scene scene = box_scene(json("[[0, 0, 0, 1, 1, 1], [1, 0, 3, 2, 1, 4], [100, 0, 0, 101, 1, 1], [0, 30, 0, 1, 31, 1]]"),
                                  {{"start", integer_value(1)}, {"near", integer_value(1)}, {"far", integer_value(1)},
                                   {"high", integer_value(31)}});
    const FaceTable& table = scene_geometry(scene).reachable(std::string("start"));
    EXPECT_EQ(faces_of_blocks(scene_geometry(scene), scene, {"start", "near"}), table.reach);
    EXPECT_EQ((std::set<std::string>{"start", "near"}), table.landing);
    EXPECT_TRUE(table.ceiling.empty());
}

TEST(FaceTableTests, AWalkOffReachesLessThanAJump) {
    // From `start` (top 2), `near` (top 1) is 0.4 away and `far` (top 1) about 3.4. A jump's radius (a jump tick, then
    // its rise and fall through top 1) reaches both; a walk-off's (a run tick, then the fall from 2) only `near`.
    const Scene scene = box_scene(json("[[0, 1, 0, 1, 2, 1], [2, 0, 0, 3, 1, 1], [5, 0, 0, 6, 1, 1]]"),
                                  {{"start", integer_value(2)}, {"near", integer_value(1)}, {"far", integer_value(1)}});
    const FaceTable& table = scene_geometry(scene).reachable(std::string("start"));
    EXPECT_EQ((std::set<std::string>{"start", "near", "far"}), table.landing);
    EXPECT_EQ((std::set<std::string>{"start", "near"}), table.walk_off);
}

TEST(FaceTableTests, EachFaceIsTestedAtItsOwnAirtime) {
    // From `start` (top 2), four tops .125 lower (a jump lands on them at airtime 12, radius 5.1; a walk-off at airtime
    // 2, radius .9) and a floor 5 lower (airtime 19, radius 7.9; a walk-off at airtime 12, radius 4.9). Player-space
    // gaps: `near` .8, `mid` 1.9, `far` 5.9, `floor` 5.9. The floor's flight reaches `far`, but its own landing does not.
    const Scene scene = box_scene(json("[[0, 1, 0, 1, 2, 1], [2.4, 0.875, 0, 3.4, 1.875, 1], "
                                       "[-3.5, 0.875, 0, -2.5, 1.875, 1], [0, 0.875, 7.5, 1, 1.875, 8.5], "
                                       "[0, -4, -7.5, 1, -3, -6.5]]"),
                                  {{"start", integer_value(2)}, {"near", real(1.875)}, {"mid", real(1.875)},
                                   {"far", real(1.875)}, {"floor", integer_value(-3)}});
    const FaceTable& table = scene_geometry(scene).reachable(std::string("start"));
    EXPECT_EQ((std::set<std::string>{"start", "near", "mid", "floor"}), table.landing);
    EXPECT_EQ((std::set<std::string>{"start", "near"}), table.walk_off);
    EXPECT_TRUE(table.reach.count("far"));
    EXPECT_EQ(19, table.flight);
}

TEST(FaceTableTests, AnUndersideIsTestedAtTheJumpsHitOnIt) {
    // Undersides .9 above start's top 2 meet the jump's third input (airtime 3, radius 1.5): `lid` .9 away is in the
    // ceiling set, `wide` 2.4 away is not, though the jump's flight (12, radius 5.1) reaches it.
    const Scene scene = box_scene(json("[[0, 1, 0, 1, 2, 1], [2.5, 4.7, 0, 3.5, 5.7, 1], [-4, 4.7, 0, -3, 5.7, 1]]"),
                                  {{"start", integer_value(2)}, {"lid", real(5.7)}, {"wide", real(5.7)}});
    const FaceTable& table = scene_geometry(scene).reachable(std::string("start"));
    EXPECT_EQ((std::set<std::string>{"lid under"}), table.ceiling);
    EXPECT_TRUE(table.reach.count("wide under"));
}

TEST(FaceTableTests, AnUndersideMetOnTheJumpTickIsTestedAtAGrindsAirtime) {
    // Undersides .2 above start's top 2. A grind is under one behind the jump tick (airtime 2, radius 1.1): `lid` 1 away is in the
    // ceiling set, `wide` 1.2 away is not.
    const Scene scene = box_scene(json("[[0, 1, 0, 1, 2, 1], [2.6, 4, 0, 3.6, 5, 1], [-2.8, 4, 0, -1.8, 5, 1]]"),
                                  {{"start", integer_value(2)}, {"lid", integer_value(5)}, {"wide", integer_value(5)}});
    EXPECT_EQ((std::set<std::string>{"lid under"}), scene_geometry(scene).reachable(std::string("start")).ceiling);
}

TEST(FaceTableTests, APretendFacesTableIsBuiltFromItsFeetAndAStandingOnesIsTheTopsOwn) {
    // `start` (top 1) and `far` (top 0, the lowest), far placed just inside a jump's reach from feet 2 over start (a
    // pretend face) at its landing airtime from there, which is later than from start's own top.
    auto airtime = [](double feet) {
        const Trace jump = replay(ScalarState{true, feet, false, -kGravity * kYDrag}, 200, true, {}, {}, kVerticalThreshold);
        return first_descent(jump, 0.).value() + 1;
    };
    const std::int64_t standing = airtime(1.), raised = airtime(2.);
    ASSERT_GT(raised, standing);
    // Player-space covers: start's x -.3..1.3; far's from x0 - .3, so the gap is x0 - 1.6.
    const double x0 = 1.6 + reach_radius(Takeoff::jump, raised) - .05;
    const Scene scene = box_scene(array({json("[0, 0, 0, 1, 1, 1]"),
                                         array({real(x0), integer_value(-1), integer_value(0), real(x0 + 1),
                                                integer_value(0), integer_value(1)})}),
                                  {{"start", integer_value(1)}, {"far", integer_value(0)}});
    const SceneGeometry& geometry = scene_geometry(scene);
    const FaceTable& own = geometry.reachable(std::string("start"));
    EXPECT_EQ(standing, own.flight);
    EXPECT_FALSE(own.reach.count("far"));
    EXPECT_FALSE(own.landing.count("far"));
    // A launch standing on its top gets the top's own table whatever feet it carries; so does a pretend face at it.
    EXPECT_EQ(&own, &geometry.reachable(geometry.launch_on("start")));
    EXPECT_EQ(&own, &geometry.reachable(Launch{"start", 2., true}));
    EXPECT_EQ(&own, &geometry.reachable(Launch{"start", 1., false}));
    const FaceTable& pretend = geometry.reachable(Launch{"start", 2., false});
    EXPECT_NE(&own, &pretend);
    EXPECT_EQ(&pretend, &geometry.reachable(Launch{"start", 2., false}));
    EXPECT_EQ(raised, pretend.flight);
    EXPECT_TRUE(pretend.reach.count("far"));
    EXPECT_TRUE(pretend.landing.count("far"));
    EXPECT_TRUE(pretend.walk_off.count("start"));  // the player falls onto the face under the pretend face
}

TEST(FaceTableTests, StepNeighboursAreOtherTopsAsHighOrHigherOneStepAway) {
    // From `low` (top 1), in player space: `step` is 0.5 higher and 0.4 away; `level` is as high and 0.4 away; `wide`
    // is as high as step but 1.4 away (more than an air tick and a jump tick); `tall` is 4.6 higher, beyond a tick's
    // fastest fall plus a step. Low is not its own neighbour.
    const Scene scene =
        box_scene(json("[[0, 0, 0, 1, 1, 1], [1.5, 0, 0, 2.5, 1.5, 1], [0, 0, 3, 1, 1.5, 4], "
                       "[-1.5, 0, 0, -0.5, 5.6, 1], [0, 0, -2, 1, 1, -1]]"),
                  {{"low", integer_value(1)}, {"step", real(1.5)}, {"wide", real(1.5)}, {"tall", real(5.6)},
                   {"level", integer_value(1)}});
    std::vector<std::string> names;
    for (const Face* f : scene_geometry(scene).face("low").step_neighbours) names.push_back(f->name);
    EXPECT_EQ((std::vector<std::string>{"level", "step"}), names);
}

TEST(FaceTableTests, AMergedLaunchFaceMeasuresFromItsWholeRegions) {
    // A's top merges with B's; `far` is 8.4 from A's box but 1.4 from the merged face.
    const Scene scene = box_scene(json("[[0, 0, 0, 1, 1, 1], [1, 0, 0, 8, 1, 1], [10, 0, 0, 11, 1, 1]]"),
                                  {{"A", integer_value(1)}, {"B", integer_value(1)}, {"far", integer_value(1)}});
    InteractionGate gate(scene);
    const FaceTable& table = gate.geometry().reachable(std::string("A+B"));
    EXPECT_EQ((std::set<std::string>{"A+B", "far"}), table.landing);
    EXPECT_EQ(faces_of_blocks(gate.geometry(), scene, {"A", "B", "far"}), table.reach);
}

TEST(FaceTableTests, Real11ExtendedTableKindsForB5) {
    // Each kind holds faces of the listed blocks: landing their tops, ceiling their undersides, and reach every face of
    // theirs but the two far Z+ sides, whose covers lie beyond the radius, and the faces lying wholly above the jump's
    // peak. Landing and ceiling test each face at its own airtime: b13b's and b18's tops, 1 above b5's, lie beyond the
    // radius of the jump's landing on them (airtime 9), and b8's and b9a/b9b/b10's undersides beyond that of the jump's
    // hit on them; all four are within the longest flight's.
    const Scene scene = prepare_scene(key(standalone_json("cases/real11/extended-anchors.json"), "request"));
    const SceneGeometry& geometry = scene_geometry(scene);
    const FaceTable& table = geometry.reachable(std::string("b5"));
    const std::pair<int, std::int64_t> top{1, 1}, under{1, -1};
    EXPECT_EQ(faces_of_blocks(geometry, scene, {"b5", "b7", "b11", "b12", "b13a"}, top), table.landing);
    EXPECT_EQ(faces_of_blocks(geometry, scene, {"b22"}, under), table.ceiling);
    EXPECT_TRUE(table.reach.count("b10+b9a+b9b under"));
    for (const char* name : {"b13b", "b18"}) {
        const Face& f = geometry.block_top(name);
        EXPECT_FALSE(within_reach(geometry.face("b5"), f, Takeoff::jump, 9)) << name;
        EXPECT_TRUE(table.reach.count(f.name)) << name;
    }
    EXPECT_FALSE(within_reach(geometry.face("b5"), geometry.face("b8 under"), Takeoff::jump, 2));
    EXPECT_TRUE(table.reach.count("b8 under"));
    std::set<std::string> reach = faces_of_blocks(geometry, scene, {"b4", "b5", "b6", "b7", "b8", "b9a", "b9b", "b10", "b11",
                                                                    "b12", "b13a", "b13b", "b14", "b18", "b19", "b20", "b22"});
    for (const char* far : {"b14+b15+b17+b18+b19 Z+", "b20 Z+"}) EXPECT_EQ(1u, reach.erase(far)) << far;
    // A face is in reach by its own lowest point, not its blocks': out of reach above the jump's peak (b5's top 6 plus
    // the rise, about 7.25) are the tops at 7.5 and higher and the side faces whose lower part other blocks cover
    // (lowest exposed point 8.2 to 11).
    for (const char* high : {"b4", "b6", "b8", "b9a", "b9b", "b10", "b14", "b19", "b20", "b22", "b6 Z+", "b8 Z+#2",
                             "b9a Z+", "b10 Z-", "b14 X+", "b14+b15+b17 Z-"})
        EXPECT_EQ(1u, reach.erase(high)) << high;
    EXPECT_EQ(reach, table.reach);
}

TEST(FaceTableTests, Real11HeightEdgesAndRegionMarginsFollowTheCut) {
    const Scene scene = prepare_scene(key(standalone_json("cases/real11/extended-anchors.json"), "request"));
    InteractionGate gate(scene);
    const SceneGeometry& geometry = gate.geometry();
    // b22+b6+b7 Z- as its maximal rectangles [x0, y0, x1, y1]: b7's column from its own bottom to its own top (open
    // height edges), the ones rising from b5's top at feet 6, which hides the face below them (closed), and those from
    // b22's bottom (open). b7's column ends at x 729.7 where b5 hides the face (closed).
    const Face& merged = geometry.face("b22+b6+b7 Z-");
    ASSERT_EQ(5u, merged.cover.size());
    EXPECT_EQ((std::vector<std::array<bool, 4>>{{false, false, true, false}, {false, true, false, false},
                                                 {false, false, false, false}, {false, true, false, false},
                                                 {false, false, false, false}}),
              merged.closed);
    // b14's Z- strip between b13b's top (feet 7) and b10's underside (feet 7.2): both edges hidden by another block.
    const Face& strip = geometry.face("b14 Z-#2");
    ASSERT_EQ(1u, strip.cover.size());
    EXPECT_EQ(7., strip.cover[0][1]);
    EXPECT_EQ((std::vector<std::array<bool, 4>>{{false, true, false, true}}), strip.closed);
    // b18's landing strip between b14 (-x) and b19 (+x): both clipped edges keep the margin inside the cover.
    const Face& b18 = geometry.block_top("b18");
    bool found = false;
    for (const Rect& c : b18.cover)
        for (const Rect& r : b18.regions)
            if (c[0] > 731. && c[2] < 732. && r[0] > 731. && r[2] < 732.) {
                found = true;
                EXPECT_EQ(c[0] + kSolverMargin, r[0]);
                EXPECT_EQ(c[2] - kSolverMargin, r[2]);
            }
    EXPECT_TRUE(found);
}

using test::context;

Value support_value(const MovementChoice& c) {
    return c.terminal_support ? text(*c.terminal_support) : kNull;
}


using Rows = std::vector<ConstraintRow>;

// Every move from a grounded node the generators built before they read the transfer table, built here with their
// helpers over every face (no face table, every top a step's or blip's higher face): its key (the transfer's start and
// ending, its faces) and its rows, each through `check`. Landings (a walk-off once per way off a supported launch;
// none onto the launch face, the run tick, nor from the start position on its first tick), the blip family from each
// lower rectangle, steps and slab boosts, a slab boost with the blip family from the top it lands on, and corner jump
// cancels, ceiling hits and grinds each built whole with every ending of its own flight (the replay with its own
// contact); rows that bound no region are no move.
using Key = std::tuple<std::string, std::string, std::string, Rows>;
void each_ground_move(const GenerationContext& c, const Program& node, const InteractionGate& gate,
                      const std::function<void(const Key&, std::optional<MovementChoice>)>& check) {
    const SceneGeometry& geometry = gate.geometry();
    const Launch& launch = *c.launch;
    const Face& from = geometry.face(launch.face);
    std::vector<Rows> ways;
    if (launch.supported)
        for (const FaceSide& way : ways_off(from))
            ways.push_back(with_part(way_rows(way, 0, "walk_off:" + from.name), RowPart::variant));
    else
        ways.push_back({});
    const bool first_tick = node.profile.duration == 0 && launch.face == geometry.start_face(gate.scene()).name;
    auto joined = [](Rows a, const Rows& b) {
        a.insert(a.end(), b.begin(), b.end());
        return a;
    };
    auto event_of = [](MovementCase kind, std::int64_t input, double plane, const std::string& face, Anchors anchors) {
        CaseEvent event;
        event.movement_case = kind;
        event.input = input;
        event.plane = plane;
        event.face = face;
        event.anchors = std::move(anchors);
        return event;
    };
    auto rectangle = [](const Region& r, std::int64_t state, const char* name) {
        return with_part(rectangle_rows(r, state, name), RowPart::variant);
    };
    auto corners = [&](const Face& face, double y, std::int64_t first) {
        std::vector<Rows> out;
        for (std::int64_t xdir : {-1, 1})
            for (std::int64_t zdir : {-1, 1})
                for (const Corner& corner : convex_corners(face, xdir, zdir, y))
                    out.push_back(with_part(corner_rows(corner, first, first + 1, xdir), RowPart::variant));
        return out;
    };
    const double y0 = c.state.position;
    // Every ending of a start whose flight is `trace`: a landing on every top, and the blip family from each lower
    // rectangle, each joined after each of `starts` (its rows) and after its own parts (`own`: a ceiling contact, a
    // grind's or cancel's case), as one whole move of `land` or `blip` type.
    const auto endings = [&](const std::string& start, const std::vector<Rows>& starts, const Trace& trace,
                             bool jumping, const ChoiceParts& own, MovementType land, MovementType blip) {
        auto whole = [&](ChoiceParts parts, std::int64_t duration, MovementType type) {
            parts.vertical.insert(parts.vertical.begin(), own.vertical.begin(), own.vertical.end());
            parts.finite.insert(parts.finite.begin(), own.finite.begin(), own.finite.end());
            parts.cases.insert(parts.cases.begin(), own.cases.begin(), own.cases.end());
            return event_choice(c, type, c.state, duration, jumping, std::move(parts));
        };
        for (const Face& lower : geometry.faces(1, 1)) {
            // A slab boost always lands on the top it stepped onto, a ground move when nothing follows.
            const bool boost = start == "slab_boost";
            if (boost && lower.name != own.cases.front().face) continue;
            const std::optional<std::int64_t> t = first_descent(trace, lower.plane);
            if (!t) continue;
            const std::int64_t L = *t;
            const double y = trace.position.at(static_cast<std::size_t>(L));
            const ContactEvent landing = contact_event(lower, Axis::y, -1, L, ContactRole::landing);
            for (const Region& r : lower.regions)
                for (const Rows& way : starts) {
                    if (boost || (start == "walk_off" && lower.name == launch.face)) break;  // the run tick
                    const Rows rows = joined(way, with_part(finite_rows(1, r, contact_region_offset(landing)),
                                                            RowPart::variant));
                    if (!rows_bound_regions(rows)) continue;
                    ChoiceParts parts;
                    parts.vertical = {VerticalContact{L + 1, -1, lower.plane}};
                    parts.finite = {landing};
                    parts.constraints = rows;
                    parts.support = lower.name;
                    parts.landing_phase = LandingPhase::pre;
                    check({start + "/land", lower.name, "", rows}, whole(std::move(parts), L + 1, land));
                }
            // The blip family: on the lower landing's tick onto (or past a corner of) a higher top.
            for (const Face& higher : geometry.faces(1, 1)) {
                if (higher.plane <= lower.plane) continue;
                const double rise = higher.plane - y;
                for (const MovementCase kind : {MovementCase::blip, MovementCase::blip_up, MovementCase::corner_blip,
                                                MovementCase::corner_blip_up}) {
                    const bool above = kind == MovementCase::blip_up || kind == MovementCase::corner_blip_up;
                    if (!(above ? y > higher.plane : 0 <= rise && rise <= f32(.6))) continue;
                    CaseEvent event = event_of(kind, L, kind == MovementCase::blip ? higher.plane : y, higher.name,
                                               {{"landing", L}, {"grounded", L + 1}});
                    event.lower_height = lower.plane;
                    event.higher_height = higher.plane;
                    event.lower_face = lower.name;
                    event.type = MovementType::stepping;
                    const std::optional<std::string> support =
                        kind == MovementCase::blip ? std::optional<std::string>(higher.name) : std::nullopt;
                    std::vector<Rows> options;
                    if (kind == MovementCase::corner_blip || kind == MovementCase::corner_blip_up)
                        options = corners(higher, y, L);
                    else
                        for (const Region& top : higher.regions)
                            for (const EdgeEntry& entry :
                                 entries(higher, top, y, L, kind == MovementCase::blip ? "blip:wall_avoid"
                                                                                       : "blip_up:outside"))
                                options.push_back(joined(entry.rows, rectangle(top, L + 1, region_rows(After::top))));
                    for (const Region& r : lower.regions)
                        for (const Rows& option : options)
                            for (const Rows& way : starts) {
                                const Rows ending = joined(rectangle(r, L, kLandingRows), option);
                                const Rows rows = joined(way, ending);
                                if (!rows_bound_regions(rows)) continue;
                                ChoiceParts parts;  // as named_choice writes the case
                                parts.vertical = {case_contact(event)};
                                parts.cases = {event};
                                parts.constraints = rows;
                                parts.support = support;
                                check({start + "/" + std::string(codec::enum_name(kind)), lower.name, higher.name,
                                       rows},
                                      whole(std::move(parts), L + 1, blip));
                            }
                }
            }
        }
    };
    for (const test::Replay& a : test::approach_replays(c, true)) {
        if (!a.jumping && launch.supported && first_tick) continue;
        endings(a.jumping ? "jump" : "walk_off", a.jumping ? std::vector<Rows>{{}} : ways, a.trace, a.jumping, {},
                MovementType::normal, MovementType::stepping);
    }
    // Ground moves and corner jump cancels onto (or past a corner of) a top a step above, grinds under an underside.
    for (const Face& face : geometry.faces(1, 1)) {
        const double rise = face.plane - y0;
        if (-kRestFall < rise && rise <= 0 && launch.supported && face.name != launch.face) {
            // A level step, or a step over a slightly lower top: each way off the launch with each way in on the same
            // state.
            const bool over = rise < 0;
            CaseEvent event = event_of(over ? MovementCase::step_over : MovementCase::normal_step, 0, y0, face.name,
                                       {{"beforeStep", 0}, {"hit", 1}});
            if (over) event.higher_height = face.plane;
            for (const Region& top : face.regions)
                for (const EdgeEntry& entry : entries(face, top, y0, 0, "case:outside"))
                    for (const Rows& way : ways) {
                        const Rows rows =
                            joined(joined(entry.rows, rectangle(top, 1, region_rows(After::top))), way);
                        if (!rows_bound_regions(rows)) continue;
                        check({over ? "step_over" : "level_step", face.name, "", rows},
                              named_choice(c, MovementType::stepping, c.state, event, false, rows, {},
                                           over ? std::nullopt : std::optional<std::string>(face.name),
                                           std::nullopt));
                    }
        }
        if (!(0 < rise && rise <= f32(.6))) continue;
        for (const bool jumping : {false, true}) {
            if (jumping && rise <= f32(.42)) continue;
            const MovementCase kind = jumping ? MovementCase::slab_boost : MovementCase::normal_step;
            const CaseEvent event =
                event_of(kind, 0, face.plane, face.name,
                         {{jumping ? "beforeJump" : "beforeStep", 0}, {jumping ? "jump" : "hit", 1}});
            std::optional<VerticalContact> lands;
            std::vector<ContactEvent> finite;
            if (jumping) {
                lands = VerticalContact{2, -1, face.plane};
                finite.push_back(contact_event(face, Axis::y, -1, 1, ContactRole::landing));
            }
            for (const Region& top : face.regions)
                for (const EdgeEntry& entry : entries(face, top, y0, 0, "case:outside")) {
                    const Rows rows = joined(entry.rows, rectangle(top, 1, region_rows(After::top)));
                    check({jumping ? "slab_boost" : "step", face.name, "", rows},
                          named_choice(c, MovementType::stepping, c.state, event, jumping, rows, finite, face.name,
                                       lands));
                }
        }
        if (!(f32(.42) < rise)) continue;
        {
            // A slab boost onto it that steps up again on its landing tick there.
            CaseEvent event =
                event_of(MovementCase::slab_boost, 0, face.plane, face.name, {{"beforeJump", 0}, {"jump", 1}});
            event.type = MovementType::stepping;
            std::vector<Rows> ways_in;
            for (const Region& top : face.regions)
                for (const EdgeEntry& entry : entries(face, top, y0, 0, "case:outside"))
                    ways_in.push_back(joined(entry.rows, rectangle(top, 1, region_rows(After::top))));
            ChoiceParts own;
            own.vertical = {case_contact(event)};
            own.cases = {event};
            endings("slab_boost", ways_in, replay(c.state, 200, true, own.vertical, {}, c.threshold), true, own,
                    MovementType::stepping, MovementType::stepping);
        }
        // A corner jump cancel's whole moves: its case, then every ending of its own flight.
        CaseEvent event =
            event_of(MovementCase::corner_jump_cancel, 0, y0, face.name, {{"beforeJump", 0}, {"jump", 1}});
        event.higher_height = face.plane;
        event.type = MovementType::stepping;
        ChoiceParts own;
        own.vertical = {case_contact(event)};
        own.cases = {event};
        endings("corner_jump_cancel", corners(face, y0, 0), replay(c.state, 200, true, own.vertical, {}, c.threshold),
                true, own, MovementType::stepping, MovementType::stepping);
    }
    if (!gate.scene().ceiling_hits.value_or(true)) return;
    // A ceiling hit's whole moves: each rectangle of each underside the jump rises into, then every ending of the
    // bounced flight.
    for (const test::Replay& a : test::approach_replays(c, true)) {
        if (!a.jumping) continue;
        for (const Face* underside : geometry.contact_faces(1, -1)) {
            const std::optional<std::int64_t> hit = first_rise(a.trace, underside->plane);
            if (!hit) continue;
            const ContactEvent event = contact_event(*underside, Axis::y, 1, *hit, ContactRole::ceiling);
            std::vector<Rows> rectangles;
            for (const Region& r : underside->regions)
                rectangles.push_back(with_part(finite_rows(1, r, contact_region_offset(event)), RowPart::variant));
            ChoiceParts own;
            own.vertical = {VerticalContact{*hit + 1, 1, underside->plane}};
            own.finite = {event};
            endings("ceiling", rectangles, replay(c.state, 200, true, own.vertical, {}, c.threshold), true, own,
                    MovementType::ceiling, MovementType::ceiling);
        }
    }
    // A grind's whole moves: each way into each underside rectangle, then every ending of its own flight.
    for (const Face* underside : geometry.contact_faces(1, -1)) {
        const double clearance = underside->plane - y0;
        if (!(0 <= clearance && clearance < f32(.42))) continue;
        CaseEvent event = event_of(MovementCase::grind, 0, y0, underside->name, {{"beforeJump", 0}, {"jump", 1}});
        event.clearance = clearance;
        event.type = MovementType::ceiling;
        std::vector<Rows> ways_in;
        for (const Region& r : underside->regions)
            for (const EdgeEntry& entry : entries(*underside, r, underside->plane, 0, "grind:outside"))
                ways_in.push_back(joined(entry.rows, rectangle(r, 1, region_rows(After::underside))));
        ChoiceParts own;
        own.vertical = {case_contact(event)};
        own.cases = {event};
        endings("grind", ways_in, replay(c.state, 200, true, own.vertical, {}, c.threshold), true, own,
                MovementType::ceiling, MovementType::ceiling);
    }
}

// Each move of a launch's transfer table by each_ground_move's key: ground moves, and every start's variant with each
// ending variant it pairs with (a whole move: a ceiling hit's, grind's and corner jump cancel's too).
std::set<Key> table_keys(const TransferTable& table) {
    std::set<Key> out;
    for (const GroundMove& move : table.ground)
        for (const TransferVariant& v : move.variants)
            out.insert({move.kind == GroundKind::step         ? "step"
                        : move.kind == GroundKind::level_step ? "level_step"
                        : move.kind == GroundKind::step_over  ? "step_over"
                                                              : "slab_boost",
                        move.target.face, "", v.rows});
    for (const AirborneStart& start : table.starts) {
        const std::string name = start.kind == StartKind::ceiling              ? "ceiling"
                                 : start.kind == StartKind::grind              ? "grind"
                                 : start.kind == StartKind::corner_jump_cancel ? "corner_jump_cancel"
                                 : start.kind == StartKind::slab_boost         ? "slab_boost"
                                 : start.kind == StartKind::jump               ? "jump"
                                                                               : "walk_off";
        for (const FlightEnding& ending : start.endings) {
            const std::string kind = ending.kind == EndingKind::land ? "land" : [&] {
                return std::string(codec::enum_name(ending.kind == EndingKind::blip      ? MovementCase::blip
                                                    : ending.kind == EndingKind::blip_up ? MovementCase::blip_up
                                                    : ending.kind == EndingKind::corner_blip
                                                        ? MovementCase::corner_blip
                                                        : MovementCase::corner_blip_up));
            }();
            for (const EndingVariant& v : ending.variants)
                for (const std::vector<std::size_t>* group : {&v.forward, &v.side, &v.backward})
                    for (std::size_t i : *group) {
                        Rows rows = start.variants.at(i).rows;
                        rows.insert(rows.end(), v.rows.begin(), v.rows.end());
                        out.insert({name + "/" + kind, ending.via.value_or(ending.target.face),
                                    ending.higher.value_or(""), rows});
                    }
        }
    }
    return out;
}

// From a grounded node, whose choices are its launch's transfer table's: every move each_ground_move builds that the
// table does not list (each a whole move, ending grounded) fails the program check. Returns how many it checked.
std::int64_t expect_left_out_rejected(const Program& node, InteractionGate& gate, const Launch& launch) {
    GenerationContext c = context(node, gate);
    c.launch = launch;
    const std::set<Key> listed = table_keys(gate.transfers(launch));
    auto rejected = [&](const Program& p) {
        return gate.check_program(std::make_shared<const Program>(p)).has_value();
    };
    std::int64_t checked = 0;
    each_ground_move(c, node, gate, [&](const Key& key, std::optional<MovementChoice> choice) {
        if (listed.count(key) || !choice) return;
        const std::optional<Program> child = append_choice(node, *choice);
        if (!child) return;
        ++checked;
        const std::string& kind = std::get<0>(key);
        SCOPED_TRACE(kind + " " + std::get<1>(key) + " " + std::get<2>(key) + " from " + launch.face + " after " +
                     std::to_string(node.profile.duration));
        EXPECT_TRUE(child->profile.grounded.back());
        EXPECT_TRUE(rejected(*child));
    });
    return checked;
}

// From each node (every one grounded: nothing ends in the air), expect_left_out_rejected. Returns the left-out choices
// checked.
std::int64_t assert_table_keeps_every_choice(const Scene& scene, const std::vector<Program>& roots) {
    std::int64_t removed = 0;
    InteractionGate gate(scene);
    const AnchorScene anchors(scene);
    for (const Program& node : nodes(roots, gate)) {
        EXPECT_TRUE(boundary_state(node).on_ground);
        if (const std::optional<Launch> launch = anchors.launch_of(node))
            removed += expect_left_out_rejected(node, gate, *launch);
    }
    return removed;
}

using test::stepping_fixture;

std::vector<std::string> stepping_fixture_names() {
    const std::set<std::string> retired{"blip-wall", "corner_blip_up", "corner_blip_up-low"};
    std::vector<std::string> out{"corner_blip", "corner_blip_up"};
    for (const auto& entry : std::filesystem::directory_iterator(std::string(PKC_TEST_FIXTURES) + "/movement/stepping"))
        if (entry.path().extension() == ".json" && !retired.count(entry.path().stem().string()))
            out.push_back(entry.path().stem().string());
    std::sort(out.begin(), out.end());
    return out;
}

TEST(FaceTableTests, TableKeepsEveryReal11Choice) {
    for (const auto& [scene, roots] : real11_inputs()) EXPECT_GT(assert_table_keeps_every_choice(scene, roots), 0);
}

TEST(FaceTableTests, TableKeepsEverySteppingFixtureChoice) {
    for (const std::string& name : stepping_fixture_names()) {
        SCOPED_TRACE(name);
        const Scene scene = prepare_scene(key(stepping_fixture(name), "request"));
        assert_table_keeps_every_choice(scene, {empty_program(to_value(scene.initial))});
    }
}

TEST(FaceTableTests, TableKeepsEveryChoiceInRandomBoxScenes) {
    test::Random rng(20261118);
    std::int64_t removed = 0;
    for (int index = 0; index < 20; ++index) {
        SCOPED_TRACE(index);
        const Scene scene = prepare_scene(random_box_request(rng));
        removed += assert_table_keeps_every_choice(scene, {empty_program(to_value(scene.initial))});
    }
    EXPECT_GT(removed, 0);
}

TEST(RunTickChoiceTests, WithheldRunTickChoicesAreExactlyTheGroundedNoJumpOnes) {
    std::vector<std::pair<Scene, std::vector<Program>>> cases = real11_inputs();
    for (const std::string& name : stepping_fixture_names()) {
        const Scene scene = prepare_scene(key(stepping_fixture(name), "request"));
        cases.push_back({scene, {empty_program(to_value(scene.initial))}});
    }
    std::set<std::pair<MovementType, std::optional<MovementCase>>> withheld;
    std::int64_t airborne = 0;
    for (const auto& [scene, roots] : cases) {
        InteractionGate gate(scene);
        for (const Program& node : nodes(roots, gate)) {
            const bool grounded = boundary_state(node).on_ground;
            airborne += !grounded;
            for (MovementType kind : {MovementType::normal, MovementType::stepping, MovementType::ceiling}) {
                auto choices = [&](bool run_ticks) {
                    GenerationContext c = context(node, gate);
                    c.run_tick_choices = run_ticks;
                    return generate_choices(kind, c);
                };
                const std::vector<MovementChoice> every = choices(true);
                Array kept, every_values;
                std::vector<const MovementChoice*> dropped;
                for (const MovementChoice& c : every) every_values.push_back(array({to_value(c.profile), support_value(c)}));
                for (std::size_t i = 0; i < every.size(); ++i)
                    if (every[i].profile.jump.at(0)) kept.push_back(every_values[i]);
                for (std::size_t i = 0; i < every.size(); ++i)
                    if (!contains(kept, every_values[i])) dropped.push_back(&every[i]);
                Array withheld_choices;
                for (const MovementChoice& c : choices(false)) withheld_choices.push_back(array({to_value(c.profile), support_value(c)}));
                EXPECT_TRUE(json_eq(array(kept), array(withheld_choices)))
                    << codec::enum_name(kind) << " " << node.profile.duration;
                for (const MovementChoice* c : dropped) {
                    for (const CaseEvent& e : c->profile.case_events) withheld.insert({kind, e.movement_case});
                    withheld.insert({kind, std::nullopt});
                }
            }
        }
    }
    EXPECT_EQ(0, airborne);  // every choice from the ground ends grounded: grinds and cancels are built whole
    const std::set<std::pair<MovementType, std::optional<MovementCase>>> wanted{
        {MovementType::normal, std::nullopt}, {MovementType::stepping, MovementCase::normal_step}};
    EXPECT_TRUE(std::includes(withheld.begin(), withheld.end(), wanted.begin(), wanted.end()));
}

TEST(RunTickChoiceTests, FasterTakeoffRunTicksStopBeforeAFlatJumpCouldLand) {
    ScalarState rest;
    rest.position = 0.;
    rest.velocity = kRestCarry;
    rest.on_ground = true;
    const std::optional<std::int64_t> descent = first_descent(replay(rest, 30, true, {}, {}, 0.), 0.);
    ASSERT_TRUE(descent.has_value());
    EXPECT_EQ(flat_jump_ticks(), *descent + 1);
    EXPECT_EQ((std::pair<std::int64_t, std::int64_t>{12, 11}), (std::pair{flat_jump_ticks(), max_takeoff_run_ticks()}));
}

// The scene of the walk-off tests: start, with arm making it an L (with_arm), deep below and the goal, the player
// starting at x .8, z 0.
Scene run_scene(bool with_arm) {
    Named blocks{{"start", json("[-2, 0, -2, 1, 1, 0]")}};
    if (with_arm) blocks.emplace_back("arm", json("[-2, 0, 0, -1, 1, 2]"));
    blocks.emplace_back("deep", json("[0, -31, 1, 8, -30, 12]"));
    blocks.emplace_back("goal", json("[12, -31, 8, 13, -30, 9]"));
    Object request = fields(boxes_request(json("[0.8, 1, 0]"), json("[0, -0.0784000015258789, 0.25]"), 0, blocks));
    put(request, "geometryBounds", json("[-10, -32, -10, 20, 12, 14]"));
    return prepare_scene(object(request));
}

// The run ticks generated from `program` (no gate) on `face`, each with the rectangle it holds the player in.
std::vector<std::pair<Region, MovementChoice>> run_ticks(const Scene& scene, const Program& program,
                                                         const std::string& face) {
    std::vector<std::pair<Region, MovementChoice>> out;
    for (MovementChoice& c : generate_choices(MovementType::normal, program_context(program, nullptr, scene))) {
        const Profile& p = c.profile;
        const bool walks_off =
            std::any_of(p.position_constraints.begin(), p.position_constraints.end(),
                        [](const ConstraintRow& r) { return r.name && r.name->rfind("walk_off:", 0) == 0; });
        if (p.duration != 1 || p.jump.at(0) || c.terminal_support != face || walks_off || !p.case_events.empty())
            continue;
        const Region r = contact_rectangle(p.position_constraints, p.case_events, p.contact_events.at(0)).value();
        out.emplace_back(r, std::move(c));
    }
    return out;
}

std::set<Region> rectangles_of(const std::vector<std::pair<Region, MovementChoice>>& runs) {
    std::set<Region> out;
    for (const auto& [r, _] : runs) out.insert(r);
    return out;
}

TEST(RunTickChoiceTests, ARunEntersEachRectangleOfItsFaceOnceAndNeverGoesBack) {
    // On the L (wide x -2.3..1.3 by z -2.3..0.3, tall x -2.3..-.7 by z -2.3..2.3, overlapping) the player starts in the
    // wide rectangle only. The first run tick holds the start point, so no tick lies before it to cross in: the wide
    // one only. After it, a run tick may stay in the wide one or cross into the tall one, which meets it; once it has,
    // every later one holds the tall one (the wide one was held in this stay). A walk-off after the crossing leaves by
    // the tall rectangle's ways only (no test gate: no reach clip).
    const Scene scene = run_scene(true);
    const SceneGeometry& geometry = scene_geometry(scene);
    const std::string launch = geometry.block_top("start").name;
    const Face& face = geometry.face(launch);
    ASSERT_EQ(2u, face.regions.size());
    const Region wide = face.regions[0][3] < 1. ? face.regions[0] : face.regions[1];
    const Region tall = face.regions[0][3] < 1. ? face.regions[1] : face.regions[0];
    const Program empty = empty_program(to_value(scene.initial));
    const auto first = run_ticks(scene, empty, launch);
    EXPECT_EQ((std::set<Region>{wide}), rectangles_of(first));
    std::optional<Program> stayed, crossed;
    for (const auto& [r, c] : first)
        if (r == wide) stayed = append_choice(empty, c);
    ASSERT_TRUE(stayed);
    // Still in the wide rectangle after a tick there: it may cross on the next tick.
    const auto second = run_ticks(scene, *stayed, launch);
    EXPECT_EQ((std::set<Region>{wide, tall}), rectangles_of(second));
    for (const auto& [r, c] : second)
        if (r == tall) crossed = append_choice(*stayed, c);
    ASSERT_TRUE(crossed);
    // After the crossing, the tall rectangle only, tick after tick.
    Program program = *crossed;
    for (int tick = 0; tick < 3; ++tick) {
        const auto next = run_ticks(scene, program, launch);
        ASSERT_EQ((std::set<Region>{tall}), rectangles_of(next)) << tick;
        program = append_choice(program, next.front().second).value();
    }
    // A hop landing back in the tall rectangle is a new arrival: the next run may cross into the wide one again.
    std::optional<Program> hopped;
    for (const MovementChoice& c :
         generate_choices(MovementType::normal, program_context(program, nullptr, scene))) {
        const Profile& p = c.profile;
        if (hopped || !p.jump.at(0) || c.terminal_support != launch || !p.case_events.empty()) continue;
        if (contact_rectangle(p.position_constraints, p.case_events, p.contact_events.back()) == tall)
            hopped = append_choice(program, c);
    }
    ASSERT_TRUE(hopped);
    EXPECT_EQ((std::set<Region>{wide, tall}), rectangles_of(run_ticks(scene, *hopped, launch)));
    // Its walk-offs leave by ways the tall rectangle borders: the table's walk-off variants of the tall rectangle.
    using Forms = std::set<std::tuple<ConstraintMode, Comparison, double>>;  // a way's rows, at any state
    auto forms = [&](const std::vector<ConstraintRow>& rows) {
        Forms out;
        for (const ConstraintRow& r : rows)
            if (r.name == "walk_off:" + launch) out.insert({r.mode, r.cmp, r.rhs});
        return out;
    };
    std::set<Forms> ways;
    InteractionGate gate(scene);
    for (const AirborneStart& start : gate.transfers(geometry.launch_on(launch)).starts)
        if (start.kind == StartKind::walk_off)
            for (const TransferVariant& v : start.variants)
                if (v.launch == tall) ways.insert(forms(v.rows));
    std::size_t walk_offs = 0;
    for (const MovementChoice& c :
         generate_choices(MovementType::normal, program_context(*crossed, nullptr, scene))) {
        const Forms f = forms(c.profile.position_constraints);
        if (f.empty()) continue;
        ++walk_offs;
        EXPECT_TRUE(ways.count(f)) << f.size();
    }
    EXPECT_GT(walk_offs, 0u);
}

TEST(RunTickChoiceTests, ARunCrossesAGapWithinOneRunTicksReach) {
    // A U top: base (x, z -.3..2.3) with arms up +z to z 4.3, start on the left (x -.3..1.3), right. Standing on the
    // left arm only (x .5, z 3.5), after a run tick there the next can carry the player over the gap between the arms
    // into the right arm when the gap is within one run tick's reach (0.5): 0.4 wide, yes; 0.6 wide, no. The base,
    // overlapping the arm, is offered.
    for (const auto& [right, crosses] : {std::pair{"[2, 0, 1, 3, 1, 4]", true}, {"[2.2, 0, 1, 3.2, 1, 4]", false}}) {
        const Scene scene = prepare_scene(boxes_request(
            json("[0.5, 1, 3.5]"), json("[0, -0.0784000015258789, 0]"), 0,
            {{"start", json("[0, 0, 2, 1, 1, 4]")}, {"base", json("[0, 0, 0, 2, 1, 2]")}, {"right", json(right)},
             {"goal", json("[8, -1, 8, 9, 0, 9]")}}));
        const std::string launch = scene_geometry(scene).block_top("start").name;
        const Program empty = empty_program(to_value(scene.initial));
        const auto first = run_ticks(scene, empty, launch);
        ASSERT_EQ(1u, first.size()) << right;  // the left arm, the one rectangle holding the start point
        const std::set<Region> offered =
            rectangles_of(run_ticks(scene, append_choice(empty, first.front().second).value(), launch));
        const auto right_arm = [](const Region& r) { return r[0] > 1.5; };
        const auto base = [](const Region& r) { return r[0] < 0. && r[2] > 3. && r[3] < 3.; };
        EXPECT_EQ(crosses, std::any_of(offered.begin(), offered.end(), right_arm)) << right;
        EXPECT_TRUE(std::any_of(offered.begin(), offered.end(), base)) << right;
    }
}

TEST(RunTickChoiceTests, TheRunTickAfterAStepStaysWhereTheStepPutThePlayer) {
    // start (top 1, x 1.3..3.3 by z -2.3..0.3) beside an L 0.5 higher (the wide rectangle x -2.3..1.3 by z -2.3..0.3,
    // the tall one x -2.3..-.7 by z -2.3..2.3). A step up enters one of the L's rectangles (no gate: by every way in),
    // and its position after holds the player there on the state the next run tick starts from: no tick lies between,
    // so that run tick holds the step's rectangle only. The one after it may cross into the other.
    const Scene scene = prepare_scene(boxes_request(
        json("[2, 1, -1]"), json("[0, -0.0784000015258789, 0]"), 0,
        {{"start", json("[1, 0, -2, 3, 1, 0]")}, {"upper", json("[-2, 0, -2, 1, 1.5, 0]")},
         {"arm", json("[-2, 0, 0, -1, 1.5, 2]")}, {"goal", json("[8, -1, 8, 9, 0, 9]")}}));
    const SceneGeometry& geometry = scene_geometry(scene);
    const std::string l = geometry.block_top("upper").name;
    ASSERT_EQ(2u, geometry.face(l).regions.size());
    const Program empty = empty_program(to_value(scene.initial));
    std::size_t steps = 0;
    for (const MovementChoice& c :
         generate_choices(MovementType::stepping, program_context(empty, nullptr, scene))) {
        if (c.terminal_support != l || c.profile.case_events.size() != 1 ||
            c.profile.case_events[0].movement_case != MovementCase::normal_step)
            continue;
        ++steps;
        const Program stepped = append_choice(empty, c).value();
        const std::int64_t after = stepping(stepped.profile.case_events[0]).state;
        const Region entered =
            named_rectangle(stepped.profile.position_constraints, after, region_rows(After::top)).value();
        const auto first = run_ticks(scene, stepped, l);
        EXPECT_EQ((std::set<Region>{entered}), rectangles_of(first));
        if (first.empty()) continue;
        EXPECT_EQ(2u, rectangles_of(run_ticks(scene, append_choice(stepped, first.front().second).value(), l)).size());
    }
    EXPECT_GT(steps, 0u);
}

TEST(RunTickChoiceTests, ARunOnAFaceOfOneRectangleKeepsIt) {
    const Scene scene = run_scene(false);
    const SceneGeometry& geometry = scene_geometry(scene);
    const std::string launch = geometry.block_top("start").name;
    ASSERT_EQ(1u, geometry.face(launch).regions.size());
    const std::set<Region> only{geometry.face(launch).regions[0]};
    Program program = empty_program(to_value(scene.initial));
    for (int tick = 0; tick < 3; ++tick) {
        const auto next = run_ticks(scene, program, launch);
        ASSERT_EQ(only, rectangles_of(next)) << tick;
        program = append_choice(program, next.front().second).value();
    }
}

}  // namespace
}  // namespace pkc
