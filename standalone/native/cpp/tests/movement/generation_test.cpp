#include "pkc/movement/generation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "gate_internal.hpp"
#include "program_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/movement/cases.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/movement/transfer_table.hpp"
#include "pkc/numerics/solver.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/node.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "search/application_internal.hpp"
#include "support/compiler.hpp"
#include "support/generation.hpp"
#include "support/movement.hpp"
#include "support/random.hpp"
#include "support/search.hpp"
#include "support/spatial.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc {
namespace {

using test::case_contact;
using test::ChoiceParts;
using test::event_choice;
using test::named_choice;
using test::json;
using test::key;
using test::json_eq;

const double kRestCarry = -kGravity * kYDrag;  // the vertical carry at rest

using test::rest_state;

// The empty program at the context's scalar state, which a context needs as its program.
Program empty_program(const Value& scalar) {
    const Object& s = fields(scalar);
    Object profile = fields(json(R"({"duration": 0, "jump": [], "sneak": [], "ladderTicks": [false], "contacts": [],
        "contactEvents": [], "caseEvents": [], "positionConstraints": [], "generatedUnits": [],
        "landingPhase": "post"})"));
    put(profile, "position", array({at(s, "position")}));
    put(profile, "velocity", array({at(s, "velocity")}));
    put(profile, "grounded", array({at(s, "onGround")}));
    Object program = fields(json(R"({"ladderEvents": [],
        "terminalSupport": null, "lastTick": null})"));
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program_from_value(object(program));
}

// The open ceiling choices (threshold 0, no gate) from rest on a floor (top 1) under `solids` (c0, c1,
// ...): a context with no gate reads its own scene. A ceiling hit or grind is a transfer's start, so the floor gives it
// its landing.
struct Ceiling {
    std::shared_ptr<const GenerationScene> scene;
    explicit Ceiling(const Value& solids) : scene(std::make_shared<const GenerationScene>(scene_of(solids))) {}
    static Scene scene_of(const Value& solids) {
        Scene scene;
        CollisionScene& collision = scene.collision_scene.emplace();
        for (std::size_t i = 0; i <= items(solids).size(); ++i) {
            const bool floor = i == items(solids).size();
            const Box box = test::box_of(floor ? json("[-4, 0, -4, 5, 1, 5]") : items(solids)[i]);
            collision.solids.push_back(box);
            scene.blocks.push_back({floor ? "floor" : "c" + std::to_string(i), static_cast<std::int64_t>(i),
                                    {box[0], box[3], box[2], box[5]}, box[4]});
        }
        scene.ceiling_hits = true;
        scene.geometry = build_scene_geometry(scene);
        return scene;
    }
    GenerationContext context() const {
        GenerationContext c;
        c.program = std::make_shared<const Program>(empty_program(rest_state()));
        c.state = ScalarState{true, 1., false, kRestCarry};
        c.scene = scene;
        c.any_start = true;
        c.launch = test::launch_at(scene->scene);
        return c;
    }
};

using test::landing_programs;

bool has_ceiling_event(const Program& p) {  // a contact event with role ceiling
    const Value events = key(to_value(p.profile), "contactEvents");
    for (const Value& e : items(events))
        if (json_equal(get_or_null(fields(e), "role"), text("ceiling"))) return true;
    return false;
}

// A wide start block under a ceiling box with the given bottom, the goal out of one jump's reach.
Scene ceiling_scene(const Value& bottom) {
    Object request = fields(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-5, -5, -5, 20, 10, 10],
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0]}, "startBlock": "start",
        "goalBlock": "goal"})"));
    const Value top = value(num(bottom) + 1.);
    put(request, "blocks",
        array({json(R"({"id": "start", "boxes": [[-2, 0, -2, 5, 1, 3]]})"),
               object({{"id", text("ceiling")},
                       {"boxes", array({array({integer_value(-2), bottom, integer_value(-2), integer_value(5), top,
                                               integer_value(3)})})}}),
               json(R"({"id": "goal", "boxes": [[15, 0, 0, 16, 1, 1]]})")}));
    return prepare_scene(object(request));
}

TEST(CeilingProfileTests, ExistingYModelRegeneratesSingleHitAndShorterLanding) {
    for (const Value& bottom : {json("3"), json("3.4"), json("3.9")}) {
        SCOPED_TRACE(canonical_json(bottom));
        const Scene scene = ceiling_scene(bottom);
        std::vector<Program> hits;
        for (const Program& p : landing_programs(scene, MovementType::ceiling, "start"))
            if (has_ceiling_event(p)) hits.push_back(p);
        EXPECT_FALSE(hits.empty());
        if (hits.empty()) continue;  // hits[0] raises, ending the subTest
        const Value profile = to_value(hits[0].profile);
        std::optional<std::int64_t> found;
        for (const Value& e : items(key(profile, "contactEvents")))
            if (json_equal(get_or_null(fields(e), "role"), text("ceiling"))) {
                found = as_int(key(e, "offset"));
                break;
            }
        ASSERT_TRUE(found.has_value());
        const std::size_t hit = static_cast<std::size_t>(*found);
        const auto ordinary = ordinary_jump_profile(1., 1., .005);
        ASSERT_TRUE(ordinary.has_value());
        EXPECT_LT(as_int(key(profile, "duration")), ordinary->first);
        const Array& velocity = items(key(profile, "velocity"));
        const Array& position = items(key(profile, "position"));
        EXPECT_TRUE(json_eq(real(kRestCarry), velocity.at(hit + 1)));
        EXPECT_LT(num(position.at(hit + 2)), num(position.at(hit + 1)));
        std::int64_t upward = 0;
        for (const Value& c : items(key(profile, "contacts"))) upward += num(key(c, "direction")) > 0;
        EXPECT_EQ(1, upward);
        const double plane = num(bottom) - f32(1.8);
        bool below = true, strictly = true;
        for (std::size_t t = 0; t < std::min(hit + 1, position.size()); ++t) below = below && num(position[t]) <= plane;
        for (std::size_t t = hit + 2; t < position.size(); ++t) strictly = strictly && num(position[t]) < plane;
        EXPECT_TRUE(below);
        EXPECT_TRUE(strictly);
    }
    bool any = false;
    for (const Program& p : landing_programs(ceiling_scene(json("5")), MovementType::ceiling, "start"))
        any = any || has_ceiling_event(p);
    EXPECT_FALSE(any);
}

using test::worker;
using test::route_compiler;

TEST(CeilingContactIntegrationTests, GeometryDiscoversBonkAndTheHitRouteSolves) {
    REQUIRE_WORKER();
    const Scene scene = prepare_scene(test::fixture("movement/ceiling-bonk.json"));
    bool jumping = false;
    for (const Program& p : landing_programs(scene, MovementType::normal)) jumping = jumping || p.profile.jump.at(0);
    EXPECT_TRUE(jumping);
    const std::vector<Program> ceiling = landing_programs(scene, MovementType::ceiling);
    const auto bonk = std::find_if(ceiling.begin(), ceiling.end(), has_ceiling_event);
    ASSERT_NE(ceiling.end(), bonk);
    EXPECT_EQ(3, bonk->profile.duration);
    const Route route = compile_program(scene, scene_geometry(scene), *bonk, true);
    const SolveHooks compiler = route_compiler();
    RepairOptions options;
    options.seconds = 15;
    options.candidate_seconds = 1;
    options.retries = 0;
    options.geometry = scene.collision_scene;
    options.faces = scene.geometry;
    const Value result = to_value(solve_contact_branches(route, compiler, options, nullptr));
    ASSERT_TRUE(json_eq(json(R"("feasible")"), key(result, "status"))) << canonical_json(result);
    const Value best = key(result, "best");
    const Value candidate = key(best, "candidate");
    EXPECT_TRUE(json_eq(json("3"), key(key(best, "plan"), "ticks")));
    EXPECT_TRUE(is_truthy(key(key(best, "geometryCheck"), "feasible")));
    bool sprinting = true, collided = false;
    for (const Value& s : items(key(key(candidate, "movement"), "sprinting"))) sprinting = sprinting && is_truthy(s);
    for (const Value& c : items(key(key(candidate, "movement"), "horizontalCollision"))) collided = collided || is_truthy(c);
    EXPECT_TRUE(sprinting);
    EXPECT_FALSE(collided);
    const Value plan = to_value(schedule(route));
    std::optional<std::int64_t> first_up;
    for (const Value& c : items(key(plan, "sceneContacts")))
        if (as_int(key(c, "axis")) == 1 && num(key(c, "direction")) > 0) {
            const std::int64_t state = as_int(key(c, "state"));
            first_up = first_up ? std::min(*first_up, state) : state;
        }
    ASSERT_TRUE(first_up.has_value());
    EXPECT_EQ(1, *first_up);
    EXPECT_TRUE(validate_vertical_schedule(route, route.profile.profile, plan_from_value(plan)).feasible);
    const Value missing = object(with(fields(key(best, "plan")), "sceneContacts", array({})));
    const Object vertical{{"vertical", key(key(best, "plan"), "vertical")},
                          {"y", key(candidate, "y")},
                          {"vy", key(candidate, "vy")},
                          {"onGround", key(candidate, "onGround")}};
    EXPECT_FALSE(is_truthy(key(test::geometry_check(to_value(scene.collision_scene.value()), fields(missing),
                                                    fields(candidate), vertical,
                                              compiler, 5),
                               "feasible")));
}

// OpenCeilingTests: a whole ceiling move (its hit, then its landing) with its ceiling contact and the rectangle its
// rows hold the player under at the hit.
struct CeilingMove {
    MovementChoice choice;
    ContactEvent hit;
    std::optional<Region> held;
};

// The ceiling moves over `solids`, by their landing: its face, the rectangle its rows hold, and the move's duration.
// The moves of one landing differ only in their ceiling rectangle.
std::map<std::tuple<std::string, std::optional<Region>, std::int64_t>, std::vector<CeilingMove>> ceiling_moves(
    const Value& solids) {
    Ceiling ceiling(solids);
    const GenerationContext c = ceiling.context();
    std::map<std::tuple<std::string, std::optional<Region>, std::int64_t>, std::vector<CeilingMove>> out;
    for (MovementChoice& choice : generate_choices(MovementType::ceiling, c)) {
        const Profile& p = choice.profile;
        const auto hit = std::find_if(p.contact_events.begin(), p.contact_events.end(),
                                      [](const ContactEvent& e) { return e.role == ContactRole::ceiling; });
        const auto landing = std::find_if(p.contact_events.begin(), p.contact_events.end(),
                                          [](const ContactEvent& e) { return e.role == ContactRole::landing; });
        if (hit == p.contact_events.end() || landing == p.contact_events.end()) continue;
        const auto key =
            std::make_tuple(landing->face.value(), contact_rectangle(p.position_constraints, p.case_events, *landing),
                            p.duration);
        const ContactEvent event = *hit;
        const std::optional<Region> held = contact_rectangle(p.position_constraints, p.case_events, event);
        out[key].push_back({std::move(choice), event, held});
    }
    return out;
}

// The moves leg_class allows along the heading `degrees`.
std::set<Move> leg(double degrees) {
    const double r = degrees * (3.141592653589793 / 180.0);
    return leg_class(std::cos(r), std::sin(r)).allowed;
}

Value offered(const std::optional<Forward>& forward = std::nullopt) {
    Ceiling ceiling(json("[[0, 3, 0, 1, 4, 1]]"));
    GenerationContext c = ceiling.context();
    c.forward = forward;
    if (forward) c.decision_point = std::vector<double>{forward->point[0], forward->point[1]};
    std::vector<std::string> kinds;
    for (const MovementChoice& choice : generate_choices(MovementType::ceiling, c)) {
        std::vector<std::string> entry;
        for (const ConstraintRow& r : choice.profile.position_constraints)
            if (r.name == std::string("grind:outside")) entry.push_back(std::string(codec::enum_name(r.mode)) + (r.cmp == Comparison::greater_equal ? "+" : "-"));
        // A backward variant (O10) is offered for holding, named as such.
        kinds.push_back((choice.backward_verdict ? "backward " : "") + (entry.empty() ? "ceiling" : "grind " + entry[0]));
    }
    std::sort(kinds.begin(), kinds.end());
    Array out;
    for (const std::string& k : kinds) out.push_back(text(k));
    return array(out);
}

Forward forward(double x, double z, const std::set<Move>& allowed) { return Forward{{x, z}, allowed}; }

TEST(OpenCeilingTests, AnOrdinaryDecisionHoldsGrindsEnteredFromBehind) {
    // The ceiling's player-centre region spans x and z [-0.3, 1.3]. No landing rules here: the ceiling hit is never
    // held, only grinds by their entered side (O12).
    const Value all = json(R"(["ceiling", "grind X+", "grind X-", "grind Z+", "grind Z-"])");
    EXPECT_TRUE(json_eq(all, offered()));
    // Under the ceiling no side is faced: the leg decides (O12). Along +Z a grind entered from Z+ moves backwards; X
    // entries move sideways. 10 degrees off +Z is still the +Z class.
    const Forward ahead = forward(.5, .5, leg(90));
    const Value z_back = json(R"(["backward grind Z+", "ceiling", "grind X+", "grind X-", "grind Z-"])");
    EXPECT_TRUE(json_eq(z_back, offered(ahead)));
    EXPECT_TRUE(json_eq(z_back, offered(forward(.5, .5, leg(80)))));
    // A +X+Z diagonal allows only +X and +Z: both entries from those sides are backward.
    EXPECT_TRUE(json_eq(json(R"(["backward grind X+", "backward grind Z+", "ceiling", "grind X-", "grind Z-"])"),
                        offered(forward(.5, .5, leg(45)))));
    // Past the Z+ side the decision point faces it whatever the leg, however far past: Z- is backward, the X sides
    // held, and the ceiling, wholly behind the decision point, is not held for that.
    const Value z_front = json(R"(["backward grind Z-", "ceiling", "grind X+", "grind X-", "grind Z+"])");
    for (const double z : {1.5, 1.8, 2., 3.}) {
        EXPECT_TRUE(json_eq(z_front, offered(forward(.5, z, ahead.allowed)))) << z;
        EXPECT_TRUE(json_eq(z_front, offered(forward(.5, z, leg(20))))) << z;
        EXPECT_TRUE(json_eq(z_front, offered(forward(.5, z, leg(45))))) << z;
    }
}

TEST(OpenCeilingTests, TouchingCoplanarCeilingsAreOneChoiceWithBothMembers) {
    // Each landing of the hit has one move: the merged underside is one rectangle, the move's own rows holding it.
    const Value boxes = json("[[0, 3, 0, 1, 4, 1], [1, 3, 0, 2, 4, 1]]");
    const auto moves = ceiling_moves(boxes);
    ASSERT_FALSE(moves.empty());
    for (const auto& [landing, found] : moves) {
        ASSERT_EQ(1u, found.size());
        EXPECT_FALSE(found[0].hit.regions);
        EXPECT_EQ(std::optional<std::string>("c0+c1 under"), found[0].hit.face);
        EXPECT_TRUE(found[0].held);
    }
}

// A ceiling clipped by a pillar is an L underside of two rectangles: one hit per rectangle on each landing, each move's
// own rows holding its rectangle at the hit's state (its start's rows, first).
TEST(OpenCeilingTests, AnLShapedCeilingIsOneHitPerRectangle) {
    const Value ceiling = json("[0, 3, 0, 2, 4, 2]"), pillar = json("[2, 0, 1, 3, 6, 2]");
    const auto moves = ceiling_moves(array({ceiling, pillar}));
    ASSERT_FALSE(moves.empty());
    const Ceiling scene(array({ceiling, pillar}));
    const std::vector<Rect>& regions = scene_geometry(scene.scene->scene).face("c0 under").regions;
    const Program start = *scene.context().program;
    for (const auto& [landing, hits] : moves) {
        ASSERT_EQ(2u, hits.size());
        std::set<Region> held;
        for (const CeilingMove& hit : hits) {
            EXPECT_EQ(std::optional<std::string>("c0 under"), hit.hit.face);
            EXPECT_FALSE(hit.hit.regions);
            ASSERT_TRUE(hit.held);
            // The rectangle's rows, a choice's variant rows, are the move's first.
            const std::vector<ConstraintRow> rows =
                with_part(finite_rows(1, *hit.held, hit.hit.offset), RowPart::variant);
            const std::vector<ConstraintRow>& all = hit.choice.profile.position_constraints;
            ASSERT_LE(rows.size(), all.size());
            const std::vector<ConstraintRow> first(all.begin(),
                                                   all.begin() + static_cast<std::ptrdiff_t>(rows.size()));
            EXPECT_TRUE(json_eq(to_value(rows), to_value(first)));
            held.insert(*hit.held);
        }
        EXPECT_EQ(std::set<Region>(regions.begin(), regions.end()), held);
        // The two rectangles are variants of one move: siblings.
        const std::optional<Program> first = append_choice(start, hits[0].choice),
                                     second = append_choice(start, hits[1].choice);
        ASSERT_TRUE(first && second);
        const AnchorScene anchors(scene.scene->scene);
        EXPECT_EQ(sibling_key(anchors, *first), sibling_key(anchors, *second));
        EXPECT_NE(program_key(*first), program_key(*second));
    }
}

// The rows that hold a program's walk-off state off its launch face `face`.
std::vector<ConstraintRow> side_rows(const Program& program, const std::string& face) {
    std::vector<ConstraintRow> out;
    for (const ConstraintRow& row : program.profile.position_constraints)
        if (row.name == "walk_off:" + face) out.push_back(row);
    return out;
}

// A move ends grounded when its Y phase, from the state before it, meets a top. For every such move of a generated
// program after the start's (a fixed position), the program's rows with its compiled contact rows hold that state
// inside a cover rectangle of the top it lands on (with each of its region choices there, when it has some), so no solve
// can plan a grounded move that finds no support: an unplanned walk-off cannot arise. Every choice the gated generator
// gives for up to two runs, then a jump or a walk-off onto a lower goal or nothing, from a rectangular start and from an
// L-shaped one (its goal a player width clear of it, so the L does not notch the goal's top). A walk-off from either
// start has the rows of one way off it at its walk-off state (one row for a side, two for the L's notch), which together
// hold that state off every rectangle of the start's cover.
TEST(GroundedStateTests, EveryGroundedMoveStartsOverItsTop) {
    for (const bool rectangle : {true, false}) {
        SCOPED_TRACE(rectangle ? "rectangular start" : "L-shaped start");
        Object request = test::flat_request();
        put(request, "initial",
            json(R"({"position": [2.8, 1, -0.5], "velocity": [0.25, -0.0784000015258789, 0], "yaw": -90})"));
        put(request, "blocks", json(rectangle ? R"([{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]},
                                                    {"id": "goal", "boxes": [[3.5, -1, -2, 8, 0, 2]]}])"
                                              : R"([{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 0]]},
                                                    {"id": "arm", "boxes": [[-2, 0, 0, 1, 1, 2]]},
                                                    {"id": "goal", "boxes": [[4, -1, -2, 8, 0, 2]]}])"));
        const Scene scene = prepare_scene(object(request));
        const SceneGeometry& geometry = scene_geometry(scene);
        const Face& start = geometry.block_top("start");
        const std::string goal = geometry.block_top("goal").name;
        InteractionGate gate(scene);
        std::vector<Program> parents{empty_program(scene.initial, kVerticalThreshold)};
        for (std::size_t from = 0, level = 0; level < 2; ++level) {
            const std::size_t to = parents.size();
            for (std::size_t i = from; i < to; ++i)
                for (Program& run : test::children(scene, parents[i], false, start.name, &gate))
                    parents.push_back(std::move(run));
            from = to;
        }
        std::vector<Program> programs(parents.begin() + 1, parents.end());
        std::int64_t walk_offs = 0;
        for (const Program& parent : parents)
            for (const bool jump : {true, false})
                for (Program& end : test::children(scene, parent, jump, goal, &gate)) {
                    if (!jump) {
                        SCOPED_TRACE("walk-off at state " + std::to_string(parent.profile.duration));
                        ++walk_offs;
                        const std::vector<ConstraintRow> sides = side_rows(end, start.name);
                        ASSERT_FALSE(sides.empty());
                        if (rectangle) EXPECT_EQ(1u, sides.size());
                        for (const ConstraintRow& side : sides)
                            EXPECT_EQ(parent.profile.duration, side.t1.value());
                        const Region off = rows_region(sides);
                        for (const Rect& c : start.cover)
                            EXPECT_TRUE(std::min(off[2], c[2]) <= std::max(off[0], c[0]) ||
                                        std::min(off[3], c[3]) <= std::max(off[1], c[1]));
                    }
                    programs.push_back(std::move(end));
                }
        EXPECT_LT(0, walk_offs);
        std::int64_t grounded = 0;
        for (const Program& program : programs) {
            const Profile& profile = program.profile;
            for (std::int64_t s = 1; s < profile.duration; ++s) {
                if (!profile.grounded.at(static_cast<std::size_t>(s + 1))) continue;
                SCOPED_TRACE(s);
                ++grounded;
                // The program's own rows at this state (a landing's rectangle among them) hold it over one rectangle.
                const Region r = rows_region(tick_rows(profile.position_constraints, s));
                const double feet = profile.position.at(static_cast<std::size_t>(s + 1));
                bool held = false;
                for (const Face& top : geometry.faces(1, 1))
                    if (std::abs(top.plane - feet) < 1e-9)
                        for (const Rect& c : top.cover)
                            held = held || (c[0] <= r[0] && c[1] <= r[1] && r[2] <= c[2] && r[3] <= c[3]);
                EXPECT_TRUE(held) << "rows hold [" << r[0] << ", " << r[1] << ", " << r[2] << ", " << r[3] << "]";
            }
        }
        EXPECT_LT(0, grounded);
    }
}

// The walk-off programs the gated normal generator gives onto `landing` after one grounded run on start (input 0 cannot
// leave the start position), and for each the sides the walk-off rule gives toward the program's landing rectangle,
// rebuilt from the repair's helpers: the leave sets of the launch face's ways off (nearest the approach's reach
// midpoint at the walk-off state first), the drop rule over them with each way's rows' reach (rows_reachable), each
// way's rows at the walk-off state.
struct WalkOffs {
    Program parent;
    std::vector<Program> programs;
    std::vector<std::vector<ConstraintRow>> sides;
};
WalkOffs walk_offs(const Scene& scene, InteractionGate& gate, const std::string& landing) {
    WalkOffs out;
    out.parent = empty_program(scene.initial, kVerticalThreshold);
    for (const Program& run : test::children(scene, out.parent, false, "start"))
        if (run.profile.duration == 1) {
            out.parent = run;
            break;
        }
    const GenerationContext context = test::context(out.parent, gate);
    const Face& launch = scene_geometry(scene).face(context.launch.value().face);
    const std::vector<FaceSide> ways = ways_off(launch);
    const SpaceBox reach = approach_state(context, 0, false).value();
    const std::array<double, 2> midpoint{(0. + reach.x[0] + reach.x[1]) / 2, (0. + reach.z[0] + reach.z[1]) / 2};
    const std::string name = "walk_off:" + launch.name;
    for (Program& p : test::children(scene, out.parent, false, landing, &gate)) {
        std::optional<Region> rectangle;
        for (const ContactEvent& e : p.profile.contact_events)
            if (e.role == ContactRole::landing && e.face == landing)
                rectangle = contact_rectangle(p.profile.position_constraints, p.profile.case_events, e);
        std::vector<ConstraintRow> sides;  // start is a rectangle: each way off it is one side, one row
        for (std::size_t i : open_ways(leave_sets(launch, ways, rectangle.value(), midpoint), [&](std::size_t way) {
                 return rows_reachable(context, way_rows(ways[way], 0, name), false, {landing, "landing"});
             })) {
            const std::vector<ConstraintRow> way =
                with_part(way_rows(ways[i], out.parent.profile.duration, name), RowPart::variant);
            EXPECT_EQ(1u, way.size());
            sides.insert(sides.end(), way.begin(), way.end());
        }
        out.sides.push_back(sides);
        out.programs.push_back(std::move(p));
    }
    return out;
}

// A scene of start (player space x -2.3..1.3, z -2.3..2.3, top 1) and `deep` 31 below it, the player at `position`
// moving at `velocity` (x, z).
Scene deep_scene(const char* position, const char* velocity, std::int64_t yaw, const char* deep) {
    Object request = fields(test::boxes_request(json(position), json(velocity), yaw,
                                          {{"start", json("[-2, 0, -2, 1, 1, 2]")}, {"deep", json(deep)},
                                           {"goal", json("[12, -31, 8, 13, -30, 9]")}}));
    put(request, "geometryBounds", json("[-10, -32, -10, 20, 12, 20]"));
    return prepare_scene(object(request));
}

// [mode, cmp] of each row.
Value forms(const std::vector<ConstraintRow>& rows) {
    Array out;
    for (const ConstraintRow& r : rows)
        out.push_back(array({text(r.mode == ConstraintMode::x ? "X" : "Z"),
                             text(r.cmp == Comparison::greater_equal ? "GE" : "LE")}));
    return array(out);
}

// Two sides a walk-off can leave start by, +x and +z, both open, reachable and feasible: each is its own program, with
// its own side row at the walk-off state, its own keys, and each passes the screen.
TEST(WalkOffSideTests, EachSideOfAWalkOffIsItsOwnProgram) {
    const Scene scene = deep_scene("[1.1, 1, 2.2]", "[0.25, -0.0784000015258789, 0]", -90, "[3, -31, -1, 6, -30, 1]");
    InteractionGate gate(scene);
    const WalkOffs found = walk_offs(scene, gate, "deep");
    ASSERT_EQ(2u, found.programs.size());
    std::set<std::string> physics, search;
    for (std::size_t i = 0; i < found.programs.size(); ++i) {
        const Program& p = found.programs[i];
        const std::vector<ConstraintRow> sides = side_rows(p, "start");
        ASSERT_EQ(1u, sides.size());
        EXPECT_EQ(found.parent.profile.duration, sides[0].t1.value());
        EXPECT_TRUE(found.sides[i].at(i) == sides[0]);
        EXPECT_EQ(std::optional<RowPart>(RowPart::variant), sides[0].part);
        physics.insert(program_physics_key(p));
        search.insert(program_key(p));
        EXPECT_FALSE(gate.check_program(std::make_shared<const Program>(p)).has_value());
    }
    EXPECT_EQ(2u, physics.size());
    EXPECT_EQ(2u, search.size());
    // The two sides are variants of one move: siblings.
    const AnchorScene anchors(scene);
    EXPECT_EQ(sibling_key(anchors, found.programs[0]), sibling_key(anchors, found.programs[1]));
    // The same next move on both keeps them siblings, two moves down. So does a parent that touched another face at one
    // of its own ticks, but it is another program: its content is in the child's key.
    Program other = found.programs[0];
    other.profile.contact_events.at(0).face = "goal";
    other.prefix_chain.reset();
    const auto siblings_after = [&](const Program& a, const Program& b, int depth, const auto& self) -> int {
        int pairs = 0;
        for (const MovementChoice& choice : generate_choices(MovementType::normal, test::context(a, gate))) {
            const std::optional<Program> after_a = append_choice(a, choice), after_b = append_choice(b, choice);
            if (!after_a || !after_b) continue;
            ++pairs;
            EXPECT_EQ(sibling_key(anchors, *after_a), sibling_key(anchors, *after_b));
            EXPECT_NE(program_key(*after_a), program_key(*after_b));
            if (depth == 0) {
                const std::optional<Program> after_other = append_choice(other, choice);
                if (!after_other) {
                    ADD_FAILURE() << "the move does not append to the other parent";
                    continue;
                }
                EXPECT_EQ(sibling_key(anchors, *after_a), sibling_key(anchors, *after_other));
                EXPECT_NE(program_key(*after_a), program_key(*after_other));
                if (pairs == 1) EXPECT_GT(self(*after_a, *after_b, 1, self), 0);
            }
        }
        return pairs;
    };
    EXPECT_GT(siblings_after(found.programs[0], found.programs[1], 0, siblings_after), 0);
    const std::vector<std::string> disagreements = test::key_disagreements(found.programs);
    EXPECT_TRUE(disagreements.empty()) << disagreements.front();
}

// The ways off an L launch (WalkOffFaceTests.AnLLaunchLeavesByItsNotch) are variants of one move: the
// walk-off's programs that leave by different ways are siblings.
TEST(WalkOffSideTests, TheWaysOffAnLLaunchAreSiblings) {
    // EachSideOfAWalkOffIsItsOwnProgram's scene with `ext` beside start along +x for z -2..0: start + ext is an L with a
    // notch at x >= 1.3, z >= 0.3 in player space; one way off is past both of the notch's edges.
    Object request = fields(test::boxes_request(json("[1.1, 1, 2.2]"), json("[0.25, -0.0784000015258789, 0]"), -90,
                                                {{"start", json("[-2, 0, -2, 1, 1, 2]")},
                                                 {"ext", json("[1, 0, -2, 2, 1, 0]")},
                                                 {"low", json("[3, -31, -1, 6, -30, 1]")},
                                                 {"goal", json("[12, -31, 8, 13, -30, 9]")}}));
    put(request, "geometryBounds", json("[-10, -32, -10, 20, 12, 20]"));
    const Scene scene = prepare_scene(object(request));
    InteractionGate gate(scene);
    Program parent = empty_program(scene.initial, kVerticalThreshold);
    for (const Program& run : test::children(scene, parent, false, "ext+start"))
        if (run.profile.duration == 1) {
            parent = run;
            break;
        }
    ASSERT_EQ(1, parent.profile.duration);
    const std::vector<Program> programs = test::children(scene, parent, false, "low", &gate);
    ASSERT_EQ(2u, programs.size());
    const AnchorScene anchors(scene);
    std::map<std::string, std::set<std::string>> ways;  // sibling key -> its programs' ways off the launch
    for (const Program& p : programs) {
        Array rows;
        for (const ConstraintRow& r : p.profile.position_constraints)
            if (r.name == std::optional<std::string>("walk_off:ext+start")) rows.push_back(to_value(r));
        ways[sibling_key(anchors, p)].insert(canonical_json(array(std::move(rows))));
    }
    EXPECT_TRUE(std::any_of(ways.begin(), ways.end(), [](const auto& w) { return w.second.size() > 1; }));
    const std::vector<std::string> disagreements = test::key_disagreements(programs);
    EXPECT_TRUE(disagreements.empty()) << disagreements.front();
}

// The sides are today's rule: the reachable open sides of the first leave set that has any, each its own program in set
// order. Beyond one side (+x): {+x, the z side toward the landing (-z on a tie), the other z side}, then {-x}. Diagonal
// (+x and +z, farther along x): {+x, +z}, then {-x, -z}. Overlapping (the landing reaches under start): all four.
TEST(WalkOffSideTests, TheSidesAreTheFirstLeaveSetsReachableOpenSides) {
    struct Case {
        const char *name, *position, *velocity;
        std::int64_t yaw;
        const char *deep, *sides;
    };
    const char* toward_x = "[0.25, -0.0784000015258789, 0]";
    const Case cases[] = {
        {"beyond, first set", "[1.1, 1, 2.2]", toward_x, -90, "[3, -31, -1, 6, -30, 1]", R"([["X", "GE"], ["Z", "GE"]])"},
        {"beyond, the opposite side", "[-2.1, 1, 0]", "[-0.25, -0.0784000015258789, 0]", 90, "[3, -31, -1, 6, -30, 1]",
         R"([["X", "LE"]])"},
        {"diagonal, the facing sides", "[1.1, 1, 2.2]", toward_x, -90, "[3, -31, 3, 6, -30, 6]",
         R"([["X", "GE"], ["Z", "GE"]])"},
        {"diagonal, an opposite side", "[-0.5, 1, -2.2]", "[0, -0.0784000015258789, -0.25]", 180,
         "[3, -31, 3, 6, -30, 6]", R"([["Z", "LE"]])"},
        {"overlapping", "[1.1, 1, 0]", toward_x, -90, "[-3, -31, -3, 6, -30, 6]", R"([["X", "GE"]])"},
    };
    for (const Case& c : cases) {
        SCOPED_TRACE(c.name);
        const Scene scene = deep_scene(c.position, c.velocity, c.yaw, c.deep);
        InteractionGate gate(scene);
        const WalkOffs found = walk_offs(scene, gate, "deep");
        ASSERT_FALSE(found.programs.empty());
        std::vector<ConstraintRow> made;
        for (std::size_t i = 0; i < found.programs.size(); ++i) {
            const std::vector<ConstraintRow> sides = side_rows(found.programs[i], "start");
            ASSERT_EQ(1u, sides.size());
            EXPECT_TRUE(found.sides[0] == found.sides[i]);
            made.push_back(sides[0]);
        }
        EXPECT_TRUE(found.sides[0] == made) << dumps(forms(found.sides[0]), true, false);
        EXPECT_TRUE(json_eq(json(c.sides), forms(made))) << dumps(forms(made), true, false);
    }
}

// Each whole move from `c` through a ceiling hit, grind or corner jump cancel against its two pieces built with the
// helpers generation used before it was whole: the start alone (event_choice with the ceiling contact, or named_choice
// with the case), appended, then its ending generated from that mid-air state (a landing's event_choice, or a blip
// family's named_choice, its ticks and rows shifted by the start's duration), appended. The program each gives must be
// the same: trace, contacts, cases and rows. Counts the moves compared by start kind and ending kind.
void expect_whole_moves_compose(const GenerationContext& c, std::map<std::pair<StartKind, EndingKind>, int>& counts) {
    std::optional<TransferTable> own;
    const TransferTable& table = c.gate ? c.gate->transfers(c.launch)
                                        : own.emplace(transfer_table(context_scene(c), context_geometry(c), *c.launch));
    const SceneGeometry& geometry = context_geometry(c);
    const double feet = c.state.position;
    auto joined = [](std::vector<ConstraintRow> a, const std::vector<ConstraintRow>& b) {
        a.insert(a.end(), b.begin(), b.end());
        return a;
    };
    for (const MovementType type : {MovementType::ceiling, MovementType::stepping})
        for (const MovementChoice& whole : generate_choices(type, c))
            for (const AirborneStart& start : table.starts) {
                if (start.kind == StartKind::jump || start.kind == StartKind::walk_off) continue;
                const Face& via = geometry.face(start.via.value());
                for (const FlightEnding& ending : start.endings)
                    for (const EndingVariant& variant : ending.variants)
                        for (const TransferVariant& from : start.variants) {
                            if (joined(from.rows, variant.rows) != whole.profile.position_constraints) continue;
                            SCOPED_TRACE(std::string(codec::enum_name(type)) + " via " + via.name);
                            // The start alone.
                            std::optional<MovementChoice> first;
                            std::int64_t d = 1;  // its duration
                            if (start.kind == StartKind::ceiling) {
                                d = *start.hit + 1;
                                ChoiceParts parts;
                                parts.vertical = {VerticalContact{d, 1, via.plane}};
                                parts.finite = {contact_event(via, Axis::y, 1, *start.hit, ContactRole::ceiling)};
                                parts.constraints = from.rows;
                                first = event_choice(c, MovementType::ceiling, c.state, d, true, std::move(parts));
                            } else {
                                CaseEvent event;
                                const bool boost = start.kind == StartKind::slab_boost;
                                event.movement_case = boost                            ? MovementCase::slab_boost
                                                      : start.kind == StartKind::grind ? MovementCase::grind
                                                                                       : MovementCase::corner_jump_cancel;
                                event.plane = boost ? via.plane : feet;
                                event.face = via.name;
                                event.anchors = {{"beforeJump", 0}, {"jump", 1}};
                                if (start.kind == StartKind::grind) event.clearance = via.plane - feet;
                                else if (!boost) event.higher_height = via.plane;
                                first = named_choice(c, type, c.state, event, true, from.rows, {}, std::nullopt);
                            }
                            ASSERT_TRUE(first);
                            const std::optional<Program> mid = append_choice(*c.program, *first);
                            ASSERT_TRUE(mid);
                            GenerationContext m = c;
                            m.program = std::make_shared<const Program>(*mid);
                            m.state = boundary_state(*mid);
                            std::vector<ConstraintRow> rows = variant.rows;  // ticks from the mid-air state
                            for (ConstraintRow& r : rows) *r.t1 -= d;
                            const std::int64_t L = ending.airtime - 1 - d;  // the landing tick from there
                            std::optional<MovementChoice> second;
                            if (ending.kind == EndingKind::land) {
                                const Face& face = geometry.face(ending.target.face);
                                ChoiceParts parts;
                                parts.vertical = {VerticalContact{L + 1, -1, face.plane}};
                                parts.finite = {contact_event(face, Axis::y, -1, L, ContactRole::landing)};
                                parts.constraints = rows;
                                parts.support = face.name;
                                parts.landing_phase = LandingPhase::pre;
                                second = event_choice(m, MovementType::normal, m.state, L + 1, false, std::move(parts));
                            } else {
                                const Face& higher = geometry.face(ending.higher.value());
                                CaseEvent event;
                                event.movement_case = ending.kind == EndingKind::blip      ? MovementCase::blip
                                                      : ending.kind == EndingKind::blip_up ? MovementCase::blip_up
                                                      : ending.kind == EndingKind::corner_blip
                                                          ? MovementCase::corner_blip
                                                          : MovementCase::corner_blip_up;
                                event.input = L;
                                event.plane = ending.kind == EndingKind::blip ? higher.plane : ending.height;
                                event.face = higher.name;
                                event.lower_face = ending.via;
                                event.lower_height = geometry.face(ending.via.value()).plane;
                                event.higher_height = higher.plane;
                                event.anchors = {{"landing", L}, {"grounded", L + 1}};
                                const std::optional<std::string> support =
                                    ending.kind == EndingKind::blip ? std::optional<std::string>(higher.name)
                                                                    : std::nullopt;
                                second = named_choice(m, MovementType::stepping, m.state, event, false, rows, {},
                                                      support);
                            }
                            ASSERT_TRUE(second);
                            const std::optional<Program> pieces = append_choice(*mid, *second);
                            const std::optional<Program> built = append_choice(*c.program, whole);
                            ASSERT_TRUE(pieces && built);
                            const Profile &a = pieces->profile, &b = built->profile;
                            EXPECT_EQ(a.duration, b.duration);
                            EXPECT_EQ(a.position, b.position);
                            EXPECT_EQ(a.velocity, b.velocity);
                            EXPECT_EQ(a.grounded, b.grounded);
                            EXPECT_EQ(a.jump, b.jump);
                            EXPECT_TRUE(json_eq(to_value(a.position_constraints), to_value(b.position_constraints)));
                            EXPECT_TRUE(json_eq(codec::encode(a.contact_events), codec::encode(b.contact_events)));
                            EXPECT_TRUE(json_eq(codec::encode(a.case_events), codec::encode(b.case_events)));
                            EXPECT_TRUE(json_eq(codec::encode(a.generated_units), codec::encode(b.generated_units)));
                            EXPECT_EQ(pieces->terminal_support, built->terminal_support);
                            ++counts[{start.kind, ending.kind}];
                        }
            }
}

TEST(GenerationTests, EachWholeMoveIsItsStartThenItsEnding) {
    // From the grind and corner jump cancel fixtures' starts and under a ceiling (OpenCeilingTests'), with the gate.
    std::map<std::pair<StartKind, EndingKind>, int> counts;
    for (const std::string name : {"grind", "corner_jump_cancel"}) {
        SCOPED_TRACE(name);
        const Scene scene = prepare_scene(key(test::stepping_fixture(name), "request"));
        InteractionGate gate(scene);
        Program root = empty_program(scene.initial, kVerticalThreshold);
        root.terminal_support = gate.geometry().start_face(scene).name;
        expect_whole_moves_compose(test::context(root, gate), counts);
    }
    Ceiling ceiling(json("[[0, 3, 0, 1, 4, 1]]"));
    expect_whole_moves_compose(ceiling.context(), counts);
    {
        // Up a stair of half blocks, from beside its first one.
        const Scene stair = prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes",
            "geometryBounds": [-10, -8, -10, 20, 12, 10],
            "initial": {"position": [0.6, 2, 0.5], "velocity": [0.2, -0.0784000015258789, 0], "yaw": -90},
            "startBlock": "start", "goalBlock": "high", "maxWallHits": 0, "maxContactCombinations": 0,
            "blocks": [{"id": "start", "boxes": [[0, 1, 0, 1, 2, 1]]}, {"id": "slab", "boxes": [[1, 1, 0, 1.5, 2.5, 1]]},
                       {"id": "high", "boxes": [[1.5, 1, 0, 2, 3, 1]]}]})"));
        InteractionGate gate(stair);
        Program root = empty_program(stair.initial, kVerticalThreshold);
        root.terminal_support = "start";
        expect_whole_moves_compose(test::context(root, gate), counts);
    }
    for (const auto& kinds : std::vector<std::pair<StartKind, EndingKind>>{
             {StartKind::ceiling, EndingKind::land},
             {StartKind::grind, EndingKind::land},
             {StartKind::corner_jump_cancel, EndingKind::land},
             {StartKind::corner_jump_cancel, EndingKind::blip},
             {StartKind::slab_boost, EndingKind::blip}})
        EXPECT_GT(counts[kinds], 0) << static_cast<int>(kinds.first) << " " << static_cast<int>(kinds.second);
}

TEST(GenerationTests, EveryChoiceFromTheGroundEndsGroundedWithinItsApproach) {
    // From every grounded node of the stepping fixtures and 20 random box scenes (test::nodes: the root and some of its
    // children), every choice ends grounded: a ceiling hit, grind and corner jump cancel are built whole. Natural fit
    // reads each whole move's reach from the decision's own approach (jumping when the move jumps) at every state its
    // rows hold and every case's position after; each is within that approach's horizon (past it the gate throws).
    std::vector<Scene> scenes;
    for (const std::string name : {"blip", "blip_up", "corner_blip", "corner_blip_up", "corner_jump_cancel", "grind",
                                   "normal_step", "slab_boost"})
        scenes.push_back(prepare_scene(key(test::stepping_fixture(name), "request")));
    test::Random rng(20261224);
    for (int i = 0; i < 20; ++i) scenes.push_back(prepare_scene(test::random_box_request(rng)));
    std::size_t whole = 0;
    for (std::size_t i = 0; i < scenes.size(); ++i) {
        SCOPED_TRACE(i);
        const Scene& scene = scenes[i];
        InteractionGate gate(scene);
        Program root = empty_program(scene.initial, kVerticalThreshold);
        root.terminal_support = gate.geometry().start_face(scene).name;
        for (const Program& node : test::nodes({root}, gate)) {
            if (!boundary_state(node).on_ground) continue;
            const GenerationContext c = test::context(node, gate);
            for (const MovementType type : {MovementType::normal, MovementType::stepping, MovementType::ceiling})
                for (const MovementChoice& choice : generate_choices(type, c)) {
                    const Profile& p = choice.profile;
                    EXPECT_TRUE(p.grounded.back());
                    const bool jumping = p.jump.at(0);
                    std::set<std::int64_t> states;
                    for (const ConstraintRow& r : p.position_constraints)
                        if ((r.mode == ConstraintMode::x || r.mode == ConstraintMode::z) && r.t1) states.insert(*r.t1);
                    for (const CaseEvent& e : p.case_events) states.insert(stepping(e).state);
                    for (const std::int64_t state : states) EXPECT_NO_THROW(approach_state(c, state, jumping)) << state;
                    const bool starts_whole =
                        std::any_of(p.contact_events.begin(), p.contact_events.end(),
                                    [](const ContactEvent& e) { return e.role == ContactRole::ceiling; }) ||
                        std::any_of(p.case_events.begin(), p.case_events.end(), [](const CaseEvent& e) {
                            return e.movement_case == MovementCase::grind ||
                                   e.movement_case == MovementCase::corner_jump_cancel;
                        });
                    whole += starts_whole;
                }
        }
    }
    EXPECT_GT(whole, 0u);
}

TEST(GenerationTests, EveryChoiceRunsAlongItsTransfersOneSimulatedTrace) {
    // From every grounded node of the stepping fixtures and 20 random box scenes, every choice carries the trace its
    // profile was assembled from: exactly the simulator's replay from the decision with the profile's own contacts,
    // those contacts holding each case event's contact and the landing on its support's top. Every variant of one move
    // (same type, contacts, duration and jump) shares one trace object: nothing simulates a move per variant.
    std::vector<Scene> scenes;
    for (const std::string name : {"blip", "blip_up", "corner_blip", "corner_blip_up", "corner_jump_cancel", "grind",
                                   "normal_step", "slab_boost"})
        scenes.push_back(prepare_scene(key(test::stepping_fixture(name), "request")));
    test::Random rng(20261225);
    for (int i = 0; i < 20; ++i) scenes.push_back(prepare_scene(test::random_box_request(rng)));
    std::size_t choices = 0, shared = 0;
    std::set<MovementCase> cases;
    for (std::size_t i = 0; i < scenes.size(); ++i) {
        SCOPED_TRACE(i);
        const Scene& scene = scenes[i];
        InteractionGate gate(scene);
        Program root = empty_program(scene.initial, kVerticalThreshold);
        root.terminal_support = gate.geometry().start_face(scene).name;
        for (const Program& node : test::nodes({root}, gate)) {
            if (!boundary_state(node).on_ground) continue;
            const GenerationContext c = test::context(node, gate);
            std::map<std::tuple<MovementType, std::string, bool>, std::set<const Trace*>> moves;
            std::map<std::tuple<MovementType, std::string, bool>, std::size_t> variants;
            for (const MovementType type : {MovementType::normal, MovementType::stepping, MovementType::ceiling})
                for (const MovementChoice& choice : generate_choices(type, c)) {
                    ++choices;
                    ASSERT_TRUE(choice.trace);
                    const Profile& p = choice.profile;
                    const bool jumping = p.jump.at(0);
                    ASSERT_TRUE(json_eq(codec::encode(replay(c.state, p.duration, jumping, p.contacts,
                                                             p.contact_events, kVerticalThreshold)),
                                        codec::encode(*choice.trace)));
                    const auto has = [&](const VerticalContact& v) {
                        return std::any_of(p.contacts.begin(), p.contacts.end(), [&](const VerticalContact& x) {
                            return json_equal(codec::encode(x), codec::encode(v));
                        });
                    };
                    for (const CaseEvent& e : p.case_events) {
                        cases.insert(e.movement_case);
                        EXPECT_TRUE(has(case_contact(e))) << codec::enum_name(e.movement_case);
                    }
                    const bool case_ends = std::any_of(p.case_events.begin(), p.case_events.end(),
                                                       [&](const CaseEvent& e) { return e.input + 1 == p.duration; });
                    if (choice.terminal_support && !case_ends)
                        EXPECT_TRUE(has(VerticalContact{p.duration, -1,
                                                        gate.geometry().face(*choice.terminal_support).plane}));
                    // One move: its type, jump, contacts and the faces its events name (two undersides at one height
                    // make equal contacts but are two transfers, each with its own trace); variants differ in rows.
                    const Array events{codec::encode(p.contacts), codec::encode(p.contact_events),
                                       codec::encode(p.case_events)};
                    const auto key = std::make_tuple(type, dumps(array(events), true, true), jumping);
                    moves[key].insert(choice.trace.get());
                    ++variants[key];
                    // Composition joins the traces: the child's states are the node's, then the choice's after its
                    // first; a decoded choice rebuilds the same trace.
                    const std::optional<Program> child = append_choice(node, choice);
                    ASSERT_TRUE(child);
                    const auto joined = [&](const auto& parent, const auto& move) {
                        auto out = parent;
                        out.insert(out.end(), move.begin() + 1, move.end());
                        return out;
                    };
                    EXPECT_EQ(joined(node.profile.position, choice.trace->position), child->profile.position);
                    EXPECT_EQ(joined(node.profile.grounded, choice.trace->on_ground), child->profile.grounded);
                    EXPECT_TRUE(json_eq(codec::encode(*choice.trace),
                                        codec::encode(*choice_from_value(to_value(choice)).trace)));
                    // The screen's preparation reads the vertical schedule from the child's trace; the scalar
                    // validator's replay of the same schedule agrees exactly.
                    const Preparation prepared = gate_prepare(scene, gate.geometry(), *child, false);
                    const VerticalCheck checked =
                        validate_vertical_schedule(prepared.route, prepared.route.profile.profile, prepared.plan);
                    EXPECT_TRUE(checked.feasible);
                    EXPECT_TRUE(json_eq(to_value(checked), to_value(prepared.vertical)));
                }
            for (const auto& [key, traces] : moves) {
                EXPECT_EQ(1u, traces.size());
                shared += variants[key] > 1;
            }
        }
    }
    EXPECT_GT(choices, 0u);
    EXPECT_GT(shared, 0u);
    for (const MovementCase c : {MovementCase::grind, MovementCase::corner_jump_cancel, MovementCase::slab_boost,
                                 MovementCase::normal_step, MovementCase::blip, MovementCase::blip_up})
        EXPECT_TRUE(cases.count(c)) << codec::enum_name(c);
}

TEST(OrdinaryJumpTests, TheOrdinaryJumpIsTheFreeJumpUntilItLandsOnTheTarget) {
    // The transfer-time bound's ordinary jump from rest on a source top is the free jump's states up to its first
    // descent through the target top, landing there on the next state with one landing contact; none when the free
    // jump never descends through it. Over a 1/16 grid of heights and every scene top of the stepping fixtures and 20
    // random box scenes, the target at most 1.3 above the source.
    std::set<double> heights;
    for (int i = -160; i <= 160; ++i) heights.insert(i / 16.);
    for (const std::string name : {"blip", "blip_up", "corner_blip", "corner_blip_up", "corner_jump_cancel", "grind",
                                   "normal_step", "slab_boost"}) {
        const Scene scene = prepare_scene(key(test::stepping_fixture(name), "request"));  // owns the faces
        for (const Face& f : scene_geometry(scene).faces(1, 1)) heights.insert(f.plane);
    }
    test::Random rng(20261224);
    for (int i = 0; i < 20; ++i) {
        const Scene scene = prepare_scene(test::random_box_request(rng));
        for (const Face& f : scene_geometry(scene).faces(1, 1)) heights.insert(f.plane);
    }
    std::size_t landed = 0, missed = 0;
    for (const double s : heights) {
        const Trace free = pkc::replay(pkc::rest_state(s), 200, true, {}, {}, kVerticalThreshold);
        for (const double t : heights) {
            if (t > s + 1.3) continue;
            SCOPED_TRACE(std::to_string(s) + " -> " + std::to_string(t));
            const std::optional<Profile> p = ordinary_jump_program_profile(s, t, kVerticalThreshold);
            const std::optional<std::int64_t> d = first_descent(free, t);
            ASSERT_EQ(d.has_value(), p.has_value());
            if (!d) {
                ++missed;
                continue;
            }
            ++landed;
            const auto L = static_cast<std::size_t>(*d);
            ASSERT_EQ(*d + 1, p->duration);
            EXPECT_EQ(std::vector<double>(free.position.begin(), free.position.begin() + L + 1),
                      std::vector<double>(p->position.begin(), p->position.end() - 1));
            EXPECT_EQ(t, p->position.back());
            EXPECT_TRUE(p->grounded.back());
            EXPECT_TRUE(std::none_of(p->grounded.begin() + 1, p->grounded.end() - 1, [](bool g) { return g; }));
            EXPECT_TRUE(json_eq(codec::encode(std::vector<VerticalContact>{VerticalContact{*d + 1, -1, t}}),
                                codec::encode(p->contacts)));
            EXPECT_TRUE(p->jump.at(0));
            EXPECT_TRUE(std::none_of(p->jump.begin() + 1, p->jump.end(), [](bool j) { return j; }));
            const auto pair = ordinary_jump_profile(s, t, kVerticalThreshold);
            ASSERT_TRUE(pair);
            EXPECT_EQ(p->duration, pair->first);
            EXPECT_EQ(p->position, pair->second);
        }
    }
    EXPECT_GT(landed, 0u);
    EXPECT_GT(missed, 0u);
}

TEST(GenerationTests, AChoiceAppendsOnlyWhereItsTraceStarts) {
    // A choice's trace starts at its decision, so appending it to a program that ends anywhere else (another height,
    // still moving) is a bug, never a silently missing child.
    const Scene scene = prepare_scene(key(test::stepping_fixture("slab_boost"), "request"));
    InteractionGate gate(scene);
    Program root = empty_program(scene.initial, kVerticalThreshold);
    root.terminal_support = gate.geometry().start_face(scene).name;
    const std::vector<MovementChoice> choices = generate_choices(MovementType::normal, test::context(root, gate));
    ASSERT_FALSE(choices.empty());
    EXPECT_TRUE(append_choice(root, choices.front()));
    for (const std::string change : {"higher", "moving"}) {
        SCOPED_TRACE(change);
        Program other = root;
        if (change == "higher") other.profile.position.back() += .5;
        if (change == "moving") other.profile.velocity.back() = 0.;
        EXPECT_THROW(append_choice(other, choices.front()), std::invalid_argument);
    }
}

TEST(GenerationTests, GenerationRunsOnlyFromRestOnTheLaunch) {
    // The transfer table's traces start at rest on the launch's feet at the vertical threshold, so a grounded decision
    // in any other state (moving, off the launch's feet, after a collision, another threshold) is a bug, never a
    // silently smaller choice set. At rest every type generates.
    const Scene scene = prepare_scene(key(test::stepping_fixture("slab_boost"), "request"));
    InteractionGate gate(scene);
    Program root = empty_program(scene.initial, kVerticalThreshold);
    root.terminal_support = gate.geometry().start_face(scene).name;
    const GenerationContext rested = test::context(root, gate);
    std::size_t found = 0;
    for (const MovementType type : {MovementType::normal, MovementType::stepping, MovementType::ceiling})
        found += generate_choices(type, rested).size();
    EXPECT_GT(found, 0u);
    for (const std::string change : {"still", "off_feet", "collision", "threshold"}) {
        SCOPED_TRACE(change);
        GenerationContext c = rested;
        if (change == "still") c.state.velocity = 0.;
        if (change == "off_feet") c.state.position += .1;
        if (change == "collision") c.state.previous_horizontal_collision = true;
        if (change == "threshold") c.threshold = 0.;
        for (const MovementType type : {MovementType::normal, MovementType::stepping, MovementType::ceiling})
            EXPECT_THROW(generate_choices(type, c), std::invalid_argument);
    }
}

// A scene of `blocks` whose start face the player stands on at (x, z), feet at 1, with the goal far below them.
Scene standing_on(const std::vector<std::pair<std::string, Value>>& blocks, double x, double z,
                  std::array<double, 2> velocity = {0., 0.}) {
    test::Named named;
    for (const auto& [id, box] : blocks) named.emplace_back(id, box);
    named.emplace_back("goal", json("[17, -31, 17, 18, -30, 18]"));
    Object request = fields(test::boxes_request(array({real(x), real(1.), real(z)}),
                                                array({real(velocity[0]), real(-0.0784000015258789), real(velocity[1])}),
                                                -90, named));
    put(request, "geometryBounds", json("[-20, -32, -20, 20, 12, 20]"));
    return prepare_scene(object(request));
}

// The start's decision with `gate`, or with none.
GenerationContext at_start(InteractionGate& gate, bool gated = true) {
    Program root = empty_program(gate.scene().initial, kVerticalThreshold);
    root.terminal_support = gate.geometry().start_face(gate.scene()).name;
    GenerationContext c = test::context(root, gate);
    if (!gated) {
        c.gate = nullptr;
        c.scene = std::make_shared<const GenerationScene>(gate.scene());
        c.any_start = true;
    }
    return c;
}

TEST(GenerationTests, GenerationWithoutAGateNeedsAnyStart) {
    // A search that forgot its gate would silently get moves nothing can reach, so no gate has to be asked for.
    const Scene scene = standing_on({{"start", json("[-2, 0, -2, 2, 1, 2]")}, {"next", json("[3, 0, -2, 6, 1, 2]")}}, 0., 0.);
    InteractionGate gate(scene);
    GenerationContext c = at_start(gate, false);
    for (const MovementType type : {MovementType::normal, MovementType::stepping, MovementType::ceiling}) {
        c.any_start = true;
        EXPECT_NO_THROW(generate_choices(type, c));
        c.any_start = false;
        EXPECT_THROW(generate_choices(type, c), std::invalid_argument);
    }
    EXPECT_FALSE(at_start(gate).any_start);
    EXPECT_FALSE(generate_choices(MovementType::normal, at_start(gate)).empty());
}

// The rectangle of the last contact of a choice, which lands on or hits a face of several.
Region rectangle_of(const MovementChoice& choice, std::size_t contact = 0) {
    return contact_rectangle(choice.profile.position_constraints, choice.profile.case_events,
                             choice.profile.contact_events.at(contact))
        .value();
}

// The jumps landing on `face`, by rectangle: each lands there once per rectangle.
std::map<Region, MovementChoice> jumps_onto(const GenerationContext& c, const std::string& face) {
    std::map<Region, MovementChoice> out;
    for (const MovementChoice& choice : generate_choices(MovementType::normal, c))
        if (choice.profile.jump.at(0) && choice.terminal_support == face)
            EXPECT_TRUE(out.emplace(rectangle_of(choice), choice).second);
    return out;
}

// The rectangles a run tick on the face after `program` holds the player in, with the choices (none over a notch).
std::map<Region, MovementChoice> run_ticks(const GenerationContext& c) {
    std::map<Region, MovementChoice> out;
    for (const MovementChoice& choice : generate_choices(MovementType::normal, c))
        if (choice.profile.duration == 1 && !choice.profile.jump.at(0) && choice.profile.case_events.empty() &&
            choice.terminal_support == c.launch.value().face)
            EXPECT_TRUE(out.emplace(rectangle_of(choice), choice).second);
    return out;
}

std::set<Region> rectangles(const std::map<Region, MovementChoice>& moves) {
    std::set<Region> out;
    for (const auto& [r, choice] : moves) out.insert(r);
    return out;
}

// A start face of two rectangles, long along x (player space -12.3..12.3 by -5.3..5.3, the larger) and long along z
// (-5.3..5.3 by -9.3..9.3), crossing in the middle.
struct CrossFace {
    Scene scene;
    InteractionGate gate;
    std::string face;
    Region along_x, along_z;
    CrossFace(double x, double z)  // the start block is the one under the player
        : scene(standing_on({{z > 5. ? "middle" : "start", json("[-12, 0, -5, 12, 1, 5]")},
                             {"near", json("[-5, 0, -9, 5, 1, -5]")},
                             {z > 5. ? "start" : "far", json("[-5, 0, 5, 5, 1, 9]")}}, x, z)),
          gate(scene), face(gate.geometry().start_face(scene).name) {
        const std::vector<Region>& regions = gate.geometry().face(face).regions;
        if (regions.size() != 2) throw std::logic_error("the cross is not two rectangles");
        along_x = regions[0][0] < regions[1][0] ? regions[0] : regions[1];
        along_z = regions[0][0] < regions[1][0] ? regions[1] : regions[0];
    }
};

TEST(OverlappingRectangleTests, AStartInTwoRectanglesIsInTheLarger) {
    // The start point is one place, so the two rectangles holding it are duplicates there and the larger stays.
    for (const bool gated : {true, false}) {
        CrossFace cross(0., 0.);
        const GenerationContext c = at_start(cross.gate, gated);
        const Face& face = cross.gate.geometry().face(cross.face);
        EXPECT_EQ(cross.along_x, last_held_rectangle(c, face));
        EXPECT_EQ((std::set<Region>{cross.along_x}), rectangles(run_ticks(c)));
        // In the z arm alone the player is on that one.
        CrossFace arm(0., 8.);
        EXPECT_EQ(arm.along_z, last_held_rectangle(at_start(arm.gate, gated), arm.gate.geometry().face(arm.face)));
    }
}

TEST(OverlappingRectangleTests, ARunCrossesOnlyOnceTheOtherRectangleHasAPlaceOfItsOwnInReach) {
    // From rest .8 inside the x rectangle's +z edge, over the overlap: until a run tick can pass that edge, crossing to
    // the z rectangle would only be standing where both are, so the run stays; then both are offered, each whole.
    CrossFace cross(0., 4.5);
    GenerationContext c = at_start(cross.gate);
    std::vector<bool> crosses;
    for (int runs = 0; runs < 8; ++runs) {
        const std::map<Region, MovementChoice> made = run_ticks(c);
        ASSERT_TRUE(made.count(cross.along_x));
        const bool offered = made.count(cross.along_z) > 0;
        const SpaceBox reach = approach_state(c, 0, false).value();
        EXPECT_EQ(runs > 0 && reach.z[1] > cross.along_x[3], offered) << runs;
        // The crossing is only for the z arm past that edge; staying is for the whole rectangle.
        EXPECT_TRUE(made.at(cross.along_x).own_places.empty());
        if (offered) {
            const std::vector<OwnPlace>& own = made.at(cross.along_z).own_places;
            ASSERT_EQ(1u, own.size());
            EXPECT_EQ(0, own[0].state);
            EXPECT_EQ((std::vector<Region>{{cross.along_z[0], cross.along_x[3], cross.along_z[2], cross.along_z[3]}}),
                      own[0].pieces);
        }
        crosses.push_back(offered);
        c = test::context(append_choice(*c.program, made.at(cross.along_x)).value(), cross.gate);
    }
    EXPECT_FALSE(crosses[1]);
    EXPECT_TRUE(crosses.back());
}

TEST(OverlappingRectangleTests, ALandingWithNoPlaceOfItsOwnInReachIsDropped) {
    // A hop back onto the face. From its middle all it reaches is the overlap: one landing, the larger rectangle's. From
    // nearer the +z arm the smaller rectangle has places the larger lacks, and the larger none: that one alone, so what
    // a rectangle adds in reach decides before its size. Nearer both ends each has its own places: both.
    const std::vector<std::pair<std::array<double, 2>, std::string>> cases{
        {{0., 0.}, "x"}, {{0., 4.}, "z"}, {{4., 4.}, "both"}};
    for (const auto& [at, kept] : cases) {
        SCOPED_TRACE(kept);
        CrossFace cross(at[0], at[1]);
        std::set<Region> expected;
        if (kept != "z") expected.insert(cross.along_x);
        if (kept != "x") expected.insert(cross.along_z);
        EXPECT_EQ(expected, rectangles(jumps_onto(at_start(cross.gate), cross.face)));
        // With no gate nothing is known to be out of reach.
        EXPECT_EQ((std::set<Region>{cross.along_x, cross.along_z}),
                  rectangles(jumps_onto(at_start(cross.gate, false), cross.face)));
    }
}

TEST(OverlappingRectangleTests, ACeilingHitWithNoPlaceOfItsOwnInReachIsDropped) {
    // A cross-shaped ceiling 2.6 over the feet, over all a jump reaches by its hit: the hit is on the larger rectangle
    // alone, and on both with no gate.
    const Scene scene = standing_on({{"start", json("[-12, 0, -12, 12, 1, 12]")}, {"lid", json("[-9, 3.6, -3, 9, 4, 3]")},
                                     {"near", json("[-3, 3.6, -6, 3, 4, -3]")}, {"far", json("[-3, 3.6, 3, 3, 4, 6]")}},
                                    0., 0.);
    InteractionGate gate(scene);
    std::map<bool, std::set<Region>> hits;
    for (const bool gated : {true, false})
        for (const MovementChoice& choice : generate_choices(MovementType::ceiling, at_start(gate, gated)))
            if (choice.profile.contact_events.at(0).role == ContactRole::ceiling) hits[gated].insert(rectangle_of(choice));
    ASSERT_EQ(2u, hits[false].size());
    const auto area = [](const Region& r) { return (r[2] - r[0]) * (r[3] - r[1]); };
    const Region larger = *std::max_element(hits[false].begin(), hits[false].end(),
                                            [&](const Region& a, const Region& b) { return area(a) < area(b); });
    EXPECT_EQ((std::set<Region>{larger}), hits[true]);
}

TEST(OverlappingRectangleTests, MovesOverDifferentEdgesAreNeverDuplicates) {
    // Diagonally off a step's corner, stepping up across its -x edge and across its -z edge allow the same places at
    // every state, but the edge decides which side is tried first: both stay.
    const Scene scene = standing_on({{"start", json("[-6, 0, -6, 6, 1, 6]")}, {"step", json("[1, 1, 1, 4, 1.5, 4]")}},
                                    .65, .65);
    InteractionGate gate(scene);
    const GenerationContext c = at_start(gate);
    std::vector<MovementChoice> steps;
    for (MovementChoice& choice : generate_choices(MovementType::stepping, c))
        if (choice.profile.case_events.at(0).movement_case == MovementCase::normal_step) steps.push_back(std::move(choice));
    ASSERT_EQ(2u, steps.size());
    for (const std::size_t i : {0, 1})
        EXPECT_TRUE(covered(c, steps[i].profile.position_constraints, steps[1 - i].profile.position_constraints, false));
    EXPECT_EQ((std::vector<bool>{false, false}), duplicate_moves(c, false, {&steps[0], &steps[1]}));
}

// Which of the hops back onto the cross from (x, z) are kept, the landing rules calling `backward` ones ("x", "z")
// backward, whichever is made first. One for its places outside the other only is marked "'".
std::set<std::string> kept_hops(double x, double z, const std::set<std::string>& backward) {
    CrossFace cross(x, z);
    const std::map<Region, MovementChoice> all = jumps_onto(at_start(cross.gate, false), cross.face);
    std::optional<std::set<std::string>> out;
    for (const std::vector<std::string>& order : {std::vector<std::string>{"x", "z"}, {"z", "x"}}) {
        std::map<std::string, MovementChoice> hops{{"x", all.at(cross.along_x)}, {"z", all.at(cross.along_z)}};
        for (const std::string& name : backward) hops.at(name).backward_verdict = BackwardVerdict{};
        const std::vector<bool> dropped =
            duplicate_moves(at_start(cross.gate), true, {&hops.at(order[0]), &hops.at(order[1])});
        std::set<std::string> kept;
        for (std::size_t i = 0; i < 2; ++i) {
            if (dropped[i]) continue;
            const MovementChoice& hop = hops.at(order[i]);
            kept.insert(order[i] + (hop.own_places.empty() ? "" : "'"));
            for (const OwnPlace& own : hop.own_places) {
                EXPECT_EQ(contact_region_offset(hop.profile.contact_events.at(0)), own.state);
                EXPECT_FALSE(own.pieces.empty());
                const Region other = order[i] == "x" ? cross.along_z : cross.along_x;
                for (const Region& piece : own.pieces) {
                    EXPECT_EQ(piece, within(piece, rectangle_of(hop)));
                    EXPECT_EQ((std::vector<Region>{piece}), outside(piece, other));
                }
            }
        }
        EXPECT_TRUE(!out || *out == kept) << "the order made decides";
        out = kept;
    }
    return *out;
}

TEST(OverlappingRectangleTests, OfTwoThatCoverEachOtherTheHigherPriorityOneStays) {
    // From the middle each rectangle has what the other has in reach; x is the larger.
    using Names = std::set<std::string>;
    EXPECT_EQ((Names{"x"}), kept_hops(0., 0., {}));
    EXPECT_EQ((Names{"x"}), kept_hops(0., 0., {"z"}));
    EXPECT_EQ((Names{"z"}), kept_hops(0., 0., {"x"}));  // the smaller, as the larger is backward
    EXPECT_EQ((Names{"x"}), kept_hops(0., 0., {"x", "z"}));
}

TEST(OverlappingRectangleTests, OneInsideAnotherIsDroppedUnlessTheOtherHasLowerPriority) {
    // Nearer the +z arm all x has in reach z has too, and z more.
    using Names = std::set<std::string>;
    EXPECT_EQ((Names{"z"}), kept_hops(0., 4., {}));
    EXPECT_EQ((Names{"z"}), kept_hops(0., 4., {"x"}));
    EXPECT_EQ((Names{"x", "z'"}), kept_hops(0., 4., {"z"}));  // x keeps its priority, z is held for its own places
    EXPECT_EQ((Names{"z"}), kept_hops(0., 4., {"x", "z"}));
}

TEST(OverlappingRectangleTests, OfTwoWithPlacesOfTheirOwnTheLowerPriorityOneIsForItsOwn) {
    // Nearer both arms each has places the other lacks: both stay, and where both are the higher priority one is the
    // move, else the larger.
    using Names = std::set<std::string>;
    EXPECT_EQ((Names{"x", "z'"}), kept_hops(4., 4., {}));
    EXPECT_EQ((Names{"x'", "z"}), kept_hops(4., 4., {"x"}));
    EXPECT_EQ((Names{"x", "z'"}), kept_hops(4., 4., {"z"}));
    EXPECT_EQ((Names{"x", "z'"}), kept_hops(4., 4., {"x", "z"}));
}

TEST(OverlappingRectangleTests, OneInsideTwoOthersTogetherIsDroppedUnlessOneHasLowerPriority) {
    // Two large rectangles, low x with low z and high x with high z, overlapping about the start. The face's other two
    // rectangles, long along x and along z through the overlap, lie in reach within those two together, though in
    // neither alone. With one of the two backward its places are no longer taken, so both long ones stay for them.
    const Scene scene = standing_on({{"start", json("[-1, 0, -2, 1, 1, 2]")}, {"low_x", json("[-12, 0, -12, -1, 1, 2]")},
                                     {"low_z", json("[-1, 0, -12, 1, 1, -2]")}, {"high_x", json("[1, 0, -2, 12, 1, 12]")},
                                     {"high_z", json("[-1, 0, 2, 1, 1, 12]")}}, 0., 0.);
    InteractionGate gate(scene);
    const std::string face = gate.geometry().start_face(scene).name;
    const std::map<Region, MovementChoice> all = jumps_onto(at_start(gate, false), face);
    ASSERT_EQ(4u, all.size());
    const auto name = [](const Region& r) {
        return std::string(r[0] < -5. ? "-" : "") + (r[2] > 5. ? "+" : "") + "x" + (r[1] < -5. ? "-" : "") +
               (r[3] > 5. ? "+" : "") + "z";
    };
    using Names = std::set<std::string>;
    const auto kept = [&](const Names& backward) {
        std::map<Region, MovementChoice> hops = all;
        std::vector<MovementChoice*> moves;
        std::vector<std::string> names;
        for (auto& [r, hop] : hops) {
            if (backward.count(name(r))) hop.backward_verdict = BackwardVerdict{};
            moves.push_back(&hop);
            names.push_back(name(r));
        }
        const std::vector<bool> dropped = duplicate_moves(at_start(gate), true, moves);
        Names out;
        for (std::size_t i = 0; i < moves.size(); ++i)
            if (!dropped[i]) out.insert(names[i]);
        return out;
    };
    EXPECT_EQ((Names{"-x-z", "+x+z"}), kept({}));
    EXPECT_EQ((Names{"-x-z", "+x+z"}), kept({"-+xz", "x-+z"}));
    EXPECT_EQ((Names{"-x-z", "+x+z", "-+xz", "x-+z"}), kept({"-x-z"}));
    EXPECT_EQ((Names{"-x-z", "+x+z"}), kept({"-x-z", "+x+z", "-+xz", "x-+z"}));
}

TEST(OverlappingRectangleTests, AMoveInsideTwoOthersIsDroppedForTheOneOfItsPriority) {
    // x inside a backward z and a forward z: the forward one takes both of them, in any order.
    CrossFace cross(0., 4.);
    const std::map<Region, MovementChoice> all = jumps_onto(at_start(cross.gate, false), cross.face);
    MovementChoice inside = all.at(cross.along_x), forward = all.at(cross.along_z), backward = forward;
    backward.backward_verdict = BackwardVerdict{};
    std::vector<MovementChoice*> moves{&inside, &backward, &forward};
    std::sort(moves.begin(), moves.end());
    do {
        const std::vector<bool> dropped = duplicate_moves(at_start(cross.gate), true, moves);
        for (std::size_t i = 0; i < moves.size(); ++i) EXPECT_EQ(moves[i] != &forward, dropped[i]);
    } while (std::next_permutation(moves.begin(), moves.end()));
}

TEST(OverlappingRectangleTests, TheLandingRulesVerdictsDecideWhichLandingStays) {
    // From start (x 0..1, z -2.5..-1.5) onto a lower corner-shaped top: `leg`, narrow in x and running on along z, and
    // `bar`, long in x. The leg's end is out of reach, so all it has in reach lies in the bar, which has more. The guide
    // set `target` makes the landing rules judge them alike or not.
    const Scene scene = standing_on({{"start", json("[0, 0, -2.5, 1, 1, -1.5]")}, {"bar", json("[3, -1, 2, 9, 0, 3]")},
                                     {"leg", json("[3, -1, 3, 4, 0, 14]")}}, .5, -2., {.25, .15});
    InteractionGate gate(scene);
    const Face& top = gate.geometry().face("bar+leg");
    ASSERT_EQ(2u, top.regions.size());
    const Region leg = top.regions[0][2] < top.regions[1][2] ? top.regions[0] : top.regions[1],
                 bar = top.regions[0][2] < top.regions[1][2] ? top.regions[1] : top.regions[0];
    struct Case {
        const char* name;
        std::array<double, 4> target;  // x0, z0, x1, z1
        RuleMode closer, arrives_away;
        std::set<std::string> kept, backward;
    };
    const Case cases[] = {
        {"neither backward", {20., 20., 21., 21.}, RuleMode::on, RuleMode::off, {"bar"}, {}},
        {"both backward", {-9., -2., -8., -1.}, RuleMode::on, RuleMode::off, {"bar"}, {"bar"}},
        // The bar passes the target within its reach, the leg stays short of it.
        {"the bar alone backward", {5., 1., 5.2, 1.2}, RuleMode::off, RuleMode::on, {"bar", "leg"}, {"bar"}},
        // Just nearer the bar than the decision is, and just farther from the leg.
        {"the leg alone backward", {5., -2.95, 5.1, -2.85}, RuleMode::on, RuleMode::off, {"bar"}, {}},
    };
    for (const Case& k : cases) {
        SCOPED_TRACE(k.name);
        GenerationContext c = at_start(gate);
        Forward forward{{.5, -2.}, {}};
        forward.target = {NumBox{k.target[0], 0., k.target[1], k.target[2], 1., k.target[3]}};
        forward.rules = BackwardRules{k.closer, k.arrives_away, .001, .05};
        c.forward = forward;
        // What the rules say of each alone, on its part in reach.
        std::set<std::string> judged, kept, backward;
        const std::map<Region, MovementChoice> made = jumps_onto(c, top.name);
        ASSERT_FALSE(made.empty());
        const std::int64_t landing = contact_region_offset(made.begin()->second.profile.contact_events.at(0));
        for (const auto& [name, r] : {std::pair{"bar", bar}, {"leg", leg}}) {
            const std::optional<Region> part = reachable_part(c, r, landing, true);
            ASSERT_TRUE(part);
            if (judge_region(forward, backward_measures(forward, part).value())) judged.insert(name);
        }
        const std::string k_name = k.name;
        EXPECT_EQ(k_name == "neither backward" ? (std::set<std::string>{})
                  : k_name == "both backward"  ? (std::set<std::string>{"bar", "leg"})
                  : k_name == "the bar alone backward" ? (std::set<std::string>{"bar"})
                                                       : (std::set<std::string>{"leg"}),
                  judged);
        for (const auto& [r, choice] : made) {
            const std::string name = r == bar ? "bar" : "leg";
            kept.insert(name);
            // Beside the leg the backward bar is only for its places past it.
            EXPECT_EQ(name == "bar" && k.kept.size() == 2, !choice.own_places.empty());
            if (choice.backward_verdict) backward.insert(name);
        }
        EXPECT_EQ(k.kept, kept);
        EXPECT_EQ(k.backward, backward);
    }
}

TEST(OverlappingRectangleTests, NoRunOrHopIsLost) {
    // Faces of two or three overlapping rectangles, simulated paths of random facings from a random start. A path that
    // stays on the face and, once out of a rectangle, never needs it again satisfies the rows of a generated run of its
    // length, in its own places, and that run passes its check; a hop landing on the face likewise a generated hop. (A
    // path that needs a rectangle again is the accepted loss: "we cant go back".)
    test::Random rng(20261226);
    const auto quarter = [&](std::int64_t lo, std::int64_t hi) { return .25 * static_cast<double>(rng.randint(lo, hi)); };
    int runs_checked = 0, crossings = 0, hops_checked = 0, faces = 0;
    for (int sample = 0; sample < 40; ++sample) {
        SCOPED_TRACE(sample);
        // Blocks through or beside the first, each overlapping it in player space.
        const double x1 = quarter(2, 24), z1 = quarter(2, 8);
        std::vector<std::pair<std::string, Value>> blocks{
            {"start", array({real(0.), real(0.), real(0.), real(x1), real(1.), real(z1)})}};
        for (int k = 0; k < rng.randint(1, 2); ++k) {
            const double a = quarter(-4, 20), w = quarter(2, 12), depth = quarter(1, 24);
            const bool above = rng.random() < .5;
            blocks.emplace_back("b" + std::to_string(k),
                                array({real(a), real(0.), real(above ? z1 : -depth), real(a + w), real(1.),
                                       real(above ? z1 + depth : 0.)}));
        }
        const double x = rng.uniform(0., x1), z = rng.uniform(0., z1);
        const Scene scene = standing_on(blocks, x, z, {rng.uniform(-.1, .1), rng.uniform(-.1, .1)});
        InteractionGate gate(scene);
        const Face& face = gate.geometry().start_face(scene);
        if (face.regions.size() < 2) continue;
        ++faces;
        const auto in = [](const Region& r, const std::array<double, 2>& p) {
            return r[0] <= p[0] && p[0] <= r[2] && r[1] <= p[1] && p[1] <= r[3];
        };
        const GenerationContext first = at_start(gate);
        const std::optional<Region> start = last_held_rectangle(first, face);
        ASSERT_TRUE(start);
        // Every plain run of kRuns ticks.
        constexpr int kRuns = 8;
        std::vector<Program> level{*first.program};
        for (int tick = 0; tick < kRuns; ++tick) {
            std::vector<Program> next;
            for (const Program& p : level)
                for (const auto& [r, choice] : run_ticks(test::context(p, gate)))
                    next.push_back(append_choice(p, choice).value());
            level = std::move(next);
        }
        ASSERT_FALSE(level.empty());
        std::vector<Program> hops;
        for (const auto& [r, choice] : jumps_onto(first, face.name))
            hops.push_back(append_choice(*first.program, choice).value());
        const auto satisfied = [&](const Program& p, const std::vector<std::array<double, 2>>& path) {
            return std::all_of(p.profile.position_constraints.begin(), p.profile.position_constraints.end(),
                               [&](const ConstraintRow& r) {
                                   const double at = path.at(static_cast<std::size_t>(r.t1.value()))
                                                         .at(r.mode == ConstraintMode::x ? 0 : 1);
                                   return r.cmp == Comparison::greater_equal ? at >= r.rhs : at <= r.rhs;
                               }) &&
                   std::all_of(p.own_places.begin(), p.own_places.end(),
                               [&](const OwnPlace& own) {
                                   return std::any_of(own.pieces.begin(), own.pieces.end(), [&](const Region& piece) {
                                       return in(piece, path.at(static_cast<std::size_t>(own.state)));
                                   });
                               }) &&
                   !gate.check_program(std::make_shared<const Program>(p));
        };
        const auto simulated = [&](const Program& p) {  // full-speed pushes along a wandering heading
            Problem problem;
            static_cast<Model&>(problem) =
                gate.analysis(std::make_shared<const Program>(p))->envelopes.model.value();
            problem.walls.clear();
            problem.contacts.clear();
            problem.movement.reset();
            problem.vertical.reset();
            std::vector<double> yaw;
            double heading = rng.uniform(-180., 180.);
            for (std::int64_t t = 0; t < problem.ticks; ++t) {
                yaw.push_back(heading);
                heading += rng.random() < .15 ? rng.uniform(-180., 180.) : rng.uniform(-30., 30.);
            }
            return validate(problem, yaw).positions;
        };
        for (int path = 0; path < 60; ++path) {
            const std::vector<std::array<double, 2>> ran = simulated(level.front());
            // The rectangles along the path: the same while the player is in it, then one not left yet.
            std::function<std::optional<int>(std::size_t, std::vector<Region>)> labels =
                [&](std::size_t state, std::vector<Region> used) -> std::optional<int> {
                if (state == kRuns) return static_cast<int>(used.size()) - 1;
                if (in(used.back(), ran[state])) return labels(state + 1, used);
                for (const Region& r : face.regions)
                    if (std::find(used.begin(), used.end(), r) == used.end() && in(r, ran[state])) {
                        std::vector<Region> more = used;
                        more.push_back(r);
                        if (const std::optional<int> found = labels(state + 1, more)) return found;
                    }
                return std::nullopt;
            };
            if (const std::optional<int> crossed = labels(0, {*start})) {
                ++runs_checked;
                crossings += *crossed > 0;
                EXPECT_TRUE(std::any_of(level.begin(), level.end(),
                                        [&](const Program& p) { return satisfied(p, ran); }));
            }
            if (hops.empty()) continue;
            const std::vector<std::array<double, 2>> hopped = simulated(hops.front());
            const std::array<double, 2>& landing = hopped.at(hopped.size() - 2);  // the landing input's state
            if (std::none_of(face.regions.begin(), face.regions.end(), [&](const Region& r) { return in(r, landing); }))
                continue;
            ++hops_checked;
            EXPECT_TRUE(std::any_of(hops.begin(), hops.end(), [&](const Program& p) { return satisfied(p, hopped); }));
        }
    }
    EXPECT_GT(faces, 25);
    EXPECT_GT(runs_checked, 500);
    EXPECT_GT(crossings, 50);
    EXPECT_GT(hops_checked, 200);
}

}  // namespace
}  // namespace pkc
