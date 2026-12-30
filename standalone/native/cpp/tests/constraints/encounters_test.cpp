#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <ostream>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "constraints/variant_state.hpp"
#include "pkc/canonical.hpp"
#include "pkc/constraints/variants.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/numerics/tick_solver.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "search/application_internal.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/screen.hpp"
#include "support/movement.hpp"
#include "support/search.hpp"
#include "support/spatial.hpp"
#include "support/values.hpp"
#include "support/variants.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

using Box6 = std::array<double, 6>;
using Point = std::array<double, 2>;

using test::reals;

Value box_value(const Box6& box) { return reals(std::vector<double>(box.begin(), box.end())); }

// source()'s keyword arguments.
struct Args {
    int n = 3;
    std::optional<std::vector<double>> y;
    Point position{-1., 0.};
    Array walls;
    std::vector<Box6> boxes{{0., 0., -.2, 1., 3., .2}};
    VariantProfile profile;
    double magnitude = 1., friction = .9;
    Value state = kNull;
    Obstacles obstacles{{0, "b0 X-"}};  // the hit faces: by default the X- face the player starts in front of
    std::optional<std::vector<Point>> reference;  // the reference solve's positions; default: every state at `position`
    std::vector<TurnedSide> turned;
    std::function<void()> check;  // replaces the owner's check
    Object model_extra;           // further model keys
    std::optional<Envelopes> envelopes;  // the owner's envelopes instead of the model's
    DebugSink debug;
};

Args with_box(Args a, const Box6& box) {
    a.boxes = {box};
    return a;
}

using test::envelopes;

struct Source {
    std::unique_ptr<ConstraintVariants> owner;
    Envelopes envelopes;
};

// One ConstraintVariants over a straight-line model.
Source source(const Args& a) {
    const std::vector<double> y = a.y.value_or(std::vector<double>(a.n + 1, 1.));
    const Value model = object({{"ticks", integer_value(a.n)},
                                {"position", reals({a.position[0], a.position[1]})},
                                {"velocity", reals({0., 0.})},
                                {"magnitude", reals(std::vector<double>(a.n, a.magnitude))},
                                {"friction", reals(std::vector<double>(a.n, a.friction))},
                                {"walls", array(a.walls)},
                                {"threshold", real(0.)}});
    Object model_fields = fields(model);
    for (const auto& [k, v] : a.model_extra) put(model_fields, k, v);
    VariantInputs inputs;
    std::vector<Box> solids;
    std::vector<std::string> ids;
    for (std::size_t i = 0; i < a.boxes.size(); ++i) {  // box i is block "b<i>"
        solids.push_back(codec::from_value<Box>(box_value(a.boxes[i]), "box"));
        ids.push_back("b" + std::to_string(i));
    }
    inputs.geometry = std::make_shared<const SceneGeometry>(solids, ids);
    inputs.profile = a.profile;
    inputs.envelopes = a.envelopes ? *a.envelopes : envelopes(object(model_fields), reals(y));
    inputs.through = a.n;
    inputs.check = a.check;
    inputs.reference = a.reference.value_or(std::vector<Point>(static_cast<std::size_t>(a.n + 1), a.position));
    inputs.turned = a.turned;
    inputs.debug = a.debug;
    Source s;
    s.envelopes = inputs.envelopes;
    s.owner = std::make_unique<ConstraintVariants>(std::move(inputs), a.obstacles, variant_state_from_value(a.state));
    return s;
}

using test::drain;
using test::list_of;

Array owner_items(const ConstraintVariants& owner) { return items(codec::encode(owner.state().items)); }

bool has(const Value& object_value, const char* name) { return get(fields(object_value), name) != nullptr; }

double d(const Value& v) {
    double out = 0.;
    numeric(v, out);
    return out;
}

// The six expanded faces of one box.
struct BoxFace {
    char axis;
    int direction;
    double plane;
};
std::vector<BoxFace> faces(const Box6& box) {
    Box b{};
    for (int i = 0; i < 6; ++i) b[i] = box[i];
    const auto bounds = expanded_box(b);
    std::vector<BoxFace> out;
    for (int i = 0; i < 3; ++i)
        for (int sign : {-1, 1}) out.push_back({"XYZ"[i], sign, bounds[i + (sign > 0 ? 3 : 0)]});
    return out;
}

bool clear(const std::vector<Box6>& boxes, const std::vector<double>& y, const std::vector<Point>& positions) {
    for (std::size_t t = 0; t + 1 < positions.size(); ++t) {
        std::array<double, 3> a{positions[t][0], y[t], positions[t][1]};
        for (int axis : {1, 0, 2}) {
            std::array<double, 3> b = a;
            b[axis] = axis == 1 ? y[t + 1] : positions[t + 1][axis / 2];
            for (const Box6& box : boxes) {
                bool separated = false;
                for (const BoxFace& f : faces(box)) {
                    const int i = f.axis == 'X' ? 0 : f.axis == 'Y' ? 1 : 2;
                    if (f.direction * (a[i] - f.plane) >= -1e-9 && f.direction * (b[i] - f.plane) >= -1e-9) separated = true;
                }
                if (!separated) return false;
            }
            a = b;
        }
    }
    return true;
}

bool satisfies(const Value& rows, const std::vector<Point>& positions) {
    for (const Value& r : items(rows)) {
        const Object& row = fields(r);
        const std::int64_t t = std::get<std::int64_t>(at(row, "t1").data);
        const double coordinate = positions.at(t)[as_text(at(row, "mode")) == "X" ? 0 : 1];
        if ((coordinate - d(at(row, "rhs"))) * (as_text(at(row, "cmp")) == "GE" ? 1 : -1) < -1e-8) return false;
    }
    return true;
}

bool any_satisfies(const std::vector<Value>& variants, const std::vector<Point>& positions) {
    for (const Value& v : variants)
        if (satisfies(key(v, "rows"), positions)) return true;
    return false;
}

// EncounterTests.assert_paths_covered: every clear two-input path is allowed by some option. With `hit` (an X face's
// hit: its tick, plane and outward sign), only the paths in front of that face where the hit tick's x move starts, as
// the hitting solve was: the options are built around that hit.
struct XHit {
    std::int64_t tick;
    double plane;
    int sign;
};
int assert_paths_covered(const std::vector<Value>& variants, const std::vector<Box6>& boxes, const std::vector<double>& y,
                         const Point& initial, const std::optional<XHit>& hit = std::nullopt) {
    int covered = 0;
    for (int first = 0; first < 360; first += 45)
        for (int second = 0; second < 360; second += 45) {
            std::vector<Point> positions{initial};
            for (int angle : {first, second}) {
                const double r = angle * (M_PI / 180.0);
                positions.push_back({positions.back()[0] + 2 * std::cos(r), positions.back()[1] + 2 * std::sin(r)});
            }
            if (hit && hit->sign * (positions.at(static_cast<std::size_t>(hit->tick))[0] - hit->plane) < 0) continue;
            if (clear(boxes, y, positions)) {
                ++covered;
                EXPECT_TRUE(any_satisfies(variants, positions)) << first << "," << second;
            }
        }
    return covered;
}

// A landing contact event on `support`'s top at input `offset`, its expanded face region held by its own rows there.
VariantProfile landing_on(const Box6& support, std::int64_t offset = 0) {
    VariantProfile out;
    out.contact_events = codec::from_value<std::vector<ContactEvent>>(
        array({object({{"axis", text("Y")}, {"direction", integer_value(-1)}, {"offset", integer_value(offset)},
                       {"role", text("landing")}, {"plane", real(support[4])}})}),
        "contactEvents");
    const Region region =
        codec::from_value<Region>(test::face_region(items(box_value(support)), 1, 1e-6), "region");
    out.position_constraints = finite_rows(1, region, offset);
    return out;
}

VariantItem clustered_item(ConstraintVariants& owner) {
    for (const VariantItem& i : owner.mutable_state().items)
        if (i.faces) return i;
    throw std::out_of_range("no obstacle item");
}

TEST(EncounterTests, KnownEntryComesFromFiniteSupportNotPostContactTravel) {
    const Box6 box{0., 0., 0., 1., 20., 1.};
    const Box6 support{0., 0., -1., 1., 1., 0.};
    Args a = with_box(Args{}, box);
    a.n = 4;
    a.position = {.5, -2.};
    a.profile = landing_on(support);
    a.magnitude = 2.;
    // The face the player meets from the support: an item for a face it is never in front of has no option.
    a.obstacles = Obstacles{{1, "b0 Z-", 1, {.5, 1., -.3}}};
    Source s = source(a);
    // prepare_item returns the prepared item.
    const VariantItem prepared = s.owner->prepare_item(s.owner->mutable_state().items.back());
    const Value item = to_value(prepared);
    EXPECT_TRUE(json_eq(json("1"), key(item, "begin")));
    Array entry;
    for (const Value& i : items(key(item, "entryFaces"))) {
        const Value& side = items(key(item, "sides")).at(std::get<std::int64_t>(i.data));
        entry.push_back(array({key(side, "axis"), key(side, "direction")}));
    }
    EXPECT_TRUE(json_eq(json(R"([["Z", -1]])"), array(entry)));
    std::vector<Value> options;
    VariantCursor cursor;
    while (std::optional<VariantOption> option = s.owner->option(prepared, cursor))
        options.push_back(codec::encode(*option));
    EXPECT_FALSE(options.empty());
    const double z_minus = faces(box)[4].plane;
    for (const Value& option : options) {
        if (!has(option, "passage")) continue;
        EXPECT_TRUE(json_eq(array({array({text("Z"), integer_value(-1), real(z_minus)})}),
                          key(items(key(key(option, "passage"), "faces")).at(0), "key")));
        // Stay back holds the stretch; a way past sits on the switch window (no landing ends this stretch: the whole
        // horizon).
        const Array& window = items(key(item, "window"));
        bool in_range = true, no_y = true;
        for (const Value& row : items(key(option, "rows")))
            in_range = in_range && d(key(row, "t1")) >= (has(option, "family") ? d(window[0]) : d(key(item, "begin")));
        for (const Value& f : items(key(key(option, "passage"), "faces"))) no_y = no_y && as_text(key(f, "axis")) != "Y";
        EXPECT_TRUE(in_range);
        EXPECT_TRUE(no_y);
    }
}

TEST(EncounterTests, AmbiguousSupportEntryPreservesBothAxes) {
    Args a;
    a.profile = landing_on({-2., 0., -2., 0., 1., 0.});
    a.magnitude = 2.;
    // The support lies in front of the X- face and past its -z end: both of that face's sides reach it.
    a.obstacles = Obstacles{{1, "b0 X-"}};
    Source s = source(a);
    const Value item = to_value(s.owner->prepare_item(s.owner->mutable_state().items.back()));
    std::set<std::string> axes;
    for (const Value& i : items(key(item, "entryFaces")))
        axes.insert(as_text(key(items(key(item, "sides")).at(std::get<std::int64_t>(i.data)), "axis")));
    EXPECT_TRUE(axes.count("X") && axes.count("Z"));
}

TEST(EncounterTests, WholeOverOrUnderClearanceHasNoHorizontalRows) {
    for (double height : {5., -3.}) {
        Args a;
        a.y = std::vector<double>(4, height);
        Source s = source(a);
        const std::vector<Value> options = drain(*s.owner);
        ASSERT_EQ(1u, options.size());
        EXPECT_TRUE(json_eq(json("[]"), key(options[0], "rows")));
        EXPECT_TRUE(json_eq(json("[]"), key(options[0], "selectedPassages")));
    }
}

TEST(EncounterTests, HeadHitIsNotALandingSegmentButSelectedFloorIs) {
    VariantProfile profile;
    profile.grounded.assign(8, false);
    profile.contact_events = codec::from_value<std::vector<ContactEvent>>(json(R"([
        {"axis": "Y", "direction": 1, "offset": 1, "role": "ceiling"},
        {"axis": "Y", "direction": -1, "offset": 4, "role": "landing"}])"), "contactEvents");
    using Segments = std::vector<std::pair<std::int64_t, std::int64_t>>;
    EXPECT_EQ((Segments{{0, 5}, {5, 7}}), landing_segments(profile, 7, "start"));
    EXPECT_EQ((Segments{{0, 3}}), landing_segments(profile, 3, "start"));
}

TEST(EncounterTests, AJumpsStretchHoldsItsRunTicks) {
    // Two run ticks on the start, a jump landing on "mid" at tick 5, two run ticks there, then a jump landing on "goal" at
    // tick 11. Each jump's stretch starts at the first grounded tick on the face it leaves. A grounded tick onto another
    // face is a landing of its own.
    VariantProfile profile;
    profile.grounded = {true, true, true, false, false, false, true, true, true, false, false, false, true};
    const auto lands = [&](std::int64_t offset, const char* face) {
        ContactEvent e;
        e.axis = Axis::y;
        e.direction = -1;
        e.offset = offset;
        e.role = ContactRole::landing;
        e.face = face;
        profile.contact_events.push_back(std::move(e));
    };
    for (const auto& [offset, face] :
         {std::pair{0, "start"}, {1, "start"}, {5, "mid"}, {6, "mid"}, {7, "mid"}, {11, "goal"}})
        lands(offset, face);
    using Segments = std::vector<std::pair<std::int64_t, std::int64_t>>;
    EXPECT_EQ((Segments{{0, 6}, {6, 12}}), landing_segments(profile, 12, "start"));
    profile.contact_events[1].face = "beside";
    EXPECT_EQ((Segments{{0, 2}, {2, 6}, {6, 12}}), landing_segments(profile, 12, "start"));
}

TEST(EncounterTests, AStepOntoAFaceStartsTheNextJumpsStretch) {
    // A run tick on the start, a normal step onto "top" (input 1), two run ticks there, then a jump landing on "goal" at
    // tick 7: the jump's stretch starts at state 2, its first grounded tick on "top". A blip at input 4 that lands on
    // "low" and steps onto "top" does the same at state 5.
    using Segments = std::vector<std::pair<std::int64_t, std::int64_t>>;
    const auto profile = [](MovementCase kind, std::int64_t input, std::vector<bool> grounded,
                            const std::vector<std::pair<std::int64_t, const char*>>& landings) {
        VariantProfile out;
        out.grounded = std::move(grounded);
        CaseEvent c;
        c.type = MovementType::stepping;
        c.movement_case = kind;
        c.input = input;
        c.face = "top";
        if (kind == MovementCase::blip) c.lower_face = "low";
        out.case_events = {c};
        for (const auto& [offset, face] : landings) {
            ContactEvent e;
            e.axis = Axis::y;
            e.direction = -1;
            e.offset = offset;
            e.role = ContactRole::landing;
            e.face = face;
            out.contact_events.push_back(std::move(e));
        }
        return out;
    };
    EXPECT_EQ((Segments{{0, 2}, {2, 8}}),
              landing_segments(profile(MovementCase::normal_step, 1, {true, true, true, true, true, false, false, false, true},
                                       {{0, "start"}, {2, "top"}, {3, "top"}, {7, "goal"}}),
                               8, "start"));
    EXPECT_EQ((Segments{{0, 5}, {5, 10}}),
              landing_segments(profile(MovementCase::blip, 4, {true, true, false, false, false, true, true, true, false, false, true},
                                       {{0, "start"}, {5, "top"}, {6, "top"}, {9, "goal"}}),
                               10, "start"));
    // A step over a notch of the face the player already runs on is a run tick: the jump's stretch holds it. One over a
    // slightly lower top leaves the player at the old height above it, off the start: a stretch of its own.
    const std::vector<bool> run_step_jump{true, true, true, true, false, false, false, true};
    EXPECT_EQ((Segments{{0, 7}}),
              landing_segments(profile(MovementCase::normal_step, 1, run_step_jump, {{0, "top"}, {2, "top"}, {6, "goal"}}), 7, "top"));
    EXPECT_EQ((Segments{{0, 2}, {2, 7}}),
              landing_segments(profile(MovementCase::step_over, 1, {true, true, true, false, false, false, false, true},
                                       {{0, "start"}, {6, "goal"}}),
                               7, "start"));
}

// p3a1/i78's shape: land on B1 at input 10, jump and land on B2 (player-space top X -0.3..1.3, Z 3.7..4.7, cut short
// by the wall B3 whose Z- face is the plane Z 4.7) at input 21, the program's last input, on its rectangle `b2`.
VariantProfile two_landings(const Region& b2 = {-.3, 4.0, 1.3, 4.7}) {
    VariantProfile profile;
    profile.grounded.assign(23, false);
    profile.contact_events = codec::from_value<std::vector<ContactEvent>>(json(R"([
        {"axis": "Y", "direction": -1, "offset": 10, "role": "landing", "plane": 1},
        {"axis": "Y", "direction": 1, "offset": 15, "role": "ceiling"},
        {"axis": "Y", "direction": -1, "offset": 21, "role": "landing", "plane": 1, "face": "b2"}])"), "contactEvents");
    // Each landing's rectangle, held by its own rows.
    profile.position_constraints = finite_rows(1, Region{-.3, -.3, 1.3, 3.3}, 10);
    for (ConstraintRow& r : finite_rows(1, b2, 21))
        profile.position_constraints.push_back(std::move(r));
    return profile;
}

Face side_face(std::int64_t axis, std::int64_t sign, double plane) {
    Face face;
    face.axis = axis;
    face.sign = sign;
    face.plane = plane;
    return face;
}

// The switch window of a clip on `face` at `tick` in two_landings(b2) cut at `through`.
SwitchWindow two_landings_window(const Face& face, std::int64_t tick, std::int64_t through,
                                 const std::vector<std::array<double, 2>>& positions,
                                 const Region& b2 = {-.3, 4.0, 1.3, 4.7}) {
    static const SceneGeometry geometry({}, {});  // the programs' rows hold their rectangles
    return switch_window(face, two_landings(b2), geometry, Envelopes{}, positions, through, tick, "start");
}

TEST(EncounterTests, AClipWaitsWhileItsWindowNeedsAJumpWithNoLanding) {
    // The last jump [11, 22) lands on B2 (a head hit does not cut it). A clip in it on a face B2's rectangle (the one
    // holding the path) is not wholly behind wants the jump after, which is past the program's end: it waits. One
    // behind, an edge on the plane included, gets this jump and is repaired now, as is a clip in the jump before.
    std::vector<std::array<double, 2>> positions(23, {0.5, 1.});
    positions[22] = {0.5, 4.5};
    const Face wall = side_face(2, -1, 4.7);  // B3 Z-: the rectangle lies in front of it
    EXPECT_TRUE(two_landings_window(wall, 21, 22, positions).past_end);
    EXPECT_TRUE(two_landings_window(wall, 11, 22, positions).past_end);
    EXPECT_EQ("b2", two_landings_window(wall, 21, 22, positions).after);
    EXPECT_FALSE(two_landings_window(wall, 10, 22, positions).past_end);  // the next jump lands by the end
    EXPECT_FALSE(two_landings_window(side_face(2, -1, 4.0), 21, 22, positions).past_end);
    EXPECT_FALSE(two_landings_window(side_face(2, 1, 4.7), 21, 22, positions).past_end);
    EXPECT_FALSE(two_landings_window(side_face(0, -1, -0.3), 21, 22, positions).past_end);
    // A face across the rectangle (any part of it past the face) waits.
    EXPECT_TRUE(two_landings_window(side_face(2, -1, 4.3), 21, 22, positions).past_end);
    EXPECT_TRUE(two_landings_window(side_face(0, 1, 0.5), 21, 22, positions).past_end);
    // Landing on B2's other rectangle (Z 3.7 to 4.0), in front of Z 4.0, whatever the path: it waits.
    EXPECT_TRUE(two_landings_window(side_face(2, -1, 4.0), 21, 22, positions, {-.3, 3.7, 1.3, 4.0}).past_end);
}

using test::stepping_program;

// The stepping cases whose move ends at the case (a slab boost's one air tick after it): a grind's or corner jump
// cancel's move lands after its case (it is built whole), so no program ends at it.
const std::vector<std::string> kSteppingCases{"normal_step", "slab_boost", "blip", "blip_up", "corner_blip",
                                              "corner_blip_up"};

// The point `from` moved 0.05 inside each of `rows` at `state` it lies outside of.
Point inside_rows(const std::vector<ConstraintRow>& rows, std::int64_t state, Point from) {
    for (const ConstraintRow& r : rows) {
        if (*r.t1 != state || r.mode == ConstraintMode::y) continue;
        double& c = from[r.mode == ConstraintMode::x ? 0 : 1];
        c = r.cmp == Comparison::greater_equal ? std::max(c, r.rhs + .05) : std::min(c, r.rhs - .05);
    }
    return from;
}

// A stepping program as the generator reads it: its profile, the feet heights and its case.
struct SteppingProfile {
    VariantProfile profile;
    std::vector<double> y;
    CaseEvent event;
};

SteppingProfile stepping_profile(const Program& program) {
    return {variant_profile(program.profile), program.profile.position, program.profile.case_events.back()};
}

// A ground case's program (its case at input 0) moved 4 ticks later, after a jump from the start face that lands
// back on it at state 3 and a run tick: stretches [0, 3) and [3, 5), the second ending at the case.
SteppingProfile after_a_landing(const Program& program, const Scene& scene) {
    constexpr std::int64_t k = 4;
    SteppingProfile out = stepping_profile(program);
    VariantProfile& p = out.profile;
    const Face& start = scene_geometry(scene).start_face(scene);
    std::vector<bool> grounded{true, false, false, true};
    grounded.insert(grounded.end(), p.grounded.begin(), p.grounded.end());
    p.grounded = grounded;
    for (ContactEvent& e : p.contact_events) e.offset += k;
    for (CaseEvent& e : p.case_events) {
        e.input += k;
        for (auto& [_, t] : e.anchors) t += k;
    }
    for (ConstraintRow& r : p.position_constraints) {
        *r.t1 += k;
        if (r.t2) *r.t2 += k;
    }
    ContactEvent landing;
    landing.axis = Axis::y;
    landing.direction = -1;
    landing.offset = k - 2;
    landing.role = ContactRole::landing;
    landing.face = start.name;
    landing.plane = start.plane;
    p.contact_events.insert(p.contact_events.begin(), landing);
    // Its rectangle, held by its own rows as generation writes them.
    for (ConstraintRow& r : finite_rows(1, start.regions.at(0), contact_region_offset(landing)))
        p.position_constraints.push_back(std::move(r));
    const double floor = out.y.front();
    std::vector<double> y{floor, floor + .4, floor + .4, floor};
    y.insert(y.end(), out.y.begin(), out.y.end());
    out.y = y;
    out.event = p.case_events.back();
    return out;
}

// The reference path of a stepping program over `through` ticks: the scene's start moved inside the case's rows at
// its input L for every state up to L, then inside its rows at L + 1 for every later state.
std::vector<Point> stepping_reference(const SteppingProfile& s, const Scene& scene, std::int64_t through) {
    const std::int64_t L = s.event.input;
    const Point before = inside_rows(s.profile.position_constraints, L,
                                     {scene.initial.position[0], scene.initial.position[2]});
    const Point after = inside_rows(s.profile.position_constraints, L + 1, before);
    std::vector<Point> out;
    for (std::int64_t t = 0; t <= through; ++t) out.push_back(t <= L ? before : after);
    return out;
}

// The case face's side faces, X-, X+, Z-, Z+: the sides of the block its name holds (a merged side names each).
std::array<std::string, 4> case_sides(const Scene& scene, const std::string& face) {
    const std::string block = face.substr(0, face.find(' '));  // "ceiling under" is the ceiling block's underside
    std::array<std::string, 4> out;
    for (const Face& f : scene_geometry(scene).all_faces()) {
        if (f.axis == 1) continue;
        const std::string members = "+" + f.name.substr(0, f.name.rfind(' ')) + "+";
        if (members.find("+" + block + "+") != std::string::npos)
            out[static_cast<std::size_t>((f.axis == 0 ? 0 : 2) + (f.sign > 0 ? 1 : 0))] = f.name;
    }
    return out;
}

// Where a hit on side face `face` stops: on its plane, at mid-height and mid-span of its first cover rectangle.
std::array<double, 3> hit_point(const Face& face) {
    const auto [y0, y1, h0, h1] = side_extent(face, 0);
    std::array<double, 3> at{};
    at[static_cast<std::size_t>(face.axis)] = face.plane;
    at[1] = (y0 + y1) / 2;
    at[face.axis == 0 ? 2 : 0] = (h0 + h1) / 2;
    return at;
}

// A generator on a stepping program over `through` ticks (its duration, or more: the program then goes on after its
// case) avoiding side face `face`, hit at tick `tick` (hit_point): the program's face table, the reference path
// stepping_reference, and the reach of a free run from its start over those ticks with the program's rows as walls.
Source stepping_source(const SteppingProfile& s, const Scene& scene, std::int64_t through, const std::string& face,
                       std::int64_t tick) {
    std::vector<Point> reference = stepping_reference(s, scene, through);
    Model model;
    model.ticks = through;
    model.position = reference.front();
    model.magnitude.assign(static_cast<std::size_t>(through), 1.);
    model.friction.assign(static_cast<std::size_t>(through), .9);
    model.base.assign(static_cast<std::size_t>(through), 0.);
    model.walls = s.profile.position_constraints;
    std::vector<double> y = s.y;
    y.resize(static_cast<std::size_t>(through + 1), y.back());
    VariantInputs inputs;
    inputs.geometry = scene.geometry;
    inputs.profile = s.profile;
    inputs.through = through;
    inputs.envelopes = envelopes(model, reals(y));
    inputs.reference = std::move(reference);
    inputs.start_face = scene_geometry(scene).start_face(scene).name;
    Source out;
    out.envelopes = inputs.envelopes;
    const Obstacle hit = obstacle_key(s.profile, through, face, tick, hit_point(scene_geometry(scene).face(face)),
                                      inputs.start_face);
    out.owner = std::make_unique<ConstraintVariants>(std::move(inputs), Obstacles{hit}, nullptr);
    return out;
}

// A prepared item's switch window: its corner ticks [lo, hi], the tick corners start from, and forward-only climbing.
struct Window {
    std::int64_t lo = 0, hi = 0, start = 0;
    bool forward = false;
};
bool operator==(const Window& a, const Window& b) {
    return a.lo == b.lo && a.hi == b.hi && a.start == b.start && a.forward == b.forward;
}
std::ostream& operator<<(std::ostream& os, const Window& w) {
    return os << "{" << w.lo << ", " << w.hi << ", " << w.start << ", " << (w.forward ? "true" : "false") << "}";
}
using SideWindows = std::array<Window, 4>;  // for the case face's X-, X+, Z-, Z+ sides

// The switch windows of a hit at `tick` on each side of the case face, over `through` ticks.
SideWindows side_windows(const SteppingProfile& s, const Scene& scene, std::int64_t through, std::int64_t tick) {
    SideWindows out;
    const std::array<std::string, 4> sides = case_sides(scene, *s.event.face);
    for (std::size_t i = 0; i < 4; ++i) {
        Source source = stepping_source(s, scene, through, sides[i], tick);
        const Value item = to_value(source.owner->prepare_item(clustered_item(*source.owner)));
        const Array& w = items(key(item, "window"));
        out[i] = {as_int(w.at(0)), as_int(w.at(1)), as_int(key(item, "start")), is_truthy(key(item, "forward"))};
    }
    return out;
}

TEST(EncounterTests, EachSteppingCasePicksItsSwitchWindow) {
    // A hit on each side of the case face, the tick before the case's input L (the first tick of a ground case's
    // stretch). The case is judged by where it starts (a lower face, or the launch face) and its position after: both
    // behind the face, this jump; both in front, the next jump; else both. With no jump after the program's end, this
    // jump and both are the same ticks. A slab boost's stretch ends at its landing on the top, a tick after the case,
    // so its window is that landing's.
    const Window first{0, 0, 0, false}, boost{0, 1, 0, false};
    const std::map<std::string, SideWindows> at_end{
        {"normal_step", {first, first, first, first}},
        {"slab_boost", {boost, boost, boost, boost}},
        {"blip", {Window{0, 11, 10}, Window{0, 11, 10}, Window{0, 11, 10}, Window{0, 11, 10}}},
        {"blip_up", {Window{0, 14, 13}, Window{0, 14, 13}, Window{0, 14, 13}, Window{0, 14, 13}}},
        {"corner_blip", {Window{0, 13, 12}, Window{0, 13, 12}, Window{0, 13, 12}, Window{0, 13, 12}}},
        {"corner_blip_up", {Window{0, 13, 12}, Window{0, 13, 12}, Window{0, 13, 12}, Window{0, 13, 12}}}};
    // The flight cases with three ticks after L + 1: their stretch ends at L + 1 inside the program.
    const std::map<std::string, SideWindows> inside{
        {"blip", {Window{0, 14, 10}, Window{0, 11, 10}, Window{0, 11, 10}, Window{0, 11, 10}}},
        {"blip_up", {Window{0, 17, 13}, Window{0, 14, 13}, Window{0, 14, 13}, Window{0, 14, 13}}},
        {"corner_blip", {Window{0, 16, 12}, Window{0, 13, 12}, Window{0, 16, 12}, Window{0, 13, 12}}},
        {"corner_blip_up", {Window{0, 16, 12}, Window{0, 13, 12}, Window{0, 16, 12}, Window{0, 13, 12}}}};
    // The ground cases after a landing on the start face (after_a_landing: stretches [0, 3) and [3, 5)): a hit at
    // tick 3, in the case's stretch, and at tick 2, in the jump before it, judged at the case.
    const Window own{0, 4, 3, false}, before{0, 4, 2, false};
    const std::map<std::string, std::pair<SideWindows, SideWindows>> after_landing{
        {"normal_step", {{own, own, own, own}, {before, before, before, before}}},
        {"slab_boost", {{own, own, own, own}, {before, before, before, before}}}};
    for (const std::string& name : kSteppingCases) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = stepping_program(name, scene);
        const SteppingProfile s = stepping_profile(program);
        const std::int64_t L = s.event.input, tick = std::max<std::int64_t>(0, L - 1);
        EXPECT_EQ(at_end.at(name), side_windows(s, scene, program.profile.duration, tick));
        if (inside.count(name)) EXPECT_EQ(inside.at(name), side_windows(s, scene, program.profile.duration + 3, tick));
        if (after_landing.count(name)) {
            const SteppingProfile landed = after_a_landing(program, scene);
            EXPECT_EQ(after_landing.at(name).first, side_windows(landed, scene, 5, 3));
            EXPECT_EQ(after_landing.at(name).second, side_windows(landed, scene, 5, 2));
        }
    }
}

TEST(EncounterTests, TheSwitchWindowJudgesAStepByWhereItStartsAndEnds) {
    // Walls facing X (plane only) against a blip that rises onto its top at state 12, the program going on to 15, and
    // a slab boost after a landing (stretches [0, 3) and [3, 5), its input at 4): both regions in front of the wall,
    // the next jump forward only (a blip's from its input, 11, which holds no corner; a ground case's from its run on
    // the launch face, 3); both behind it, this jump; the lower face in front and the top behind, both.
    struct Case {
        const char* name;
        std::int64_t sign;
        double plane;
        Window expected;
    };
    for (const Case& c : std::vector<Case>{{"blip", -1, 6., {11, 14, 11, true}},
                                           {"blip", 1, 6., {0, 11, 10, false}},
                                           {"blip", -1, 2.7, {0, 14, 10, false}},
                                           {"slab_boost", -1, 10., {3, 4, 3, true}},
                                           {"slab_boost", 1, 10., {0, 4, 3, false}}}) {
        SCOPED_TRACE(std::string(c.name) + " " + std::to_string(c.sign) + " " + std::to_string(c.plane));
        Scene scene;
        const Program program = stepping_program(c.name, scene);
        const bool ground = std::string(c.name) == "slab_boost";
        const SteppingProfile s = ground ? after_a_landing(program, scene) : stepping_profile(program);
        const std::int64_t through = ground ? 5 : program.profile.duration + 3, tick = s.event.input - 1;
        const SwitchWindow w = switch_window(side_face(0, c.sign, c.plane), s.profile, scene_geometry(scene), Envelopes{},
                                             stepping_reference(s, scene, through), through, tick,
                                             scene_geometry(scene).start_face(scene).name);
        EXPECT_EQ(c.expected, (Window{w.lo, w.hi, w.start, w.forward}));
    }
}

using Deferred = std::array<bool, 4>;  // a clip on the case face's X-, X+, Z-, Z+ sides

// Whether a clip at `tick` on each side of the case face (at hit_point) waits for the next movement: its switch window
// reaches past the program's end. Every window names the case face as the last face the program stands on.
Deferred deferred_clips(const SteppingProfile& s, const Scene& scene, std::int64_t through, std::int64_t tick) {
    const SceneGeometry& geometry = scene_geometry(scene);
    const std::vector<Point> positions = stepping_reference(s, scene, through);
    const std::array<std::string, 4> sides = case_sides(scene, *s.event.face);
    const Envelopes reach = stepping_source(s, scene, through, sides[0], tick).envelopes;
    Deferred out{};
    for (std::size_t i = 0; i < 4; ++i) {
        const Face& face = geometry.face(sides[i]);
        const SwitchWindow w = switch_window(face, s.profile, geometry, reach, positions, through, tick,
                                             geometry.start_face(scene).name);
        out[i] = w.past_end;
        EXPECT_EQ(*s.event.face, w.after) << i;
    }
    return out;
}

TEST(EncounterTests, EachSteppingCaseDefersItsLastJumpClips) {
    // A clip the tick before the case's input (the first tick of a ground case's stretch) on each side of the case
    // face, the case ending the program. A side clip waits unless both the case's regions lie behind the face (this
    // jump): the next jump is past the end. A slab boost's stretch ends at its landing on the top, judged as a landing:
    // the program has its landing, so no side clip waits.
    const std::map<std::string, Deferred> at_end{
        {"normal_step", {true, false, false, false}},    {"slab_boost", {false, false, false, false}},
        {"blip", {true, false, false, false}},           {"blip_up", {true, false, false, false}},
        {"corner_blip", {true, false, true, false}},     {"corner_blip_up", {true, false, true, false}}};
    // The ground cases after a landing on the start face (stretches [0, 3) and [3, 5)), a clip at 3 and at 2: the jump
    // that landed on the launch face is part of the case's jump, so both are judged at the case.
    const std::map<std::string, std::pair<Deferred, Deferred>> after_landing{
        {"normal_step", {{true, false, false, false}, {true, false, false, false}}},
        {"slab_boost", {{true, false, false, false}, {true, false, false, false}}}};
    for (const std::string& name : kSteppingCases) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = stepping_program(name, scene);
        const SteppingProfile s = stepping_profile(program);
        const std::int64_t tick = std::max<std::int64_t>(0, s.event.input - 1);
        EXPECT_EQ(at_end.at(name), deferred_clips(s, scene, program.profile.duration, tick));
        if (!after_landing.count(name)) continue;
        const SteppingProfile landed = after_a_landing(program, scene);
        EXPECT_EQ(after_landing.at(name).first, deferred_clips(landed, scene, 5, 3));
        EXPECT_EQ(after_landing.at(name).second, deferred_clips(landed, scene, 5, 2));
    }
}

VariantProfile landings(const std::vector<std::tuple<std::int64_t, std::string, Region>>& contacts);

TEST(EncounterTests, ALandingPastAPerpendicularWallsEndIsBeyondIt) {
    // The wall's X- face (plane -0.3, Z -0.5..0.5 in player space at the hit's height) hit at tick 1 by a jump landing
    // at state 2 on a region in front of its plane and past its +Z end (stretches [0, 2) and [2, 5)): the landing is
    // beyond the face, so the ways past stay on the hit's jump, from the hit both ways.
    Args a;
    a.n = 5;
    a.magnitude = .5;
    a.friction = 0.;
    a.profile = landings({{1, "pad", {Region{-1.5, 1., -.5, 2.}}}});
    a.obstacles = Obstacles{{0, "b0 X-", 1, {-.3, 1., 0.}}};
    Source s = source(a);
    const Value item = to_value(s.owner->prepare_item(clustered_item(*s.owner)));
    EXPECT_TRUE(json_eq(json("[0, 1]"), key(item, "window")));
    EXPECT_EQ(1, as_int(key(item, "start")));
    EXPECT_FALSE(is_truthy(key(item, "forward")));
}

TEST(EncounterTests, ALandingIsPlacedAgainstTheWallAtItsOwnHeight) {
    // Both landings, at state 4 with the feet at 1, lie in front of a wall's plane and past its end at the hit's height,
    // but beside it at their own: the wall goes on above the block landed on, which hides it below; and a ledge goes on
    // beside the pillar hit above it. The crossing is on the next jump, forward only.
    struct Case {
        std::vector<Box6> boxes;
        const char* face;
        std::vector<double> y;
        std::array<double, 3> hit;
        Region landing;
    };
    for (const Case& c : std::vector<Case>{
             {{{-1., 0., -2., 0., 1., -1.}, {0., 0., -2., 1., 3., 1.}}, "b1 X-", {.6, .92, 1.1, 1.05, 1., 1.2, 1.}, {-.3, .92, 0.},
              {-1.3, -2.3, -.4, -.7}},
             {{{0., 0., 0., 1., 3., 1.}, {0., 0., 1., 1., 1.2, 4.}}, "b0+b1 X-", {1.5, 1.5, 1.4, 1.2, 1., 1.2, 1.}, {-.3, 1.5, .5},
              {-1.5, 2., -.5, 3.}}}) {
        SCOPED_TRACE(c.face);
        Args a;
        a.n = 6;
        a.boxes = c.boxes;
        a.position = {-.6, c.hit[2]};
        a.y = c.y;
        a.profile = landings({{3, "pad", c.landing}});
        a.obstacles = Obstacles{{0, c.face, 0, c.hit}};
        Source s = source(a);
        const Value item = to_value(s.owner->prepare_item(clustered_item(*s.owner)));
        EXPECT_TRUE(json_eq(json("[4, 5]"), key(item, "window")));
        EXPECT_EQ(4, as_int(key(item, "start")));
        EXPECT_TRUE(is_truthy(key(item, "forward")));
    }
}

TEST(EncounterTests, AGrindTickIsScanned) {
    Args a;
    a.n = 2;
    CaseEvent grind;  // a grind case at input 0
    grind.movement_case = MovementCase::grind;
    a.profile.case_events = {grind};
    a.y = std::vector<double>(3, 1.);
    // The owner is built over envelopes of the model with a vertical grind contact (its constructor reads envelopes only
    // for the context digest); the grind's tick 0 is scanned like any other.
    a.model_extra = {{"vertical", json(R"({"profile": "minecraft-1.8.9", "position": 1.0, "velocity": 0.0, "onGround": true,
                                           "previousHorizontalCollision": false, "threshold": 0.005,
                                           "jumpVelocity": [0.42, null], "sneak": [false, false],
                                           "contacts": [{"state": 1, "direction": -1, "plane": 1.0, "case": "grind",
                                                         "clearance": 0.2}]})")}};
    Source s = source(a);
    const Value item = to_value(s.owner->prepare_item(s.owner->mutable_state().items.at(0)));
    EXPECT_FALSE(has(item, "uncertain"));
    bool at_zero = false;
    for (const Value& p : items(key(item, "phases"))) at_zero = at_zero || std::get<std::int64_t>(key(p, "at").data) / 3 == 0;
    EXPECT_TRUE(at_zero);
    // The jump rises to the underside, 0.2 up, and moves under it there; the stepping code ends it at 1.
    const PhaseBoxes& tick = s.envelopes.phases.at(0);
    EXPECT_EQ((Interval{1., 1.2}), tick.y.y);
    EXPECT_EQ((Interval{1.2, 1.2}), tick.x.y);
    EXPECT_EQ((Interval{1.2, 1.2}), tick.z.y);
    EXPECT_EQ((Interval{1., 1.}), s.envelopes.states.at(1).y);
}

TEST(EncounterTests, DownstreamFacesUseActualConditionedBoundsAndRestoreInSibling) {
    Args a;
    a.n = 2;
    Source s = source(a);
    const Value base = to_value(s.owner->envelopes());
    const Value rows = json(R"([{"mode": "Z", "t1": 1, "cmp": "GE", "rhs": 0.8}])");
    const auto av = s.owner->analyze(constraint_rows_from_value(rows));
    const auto bv = s.owner->analyze(
        constraint_rows_from_value(json(R"([{"mode": "Z", "t1": 1, "cmp": "LE", "rhs": -0.8}])")));
    std::vector<Value> prepared;
    std::vector<Source> preparers;
    for (const auto& analysis : {av, bv}) {
        // An owner built over the conditioned envelopes prepares from them (prepare_item reads the active envelopes,
        // else the base).
        Args conditioned = a;
        conditioned.envelopes = analysis->envelopes;
        preparers.push_back(source(conditioned));
        prepared.push_back(to_value(preparers.back().owner->prepare_item(s.owner->mutable_state().items.at(0))));
    }
    EXPECT_GT(av->envelopes.states.at(1).z[0], .79);
    EXPECT_LT(bv->envelopes.states.at(1).z[1], -.79);
    EXPECT_TRUE(json_eq(base, to_value(s.owner->envelopes())));
    // At state1 Z is already outside this box; its second input Y/X phases
    // are removed before any timing choices for this encounter are expanded.
    EXPECT_FALSE(contains(items(key(prepared[0], "possiblePhases")), json(R"([1, "Y"])")));
    EXPECT_FALSE(contains(items(key(prepared[0], "possiblePhases")), json(R"([1, "X"])")));
    for (const Source& preparer : preparers) {  // the owners prepare_item ran on
        const Value state = codec::encode(preparer.owner->state());
        const Value* built = get(fields(key(state, "metrics")), "optionsBuilt");
        EXPECT_TRUE(json_eq(json("0"), built ? *built : integer_value(0)));
    }
    EXPECT_FALSE(json_equal(to_value(av->envelopes), to_value(bv->envelopes)));
}

Value ge_row(std::int64_t t, const char* axis, double value, const char* name = nullptr) {
    Object row{{"t1", integer_value(t)}, {"mode", text(axis)}, {"cmp", text("GE")},
               {"rhs", real(value)}};
    if (name) row.emplace_back("name", text(name));
    return object(std::move(row));
}

TEST(EncounterTests, RejectedFacesAndOptionsAreLoggedWithTheirCounts) {
    // Three faces hit in one stretch (a repair path that met them in turn).
    Args a;
    a.obstacles = Obstacles{{0, "b0 X-"}, {0, "b0 Z-"}, {0, "b0 Z+"}};
    Source s = source(a);
    drain(*s.owner);
    const Value state = codec::encode(s.owner->state());
    const Value& metrics = key(state, "metrics");
    const Array& log = items(key(state, "encounterLog"));
    EXPECT_TRUE(json_eq(integer_value(static_cast<std::int64_t>(log.size())), key(metrics, "preparedEncounters")));
    std::int64_t faces_total = 0, phases_total = 0;
    for (const Value& e : log) {
        faces_total += static_cast<std::int64_t>(items(key(e, "excludedFaces")).size());
        phases_total += static_cast<std::int64_t>(items(key(e, "coveredPhases")).size());
    }
    EXPECT_TRUE(json_eq(integer_value(faces_total), key(metrics, "excludedFaces")));
    EXPECT_TRUE(json_eq(integer_value(phases_total), key(metrics, "excludedPhases")));
    std::int64_t duplicate = 0;
    for (const Value& dropped : items(key(state, "droppedOptions"))) duplicate += as_text(key(dropped, "reason")) == "duplicate";
    const Value* counted = get(fields(metrics), "duplicateOptions");
    EXPECT_TRUE(json_eq(integer_value(duplicate), counted ? *counted : integer_value(0)));
}

using test::flat_scene;

TEST(EncounterTests, LegacyLocalCapFieldsAreRemovedFromNormalizedPolicy) {
    Object request = fields(to_value(flat_scene()));
    for (const char* k : {"maxContactBranches", "maxPassageCandidates"}) put(request, k, integer_value(1));
    for (const char* k : {"maxBlockagesPerObstacle", "maxHorizontalBlockagesPerObstacle", "maxVerticalBlockagesPerObstacle"})
        put(request, k, integer_value(0));
    const Value normalized = to_value(prepare_scene(object(request)));
    const Value base = to_value(flat_scene());
    for (const auto& [k, v] : request)
        if (!get(fields(base), k)) EXPECT_EQ(nullptr, get(fields(normalized), k)) << k;
}

TEST(EncounterTests, SmallExactPathsAreCoveredIncludingVerticalAndReflectedGeometry) {
    // Independent Y/X/Z axis sweeps, rather than the old generator's strings. The player starts in front of the
    // face it meets, the one hit at the first tick whose x move is at the box's height; two inputs can stay in front,
    // pass one edge, or go over or under, never two corners.
    struct Case {
        double shift;
        int sign;
        std::vector<double> y;
        std::int64_t hit;
    };
    for (const Case& c : std::vector<Case>{{0., 1, {1., 1., 1.}, 0}, {13., -1, {1., 1., 1.}, 0},
                                           {0., 1, {1., 4., 1.}, 1}, {0., 1, {-2., 1., -2.}, 0}}) {
        const Box6 box{c.shift, 0., -.2, c.shift + 1., 3., .2};
        const Point initial{c.sign == 1 ? c.shift - 1. : c.shift + 2., 0.};
        const double plane = c.sign == 1 ? c.shift - .3 : c.shift + 1.3;
        Args a = with_box(Args{}, box);
        a.n = 2;
        a.y = c.y;
        a.position = initial;
        a.magnitude = 2.;
        a.friction = 0.;
        a.obstacles = Obstacles{{0, c.sign == 1 ? "b0 X-" : "b0 X+", c.hit,
                                 {plane, c.y.at(static_cast<std::size_t>(c.hit) + 1), 0.}}};
        SCOPED_TRACE(dumps(array({real(c.shift), reals(c.y)}), false, false));
        const std::vector<Value> variants = drain(*source(a).owner);
        EXPECT_FALSE(variants.empty());
        EXPECT_GT(assert_paths_covered(variants, {box}, c.y, initial, XHit{c.hit, plane, -c.sign}), 0);
    }
}

TEST(EncounterTests, FlushBoxesArePassedFaceByFaceAndTheirPathsAreCovered) {
    // A tall box with a lower one flush on its +x side. The player starts in front of the face it hits, within the face's
    // extent, hit at the first tick whose x move is at that box's height: at every height the options still allow each
    // path clear of both boxes (going away, past one corner, or over), and every passage avoids that face.
    const std::vector<Box6> boxes{{0., 0., -.2, 1., 3., .2}, {1., 0., -.6, 2., 1.5, .2}};
    struct Hit {
        Point initial;
        std::string face;
        double plane, top;  // the face's plane and its box's top
        int sign;
    };
    for (const std::vector<double>& y : std::vector<std::vector<double>>{
             {1., 1., 1.}, {1., 2.5, 1.}, {1., 2.5, 2.5}, {2.5, 1., 2.5}})
        for (const Hit& hit : std::vector<Hit>{{{-1., 0.}, "b0 X-", -.3, 3., -1}, {{2.8, 0.}, "b1 X+", 2.3, 1.5, 1}}) {
            SCOPED_TRACE(hit.face + " " + dumps(reals(y), false, false));
            std::optional<std::int64_t> tick;
            for (std::int64_t t = 0; t < 2 && !tick; ++t)
                if (y[static_cast<std::size_t>(t) + 1] < hit.top) tick = t;
            if (!tick) continue;  // the face is never at the player's height: no solve hits it
            Args a;
            a.n = 2;
            a.y = y;
            a.boxes = boxes;
            a.position = hit.initial;
            a.magnitude = 2.;
            a.friction = 0.;
            a.obstacles = Obstacles{{0, hit.face, *tick, {hit.plane, y[static_cast<std::size_t>(*tick) + 1], 0.}}};
            Source s = source(a);
            const std::vector<Value> variants = drain(*s.owner);
            EXPECT_GT(assert_paths_covered(variants, boxes, y, hit.initial, XHit{*tick, hit.plane, hit.sign}), 0);
            for (const Value& v : variants)
                for (const Value& p : items(key(v, "selectedPassages"))) EXPECT_EQ(hit.face, as_text(key(p, "owner")));
        }
}

TEST(EncounterTests, StayingWestWhileRisingOverTheLowerBoxIsOneSide) {
    // In front of the boxes' merged Z- face, past the low box's -x end, above it (past the tall one's -x end only),
    // and back down: the nested -x ends are one side, not a revisit.
    const std::vector<Box6> boxes{{0., 0., 0., 1., 3., 1.}, {-1., 0., 0., 0., 1.5, 1.}};
    const std::vector<double> y{1., 1., 1., 2.5, 1.};
    const std::vector<Point> positions{{-.5, -1.}, {-2., -1.}, {-2., .5}, {-2., .5}, {-2., .5}};
    EXPECT_TRUE(clear(boxes, y, positions));
    Args a;
    a.obstacles = Obstacles{{0, "b0+b1 Z-"}};
    a.n = 4;
    a.y = y;
    a.boxes = boxes;
    a.position = positions[0];
    a.magnitude = 2.;
    a.friction = 0.;
    EXPECT_TRUE(any_satisfies(drain(*source(a).owner), positions));
}

TEST(EncounterTests, VariantsDifferingOnlyInSwitchTicksShareAFamily) {
    Args a;
    a.n = 4;
    a.magnitude = 1.;
    a.friction = 0.;
    const std::vector<Value> variants = drain(*source(a).owner);
    std::map<std::string, Value> sides;  // family (as JSON) -> its passages' face keys
    for (const Value& v : variants) {
        Array path;
        std::int64_t switches = 0;
        for (const Value& p : items(key(v, "selectedPassages"))) {
            Array keys;
            for (const Value& f : items(key(p, "faces"))) keys.push_back(key(f, "key"));
            switches += static_cast<std::int64_t>(keys.size()) - 1;
            path.push_back(array(keys));
        }
        const Value& held = sides.emplace(dumps(key(v, "family"), false, false), array(path)).first->second;
        EXPECT_TRUE(json_eq(array(path), held));
        EXPECT_EQ(switches, static_cast<std::int64_t>(items(key(v, "switches")).size()));
    }
    std::set<std::string> distinct;
    for (const auto& [family, path] : sides) distinct.insert(dumps(path, false, false));
    EXPECT_EQ(sides.size(), distinct.size());
    bool varied = false;
    for (const auto& [family, path] : sides) {
        std::set<std::string> switch_sets;
        for (const Value& v : variants)
            if (dumps(key(v, "family"), false, false) == family) switch_sets.insert(dumps(key(v, "switches"), false, false));
        varied = varied || switch_sets.size() > 1;
    }
    EXPECT_TRUE(varied);
}

TEST(EncounterTests, AnItemIsTheHitFace) {
    // Two touching blocks: a hit on the first's X- face is one item naming that face alone, and every row it builds is
    // named by it. A second hit face that shares the block is its own item.
    Args a;
    a.boxes = {{0., 0., -.2, 1., 3., .2}, {1., 0., -.2, 2., 3., .2}};
    a.obstacles = Obstacles{{0, "b0 X-"}};
    Source s = source(a);
    auto obstacle_items = [](const ConstraintVariants& owner) {
        Array out;
        for (const Value& i : owner_items(owner))
            if (has(i, "faces")) out.push_back(array({key(i, "faces"), key(i, "owner")}));
        return array(out);
    };
    EXPECT_TRUE(json_eq(json(R"([[["b0 X-"], "b0 X-"]])"), obstacle_items(*s.owner)));
    for (const Value& v : drain(*s.owner))
        for (const Value& r : items(key(v, "rows"))) EXPECT_EQ("avoidance:b0 X-", as_text(key(r, "name")));
    const ConstraintVariants both(s.owner->inputs(), {{0, "b0 X-"}, {0, "b0+b1 Z-"}}, nullptr);
    EXPECT_TRUE(json_eq(json(R"([[["b0 X-"], "b0 X-"], [["b0+b1 Z-"], "b0+b1 Z-"]])"), obstacle_items(both)));
}

TEST(EncounterTests, AChildOffersOnlyItsHitFace) {
    // The path's rows hold the rectangle generation chose (the program's own rows); a repair node offers only its face,
    // so each of its variants keeps every path row (or a tighter face row on the same bound) and chooses nothing else.
    auto row = [](std::int64_t t, const char* mode, const char* cmp, double rhs, const char* name) {
        return object({{"t1", integer_value(t)}, {"mode", text(mode)}, {"cmp", text(cmp)}, {"rhs", real(rhs)},
                       {"name", text(name)}});
    };
    auto rectangle = [&](double x0, double x1) {
        return array({row(2, "X", "GE", x0, "contact:region"), row(2, "X", "LE", x1, "contact:region"),
                      row(2, "Z", "GE", -.5, "contact:region"), row(2, "Z", "LE", .5, "contact:region")});
    };
    Array nested;  // one-sided bounds, each looser than the last
    for (double v : {-.5, .5, 1.5}) nested.push_back(array({row(2, "X", "LE", v, "contact:region")}));
    const Array touching{rectangle(-1.5, -.5), rectangle(-.5, .5)};  // as two tops meeting at a line
    const Array disjoint{rectangle(-1.5, -.7), rectangle(-.3, .5)};
    auto held = [](const Array& rows, const Value& path_row) {
        const Object& p = fields(path_row);
        const double rhs = d(at(p, "rhs"));
        const bool lower = as_text(at(p, "cmp")) == "GE";
        for (const Value& r : rows) {
            const Object& o = fields(r);
            if (json_equal(at(o, "t1"), at(p, "t1")) && json_equal(at(o, "mode"), at(p, "mode")) &&
                json_equal(at(o, "cmp"), at(p, "cmp")))
                return lower ? d(at(o, "rhs")) >= rhs : d(at(o, "rhs")) <= rhs;
        }
        return false;
    };
    Args a;
    a.obstacles = Obstacles{};
    Source s = source(a);
    for (const Array& options : {nested, touching, disjoint}) {
        std::size_t child_variants = 0;
        for (const Value& rectangle_rows : options) {
            const Array fixed = items(rectangle_rows);
            const std::unique_ptr<ConstraintVariants> child =
                s.owner->child({0, "b0 X-"}, constraint_rows_from_value(array(fixed)), {}, *s.owner->inputs().reference,
                               nullptr);
            for (const Value& i : owner_items(*child)) EXPECT_TRUE(has(i, "faces"));
            for (const Value& v : drain(*child)) {
                ++child_variants;
                const Array rows = items(key(v, "rows"));
                for (const Value& f : fixed) EXPECT_TRUE(held(rows, f)) << dumps(f, false, false);
                for (const Value& choice : items(key(v, "branchChoices"))) EXPECT_TRUE(has(choice, "faces"));
            }
        }
        EXPECT_GT(child_variants, 0u);
    }
}

TEST(EncounterTests, ARowTheEnvelopesWereConditionedOnIsImplied) {
    // Conditioning widens a row's bound by kRowWidening; the row itself, and any looser one, still counts as implied.
    const std::vector<ConstraintRow> rows = constraint_rows_from_value(
        array({ge_row(2, "X", -1.5),
               object({{"t1", integer_value(2)}, {"mode", text("X")}, {"cmp", text("LE")}, {"rhs", real(-.5)}})}));
    auto le = [](double rhs) {
        return constraint_rows_from_value(
            array({object({{"t1", integer_value(2)}, {"mode", text("X")}, {"cmp", text("LE")}, {"rhs", real(rhs)}})}));
    };
    const Source s = source(Args{});
    Envelopes without_model = s.envelopes;
    without_model.model.reset();
    for (const Envelopes& base : {s.envelopes, without_model}) {
        const Envelopes conditioned = condition_envelopes(base, rows).envelopes;
        EXPECT_TRUE(rows_entailed(conditioned, {}, rows));
        EXPECT_FALSE(rows_entailed(conditioned, {}, le(-.6)));
        EXPECT_TRUE(rows_entailed(conditioned, {}, le(.5)));
    }
}

TEST(EncounterTests, AMoveBuildsSidesAroundTheCoverItCanReach) {
    // Two touching solids whose Z- faces merge into one face of both; the second solid's part lies beyond two ticks of
    // travel. Each move's sides are built around the part of the face the player can reach then: its -x end is offered,
    // and no side past the far solid's +x end (x >= 4.3).
    Args a;
    a.n = 2;
    a.boxes = {{0., 0., -.2, 3., 3., .2}, {3., 0., -.2, 4., 3., 2.}};
    a.position = {-1., -1.};
    a.magnitude = 1.;
    a.friction = 0.;
    a.obstacles = Obstacles{{0, "b0+b1 Z-"}};
    Source s = source(a);
    const Value item = to_value(s.owner->prepare_item(clustered_item(*s.owner)));
    bool low_end = false;
    for (const Value& p : items(key(item, "phases")))
        for (const auto& [index, rows] : fields(key(p, "options"))) {  // keyed by side index strings
            const Value& side = items(key(item, "sides")).at(std::stoul(index));
            for (const Value& b : items(key(side, "bounds"))) {
                const Value kind = array({key(b, "axis"), key(b, "direction")});
                low_end = low_end || (json_equal(kind, json(R"(["X", -1])")) && std::abs(d(key(b, "plane")) + .3) < 1e-6);
                EXPECT_FALSE(json_equal(kind, json(R"(["X", 1])")) && d(key(b, "plane")) > 4.3 - 1e-6);
            }
        }
    EXPECT_TRUE(low_end);
}

TEST(EncounterTests, FeetOnASupportThatClipsTheFaceAreAtItsHeight) {
    // A support flush in front of a tall block covers the block's Z- face up to the support's top (y = 6). A player
    // standing on the support moves into the tall block, so every move is at the face's height: no move is clear, and
    // staying back holds z in front of the face.
    Args a;
    a.boxes = {{0., 0., 0., 1., 20., 1.}, {0., 0., -1., 1., 6., 0.}};
    a.y = std::vector<double>(4, 6.);
    a.position = {.5, -.5};
    a.friction = 0.;
    a.obstacles = Obstacles{{0, "b0 Z-"}};
    Source s = source(a);
    const Value item = to_value(s.owner->prepare_item(clustered_item(*s.owner)));
    EXPECT_TRUE(json_eq(json("[]"), key(item, "verticalClear")));
    EXPECT_FALSE(items(key(item, "phases")).empty());
}

TEST(EncounterTests, TheEncounterDebugEventListsItsOptions) {
    // The box's X- face is hit. With the debug events on the variants are the same; the encounter event lists staying
    // back and corners, and each option popped is an option event.
    Args a;
    Source plain = source(a);
    const std::vector<Value> expected = drain(*plain.owner);
    std::vector<Value> events;
    a.debug = [&events](const char* kind, Object fields) {
        fields.emplace_back("kind", text(kind));
        events.push_back(object(std::move(fields)));
    };
    Source s = source(a);
    const std::vector<Value> variants = drain(*s.owner);
    ASSERT_EQ(expected.size(), variants.size());
    for (std::size_t i = 0; i < variants.size(); ++i) EXPECT_TRUE(json_eq(expected[i], variants[i]));
    std::vector<Value> encounters;
    std::set<std::string> fates, kinds;
    for (const Value& e : events) {
        if (as_text(key(e, "kind")) == "encounter") encounters.push_back(e);
        if (as_text(key(e, "kind")) == "option") fates.insert(as_text(key(e, "fate")));
    }
    ASSERT_EQ(1u, encounters.size());
    const Value& e = encounters[0];
    EXPECT_TRUE(json_eq(json(R"(["b0 X-"])"), key(e, "faces")));
    EXPECT_TRUE(json_eq(json("[1, 8]"), key(e, "run")));  // tick 0 phase X (the hit's) to the last move, tick 2 phase Z
    for (const Value& o : items(key(e, "options"))) kinds.insert(as_text(key(o, "kind")));
    EXPECT_TRUE(kinds.count("stay_back"));
    EXPECT_TRUE(kinds.count("corner"));
    EXPECT_TRUE(fates.count("offered"));
}

// Landing contacts at height 1, each at an input offset on a named face, its rectangle held by its own rows as
// generation writes them.
VariantProfile landings(const std::vector<std::tuple<std::int64_t, std::string, Region>>& contacts) {
    Array events;
    VariantProfile out;
    for (const auto& [offset, face, rectangle] : contacts) {
        events.push_back(object({{"axis", text("Y")}, {"direction", integer_value(-1)}, {"offset", integer_value(offset)},
                                 {"role", text("landing")}, {"face", text(face)}, {"plane", real(1.)}}));
        for (ConstraintRow& r : finite_rows(1, rectangle, offset)) out.position_constraints.push_back(std::move(r));
    }
    out.contact_events = codec::from_value<std::vector<ContactEvent>>(array(events), "contactEvents");
    return out;
}

TEST(EncounterTests, TheLandingsRectangleSetsTheSwitchWindow) {
    // The landing at state 2 is on a rectangle in front of the face or one past it, each its own program (generation
    // fixed it; the repair only reads it): in front, the switch window is the next stretch (forward only); past it, the
    // hit's own, whatever the reference path.
    const Region past{-.3, -1., .5, 1.}, front{-2., -1., -.5, 1.};
    const Obstacle hit{0, "b0 X-", 0, {-.3, 1., 0.}};
    std::vector<Point> path(6, Point{-1., 0.});
    path[2] = {0., 0.};
    const auto window = [&](const Region& landing) {
        Args a;
        a.n = 5;
        a.magnitude = .5;
        a.friction = 0.;
        a.obstacles = Obstacles{hit};
        a.profile = landings({{1, "first", {landing}}, {3, "next", {front}}});
        a.reference = std::vector<Point>(6, Point{-1., 0.});
        Source s = source(a);
        // A repair node measures against the path that hit it.
        const std::unique_ptr<ConstraintVariants> node = s.owner->child(hit, {}, {}, path, nullptr);
        EXPECT_EQ(path, *node->inputs().reference);
        const Value item = to_value(node->prepare_item(clustered_item(*node)));
        return std::make_pair(is_truthy(key(item, "forward")), dumps(key(item, "window"), false, false));
    };
    EXPECT_EQ(std::make_pair(true, std::string("[2, 3]")), window(front));
    EXPECT_EQ(std::make_pair(false, std::string("[0, 1]")), window(past));
}

TEST(EncounterTests, ARepairNodeKeepsTheProgramsTurnedSidesUnderItsPaths) {
    // The program's kept corners turned onto b0 X+; the node's path turned onto b0 Z-: both count.
    Args a;
    a.turned = {{"b0 Z+", "b0 X+"}};
    Source s = source(a);
    const std::unique_ptr<ConstraintVariants> node =
        s.owner->child(s.owner->obstacle_key("b0 X-", 0, {}), {}, {{"b0 X-", "b0 Z-"}}, *s.owner->inputs().reference,
                       nullptr);
    EXPECT_EQ((std::vector<TurnedSide>{{"b0 Z+", "b0 X+"}, {"b0 X-", "b0 Z-"}}), node->inputs().turned);
}

TEST(EncounterTests, AHitTopFaceHasNoStayBack) {
    Args a;
    a.obstacles = Obstacles{{0, "b0"}};
    Source s = source(a);
    const Value item = to_value(s.owner->prepare_item(clustered_item(*s.owner)));
    EXPECT_EQ(nullptr, get(fields(item), "stayBack"));
}

// Every option of a generator's one hit face, from its prepared item.
std::vector<Value> options_of(ConstraintVariants& owner) {
    const VariantItem item = owner.prepare_item(clustered_item(owner));
    std::vector<Value> out;
    VariantCursor cursor;
    while (std::optional<VariantOption> option = owner.option(item, cursor)) out.push_back(codec::encode(*option));
    return out;
}
std::vector<Value> options_of(Source& s) { return options_of(*s.owner); }

// The options of a hit on an X- face: the states stay back holds (none: no stay back) and the corners in the order they
// are offered, each as its opening, its tick and its bounds along the face ("low t2 z<=2.7", "gap0 t1 1.3<=z<=2.7",
// "high t3 z>=4.3"; "low" and "high" are the face's ends).
struct Offered {
    std::optional<std::set<std::int64_t>> stay_back;
    std::vector<std::string> past;
    std::set<std::string> corners() const { return {past.begin(), past.end()}; }
    std::set<std::string> openings() const {  // without their ticks and bounds
        std::set<std::string> out;
        for (const std::string& p : past) out.insert(p.substr(0, p.find(' ')));
        return out;
    }
};

Offered offered(Args a, const char* face, std::int64_t tick, const std::array<double, 3>& position) {
    a.obstacles = Obstacles{{0, face, tick, position}};
    Source s = source(a);
    Offered out;
    for (const Value& option : options_of(s)) {
        if (!has(option, "family")) {
            out.stay_back.emplace();
            for (const Value& r : items(key(option, "rows"))) out.stay_back->insert(as_int(key(r, "t1")));
            continue;
        }
        std::string lo, hi;
        for (const Value& r : items(key(option, "rows"))) {
            if (as_text(key(r, "mode")) != "Z") continue;
            char bound[32];
            std::snprintf(bound, sizeof bound, "%.1f", d(key(r, "rhs")));
            (as_text(key(r, "cmp")) == "GE" ? lo : hi) = bound;
        }
        const Value& family = key(option, "family");
        const std::int64_t direction = as_int(key(family, "direction"));
        out.past.push_back((direction < 0   ? "low"
                            : direction > 0 ? "high"
                                            : "gap" + std::to_string(as_int(key(family, "ordinal")))) +
                           " t" + std::to_string(as_int(items(key(option, "switches")).at(0))) +
                           (lo.empty() ? " z<=" + hi : hi.empty() ? " z>=" + lo : " " + lo + "<=z<=" + hi));
    }
    return out;
}

// `a` with the player's `mode` coordinate held in [lo, hi] at `state` (lo only without hi).
void hold(Args& a, std::int64_t state, const char* mode, double lo, std::optional<double> hi = std::nullopt) {
    const auto row = [&](const char* cmp, double rhs) {
        a.walls.push_back(object({{"t1", integer_value(state)}, {"mode", text(mode)}, {"cmp", text(cmp)}, {"rhs", real(rhs)}}));
    };
    row("GE", lo);
    if (hi) row("LE", *hi);
}

// The wall "b1+b2+b3+b4 X-" beside a player on b0 (top 1.0), which stands flush in front of tall b1. Overhead b2 (feet
// above 0.7), floor b3 (top 0.5) and tall b4 (z 2.7-4.3) carry it on. Below b0's top it starts at z -0.7, closed: b0
// hides b1's part; from b0's top up it starts at -2.3. The player runs off b0 toward +z, falls under b2 and lands on b3:
// moves 0 and 1 are at b2's height, move 2 (feet 0.54) is under it, with only b4 left of the wall.
constexpr const char* kWall = "b1+b2+b3+b4 X-";
Args off_a_top_under_a_block() {
    Args a;
    a.n = 5;
    a.friction = 0.;
    a.position = {-.6, -.75};
    a.boxes = {{-1., 0., -2., 0., 1., -1.}, {0., 0., -2., 1., 3., -1.}, {0., 2.5, -1., 1., 4., 3.},
               {0., 0., -1., 1., .5, 3.},   {0., 0., 3., 1., 3., 4.}};
    a.y = std::vector<double>{1., .92, .77, .54, .5, .5};
    return a;
}

TEST(EncounterTests, RunningOffATopUnderABlockStaysBackOrGoesPastOnceClear) {
    // The player must be over b3, past the plane, from state 4. Staying back holds the ends of moves 0 and 1 and
    // nothing after: from move 2 the wall is not beside the player, though b4 is at its height. The one way past is the
    // wall's low end where it is open (z <= 2.7), at move 2 or 3; at moves 0 and 1 that end is closed.
    Args a = off_a_top_under_a_block();
    for (const auto& [t, lo, hi] :
         {std::tuple{1, -.65, -.5}, {2, -.4, -.2}, {3, 0., .2}, {4, .4, .6}, {5, .8, 1.}})
        hold(a, t, "Z", lo, hi);
    for (const std::int64_t t : {4, 5}) hold(a, t, "X", 0.);
    const Offered o = offered(a, kWall, 0, {-.3, .92, -.65});
    ASSERT_TRUE(o.stay_back);
    ASSERT_FALSE(o.stay_back->empty());
    EXPECT_EQ(2, *o.stay_back->rbegin());
    EXPECT_EQ((std::set<std::string>{"low t2 z<=2.7", "low t3 z<=2.7"}), o.corners());
}

TEST(EncounterTests, NoOptionWhereTheOnlyEndInReachIsClosed) {
    // The same wall at b2's height throughout, the player beside it and past its plane from state 3: it cannot stay back,
    // and the only end in reach is hidden by b0.
    Args a = off_a_top_under_a_block();
    a.y = std::vector<double>(6, .92);
    for (std::int64_t t = 1; t <= 5; ++t) hold(a, t, "Z", -.6, .2);
    for (std::int64_t t = 3; t <= 5; ++t) hold(a, t, "X", 0.);
    const Offered o = offered(a, kWall, 0, {-.3, .92, -.5});
    EXPECT_FALSE(o.stay_back);
    EXPECT_TRUE(o.past.empty());
}

TEST(EncounterTests, BeingPastThePlaneIsJudgedBesideTheFace) {
    // One wall (z -0.3 to 3.3), the player at its low end and past its plane from state 3. Wholly beyond the end then, it
    // is not beside the wall: staying back holds the moves before. Partly beside it (z -0.6 to 0), it cannot stay back;
    // going past the low end remains.
    for (const bool beside : {false, true}) {
        SCOPED_TRACE(beside);
        Args a;
        a.n = 4;
        a.friction = 0.;
        a.boxes = {{0., 0., 0., 1., 3., 3.}};
        a.position = {-.6, -.2};
        hold(a, 1, "Z", -.5, -.1);
        hold(a, 2, "Z", -.8, -.6);
        for (const std::int64_t t : {3, 4}) {
            hold(a, t, "Z", beside ? -.6 : -.8, beside ? 0. : -.6);
            hold(a, t, "X", 0.);
        }
        const Offered o = offered(a, "b0 X-", 0, {-.3, 1., -.2});
        EXPECT_EQ(!beside, o.stay_back.has_value());
        EXPECT_EQ((std::set<std::string>{"low"}), o.openings());
    }
}

TEST(EncounterTests, ALedgeBesideAPillarIsPassedThroughItsOpening) {
    // A low ledge (b0, top 0.5) and a tall pillar (b1, z -0.5 to 0.5) share one X- face. The player hits the ledge at z -1
    // with feet at 0, then rises above it from move 1: there the face's low end is the pillar's, over the hit. Staying
    // back holds the face while the pillar can be reached, and is gone when the player must be past it beside the pillar.
    Args a;
    a.n = 4;
    a.boxes = {{0., 0., -1.5, 1., .5, -.2}, {0., 0., -.2, 1., 3., .2}};
    a.position = {-1., -1.};
    a.y = std::vector<double>{0., 0., 1., 1., 1.};
    const std::array<double, 3> hit{-.3, 0., -1.};
    const Offered free = offered(a, "b0+b1 X-", 0, hit);
    ASSERT_TRUE(free.stay_back);
    EXPECT_EQ((std::set<std::int64_t>{0, 1, 2, 3, 4}), *free.stay_back);
    hold(a, 4, "X", 0.);
    const Offered past = offered(a, "b0+b1 X-", 0, hit);
    EXPECT_FALSE(past.stay_back);
    for (const Offered* o : {&free, &past})
        for (const char* corner : {"low t1 z<=-0.5", "low t2 z<=-0.5", "low t3 z<=-0.5"})
            EXPECT_TRUE(o->corners().count(corner)) << corner;
}

// The blocks of one X- face, each at x 0-1 from z0 to z1 and from `bottom` to `top`. The player starts in front of it at
// `z`, with the feet at `y` and room to reach the openings around it within a few ticks.
struct Pillar {
    double z0, z1, top, bottom = 0.;
};
Args pillars(const std::vector<Pillar>& row, std::vector<double> y, double z) {
    Args a;
    a.friction = 0.;
    a.magnitude = 3.;
    a.position = {-.6, z};
    a.n = static_cast<int>(y.size()) - 1;
    a.y = std::move(y);
    a.boxes.clear();
    for (const Pillar& p : row) a.boxes.push_back({0., p.bottom, p.z0, 1., p.top, p.z1});
    return a;
}

TEST(EncounterTests, OpeningsAreNamedByTheirPlaceNotByTheHit) {
    // Tall b0, b2, b3 over low b1: gaps at z 1.3-3.2 and 4.8-6.7. Hit on the middle pillar, on the low one, or over a gap
    // (from below it), the openings are the same: the face's two ends and its two gaps, low to high.
    const std::vector<Pillar> row{{0., 1., 6.}, {1., 7., .5}, {3.5, 4.5, 6.}, {7., 8., 6.}};
    const std::set<std::string> expected{"low t2 z<=-0.3", "gap0 t2 1.3<=z<=3.2", "gap1 t2 4.8<=z<=6.7", "high t2 z>=8.3"};
    for (const double z : {.5, 2., 4.}) {
        SCOPED_TRACE(z);
        Args a = pillars(row, {.4, .4, 1., 1., 1.}, z);
        a.magnitude = 5.;  // every opening is within two moves of each start
        const std::set<std::string> all = offered(a, "b0+b1+b2+b3 X-", 0, {-.3, .4, z}).corners();
        for (const std::string& corner : expected) EXPECT_TRUE(all.count(corner)) << corner;
    }
}

TEST(EncounterTests, AGapKeepsItsNumberWhileItOverlaps) {
    // From move 2 the player is above b2 and the gap is wider: still the same gap.
    const std::vector<Pillar> row{{0., 1., 6.}, {1., 3., .5}, {2.5, 3., 2.}, {3., 4., 6.}};
    const std::set<std::string> all = offered(pillars(row, {1., 1., 1., 2.5, 2.5}, .5), "b0+b1+b2+b3 X-", 0, {-.3, 1., .5}).corners();
    for (const char* corner : {"gap0 t1 1.3<=z<=2.2", "gap0 t2 1.3<=z<=2.7", "gap0 t3 1.3<=z<=2.7"})
        EXPECT_TRUE(all.count(corner)) << corner;
}

TEST(EncounterTests, AnotherGapIsAnotherFamily) {
    // From move 2 the player is at the height of overhead b4, which fills the near gap (z 1.3-3.2): the far one (4.8-6.7)
    // does not take its place.
    const std::vector<Pillar> row{{0., 1., 6.}, {1., 7., .5}, {3.5, 4.5, 6.}, {7., 8., 6.}, {1., 3.5, 6., 4.}};
    const Offered o = offered(pillars(row, {1., 1., 1., 2.5, 2.5, 2.5}, .5), "b0+b1+b2+b3+b4 X-", 0, {-.3, 1., .5});
    std::map<std::string, std::set<std::string>> bounds;  // opening -> its bounds along the face, over its ticks
    for (const std::string& p : o.past) bounds[p.substr(0, p.find(' '))].insert(p.substr(p.rfind(' ') + 1));
    EXPECT_EQ((std::map<std::string, std::set<std::string>>{{"low", {"z<=-0.3"}},
                                                            {"gap0", {"1.3<=z<=3.2"}},
                                                            {"gap1", {"4.8<=z<=6.7"}},
                                                            {"high", {"z>=8.3"}}}),
              bounds);
}

TEST(EncounterTests, MergedGapsAreANewFamily) {
    // Two gaps beside b2 (top 2.0) below its top, one over it from move 2: a third family, and no opening is lost.
    const std::vector<Pillar> row{{0., 1., 6.}, {1., 7., .5}, {3.5, 4.5, 2.}, {7., 8., 6.}};
    const std::set<std::string> all =
        offered(pillars(row, {1., 1., 1., 2.5, 2.5, 2.5}, 4.), "b0+b1+b2+b3 X-", 1, {-.3, 1., 4.}).corners();
    for (const char* corner : {"gap0 t1 1.3<=z<=3.2", "gap1 t1 4.8<=z<=6.7", "gap2 t2 1.3<=z<=6.7", "gap2 t3 1.3<=z<=6.7"})
        EXPECT_TRUE(all.count(corner)) << corner;
}

TEST(EncounterTests, AnOpeningOnlyBeforeTheHitClimbsBack) {
    // The gap over b1 (top 1.0) is there on moves 1 and 2; the player then falls below b1's top and hits the wall on move
    // 4. The gap's climb starts at its latest move, 2, and may step back; the ends start at the hit.
    Args a = pillars({{0., 1., 6.}, {1., 3., 1.}, {3., 4., 6.}}, {1.4, 1.4, 1.4, 1.4, .9, .5, .5}, .5);
    a.obstacles = Obstacles{{0, "b0+b1+b2 X-", 4, {-.3, .5, .5}}};
    Source s = source(a);
    std::vector<std::int64_t> ticks;
    for (const Value& option : options_of(s)) {
        if (!has(option, "family") || as_int(key(key(option, "family"), "direction")) != 0) continue;
        ticks.push_back(as_int(items(key(option, "switches")).at(0)));
        EXPECT_FALSE(is_truthy(key(option, "forward")));
    }
    EXPECT_EQ((std::vector<std::int64_t>{2, 1}), ticks);
}

TEST(EncounterTests, AnOpeningThePlayerDropsIntoIsOffered) {
    // The player falls from above the wall in line with its gap (z 1.3-2.7), at the wall's height from move 2. The gap is
    // offered from there on, one family.
    Args a = pillars({{0., 1., 2.}, {1., 3., .5}, {3., 4., 2.}}, {3., 3., 2.5, 1., 1., 1.}, 2.);
    for (const std::int64_t t : {1, 2, 3}) hold(a, t, "Z", 1.8, 2.2);
    std::set<std::string> gaps;
    for (const std::string& p : offered(a, "b0+b1+b2 X-", 4, {-.3, 1., 2.8}).past)
        if (p.rfind("gap", 0) == 0) gaps.insert(p);
    EXPECT_EQ((std::set<std::string>{"gap0 t2 1.3<=z<=2.7", "gap0 t3 1.3<=z<=2.7", "gap0 t4 1.3<=z<=2.7"}), gaps);
}

// Each variant's passages as their side keys, by family.
std::map<std::string, std::set<std::string>> families_of(const std::vector<Value>& variants) {
    std::map<std::string, std::set<std::string>> out;
    for (const Value& v : variants) {
        Array keys;
        for (const Value& p : items(key(v, "selectedPassages")))
            for (const Value& f : items(key(p, "faces"))) keys.push_back(key(f, "key"));
        out[as_text(key(v, "family"))].insert(dumps(array(keys), false, false));
    }
    return out;
}

TEST(EncounterTests, AHitFaceGoesAwayOrPastOneCorner) {
    // The box's X- face (x = -0.3) is hit, the player in front of it on flat ground. Going away keeps x <= -0.3 on
    // every move. Going past an end constrains one position only, where an x move starts: x <= -0.3 and past the end
    // (z <= -0.5 or z >= 0.5), both at the same tick. The families are going away and the two ends, each end climbed
    // over several corner ticks.
    Args a;
    a.n = 4;
    a.friction = 0.;
    Source s = source(a);
    std::set<std::string> ends;
    for (const Value& option : options_of(s)) {
        const Array& rows = items(key(option, "rows"));
        if (!has(option, "family")) {  // staying back
            for (const Value& r : rows) EXPECT_TRUE(json_eq(json(R"(["X", "LE"])"), array({key(r, "mode"), key(r, "cmp")})));
            continue;
        }
        ASSERT_EQ(2u, rows.size());
        const Value& face = as_text(key(rows[0], "mode")) == "X" ? rows[0] : rows[1];
        const Value& end = as_text(key(rows[0], "mode")) == "X" ? rows[1] : rows[0];
        EXPECT_TRUE(json_eq(json(R"(["X", "LE"])"), array({key(face, "mode"), key(face, "cmp")})));
        EXPECT_EQ("Z", as_text(key(end, "mode")));
        EXPECT_TRUE(json_eq(key(face, "t1"), key(end, "t1")));
        ends.insert(as_text(key(end, "cmp")));
        // The corner turns onto the box's own side past that end (Z- or Z+).
        const bool low = as_text(key(end, "cmp")) == "LE";
        EXPECT_TRUE(json_eq(array({object({{"corner", text("b0 X-")}, {"face", text(low ? "b0 Z-" : "b0 Z+")}})}),
                            key(option, "turned")));
    }
    EXPECT_EQ((std::set<std::string>{"GE", "LE"}), ends);
    const std::vector<Value> variants = drain(*s.owner);
    const auto families = families_of(variants);
    EXPECT_EQ(3u, families.size());
    std::map<std::string, std::set<std::string>> ticks;  // corner families' corner ticks
    for (const Value& v : variants)
        if (!items(key(v, "switches")).empty()) ticks[as_text(key(v, "family"))].insert(dumps(key(v, "switches"), false, false));
    ASSERT_EQ(2u, ticks.size());
    for (const auto& [_, at] : ticks) EXPECT_GT(at.size(), 1u);
}

TEST(EncounterTests, AGoingPastCornerSitsOnEachMoveStartingPastTheFacesEnd) {
    // In front of the box's X- face, the player runs +z past its z+ end (0.5): z is 0.2-0.3 at state 1 and 0.6-0.7 at
    // state 2. A corner only has to get past the real end: tick 2's x move, the first one starting past it, holds one,
    // and so does tick 3's, though the player was already past the end before it; tick 1 cannot reach the end.
    Args a;
    a.n = 4;
    for (const auto& [t, lo, hi] : {std::tuple{1, .2, .3}, {2, .6, .7}, {3, 1., 1.1}, {4, 1.4, 1.5}}) {
        a.walls.push_back(object({{"t1", integer_value(t)}, {"mode", text("Z")}, {"cmp", text("GE")}, {"rhs", real(lo)}}));
        a.walls.push_back(object({{"t1", integer_value(t)}, {"mode", text("Z")}, {"cmp", text("LE")}, {"rhs", real(hi)}}));
    }
    Source s = source(a);
    std::vector<std::int64_t> ticks;
    for (const Value& option : options_of(s)) {
        if (!has(option, "family") || as_text(key(key(option, "family"), "kind")) != "corner") continue;
        for (const Value& r : items(key(option, "rows")))
            if (as_text(key(r, "mode")) == "Z") EXPECT_EQ("GE", as_text(key(r, "cmp")));
        ticks.push_back(as_int(items(key(option, "switches")).at(0)));
    }
    EXPECT_EQ((std::vector<std::int64_t>{2, 3}), ticks);
}

TEST(EncounterTests, ARunTickPastALowXFaceHoldsItsEndWhereItEnds) {
    // Runs at the box's X- face, the third tick into it. Past a box at most a step up, with room to step up, a run tick's
    // corner holds z where the tick ends, as a Z face's does; else where it starts.
    const Box6 low{0., 1., -.2, 1., 1.5, .2}, high{0., 1., -.2, 1., 1.7, .2}, ceiling{.05, 2.9, -.2, 1., 3.5, .2};
    const auto later = [](std::vector<Box6> boxes, bool runs) {  // how much later than its x a corner on that tick holds z
        Args a;
        a.n = 4;
        a.friction = 0.;
        a.boxes = std::move(boxes);
        a.position = {-1.4, 0.};
        a.reference = std::vector<Point>{{-1.4, 0.}, {-1., 0.}, {-.6, 0.}, {-.2, 0.}, {.2, 0.}};
        a.obstacles = Obstacles{{runs ? 1 : 0, "b0 X-", 2}};
        if (runs) {
            a.profile.grounded.assign(5, true);
            for (std::int64_t t = 0; t < 4; ++t) {
                ContactEvent floor;
                floor.axis = Axis::y, floor.direction = -1, floor.offset = t, floor.plane = 1., floor.role = ContactRole::landing;
                floor.face = "floor";
                a.profile.contact_events.push_back(floor);
            }
        }
        Source s = source(a);
        std::set<std::int64_t> out;
        for (const Value& option : options_of(s)) {
            if (!has(option, "family") || as_int(items(key(option, "switches")).at(0)) != 2) continue;
            std::map<std::string, std::int64_t> at;
            for (const Value& r : items(key(option, "rows"))) at[as_text(key(r, "mode"))] = as_int(key(r, "t1"));
            out.insert(at.at("Z") - at.at("X"));
        }
        return out;
    };
    EXPECT_EQ(std::set<std::int64_t>{1}, later({low}, true));
    EXPECT_EQ(std::set<std::int64_t>{0}, later({low}, false));           // no run tick
    EXPECT_EQ(std::set<std::int64_t>{0}, later({high}, true));           // no step up
    EXPECT_EQ(std::set<std::int64_t>{0}, later({low, ceiling}, true));   // no room for one
}

TEST(EncounterTests, AZFacingCornerUsesTheNextXPosition) {
    // The box's Z- face is hit from in front of it. A z move at tick k starts at z of position k and x of position k+1
    // (x moves first), so a corner holds z at k in front of the face and x at k+1 past an end.
    Args a;
    a.n = 4;
    a.position = {.5, -1.};
    a.friction = 0.;
    a.obstacles = Obstacles{{0, "b0 Z-"}};
    Source s = source(a);
    std::int64_t corners = 0;
    for (const Value& option : options_of(s)) {
        if (!has(option, "family")) continue;  // staying back
        const Array& rows = items(key(option, "rows"));
        ASSERT_EQ(2u, rows.size());
        const Value& face = as_text(key(rows[0], "mode")) == "Z" ? rows[0] : rows[1];
        const Value& end = as_text(key(rows[0], "mode")) == "Z" ? rows[1] : rows[0];
        EXPECT_EQ("LE", as_text(key(face, "cmp")));
        EXPECT_EQ("X", as_text(key(end, "mode")));
        EXPECT_EQ(as_int(key(face, "t1")) + 1, as_int(key(end, "t1")));
        ++corners;
    }
    EXPECT_GT(corners, 0);
}

TEST(EncounterTests, GoingPastAFaceThatRisesOutOfReachFollowsItsNearestEndInOneFamily) {
    // A tall box with a low one flush on its -x side; their Z- faces merge into one face, hit at tick 0 on the tall box's
    // part. The player rises above the low box mid-stretch: the way past the -x end is one family whose corner sits at
    // the nearest end at each tick's height, past the low box (x <= -1.3) while it is at the player's height and past
    // the tall box (x <= -0.3) once above it.
    Args a;
    a.n = 4;
    a.boxes = {{0., 0., 0., 1., 3., 1.}, {-1., 0., 0., 0., 1.5, 1.}};
    a.y = std::vector<double>{1., 1., 1., 2.5, 2.5};
    a.position = {-.5, -1.};
    a.magnitude = 2.;
    a.friction = 0.;
    a.obstacles = Obstacles{{0, "b0+b1 Z-", 0, {.5, 1., -.3}}};
    Source s = source(a);
    std::set<std::string> families, ends;  // of the corners past the -x end
    for (const Value& v : drain(*s.owner))
        for (const Value& p : items(key(v, "selectedPassages"))) {
            const Array& sides = items(key(p, "faces"));
            if (sides.size() != 2) continue;
            const Array& bound = items(items(key(sides[1], "key")).at(0));
            if (as_text(bound[0]) != "X" || as_int(bound[1]) != -1) continue;
            ends.insert(dumps(bound[2], false, false));
            families.insert(as_text(key(v, "family")));
        }
    EXPECT_EQ(2u, ends.size());
    EXPECT_EQ(1u, families.size());
}

TEST(EncounterTests, GoingOverIsStayingBack) {
    // The player, hit at tick 0, rises above the box during tick 2's y move and stays there, past the face's plane
    // from state 4. Staying back is one option holding x <= -0.3 only while the box is at the player's height (through
    // state 2, where tick 2's y move starts); above it, nothing, and being past the plane there does not drop it.
    Args a;
    a.n = 5;
    a.y = std::vector<double>{1., 1., 1., 4., 4., 4.};
    a.friction = 0.;
    for (const std::int64_t t : {4, 5})
        a.walls.push_back(object({{"t1", integer_value(t)}, {"mode", text("X")}, {"cmp", text("GE")}, {"rhs", real(0.)}}));
    Source s = source(a);
    std::int64_t stay = 0;
    for (const Value& option : options_of(s)) {
        if (has(option, "family")) {
            EXPECT_EQ("corner", as_text(key(key(option, "family"), "kind")));
            continue;
        }
        ++stay;
        const Array& rows = items(key(option, "rows"));
        EXPECT_FALSE(rows.empty());
        for (const Value& r : rows) {
            EXPECT_TRUE(json_eq(json(R"(["X", "LE"])"), array({key(r, "mode"), key(r, "cmp")})));
            EXPECT_LE(as_int(key(r, "t1")), 2);
        }
    }
    EXPECT_EQ(1, stay);
}

TEST(EncounterTests, BeingPastThePlaneAtTheFacesHeightLeavesNoStayBack) {
    // The player, hit at tick 0 at the box's height throughout, must be past the X- face's plane (x >= 0) from state 2:
    // tick 1's z move (after its x move, at state 2's x) lies wholly past it, so there is no staying back, only corners.
    Args a;
    a.n = 4;
    a.friction = 0.;
    for (const std::int64_t t : {2, 3, 4})
        a.walls.push_back(object({{"t1", integer_value(t)}, {"mode", text("X")}, {"cmp", text("GE")}, {"rhs", real(0.)}}));
    std::vector<Value> stops;
    a.debug = [&stops](const char* kind, Object fields) {
        if (std::string(kind) == "encounter")
            if (const Value* stop = get(fields, "stayBackStop")) stops.push_back(*stop);
    };
    Source s = source(a);
    const Value item = to_value(s.owner->prepare_item(clustered_item(*s.owner)));
    EXPECT_EQ(5, as_int(key(item, "pastAt")));  // tick 1 phase Z
    for (const Value& option : options_of(s)) EXPECT_TRUE(has(option, "family"));
    ASSERT_EQ(1u, stops.size());
    EXPECT_EQ("past", as_text(key(stops[0], "reason")));
}

// ---- the hit's run: stay back's rows and drop are judged only on the unbroken moves at the face's height around the
// hit. A low box (top 0.5) under a jump (feet 0, 0.3, 0.7, 0.9, 0.7, 0.3, 0) puts the face at the player's height on
// the take-off (tick 0 phase Y to tick 1 phase Y) and on the descent (tick 4 phase Y to tick 5 phase Z) only.
Args jump_over_low_box() {
    Args a;
    a.n = 6;
    a.y = std::vector<double>{0., .3, .7, .9, .7, .3, 0.};
    a.boxes = {{0., 0., -.2, 1., .5, .2}};
    a.friction = 0.;
    return a;
}

Value x_past_the_face(std::int64_t state) {  // x >= 0, wholly past the X- face's plane (-0.3)
    return object({{"t1", integer_value(state)}, {"mode", text("X")}, {"cmp", text("GE")}, {"rhs", real(0.)}});
}

// The run (its first and last move, `at` = 3 * tick + phase) and the states stay back's rows bind (none: no stay back).
struct StayBack {
    std::optional<std::array<std::int64_t, 2>> run;
    std::optional<std::set<std::int64_t>> states;
};
StayBack stay_back_of(Source& s) {
    StayBack out;
    const Value item = to_value(s.owner->prepare_item(clustered_item(*s.owner)));
    if (has(item, "run")) out.run = std::array<std::int64_t, 2>{as_int(items(key(item, "run"))[0]), as_int(items(key(item, "run"))[1])};
    for (const Value& option : options_of(s)) {
        if (has(option, "family")) continue;
        out.states.emplace();
        for (const Value& r : items(key(option, "rows"))) out.states->insert(as_int(key(r, "t1")));
    }
    return out;
}

TEST(EncounterTests, BeingPastThePlaneInAnotherRunKeepsStayingBack) {
    // Hit at tick 0 on the take-off, then over the box and wholly past its X- face's plane on the descent (x >= 0 from
    // state 4): the crossing is above the face, so stay back holds x <= -0.3 on the take-off only.
    Args a = jump_over_low_box();
    for (const std::int64_t t : {4, 5, 6}) a.walls.push_back(x_past_the_face(t));
    a.obstacles = Obstacles{{0, "b0 X-", 0, {-.3, .3, 0.}}};
    Source s = source(a);
    const StayBack stay = stay_back_of(s);
    EXPECT_EQ((std::array<std::int64_t, 2>{1, 3}), stay.run);  // tick 0 phase X to tick 1 phase Y
    ASSERT_TRUE(stay.states);
    ASSERT_FALSE(stay.states->empty());
    EXPECT_LE(*stay.states->rbegin(), 1);
    EXPECT_FALSE(has(to_value(s.owner->prepare_item(clustered_item(*s.owner))), "pastAt"));
}

TEST(EncounterTests, AHitOnTheWayDownStartsItsRunThere) {
    // From x -3 at 0.5 a tick the take-off cannot reach the X- face (plane -0.3); the descent can from tick 5 phase X,
    // where the hit is: the run and the rows are there.
    Args a = jump_over_low_box();
    a.position = {-3., 0.};
    a.magnitude = .5;
    a.obstacles = Obstacles{{0, "b0 X-", 5, {-.3, 0., 0.}}};
    Source s = source(a);
    const StayBack stay = stay_back_of(s);
    EXPECT_EQ((std::array<std::int64_t, 2>{16, 17}), stay.run);  // tick 5 phase X to tick 5 phase Z
    ASSERT_TRUE(stay.states);
    ASSERT_FALSE(stay.states->empty());
    EXPECT_GE(*stay.states->begin(), 5);
}

TEST(EncounterTests, StayingBackHoldsOnlyTheHitsRun) {
    // Both the take-off and the descent can reach the X- face; the hit is on the descent (tick 4): rows on the
    // descent's states only, none on the take-off's.
    Args a = jump_over_low_box();
    a.obstacles = Obstacles{{0, "b0 X-", 4, {-.3, .3, 0.}}};
    Source s = source(a);
    const StayBack stay = stay_back_of(s);
    EXPECT_EQ((std::array<std::int64_t, 2>{12, 17}), stay.run);  // tick 4 phase Y to tick 5 phase Z
    ASSERT_TRUE(stay.states);
    ASSERT_FALSE(stay.states->empty());
    EXPECT_GE(*stay.states->begin(), 4);
}

TEST(EncounterTests, BeingPastThePlaneInTheHitsRunLeavesNoStayBack) {
    // The hit on the descent (tick 4), and wholly past the plane at the face's height later in the same run (x >= 0 at
    // state 6, tick 5 phase Z): no stay back.
    Args a = jump_over_low_box();
    a.walls.push_back(x_past_the_face(6));
    a.obstacles = Obstacles{{0, "b0 X-", 4, {-.3, .3, 0.}}};
    std::vector<Value> stops;
    a.debug = [&stops](const char* kind, Object fields) {
        if (std::string(kind) == "encounter")
            if (const Value* stop = get(fields, "stayBackStop")) stops.push_back(*stop);
    };
    Source s = source(a);
    const StayBack stay = stay_back_of(s);
    EXPECT_EQ((std::array<std::int64_t, 2>{12, 17}), stay.run);
    EXPECT_FALSE(stay.states);
    ASSERT_FALSE(stops.empty());
    EXPECT_EQ("past", as_text(key(stops[0], "reason")));
}

// The hit on the descent at tick 4, a stepping case's input: a case's tick is scanned like any other, so tick 4's moves
// hold rows too (an X face: tick 4 reads states 4 and 5, tick 5 reads 5 and 6).
Args hit_at_a_case_tick(bool with_case) {
    Args a = jump_over_low_box();
    if (with_case) {
        CaseEvent step;
        step.input = 4;
        a.profile.case_events = {step};
    }
    a.obstacles = Obstacles{{0, "b0 X-", 4, {-.3, .3, 0.}}};
    return a;
}

TEST(EncounterTests, ACaseTickCarriesStayBacksRows) {
    Source s = source(hit_at_a_case_tick(true));
    const StayBack stay = stay_back_of(s);
    EXPECT_EQ((std::array<std::int64_t, 2>{12, 17}), stay.run);
    ASSERT_TRUE(stay.states);
    EXPECT_EQ((std::set<std::int64_t>{4, 5, 6}), *stay.states);
}

TEST(EncounterTests, ACaseTickPreparesLikeAnyOtherTick) {
    // A bare case event (no face, no rows) changes no standing and no switch window here (one stretch, [0, 6)), so the
    // prepared item is the same with and without it.
    Source with = source(hit_at_a_case_tick(true)), without = source(hit_at_a_case_tick(false));
    const Value a = to_value(with.owner->prepare_item(clustered_item(*with.owner)));
    const Value b = to_value(without.owner->prepare_item(clustered_item(*without.owner)));
    EXPECT_TRUE(json_eq(a, b));
}

TEST(EncounterTests, ALandingInFrontKeepsStayingBackThroughTheNextJump) {
    // The wall's X- face hit at tick 1 by a jump that lands in front of it at state 2: the corners move to the next jump
    // ([2, 5)), and staying back holds x <= -0.3 on both the hit's jump and the next one.
    Args a;
    a.n = 5;
    a.magnitude = .5;
    a.friction = 0.;
    a.profile = landing_on(Box6{-2.5, -1., -1., -.6, 0., 1.}, 1);
    a.obstacles = Obstacles{{0, "b0 X-", 1, {-.3, 1., 0.}}};
    Source s = source(a);
    std::set<std::int64_t> states;
    for (const Value& option : options_of(s))
        if (!has(option, "family"))
            for (const Value& r : items(key(option, "rows"))) states.insert(as_int(key(r, "t1")));
    ASSERT_FALSE(states.empty());
    EXPECT_LE(*states.begin(), 2);  // the hit's jump: its moves end by state 2
    EXPECT_GE(*states.rbegin(), 3);  // the next jump
}

TEST(EncounterTests, TheLandingEndingTheHitsJumpPicksTheSwitchWindow) {
    // The wall's X- face (plane -0.3) hit by a jump that lands at tick 1 (stretches [0, 2) and [2, 5)). A landing in
    // front of the face moves the ways past to the next jump, from the landing tick + 1 (an x-facing face), climbing
    // forward; a landing beyond it keeps them on the hit's jump from the hit tick both ways; with no landing ending
    // the stretch, the hit's stretch is the whole horizon.
    struct Case {
        std::optional<Box6> support;
        std::int64_t hit, lo, hi, start;
        bool forward;
    };
    for (const Case& c : std::vector<Case>{{Box6{-2.5, -1., -1., -.6, 0., 1.}, 1, 2, 4, 2, true},
                                           {Box6{1.5, -1., -1., 2.5, 0., 1.}, 1, 0, 1, 1, false},
                                           {std::nullopt, 1, 0, 4, 1, false}}) {
        Args a;
        a.n = 5;
        a.magnitude = .5;
        a.friction = 0.;
        if (c.support) a.profile = landing_on(*c.support, 1);
        a.obstacles = Obstacles{{0, "b0 X-", c.hit, {-.3, 1., 0.}}};
        SCOPED_TRACE(c.lo);
        Source s = source(a);
        const Value item = to_value(s.owner->prepare_item(clustered_item(*s.owner)));
        EXPECT_TRUE(json_eq(array({integer_value(c.lo), integer_value(c.hi)}), key(item, "window")));
        EXPECT_EQ(c.start, as_int(key(item, "start")));
        EXPECT_EQ(c.forward, is_truthy(key(item, "forward")));
        for (const Value& option : options_of(s)) {
            if (!has(option, "family")) continue;
            const std::int64_t tick = as_int(items(key(option, "switches")).at(0));
            EXPECT_LE(c.lo, tick);
            EXPECT_LE(tick, c.hi);
            if (c.forward) EXPECT_TRUE(is_truthy(key(option, "forward")));
        }
    }
}

TEST(EncounterTests, ALandingStraddlingTheFaceOpensTheHitsJumpAndTheNextOne) {
    // The hit's jump lands at state 2 on a rectangle straddling the X- face's plane, and the next jump at state 4
    // (stretches [0, 2), [2, 4), [4, 5)): the switch window is the hit's jump and the next one, from the hit both ways.
    const Region straddling{-1., -1., .5, 1.}, front{-2., -1., -.5, 1.};
    Args a;
    a.n = 5;
    a.magnitude = .5;
    a.friction = 0.;
    a.profile = landings({{1, "first", {straddling}}, {3, "next", {front}}});
    a.obstacles = Obstacles{{0, "b0 X-", 1, {-.3, 1., 0.}}};
    Source s = source(a);
    const Value item = to_value(s.owner->prepare_item(clustered_item(*s.owner)));
    EXPECT_TRUE(json_eq(json("[0, 3]"), key(item, "window")));
    EXPECT_EQ(1, as_int(key(item, "start")));
    EXPECT_FALSE(is_truthy(key(item, "forward")));
}

TEST(EncounterTests, ADirectionWithNoCornerAtItsStartClimbsForwardFromItsFirstCorner) {
    // Hit at tick 0, where the player's z is the fixed start (0, inside the face's z extent): no corner there, so
    // each corner family starts at its first later corner, built first, and climbs forward only.
    Args a;
    a.n = 4;
    a.obstacles = Obstacles{{0, "b0 X-", 0, {-.3, 1., 0.}}};
    Source s = source(a);
    std::map<std::string, std::vector<std::int64_t>> corners;  // family -> its ticks in emission order
    for (const Value& option : options_of(s)) {
        if (!has(option, "family") || as_text(key(key(option, "family"), "kind")) != "corner") continue;
        EXPECT_TRUE(is_truthy(key(option, "forward")));
        corners[dumps(key(option, "family"), false, false)].push_back(as_int(items(key(option, "switches")).at(0)));
    }
    EXPECT_FALSE(corners.empty());
    for (const auto& [_, ticks] : corners) {
        EXPECT_LT(0, ticks.front());
        EXPECT_EQ(ticks.front(), *std::min_element(ticks.begin(), ticks.end()));
    }
}

TEST(EncounterTests, AHitTopFaceGoesPastOneSide) {
    // The player drops through the box's top plane during tick 1's y move, the hit's tick. Going past the top face is
    // being beside the box there: one option per side, each holding x or z of position 1 only.
    Args a;
    a.n = 3;
    a.y = std::vector<double>{4., 4., 2., 2.};
    a.magnitude = 2.;
    a.friction = 0.;
    a.obstacles = Obstacles{{0, "b0", 1}};
    Source s = source(a);
    const std::vector<Value> options = options_of(s);
    EXPECT_FALSE(options.empty());
    for (const Value& option : options) {
        const Array& rows = items(key(option, "rows"));
        ASSERT_EQ(1u, rows.size());
        EXPECT_EQ(1, as_int(key(rows[0], "t1")));
    }
}

// A top hit while dropping through its plane (3) in tick 1's y move, as AHitTopFaceGoesPastOneSide.
Args top_hit(const std::vector<Box6>& boxes, const std::string& face, Point position, double magnitude) {
    Args a;
    a.n = 3;
    a.y = std::vector<double>{4., 4., 2., 2.};
    a.magnitude = magnitude;
    a.friction = 0.;
    a.position = position;
    a.boxes = boxes;
    a.obstacles = Obstacles{{0, face, 1}};
    return a;
}

// Each option as its rows' "X GE"-style forms, sorted and joined by " & ", every row at state 1 (where tick 1's y move
// starts); the options as a multiset (the repair sorts them itself).
std::multiset<std::string> ways_of(const std::vector<Value>& options) {
    std::multiset<std::string> out;
    for (const Value& option : options) {
        std::vector<std::string> forms;
        for (const Value& r : items(key(option, "rows"))) {
            EXPECT_EQ(1, as_int(key(r, "t1")));
            forms.push_back(as_text(key(r, "mode")) + " " + as_text(key(r, "cmp")));
        }
        std::sort(forms.begin(), forms.end());
        std::string text;
        for (const std::string& f : forms) text += (text.empty() ? "" : " & ") + f;
        out.insert(text);
    }
    return out;
}

TEST(EncounterTests, AHitLTopIsLeftByItsNotch) {
    // The L of WalkOffFaceTests.TheSupportIsTheLaunchComponent at height 3 (x -.3..3.3 by z -.3..1.3 and x -.3..2.3 by
    // z -.3..2.3; notch x >= 2.3, z >= 1.3), every way in reach: the repair leaves it by its ways off, as the walk-off
    // does, the notch one option of two rows.
    const Args a = top_hit({{0., 0., 0., 2., 3., 2.}, {2., 0., 0., 3., 3., 1.}}, "b0+b1", {1.5, 1.}, 5.);
    Source s = source(a);
    const std::vector<Value> options = options_of(s);
    EXPECT_EQ((std::multiset<std::string>{"X GE & Z GE", "X GE", "X LE", "Z GE", "Z LE"}), ways_of(options));
    const double half = f32(0.6) / 2;
    bool notch = false;
    for (const Value& option : options) {
        const Array& rows = items(key(option, "rows"));
        if (rows.size() != 2) continue;
        notch = true;
        std::set<std::pair<std::string, double>> bounds;
        for (const Value& r : rows) bounds.insert({as_text(key(r, "mode")), d(key(r, "rhs"))});
        EXPECT_EQ((std::set<std::pair<std::string, double>>{{"X", 2 + half + kSolverMargin}, {"Z", 1 + half + kSolverMargin}}),
                  bounds);
    }
    EXPECT_TRUE(notch);
    // Landing past +z (x -.3..2.3, z 2.7..5.3, the walk-off test's): the notch and +z forward, -x and +x side; -z, with
    // the whole face between it and the landing, is held back.
    Args toward = a;
    toward.profile = landings({{2, "low", Region{-.3, 2.7, 2.3, 5.3}}});
    Source t = source(toward);
    EXPECT_EQ((std::multiset<std::string>{"X GE & Z GE", "X GE", "X LE", "Z GE"}), ways_of(options_of(t)));
}

TEST(EncounterTests, AWalledSideOfAHitTopIsNoWay) {
    // A taller block along the top's +x side clips it at x 1.7 and stands there at the hit's height: past that edge is
    // inside the taller block, so the repair offers only -x, -z and +z.
    Source s = source(top_hit({{0., 0., 0., 2., 3., 2.}, {2., 0., 0., 3., 5., 2.}}, "b0", {1., 1.}, 5.));
    EXPECT_EQ((std::multiset<std::string>{"X LE", "Z GE", "Z LE"}), ways_of(options_of(s)));
}

TEST(EncounterTests, AUGapOfAHitTopIsOneWay) {
    // The U of WalkOffFaceTests.AUGapIsOneWayWithThreeBounds at height 3 (gap x 1.3..1.7, z >= 1.3), the reach x and z
    // 1.2..1.8 (over the face, so the hit is not already avoided): the gap is the one way in reach, three rows.
    Source s = source(top_hit({{0., 0., 0., 3., 3., 1.}, {0., 0., 1., 1., 3., 3.}, {2., 0., 1., 3., 3., 3.}}, "b0+b1+b2",
                              {1.5, 1.5}, .3));
    EXPECT_EQ((std::multiset<std::string>{"X GE & X LE & Z GE"}), ways_of(options_of(s)));
}

// One way off a face as its rows' "X GE 2.3001"-style forms, states left out.
using Way = std::set<std::string>;

std::string row_form(bool x, bool ge, double rhs) {
    char text[48];
    std::snprintf(text, sizeof text, "%s %s %.4f", x ? "X" : "Z", ge ? "GE" : "LE", rhs);
    return text;
}

std::vector<Box6> boxes_of(const Value& solids) {
    std::vector<Box6> out;
    for (const Value& box : items(solids)) {
        const Array& v = items(box);
        out.push_back({d(v[0]), d(v[1]), d(v[2]), d(v[3]), d(v[4]), d(v[5])});
    }
    return out;
}

// The repair's ways for a hit on `ceiling` at the take-off of `program` (generation's, its case at input 0; the
// take-off check's hit: tick 1, phase Y) from `under`, the program moved one run tick later so the take-off has a
// reach: its profile and feet over a straight-line reach wide enough for every way; with `walled`, that reach is held
// by the program's own rows, as the repair's envelope is. `rise` replaces the feet after the take-off (the envelope's
// Y range on a corner jump cancel's case tick reaches the take-off height + the jump).
std::set<Way> repair_ways(const Value& solids, const Program& program, const std::string& ceiling, Point under,
                          std::optional<double> rise = std::nullopt, bool walled = false) {
    constexpr std::int64_t k = 1;
    VariantProfile p = variant_profile(program.profile);
    p.grounded.insert(p.grounded.begin(), k, true);
    for (ContactEvent& e : p.contact_events) e.offset += k;
    for (CaseEvent& e : p.case_events) {
        e.input += k;
        for (auto& [_, t] : e.anchors) t += k;
    }
    for (ConstraintRow& r : p.position_constraints) {
        *r.t1 += k;
        if (r.t2) *r.t2 += k;
    }
    std::vector<double> y(k, program.profile.position.front());
    y.insert(y.end(), program.profile.position.begin(), program.profile.position.end());
    if (rise) y.at(k + 1) = *rise;
    Args a;
    a.n = static_cast<int>(program.profile.duration + k);
    a.y = y;
    a.position = under;
    a.magnitude = 5.;
    a.friction = 0.;
    a.boxes = boxes_of(solids);
    a.obstacles = Obstacles{{0, ceiling, k, {under[0], y[k], under[1]}}};
    a.profile = p;
    if (walled)
        for (const ConstraintRow& r : p.position_constraints) a.walls.push_back(to_value(r));
    Source s = source(a);
    std::set<Way> out;
    for (const Value& option : options_of(s)) {
        Way way;
        for (const Value& r : items(key(option, "rows"))) {
            EXPECT_EQ(k, as_int(key(r, "t1")));  // at the take-off
            way.insert(row_form(as_text(key(r, "mode")) == "X", as_text(key(r, "cmp")) == "GE", d(key(r, "rhs"))));
        }
        out.insert(way);
    }
    return out;
}

TEST(EncounterTests, ATakeoffUnderALowCeilingLeavesItTowardTheStep) {
    // The ceiling (underside plane 1.2, cover x .7..1.7 by z -.3..1.3) over the take-off, clipped by the step (top 1.5,
    // x 1.7..3.3), which stands along its +x edge (no +x way). The repair of the take-off hit sorts a normal step's and
    // a slab boost's ways toward the step's top rectangle, where -x lies behind the ceiling and is dropped (a normal
    // step has no landing contact: without its top it would keep -x), and a corner jump cancel's toward its region
    // past the corner. Together, the two z ways. A corner jump cancel's own move keeps the take-off height, so the scan
    // meets the ceiling on no move; its rows still sit at the take-off, the hit's tick, as they do when the envelope's
    // Y range reaches the jump height (1.42, above the ceiling's plane). A pit's floor (top 0) lies below, so a cancel
    // past a corner over nothing still lands within the context's inputs (a start with no landing is no transfer).
    const Value solids =
        json("[[-2, 0, -2, 2, 1, 4], [2, 0, 0, 3, 1.5, 2], [1, 3, 0, 2, 4, 1], [-6, -1, -6, 8, 0, 8]]");
    for (const MovementCase kind :
         {MovementCase::normal_step, MovementCase::slab_boost, MovementCase::corner_jump_cancel}) {
        SCOPED_TRACE(std::string(codec::enum_name(kind)));
        std::set<Way> all;
        const std::vector<Program> found = test::stepping_case_programs(solids, kind);
        EXPECT_FALSE(found.empty());
        for (const Program& program : found) {
            const std::set<Way> repaired = repair_ways(solids, program, "b2 under", {1.2, .5});
            all.insert(repaired.begin(), repaired.end());
            if (kind == MovementCase::corner_jump_cancel)
                EXPECT_EQ(repaired, repair_ways(solids, program, "b2 under", {1.2, .5}, 1.42));
        }
        EXPECT_EQ((std::set<Way>{{"Z GE 1.3001"}, {"Z LE -0.3001"}}), all);
    }
}

TEST(EncounterTests, ATakeoffsWaysMustBeReachableWithItsOwnRows) {
    // The scene of ATakeoffUnderALowCeilingLeavesItTowardTheStep, the reach held by each program's own rows: a way is
    // offered only where it can hold together with the program's take-off rows, and where no way of the first leave
    // set can, the backward set is tried. The step's top is two rectangles (the ceiling covers it up to x 2.3 over
    // z -.3..1.3): A x 1.7..3.3 by z 1.3..2.3, beside the ceiling's +z side, and B x 2.3..3.3 by z -.3..2.3. Each
    // program by its take-off's entry row and its top rectangle (a step) or the Z edge row it passes at J (a corner
    // jump cancel, one program per landing of its whole move). The pit below is that test's.
    const Value solids =
        json("[[-2, 0, -2, 2, 1, 4], [2, 0, 0, 3, 1.5, 2], [1, 3, 0, 2, 4, 1], [-6, -1, -6, 8, 0, 8]]");
    const Way plus{"Z GE 1.3001"}, minus{"Z LE -0.3001"};
    // Toward A only +z is forward, -z and -x lie behind the ceiling. Toward B both z ways are side ways: a take-off
    // entering across the step's Z- side (z <= -.3) cannot also be at z >= 1.3, nor one across its Z+ side at
    // z <= -.3; one across its X+ side can be at either.
    const std::map<std::pair<std::string, std::string>, std::set<Way>> steps{
        {{"X LE 1.6999", "A"}, {plus}},  {{"Z GE 2.3001", "A"}, {plus}},  {{"X GE 3.3001", "A"}, {plus}},
        {{"Z LE -0.3001", "B"}, {minus}}, {{"Z GE 2.3001", "B"}, {plus}}, {{"X GE 3.3001", "B"}, {plus, minus}}};
    // Past the +z corner, +z is forward. Past the -z corner from the X+ side, -z is the forward way, but the corner
    // holds the take-off at z >= -.3 in front of that side: no way of the first set can hold, so the backward +z is
    // taken.
    const std::map<std::pair<std::string, std::string>, std::set<Way>> corners{
        {{"X GE 3.3001", "Z LE -0.3001"}, {plus}},
        {{"X GE 3.3001", "Z GE 2.3001"}, {plus}},
        {{"X LE 1.6999", "Z GE 2.3001"}, {plus}}};
    const auto form = [](const ConstraintRow& r) {
        return row_form(r.mode == ConstraintMode::x, r.cmp == Comparison::greater_equal, r.rhs);
    };
    for (const MovementCase kind :
         {MovementCase::normal_step, MovementCase::slab_boost, MovementCase::corner_jump_cancel}) {
        SCOPED_TRACE(std::string(codec::enum_name(kind)));
        const bool corner = kind == MovementCase::corner_jump_cancel;
        std::set<std::pair<std::string, std::string>> seen;
        for (const Program& program : test::stepping_case_programs(solids, kind)) {
            std::pair<std::string, std::string> which;
            for (const ConstraintRow& r : program.profile.position_constraints) {
                if (r.name == std::string("case:outside") && *r.t1 == 0) which.first = form(r);
                if (corner && r.name == std::string("case:outside") && *r.t1 == 1) which.second = form(r);
                if (!corner && r.name == std::string("case:region") && *r.t1 == 1 && r.mode == ConstraintMode::z &&
                    r.cmp == Comparison::greater_equal)
                    which.second = r.rhs > 1. ? "A" : "B";
            }
            SCOPED_TRACE(which.first + " / " + which.second);
            const auto& expected = corner ? corners : steps;
            ASSERT_TRUE(expected.count(which));
            EXPECT_EQ(expected.at(which), repair_ways(solids, program, "b2 under", {1.2, .5}, std::nullopt, true));
            seen.insert(which);
        }
        EXPECT_EQ(corner ? corners.size() : steps.size(), seen.size());
    }
}

TEST(EncounterTests, ATakeoffUnderALowLCeilingIsLeftByItsNotch) {
    // An L ceiling over the take-off (plane 1.2; cover x -.3..2.3 by z -1.3..0.3 and x -.3..1.3 by z -.3..1.3, notch
    // x >= 1.3, z >= .3) and a step up +x (top x 2.7..4.3): the notch is one way of two rows (either alone would leave
    // part of the ceiling over the player), and -x, behind the ceiling from the step, is dropped.
    const Value solids = json("[[-2, 0, -2, 3, 1, 4], [3, 0, 0, 4, 1.5, 2], [0, 3, -1, 2, 4, 0], [0, 3, 0, 1, 4, 1]]");
    for (const MovementCase kind : {MovementCase::normal_step, MovementCase::slab_boost}) {
        SCOPED_TRACE(std::string(codec::enum_name(kind)));
        std::set<Way> all;
        const std::vector<Program> found = test::stepping_case_programs(solids, kind);
        EXPECT_FALSE(found.empty());
        for (const Program& program : found) {
            const std::set<Way> repaired = repair_ways(solids, program, "b2+b3 under", {1., .5});
            all.insert(repaired.begin(), repaired.end());
        }
        EXPECT_EQ((std::set<Way>{{"X GE 2.3001"}, {"Z LE -1.3001"}, {"Z GE 1.3001"}, {"X GE 1.3001", "Z GE 0.3001"}}),
                  all);
    }
}

// A jump from (0, 0) under a low ceiling (b0's underside: plane 1.2, cover x -1..1 by z -1..1) rising through its
// plane in tick 1's y move, the hit's tick, then `event` at input 2 with `rows`: the repair's ways off the ceiling at
// state 1 (ways_of).
std::multiset<std::string> ways_before(const CaseEvent& event, const std::vector<ConstraintRow>& rows) {
    Args a;
    a.n = 4;
    a.y = std::vector<double>{1., 1., 1.4, 1.4, 1.4};
    a.magnitude = 5.;
    a.friction = 0.;
    a.position = {0., 0.};
    a.boxes = {{-.7, 3., -.7, .7, 4., .7}};
    a.obstacles = Obstacles{{0, "b0 under", 1}};
    a.profile.case_events = {event};
    a.profile.position_constraints = rows;
    Source s = source(a);
    return ways_of(options_of(s));
}

std::vector<ConstraintRow> named(std::vector<ConstraintRow> rows, const std::string& name) {
    for (ConstraintRow& r : rows) r.name = name;
    return rows;
}

TEST(EncounterTests, AnUndersideHitSortsTowardTheNextCasesPositionAfter) {
    // A blip at input 2 onto a top rectangle +x of the ceiling (x 2..4 by z -1..1, its `case:region` at state 3): +x
    // forward, -x behind the ceiling from it and dropped, the z ways side ways (with no landing contact, the ways were
    // sorted toward nothing and -x kept).
    CaseEvent blip;
    blip.type = MovementType::stepping;
    blip.movement_case = MovementCase::blip;
    blip.input = 2;
    blip.plane = 1.4;
    blip.face = "top";
    blip.lower_face = "low";
    EXPECT_EQ((std::multiset<std::string>{"X GE", "Z GE", "Z LE"}),
              ways_before(blip, named(finite_rows(1, {2., -1., 4., 1.}, 3), "case:region")));
    // A corner blip there instead: it lands on the lower face at L = 2 (x 1.5..2.5 by z -1..1, toward which the z ways
    // would be side ways) and its position after at 3 is past the higher face's corner (x >= 2.5, z >= 1.5): the sort
    // takes that upper region (user, 2026-12-23), where +x and +z are forward and -x and -z lie behind the ceiling.
    CaseEvent corner = blip;
    corner.movement_case = MovementCase::corner_blip;
    std::vector<ConstraintRow> rows = named(finite_rows(1, {1.5, -1., 2.5, 1.}, 2), kLandingRows);
    for (ConstraintRow& r : named(finite_rows(1, {2.5, 1.5, 2.5, 1.5}, 3), "case:outside"))
        if (r.cmp == Comparison::greater_equal) rows.push_back(r);  // x >= 2.5 and z >= 1.5 only
    EXPECT_EQ((std::multiset<std::string>{"X GE", "Z GE"}), ways_before(corner, rows));
}

TEST(EncounterTests, AnOpenStretchsFaceItemRecordsItsBranchChoice) {
    // The stretch [2, 4) is still in the air at the horizon: its rows carry into the children, so its choice is recorded.
    Args hit;
    hit.n = 4;
    hit.profile = VariantProfile{{false, false, true, false, false}, {}, {}, {}};
    hit.obstacles = Obstacles{{2, "b0 X-"}};
    const std::vector<Value> variants = drain(*source(hit).owner);
    ASSERT_FALSE(variants.empty());
    for (const Value& v : variants) {
        Array faces;
        for (const Value& c : items(key(v, "branchChoices"))) faces.push_back(key(c, "faces"));
        EXPECT_TRUE(json_eq(json(R"([["b0 X-"]])"), array(faces)));
    }
}

TEST(EncounterTests, ConflictDrivenGeneratorEnumeratesOnlyHitObstacles) {
    const std::vector<Box6> boxes{{0., 0., -.2, 1., 3., .2}, {0., 0., 4., 1., 3., 5.}};
    Args a;
    a.boxes = boxes;
    a.obstacles = Obstacles{};
    Source s = source(a);
    Array clustered;
    for (const Value& i : owner_items(*s.owner))
        if (has(i, "faces")) clustered.push_back(i);
    EXPECT_TRUE(json_eq(json("[]"), array(clustered)));
    EXPECT_TRUE(json_eq(json("[]"), key(drain(*s.owner).at(0), "rows")));
    const std::unique_ptr<ConstraintVariants> hit =
        s.owner->child(s.owner->obstacle_key("b1 Z-", 0, {}), {}, {}, *s.owner->inputs().reference, nullptr);
    Array faces;
    for (const Value& i : owner_items(*hit))
        if (has(i, "faces")) faces.push_back(key(i, "faces"));
    EXPECT_TRUE(json_eq(json(R"([["b1 Z-"]])"), array(faces)));
    EXPECT_TRUE(json_eq(json(R"([{"tick": 0, "face": "b1 Z-", "begin": 0, "position": [0.0, 0.0, 0.0]}])"),
                        codec::encode(hit->state().obstacles)));
    // A saved state keeps its obstacle set.
    Args resumed = a;
    resumed.state = json(dumps(codec::encode(hit->state()), false, false));
    const Source r = source(resumed);
    EXPECT_EQ((Obstacles{{0, "b1 Z-"}}), r.owner->obstacles());
}

TEST(EncounterTests, AHitBelongsToTheStretchWhoseEncounterSweepsItsMovement) {
    // Landing at state 2: the movement from state 1 ends on the landing and is swept by the stretch before it.
    const VariantProfile airborne{{false, false, true, false, false}, {}, {}, {}};
    Args a;
    a.n = 4;
    a.profile = airborne;
    a.obstacles = Obstacles{};
    a.magnitude = 1.;
    a.friction = 0.;
    Source s = source(a);
    const std::string wall = "b0 X-";
    EXPECT_EQ((Obstacles{{0, wall, 0}, {0, wall, 1}, {2, wall, 2}, {2, wall, 3}}),
              (Obstacles{s.owner->obstacle_key(wall, 0, {}), s.owner->obstacle_key(wall, 1, {}),
                         s.owner->obstacle_key(wall, 2, {}), s.owner->obstacle_key(wall, 3, {})}));
    const std::unique_ptr<ConstraintVariants> hit =
        s.owner->child(s.owner->obstacle_key(wall, 1, {}), {}, {}, *s.owner->inputs().reference, nullptr);
    const Value item = to_value(hit->prepare_item(clustered_item(*hit)));
    std::set<std::int64_t> inputs;
    for (const Value& p : items(key(item, "phases"))) inputs.insert(std::get<std::int64_t>(key(p, "at").data) / 3);
    EXPECT_TRUE(inputs.count(1));
    Args root;  // source(4, profile=airborne, obstacles=[]): the default magnitude and friction
    root.n = 4;
    root.profile = airborne;
    root.obstacles = Obstacles{};
    EXPECT_EQ((Obstacle{0, wall}), source(root).owner->obstacle_key(wall, 0, {}));
}

// i98's B1 and B2 (blocks b0, b1) at their real coordinates, time-compressed: B2's Z- face ("b1 Z-", plane z 2.7, at
// feet 1-4, above B1) and their merged X+ face ("b0+b1 X+", plane x 1.3; B2's part z 2.7-4.3). The player starts in
// front of B2's Z- face beside its X+ end, feet at 1.42 (above B1, below B2's top) unless `y` says otherwise.
Args b1_and_b2(std::optional<std::vector<double>> y = std::nullopt) {
    Args a;
    a.n = 5;
    a.friction = 0.;
    a.position = {1., 2.2};
    a.boxes = {{0., 0., 0., 1., 1., 3.}, {0., 0., 3., 1., 4., 4.}};
    a.y = y.value_or(std::vector<double>(6, 1.42));
    a.obstacles = Obstacles{};
    return a;
}

ConstraintRow avoiding(const char* face, ConstraintMode mode, Comparison cmp, double rhs, std::int64_t t) {
    return ConstraintRow{cmp, mode, std::string("avoidance:") + face, rhs, t};
}

// B2's Z-/X+ corner as i98's frame 0 kept it, a tick earlier: z <= 2.6999 at state 0, x >= 1.3001 at state 1.
std::vector<ConstraintRow> b2_corner() {
    return {avoiding("b1 Z-", ConstraintMode::z, Comparison::less_equal, 2.6999, 0),
            avoiding("b1 Z-", ConstraintMode::x, Comparison::greater_equal, 1.3001, 1)};
}

// A repair node of `s` for `hit` whose path keeps `rows`: in the program's kept rows, or as the node's own.
std::unique_ptr<ConstraintVariants> keeping(Args a, const Obstacle& hit, const std::vector<ConstraintRow>& rows,
                                            bool in_program, Source& s) {
    if (in_program) a.profile.position_constraints = rows;
    s = source(a);
    return s.owner->child(hit, in_program ? std::vector<ConstraintRow>{} : rows, {}, *s.owner->inputs().reference,
                          nullptr);
}

using RowKey = std::tuple<std::string, std::string, std::int64_t>;  // mode, cmp, state
std::set<RowKey> row_keys(const Value& option) {
    std::set<RowKey> out;
    for (const Value& r : items(key(option, "rows")))
        out.insert({as_text(key(r, "mode")), as_text(key(r, "cmp")), as_int(key(r, "t1"))});
    return out;
}

TEST(EncounterTests, AHitOnAFaceAKeptCornerTurnedOntoHoldsItsSideFromThatCorner) {
    // i98, frame 7: the path keeps B2's Z-/X+ corner, which turns onto B1+B2 X+, and B1+B2 X+ is hit in tick 1 beside
    // B2. Every corner past B2's Z+ end (z >= 4.3001 at state j) also holds x >= 1.3001 from state 2 up to j, and no
    // family goes back round B2's Z- face (z <= 2.6999). The corner rows may be the program's or the node's.
    for (const bool in_program : {true, false}) {
        SCOPED_TRACE(in_program);
        Args a = b1_and_b2();
        a.turned = {{"b1 Z-", "b0+b1 X+"}};
        Source s;
        const auto node = keeping(a, {0, "b0+b1 X+", 1, {1.3, 1.42, 3.5}}, b2_corner(), in_program, s);
        std::set<std::int64_t> corners;
        for (const Value& option : options_of(*node)) {
            EXPECT_EQ(0u, row_keys(option).count({"Z", "LE", 0}) + row_keys(option).count({"Z", "LE", 1}));
            if (!has(option, "family")) continue;
            const std::int64_t j = as_int(items(key(option, "switches")).at(0));
            corners.insert(j);
            std::set<RowKey> expected{{"Z", "GE", j}};
            for (std::int64_t t = 2; t <= j; ++t) expected.insert({"X", "GE", t});
            EXPECT_EQ(expected, row_keys(option)) << j;
        }
        ASSERT_FALSE(corners.empty());
        EXPECT_LE(3, *corners.rbegin());
    }
}

TEST(EncounterTests, ATurnedOntoSideIsHeldAtBothEndsOfAMoveAtTheFacesHeight) {
    // As above, with the feet above B2's top (4) in ticks 2 and 3's moves: state 2, where tick 1's move ends, is held;
    // state 3, between two moves above the face, is not, nor state 4, where the corner starts: the player comes down to
    // the face's height there, and past its end is enough.
    Args a = b1_and_b2(std::vector<double>{1.42, 1.42, 1.42, 4.5, 4.5, 1.42});
    a.turned = {{"b1 Z-", "b0+b1 X+"}};
    Source s;
    const auto node = keeping(a, {0, "b0+b1 X+", 1, {1.3, 1.42, 3.5}}, b2_corner(), true, s);
    std::int64_t corners = 0;
    for (const Value& option : options_of(*node)) {
        if (!has(option, "family")) continue;
        EXPECT_EQ(4, as_int(items(key(option, "switches")).at(0)));
        EXPECT_EQ((std::set<RowKey>{{"X", "GE", 2}, {"Z", "GE", 4}}), row_keys(option));
        ++corners;
    }
    EXPECT_EQ(1, corners);
}

// Each corner option's rows on a hit on `face` at `tick`, by its switch tick; the ends' or gap's options of one tick
// joined. `hit_rows` collects the ticks whose corners hold the hit face's own side.
std::map<std::int64_t, std::set<RowKey>> corner_rows_of(Args a, const char* face, std::int64_t tick,
                                                        const std::array<double, 3>& position,
                                                        std::set<std::int64_t>& hit_rows) {
    a.obstacles = Obstacles{{0, face, tick, position}};
    Source s = source(a);
    std::map<std::int64_t, std::set<RowKey>> out;
    for (const Value& option : options_of(s)) {
        if (!has(option, "family")) continue;
        const std::int64_t at = as_int(items(key(option, "switches")).at(0));
        for (const RowKey& row : row_keys(option)) out[at].insert(row);
        if (has(option, "hitRows") && !items(key(option, "hitRows")).empty()) hit_rows.insert(at);
    }
    return out;
}

TEST(EncounterTests, ACornerIsInFrontOnlyWhenTheMoveBeforeWasAtTheFacesHeight) {
    // The player comes down beside a wall (top 3) and is at its height from tick 2's move on. Above it nothing keeps them
    // in front of the face, so tick 2's corner only holds them past the end; tick 3's also in front, where tick 2's move
    // ended. The same coming up beside a wall that hangs (bottom 3, reached with the feet at 1.2).
    struct Case {
        const char* name;
        Box6 box;
        std::vector<double> y;
    };
    for (const Case& c : {Case{"down", {0., 0., -.2, 1., 3., .2}, {4., 4., 3.5, 2.5, 2.5, 2.5}},
                          Case{"up", {0., 3., -.2, 1., 6., .2}, {0., 0., .8, 1.6, 1.6, 1.6}}}) {
        SCOPED_TRACE(c.name);
        Args a;
        a.n = 5;
        a.friction = 0.;
        a.y = c.y;
        a.boxes = {c.box};
        std::set<std::int64_t> in_front;
        auto rows = corner_rows_of(a, "b0 X-", 2, {-.3, c.y[3], 0.}, in_front);
        EXPECT_EQ((std::set<RowKey>{{"Z", "LE", 2}, {"Z", "GE", 2}}), rows[2]);
        EXPECT_EQ((std::set<RowKey>{{"X", "LE", 3}, {"Z", "LE", 3}, {"Z", "GE", 3}}), rows[3]);
        EXPECT_EQ(0u, rows.count(1));
        EXPECT_EQ(0u, in_front.count(2));
        EXPECT_EQ(1u, in_front.count(3));
        // The Z- face: x moves before z, so past the end is a state later.
        a.position = {.5, -1.};
        a.boxes = {{.3, c.box[1], 0., .7, c.box[4], 1.}};
        in_front.clear();
        rows = corner_rows_of(a, "b0 Z-", 2, {.5, c.y[3], -.3}, in_front);
        EXPECT_EQ((std::set<RowKey>{{"X", "LE", 3}, {"X", "GE", 3}}), rows[2]);
        EXPECT_EQ((std::set<RowKey>{{"Z", "LE", 3}, {"X", "LE", 4}, {"X", "GE", 4}}), rows[3]);
        EXPECT_EQ(0u, in_front.count(2));
    }
}

TEST(EncounterTests, AGapThePlayerDropsIntoHoldsThemBetweenItsWallsOnly) {
    // From above the wall (tops 2) into its gap (z 1.3-2.7) in tick 2: both walls' bounds, and x only from tick 3 on.
    Args a = pillars({{0., 1., 2.}, {1., 3., .5}, {3., 4., 2.}}, {3., 3., 2.5, 1., 1., 1.}, 2.);
    for (const std::int64_t t : {1, 2, 3}) hold(a, t, "Z", 1.8, 2.2);
    std::set<std::int64_t> in_front;
    auto rows = corner_rows_of(a, "b0+b1+b2 X-", 4, {-.3, 1., 2.8}, in_front);
    EXPECT_EQ((std::set<RowKey>{{"Z", "LE", 2}, {"Z", "GE", 2}}), rows[2]);
    EXPECT_EQ(1u, rows[3].count({"X", "LE", 3}));
    EXPECT_EQ(1u, rows[4].count({"X", "LE", 4}));
}

TEST(EncounterTests, AFaceIsAtThePlayersHeightWhenAnyPartOfItIs) {
    // Beside tall b0 all along, the player comes down to low b1's height (top 1) in tick 2: they had to stay in front of
    // b0 before, so tick 2's corner holds them in front too.
    Args a = pillars({{0., 1., 6.}, {1., 3., 1.}}, {1.6, 1.6, 1.4, .8, .8, .8}, .5);
    std::set<std::int64_t> in_front;
    auto rows = corner_rows_of(a, "b0+b1 X-", 2, {-.3, .8, .5}, in_front);
    EXPECT_EQ(1u, rows[2].count({"X", "LE", 2}));
    EXPECT_EQ(1u, in_front.count(2));
}

TEST(EncounterTests, StayingBackHoldsATurnedOntoSideBeforeItsOwnFirstRow) {
    // The path last holds B1+B2 X+'s side after B2's corner at state 0; the hit's jump starts at state 2 (a landing at
    // state 2), so staying back's own rows start at state 2 and it also holds x >= 1.3001 at state 1.
    Args a = b1_and_b2();
    a.turned = {{"b1 Z-", "b0+b1 X+"}};
    a.profile = landings({{1, "b0", {Region{-.3, -.3, 1.3, 3.3}}}});
    Source s;
    const auto node = keeping(a, {2, "b0+b1 X+", 3, {1.3, 1.42, 3.5}},
                              {avoiding("b1 Z-", ConstraintMode::x, Comparison::greater_equal, 1.3001, 0)}, true, s);
    std::int64_t stay = 0;
    for (const Value& option : options_of(*node)) {
        if (has(option, "family")) continue;
        ++stay;
        const std::set<RowKey> rows = row_keys(option);
        EXPECT_EQ(1u, rows.count({"X", "GE", 1}));
        EXPECT_EQ(0u, rows.count({"X", "GE", 0}));
    }
    EXPECT_EQ(1, stay);
}

TEST(EncounterTests, ACornerRecordsTheFaceItTurnsOnto) {
    // B2's Z- face hit from in front: a corner past its X+ end turns onto B1+B2 X+ (the blocks' merged side round that
    // end), past its X- end onto B1+B2 X-.
    Args a = b1_and_b2();
    a.position = {.5, 2.};
    a.obstacles = Obstacles{{0, "b1 Z-", 0, {.5, 1.42, 2.7}}};
    Source s = source(a);
    auto turned = [](const char* face) {
        return dumps(array({object({{"corner", text("b1 Z-")}, {"face", text(face)}})}), false, false);
    };
    std::set<std::string> seen;
    for (const Value& option : options_of(s))
        if (has(option, "family")) seen.insert(dumps(key(option, "turned"), false, false));
    EXPECT_EQ((std::set<std::string>{turned("b0+b1 X+"), turned("b0+b1 X-")}), seen);
}

TEST(EncounterTests, ARehitOfAKeptCornerExtendsItsTurnedOntoSide) {
    // B2's Z-/X+ corner kept (turned onto B1+B2 X+, last x row at state 1). B2's Z- face hit again in tick 1, whose z
    // move reads x at state 2: the one option holds x >= 1.3001 at state 2; hit in tick 3: states 2-4. Hit in tick 0
    // (x at state 1, which the corner holds): a fresh hit with corners. The corner rows may be the program's or the
    // node's.
    for (const bool in_program : {true, false})
        for (const auto& [tick, states] :
             std::vector<std::pair<std::int64_t, std::vector<std::int64_t>>>{{1, {2}}, {3, {2, 3, 4}}, {0, {}}}) {
            SCOPED_TRACE(std::to_string(in_program) + " " + std::to_string(tick));
            Args a = b1_and_b2();
            a.turned = {{"b1 Z-", "b0+b1 X+"}};
            Source s;
            const auto node = keeping(a, {0, "b1 Z-", tick, {1.29, 1.42, 2.7}}, b2_corner(), in_program, s);
            const std::vector<Value> options = options_of(*node);
            if (states.empty()) {
                EXPECT_TRUE(std::any_of(options.begin(), options.end(), [](const Value& o) { return has(o, "family"); }));
                continue;
            }
            ASSERT_EQ(1u, options.size());
            EXPECT_FALSE(has(options[0], "family"));
            std::set<RowKey> expected;
            for (const std::int64_t t : states) expected.insert({"X", "GE", t});
            EXPECT_EQ(expected, row_keys(options[0]));
        }
}

// Tall b0 (z 0-1) and b2 (z 3-4) with low b1 between them (x 0-1) are one X+ face ("b0+b1+b2 X+"); at feet 1.42, above
// b1, its cover has a gap between b0's part (z -0.3 to 1.3) and b2's (z 2.7 to 4.3). The player starts at `position`.
Args gap_scene(Point position) {
    Args a;
    a.n = 5;
    a.friction = 0.;
    a.position = position;
    a.boxes = {{0., 0., 0., 1., 4., 1.}, {0., 0., 1., 1., 1., 3.}, {0., 0., 3., 1., 4., 4.}};
    a.y = std::vector<double>(6, 1.42);
    a.obstacles = Obstacles{};
    return a;
}

TEST(EncounterTests, ACornerIntoAGapHoldsAndTurnsOntoBothItsWalls) {
    // A corner into the gap holds x >= 1.3001 and both of the gap's bounds at one state, and turns onto both its walls,
    // b0's Z+ and b2's Z-; past an end it turns onto the one side there.
    Args a = gap_scene({1.5, .5});
    a.obstacles = Obstacles{{0, "b0+b1+b2 X+", 0, {1.3, 1.42, .5}}};
    Source s = source(a);
    const auto turned = [](const Value& option) {
        std::set<std::string> out;
        for (const Value& t : items(key(option, "turned"))) {
            EXPECT_EQ("b0+b1+b2 X+", as_text(key(t, "corner")));
            out.insert(as_text(key(t, "face")));
        }
        return out;
    };
    std::set<std::int64_t> seen;
    for (const Value& option : options_of(s)) {
        if (!has(option, "family")) continue;
        const std::int64_t j = as_int(items(key(option, "switches")).at(0));
        const std::int64_t direction = as_int(key(key(option, "family"), "direction"));
        seen.insert(direction);
        std::set<RowKey> rows{{"X", "GE", j}};
        if (direction >= 0) rows.insert({"Z", "GE", j});
        if (direction <= 0) rows.insert({"Z", "LE", j});
        EXPECT_EQ(rows, row_keys(option)) << j;
        EXPECT_EQ((direction < 0   ? std::set<std::string>{"b0 Z-"}
                   : direction > 0 ? std::set<std::string>{"b2 Z+"}
                                   : std::set<std::string>{"b0 Z+", "b2 Z-"}),
                  turned(option))
            << j;
    }
    EXPECT_EQ((std::set<std::int64_t>{-1, 0, 1}), seen);
}

TEST(EncounterTests, AGapIsOfferedOnEachMoveStartingInsideIt) {
    // Hit beside b0, the player's z held at 1.0-1.1 at state 1 (b0's part), 1.8-1.9 and 2.0-2.1 at states 2 and 3
    // (inside the gap), 2.3-2.4 at state 4. The gap's corner sits on tick 2's x move, the first starting inside it, and
    // on each one after, though the player was already inside before it; tick 1 cannot reach it.
    Args a = gap_scene({1.5, .5});
    a.obstacles = Obstacles{{0, "b0+b1+b2 X+", 0, {1.3, 1.42, .5}}};
    for (const auto& [t, lo, hi] : {std::tuple{1, 1., 1.1}, {2, 1.8, 1.9}, {3, 2., 2.1}, {4, 2.3, 2.4}}) {
        a.walls.push_back(object({{"t1", integer_value(t)}, {"mode", text("Z")}, {"cmp", text("GE")}, {"rhs", real(lo)}}));
        a.walls.push_back(object({{"t1", integer_value(t)}, {"mode", text("Z")}, {"cmp", text("LE")}, {"rhs", real(hi)}}));
    }
    Source s = source(a);
    std::set<std::int64_t> ticks;
    for (const Value& option : options_of(s))
        if (has(option, "family") && as_int(key(key(option, "family"), "direction")) == 0)
            ticks.insert(as_int(items(key(option, "switches")).at(0)));
    EXPECT_EQ((std::set<std::int64_t>{2, 3, 4}), ticks);
}

// gap_scene with a corner into its gap kept at state 1 (x >= 1.3001, 1.3001 <= z <= 2.6999), turned onto both its walls.
constexpr const char* kGapWall = "b0+b1+b2 X+";
Args after_a_gap_corner(Point position) {
    Args a = gap_scene(position);
    a.turned = {{kGapWall, "b0 Z+"}, {kGapWall, "b2 Z-"}};
    return a;
}
std::vector<ConstraintRow> gap_corner() {
    return {avoiding(kGapWall, ConstraintMode::x, Comparison::greater_equal, 1.3001, 1),
            avoiding(kGapWall, ConstraintMode::z, Comparison::greater_equal, 1.3001, 1),
            avoiding(kGapWall, ConstraintMode::z, Comparison::less_equal, 2.6999, 1)};
}

TEST(EncounterTests, ARehitOfAGapCornerHoldsTheGapFromEitherSide) {
    // The X+ face hit again in tick 2, before the crossing: at z 1.0, on b0's part, the one option holds z >= 1.3001 at
    // state 2; at z 3.5, on b2's part, z <= 2.6999.
    for (const auto& [z, cmp] : {std::pair{1., "GE"}, {3.5, "LE"}}) {
        SCOPED_TRACE(z);
        Source s;
        const auto node =
            keeping(after_a_gap_corner({1.5, .5}), {0, kGapWall, 2, {1.3, 1.42, z}}, gap_corner(), true, s);
        const std::vector<Value> options = options_of(*node);
        ASSERT_EQ(1u, options.size());
        EXPECT_FALSE(has(options[0], "family"));
        EXPECT_EQ((std::set<RowKey>{{"Z", cmp, 2}}), row_keys(options[0]));
    }
}

TEST(EncounterTests, AHitOnEitherWallOfAGapHoldsItsSide) {
    // Inside the gap the player hits b0's Z+ or b2's Z- in tick 3. Every option holds that wall's side from the crossing
    // (state 2) up to its own corner's state, and none goes back out of the gap (x >= 1.3).
    for (const auto& [wall, z, cmp] : {std::tuple{"b0 Z+", 1.3, "GE"}, {"b2 Z-", 2.7, "LE"}}) {
        SCOPED_TRACE(wall);
        Source s;
        const auto node = keeping(after_a_gap_corner({1.5, 2.}), {0, wall, 3, {.9, 1.42, z}}, gap_corner(), true, s);
        std::int64_t corners = 0;
        for (const Value& option : options_of(*node)) {
            if (!has(option, "family")) continue;
            ++corners;
            const std::int64_t j = as_int(items(key(option, "switches")).at(0));
            const std::set<RowKey> rows = row_keys(option);
            for (std::int64_t t = 2; t <= j; ++t) EXPECT_EQ(1u, rows.count({"Z", cmp, t})) << j << " " << t;
            for (const auto& [mode, side, _] : rows) EXPECT_FALSE(mode == "X" && side == "GE") << j;
        }
        EXPECT_GT(corners, 0);
    }
}

TEST(EncounterTests, NoCornerGoesBackIntoAGapThroughTheKeptCornersWall) {
    // The gap scene above. The path keeps b2's Z-/X+ corner (out of the gap round b2, z <= 2.6999 at state 0 and
    // x >= 1.3001 at state 1), turned onto the X+ face; the X+ face is hit beside b2 in tick 1. The gap opening is
    // bounded by b2's Z- side (z <= 2.7), so going into it is going back round that corner: no gap family. Without
    // the kept corner it has one.
    for (const bool kept : {false, true}) {
        SCOPED_TRACE(kept);
        Args a = gap_scene({1.5, 2.});
        if (kept) a.turned = {{"b2 Z-", "b0+b1+b2 X+"}};
        Source s;
        const auto node = keeping(a, {0, "b0+b1+b2 X+", 1, {1.3, 1.42, 3.}},
                                  {avoiding("b2 Z-", ConstraintMode::z, Comparison::less_equal, 2.6999, 0),
                                   avoiding("b2 Z-", ConstraintMode::x, Comparison::greater_equal, 1.3001, 1)},
                                  true, s);
        std::int64_t gaps = 0;
        for (const Value& option : options_of(*node)) {
            if (!has(option, "family")) continue;
            const std::int64_t j = as_int(items(key(option, "switches")).at(0));
            const std::set<RowKey> rows = row_keys(option);
            gaps += rows.count({"Z", "GE", j}) && rows.count({"Z", "LE", j});
        }
        EXPECT_EQ(!kept, gaps > 0);
    }
}

TEST(EncounterTests, AHitOnASeparateCoplanarFaceIsNotATurnedOntoFace) {
    // Tall b0 (z 0-1) and b1 (z 3-4), x 0-1: separate X+ faces on one plane (x 1.3). The path keeps a Z- corner whose
    // x >= 1.3001 row at state 0 turned onto one of them; b1's X+ face is hit in tick 1. Turned onto b0's X+ face, no
    // corner holds x before its own state; turned onto b1's, the corners past b1's z+ end do.
    for (const std::string onto : {"b0 X+", "b1 X+"}) {
        SCOPED_TRACE(onto);
        Args a;
        a.n = 5;
        a.friction = 0.;
        a.position = {1.5, 2.};
        a.boxes = {{0., 0., 0., 1., 4., 1.}, {0., 0., 3., 1., 4., 4.}};
        a.y = std::vector<double>(6, 1.42);
        a.obstacles = Obstacles{};
        const std::string corner = onto.substr(0, 2) + " Z-";
        a.turned = {{corner, onto}};
        Source s;
        const auto node = keeping(a, {0, "b1 X+", 1, {1.3, 1.42, 3.}},
                                  {avoiding(corner.c_str(), ConstraintMode::x, Comparison::greater_equal, 1.3001, 0)},
                                  true, s);
        std::int64_t corners = 0;
        bool extended = false;
        for (const Value& option : options_of(*node)) {
            if (!has(option, "family")) continue;
            ++corners;
            const std::int64_t j = as_int(items(key(option, "switches")).at(0));
            for (const RowKey& r : row_keys(option)) extended = extended || (std::get<0>(r) == "X" && std::get<2>(r) < j);
        }
        EXPECT_GT(corners, 0);
        EXPECT_EQ(onto == "b1 X+", extended);
    }
}

TEST(EncounterTests, ARehitOfAKeptXFaceCornerExtendsItsTurnedOntoSideFromTheNextTick) {
    // B1+B2 X+'s Z+ corner kept at state 1 (x >= 1.3001, z >= 4.3001; turned onto B2's Z+ face). B1+B2 X+ hit again in
    // tick 2, whose x move reads z at state 2: the one option holds z >= 4.3001 at state 2.
    Args a = b1_and_b2();
    a.position = {1.5, 3.5};
    a.turned = {{"b0+b1 X+", "b1 Z+"}};
    Source s;
    const auto node = keeping(a, {0, "b0+b1 X+", 2, {1.3, 1.42, 4.2}},
                              {avoiding("b0+b1 X+", ConstraintMode::x, Comparison::greater_equal, 1.3001, 1),
                               avoiding("b0+b1 X+", ConstraintMode::z, Comparison::greater_equal, 4.3001, 1)},
                              true, s);
    const std::vector<Value> options = options_of(*node);
    ASSERT_EQ(1u, options.size());
    EXPECT_EQ((std::set<RowKey>{{"Z", "GE", 2}}), row_keys(options[0]));
}

// ---- two repairs in a row, played out: the first repair's path hits a face, and every option of the second is solved by
// the tick solver and replayed by the scene check. An option whose path meets the same face, tick and cover rectangle
// again is pruned by the repair tree as a repeat, so it repaired nothing.

struct Flight {
    Args args;  // the boxes, feet heights, start and kept corner
    Point velocity{}, aim{};
    std::vector<ConstraintRow> kept;  // the first repair's rows
};

struct Flown {
    bool feasible = false;
    std::vector<Point> path;
    std::optional<SceneClip> hit;  // none: it replays clean
    std::int64_t tick = 0;
    bool clean() const { return feasible && !hit; }
    bool repeats(const Flown& o) const {
        return hit && o.hit && tick == o.tick && hit->face == o.hit->face && hit->rectangle == o.hit->rectangle;
    }
};

constexpr double kAirPush = .026 * .98, kAirFriction = .91;  // sprinting in the air

// The path that goes furthest toward the aim under the kept rows and `rows`.
Flown fly(const Flight& f, const std::vector<ConstraintRow>& rows) {
    const auto n = static_cast<std::size_t>(f.args.n);
    TickProblem t;
    t.velocity = f.velocity;
    t.radius.assign(n, kAirPush);
    t.friction.assign(n, kAirFriction);
    for (int a : {0, 1}) t.low[a].assign(n + 1, -TickProblem::kOpen), t.high[a].assign(n + 1, TickProblem::kOpen);
    for (const std::vector<ConstraintRow>* from : {&f.kept, &rows})
        for (const ConstraintRow& r : *from) {
            const int a = r.mode == ConstraintMode::x ? 0 : 1;
            const auto s = static_cast<std::size_t>(*r.t1);
            const double limit = r.rhs - f.args.position[a];
            if (r.cmp == Comparison::greater_equal) t.low[a][s] = std::max(t.low[a][s], limit);
            else t.high[a][s] = std::min(t.high[a][s], limit);
        }
    t.goal = TickProblem::Goal{f.aim, 0.};
    const TickAnswer answer = solve_ticks(t);
    Flown out;
    out.feasible = answer.verdict == TickVerdict::feasible;
    if (!out.feasible) return out;
    SceneCheckRequest request;
    Point at = f.args.position, v = f.velocity;
    const std::vector<double>& y = *f.args.y;
    for (std::size_t s = 0; s <= n; ++s) {
        out.path.push_back(at);
        request.positions.push_back({at[0], y[s], at[1]});
        request.expected_ground.push_back(false);
        if (s == n) break;
        const Point move{v[0] + answer.pushes[s][0], v[1] + answer.pushes[s][1]};
        request.movement.push_back({move[0], y[s + 1] - y[s], move[1]});
        for (int a : {0, 1}) at[a] += move[a], v[a] = kAirFriction * move[a];
    }
    CollisionScene scene;
    scene.profile = "minecraft-1.8.9";
    scene.bounds = {-20., -20., -20., 20., 20., 20.};
    std::vector<std::string> ids;
    for (const Box6& b : f.args.boxes) {
        scene.solids.push_back(b);
        ids.push_back("b" + std::to_string(ids.size()));
    }
    const SceneCheck check = check_scene(SceneGeometry(scene.solids, ids), scene, request, std::nullopt);
    if (check.feasible) return out;
    out.hit = check.clips.value().at(0);
    out.tick = check.tick.value();
    return out;
}

// The first repair's path, and the second's options: whether each is a corner, and its path.
struct Repaired {
    Flown first;
    std::vector<std::pair<bool, Flown>> options;
};
Repaired repair_again(const Flight& f) {
    Repaired out;
    out.first = fly(f, {});
    if (!out.first.hit) throw std::runtime_error("the first repair's path hits nothing");
    Args a = f.args;
    a.friction = kAirFriction;
    a.magnitude = kAirPush;
    a.model_extra = {{"velocity", reals({f.velocity[0], f.velocity[1]})}};
    a.reference = out.first.path;
    Source s;
    const auto node = keeping(a, {0, out.first.hit->face, out.first.tick, out.first.hit->position}, f.kept, false, s);
    while (const std::optional<Variant> v = node->next())
        out.options.emplace_back(v->branch_choices.at(0).family.has_value(), fly(f, v->rows));
    return out;
}

std::vector<double> falling(double y, double velocity, int ticks) {
    std::vector<double> out{y};
    for (int t = 0; t < ticks; ++t) {
        out.push_back(y += velocity);
        velocity = (velocity - .08) * .98;
    }
    return out;
}

TEST(SecondRepairTests, GoingPastTheNextWallNeverRepeatsItsHit) {
    // The player rounds low b0's Z-/X+ corner (top 0.8) and jumps along its X+ side: beside it on moves 0 and 1, above it
    // on moves 2 to 7, beside it again from move 8. The path hits the side on move 1. A corner at move 8 or later also
    // holds the player off it where move 1 ends.
    Flight f;
    f.args.n = 10;
    f.args.boxes = {{0., 0., 0., 1., .8, 1.}};
    f.args.y = falling(0., .42, 10);
    f.args.position = {1.36, -.31};
    f.args.turned = {{"b0 Z-", "b0 X+"}};
    f.velocity = {-.06, .2};
    f.aim = {0., 1.};
    f.kept = {avoiding("b0 Z-", ConstraintMode::z, Comparison::less_equal, -.3001, 0),
              avoiding("b0 Z-", ConstraintMode::x, Comparison::greater_equal, 1.3001, 1)};
    const Repaired r = repair_again(f);
    ASSERT_EQ("b0 X+", r.first.hit->face);
    ASSERT_EQ(1, r.first.tick);
    std::int64_t corners = 0;
    for (const auto& [corner, flown] : r.options) {
        EXPECT_FALSE(flown.repeats(r.first));
        corners += corner;
    }
    EXPECT_GT(corners, 0);
}

TEST(SecondRepairTests, AHitWhereTheGapIsFilledIsAFreshHit) {
    // A corner is kept in the gap over low b1 (top 1.0) at state 1. The player falls and meets the wall on move 3, with
    // the feet at 0.73, where b1 fills the gap: staying in line with it would only meet b1. Staying back is offered, and
    // flies clean.
    Flight f;
    f.args = after_a_gap_corner({1.65, 1.36});
    f.args.n = 6;
    f.args.y = falling(1.5, -.0784, 6);
    f.velocity = {-.05, -.05};
    f.aim = {-1., 0.};
    f.kept = gap_corner();
    const Repaired r = repair_again(f);
    ASSERT_EQ(kGapWall, r.first.hit->face);
    ASSERT_EQ(3, r.first.tick);
    EXPECT_TRUE(std::any_of(r.options.begin(), r.options.end(),
                            [](const auto& o) { return !o.first && o.second.clean(); }));
}

}  // namespace
}  // namespace pkc
