#include "pkc/movement/contact_combinations.hpp"

#include <functional>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/constraints/avoidance.hpp"
#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/scene/ladders.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kBodyHeight = f32(1.8);     // scene/geometry.BODY_HEIGHT
const double kHalfWidth = f32(0.6) / 2;  // scene/route.HALF_WIDTH
const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY

Value negated(const Value& v) {
    const Num n = num(v);
    return value(Num{-n.value, n.integral});
}

// tests/unit/movement/test_contact_combinations.event.
Object event(const std::string& axis, std::int64_t tick = 0, std::int64_t direction = 1, Value box = kNull,
             const std::string& role = "contact") {
    if (is_null(box))
        box = json(axis == "X" ? "[1, -2, -2, 2, 8, 2]" : axis == "Z" ? "[-2, -2, 1, 2, 8, 2]" : "[-2, 3, -2, 2, 4, 2]");
    const int a = axis == "X" ? 0 : axis == "Y" ? 1 : 2;
    const double width = axis == "Y" ? kBodyHeight : kHalfWidth;
    const Array& b = items(box);
    const Num plane = direction > 0 ? sub(num(b[a]), flt(width))
                                    : add(num(b[a + 3]), axis == "Y" ? whole(0) : flt(width));
    return {{"leg", integer_value(0)}, {"offset", integer_value(tick)}, {"axis", text(axis)},
            {"direction", integer_value(direction)}, {"plane", value(plane)}, {"boxes", array({box})},
            {"surface", kNull}, {"regions", array({expanded_face(b, a, flt(1e-6))})}, {"role", text(role)}};
}

Value ev(const std::string& axis, std::int64_t tick = 0, std::int64_t direction = 1, Value box = kNull,
         const std::string& role = "contact") {
    return object(event(axis, tick, direction, std::move(box), role));
}

std::vector<Array> combinations(const Array& pool, std::int64_t max_events = 3, std::int64_t limit = 1000,
                                const Array& ladder_windows = {}) {
    ContactCombinations stream(pool, max_events, limit, ladder_windows, {}, false);
    std::vector<Array> out;
    while (auto chosen = stream.next()) out.push_back(*chosen);
    return out;
}

Value profiles(const Value& source_top, const Value& target_top, const Array& opportunities, std::int64_t max_inputs,
               std::int64_t max_events, std::int64_t limit) {
    return generate_contact_profiles(source_top, target_top, opportunities, max_inputs, max_events, limit, std::nullopt,
                                     std::nullopt, {}, {}, std::nullopt);
}

Value slice(const Value& list, std::size_t begin, std::size_t end) {
    const Array& all = items(list);
    return array(Array(all.begin() + static_cast<std::ptrdiff_t>(begin), all.begin() + static_cast<std::ptrdiff_t>(end)));
}

Value concat(const Value& a, const Value& b) {
    Array out = items(a);
    out.insert(out.end(), items(b).begin(), items(b).end());
    return array(out);
}

Array walls_where(const Value& plan, const std::function<bool(const std::string&)>& matches) {
    Array out;
    for (const Value& w : items(key(plan, "walls")))
        if (matches(as_text(key(w, "name")))) out.push_back(w);
    return out;
}

Value route_request(const Array& contacts) {
    return object(with(fields(json(R"({"version": 1, "initial": {"position": [0, 1, 0], "velocity": [0, 0, 0]},
        "blocks": [{"bounds": [-1, 1, -1, 1], "top": 1}, {"bounds": [0, 2, 0, 2], "top": 1}],
        "airtimes": [4], "sharedMovement": true})")), "contactEvents", array(contacts)));
}

Value with_rest_carry(const Value& request) {
    Object r = fields(request);
    put(r, "initial", object(with(fields(at(r, "initial")), "velocity",
                                  array({integer_value(0), real(kRestCarry), integer_value(0)}))));
    return object(r);
}

TEST(CombinationTests, SelectedHitCanTouchItsAvoidanceFaceWithoutErasingOtherClearance) {
    const Object h = event("X", 1);
    const Value plane = at(h, "plane");
    Object request = fields(json(R"({"version": 1, "initial": {"position": [0, 1, 0]},
        "blocks": [{"bounds": [-1, 1, -1, 1], "top": 1}, {"bounds": [-1, 1, -1, 1], "top": 1}],
        "airtimes": [4], "sharedMovement": true})"));
    put(request, "initial", object(with(fields(at(request, "initial")), "velocity",
                                        array({integer_value(0), real(kRestCarry), integer_value(0)}))));
    put(request, "contactEvents", array({object(h)}));
    put(request, "passages", array({object({{"leg", integer_value(0)}, {"solidIndex", integer_value(0)},
                                            {"faces", array({object({{"axis", text("X")}, {"direction", integer_value(-1)},
                                                                     {"plane", plane}})})},
                                            {"gates", array({})}})}));
    const Value r = prepare_route(object(request));
    const Value p = schedule(r, {0});
    const Array walls = walls_where(p, [](const std::string& n) { return n == "blockage:0"; });
    std::optional<Value> at_two;
    bool others_below = true;
    for (const Value& w : walls) {
        if (as_int(key(w, "t1")) == 2) {
            if (!at_two) at_two = key(w, "rhs");
        } else {
            others_below = others_below && num(key(w, "rhs")).value < num(plane).value;
        }
    }
    ASSERT_TRUE(at_two);
    EXPECT_TRUE(py_eq(plane, *at_two));
    EXPECT_TRUE(others_below);
    const Object face{{"axis", text("X")}, {"direction", integer_value(-1)}, {"plane", real(num(plane).value + .1)}};
    EXPECT_TRUE(py_eq(real(kSolverMargin), value(face_clearance(fields(r), 0, 2, face))));
}

TEST(CombinationTests, EverySameTickAxisSubsetAndTwoTickPairIsGenerated) {
    Array pool;
    for (std::int64_t t : {0, 1})
        for (const char* a : {"X", "Y", "Z"}) pool.push_back(ev(a, t));
    using Signature = std::vector<std::pair<std::int64_t, std::string>>;
    auto signature = [](const Array& c) {
        Signature s;
        for (const Value& e : c) s.emplace_back(as_int(key(e, "offset")), as_text(key(e, "axis")));
        return s;
    };
    std::set<Signature> actual, expected;
    for (const Array& c : combinations(pool, 6, 10000)) actual.insert(signature(c));
    for (unsigned mask = 1; mask < (1u << pool.size()); ++mask) {
        Array c;
        for (std::size_t i = 0; i < pool.size(); ++i)
            if (mask & (1u << i)) c.push_back(pool[i]);
        expected.insert(signature(c));
    }
    EXPECT_EQ(expected, actual);
    EXPECT_EQ(63u, actual.size());
}

TEST(CombinationTests, FreeGapIsIndependentButFullLadderSequenceIsCombined) {
    const Array pool{ev("X", 0), ev("Y", 3), ev("Z", 8)};
    EXPECT_EQ(3u, combinations(pool, 3, 100).size());
    const auto combined = combinations(pool, 3, 100, items(json(R"([{"leg": 0, "start": 0, "end": 8}])")));
    EXPECT_EQ(7u, combined.size());
}

TEST(CombinationTests, DifferentBlocksAndNormalSignsDoNotFilterCombinationTypes) {
    for (std::int64_t xs : {-1, 1})
        for (std::int64_t zs : {-1, 1}) {
            Object x = event("X", 0, xs), z = event("Z", 0, zs);
            put(x, "blockId", text("a"));
            put(z, "blockId", text("b"));
            EXPECT_EQ(3u, combinations({object(x), object(z)}, 3, 100).size());
        }
}

TEST(CombinationTests, ConflictingPlaneRejectedAndCompatibleDuplicateMerged) {
    const Value c = json(R"({"state": 1, "axis": 0, "plane": 0.7, "direction": 1})");
    EXPECT_TRUE(py_eq(array({c}), array(merge_contacts({c, c}, false))));
    for (const Value& changed : {object(with(fields(c), "plane", real(.8))),
                                 object(with(fields(c), "direction", integer_value(-1)))})
        EXPECT_THROW(merge_contacts({c, changed}, false), std::invalid_argument);
    EXPECT_EQ(2u, combinations({ev("X"), ev("X", 0, -1)}, 3, 100).size());
}

TEST(CombinationTests, TouchingCoplanarCeilingsAreOneContactWithBothMembers) {
    const Value boxes = json("[[0, 3, 0, 1, 4, 1], [1, 3, 0, 2, 4, 1]]");
    const Array opportunities = ceiling_opportunities(items(boxes), 12);
    EXPECT_EQ(12u, combinations(opportunities, 1).size());
    const Value generated = profiles(real(0.), real(0.), opportunities, 200, 1, 1000);
    const Array& found = items(key(generated, "profiles"));
    ASSERT_EQ(1u, found.size());
    const Array& events = items(key(found[0], "contactEvents"));
    ASSERT_EQ(1u, events.size());
    EXPECT_TRUE(py_eq(array({integer_value(4), boxes}), array({key(events[0], "offset"), key(events[0], "boxes")})));
    const Num margin = flt(kSolverMargin);
    const Value region = concat(slice(expanded_face(items(items(boxes)[0]), 1, margin), 0, 2),
                                slice(expanded_face(items(items(boxes)[1]), 1, margin), 2, 4));
    EXPECT_TRUE(py_eq(array({region}), key(events[0], "regions")));
}

TEST(CombinationTests, SameTickAlternativesAreNeverCombined) {
    const Array pool{ev("Y", 4, 1, json("[0, 3, 0, 1, 4, 1]")), ev("Y", 4, 1, json("[1, 3, 3, 2, 4, 4]"))};
    EXPECT_EQ(2u, combinations(pool, 1).size());
    EXPECT_EQ(2u, combinations(pool, 2).size());
}

TEST(CombinationTests, EventsAndBeforeAfterAvoidanceFollowRunInsertion) {
    Array contacts;
    for (Object e : {event("X"), event("Z", 1), event("Y", 1)}) {
        put(e, "avoidBefore", json(R"([{"mode": "Z", "t1": 0, "cmp": "GE", "rhs": -0.5}])"));
        put(e, "avoidAfter", json(R"([{"mode": "X", "t1": 2, "cmp": "LE", "rhs": 2}])"));
        contacts.push_back(object(e));
    }
    const Value r = prepare_route(with_rest_carry(route_request(contacts)));
    const Value a = schedule(r, {0}), b = schedule(r, {3});
    for (const char* field : {"sceneContacts", "verticalContacts"}) {
        Array shifted, later;
        for (const Value& c : items(key(a, field))) shifted.push_back(integer_value(as_int(key(c, "state")) + 3));
        for (const Value& c : items(key(b, field))) later.push_back(key(c, "state"));
        EXPECT_TRUE(py_eq(array(shifted), array(later))) << field;
    }
    auto contact = [](const std::string& n) { return n.rfind("contact:", 0) == 0; };
    Array x, y;
    for (const Value& w : walls_where(a, contact)) x.push_back(integer_value(as_int(key(w, "t1")) + 3));
    for (const Value& w : walls_where(b, contact)) y.push_back(key(w, "t1"));
    EXPECT_TRUE(py_eq(array(x), array(y)));
    EXPECT_TRUE(py_eq(json("[]"), key(schedule(r, {3}, "run"), "sceneContacts")));
    EXPECT_TRUE(walls_where(a, [](const std::string& n) { return n.find("reverse") != std::string::npos; }).empty());
}

TEST(CombinationTests, ContactOnLandingInputAndActualStepHaveExplicitRepresentation) {
    const Array contacts{ev("X", 3), ev("Y", 3, -1, json("[-2, 0, -2, 2, 1, 2]"), "landing")};
    const Value r = prepare_route(with_rest_carry(route_request(contacts)));
    std::set<std::int64_t> states;
    const Value plan = schedule(r, {0});
    for (const Value& c : items(key(plan, "sceneContacts"))) states.insert(as_int(key(c, "state")));
    EXPECT_EQ((std::set<std::int64_t>{4}), states);
    Object changed = fields(r);
    Array events = items(at(changed, "contactEvents"));
    events[0] = object(with(fields(events[0]), "plane", value(add(num(key(events[0], "plane")), whole(1)))));
    put(changed, "contactEvents", array(events));
    EXPECT_THROW(prepare_route(object(changed)), std::invalid_argument);
}

Value flags(std::initializer_list<bool> values) {
    Array out;
    for (bool v : values) out.push_back(boolean(v));
    return array(out);
}

Value repeated(bool v, std::size_t n) { return array(Array(n, boolean(v))); }

Value trace(const Value& initial, const Value& ladder, const Value& sneak, const Value& hit, const Value& contacts) {
    return trace_ladder_schedule(initial, ladder, sneak, hit, kNull, kNull, integer_value(0), contacts, kNull, true,
                                 real(.005));
}

double at_index(const Value& t, const char* field, std::size_t i) { return num(items(key(t, field)).at(i)).value; }

TEST(MixedVerticalTests, SameTickCeilingClimbRefreshAndNoClimbGiveDifferentCarry) {
    const Value initial = object({{"position", real(1.98)}, {"velocity", real(kClimbCarry)}});
    const Value ceiling = json(R"([{"state": 1, "plane": 2, "direction": 1}])");
    const Value active = trace(initial, repeated(true, 4), repeated(false, 3), flags({true, false, false}), ceiling);
    const Value stopped = trace(initial, repeated(true, 4), repeated(false, 3), repeated(false, 3), ceiling);
    EXPECT_TRUE(py_eq(items(key(stopped, "position")).at(1), items(key(active, "position")).at(1)));
    EXPECT_TRUE(py_eq(real(kClimbCarry), items(key(active, "velocity")).at(1)));
    EXPECT_TRUE(py_eq(real(kRestCarry), items(key(stopped, "velocity")).at(1)));
    EXPECT_GT(at_index(active, "position", 2), at_index(stopped, "position", 2));
}

TEST(MixedVerticalTests, RepeatedCeilingClimbSequenceAndFinalOmission) {
    const Value initial = object({{"position", real(2.)}, {"velocity", real(kClimbCarry)}});
    Array ceilings;
    for (std::int64_t state = 1; state < 6; ++state)
        ceilings.push_back(object({{"state", integer_value(state)}, {"plane", integer_value(2)},
                                   {"direction", integer_value(1)}}));
    const Value active = trace(initial, repeated(true, 7), repeated(false, 6),
                               flags({true, true, true, true, true, false}), array(ceilings));
    const Value stopped = trace(initial, repeated(true, 7), repeated(false, 6),
                                flags({true, true, true, true, false, false}), array(ceilings));
    EXPECT_TRUE(py_eq(array(Array(6, real(2.))), slice(key(active, "position"), 0, 6)));
    EXPECT_TRUE(py_eq(real(kClimbCarry), items(key(active, "velocity")).at(5)));
    EXPECT_TRUE(py_eq(real(kRestCarry), items(key(stopped, "velocity")).at(5)));
    EXPECT_LT(at_index(stopped, "position", 6), 2.);
}

TEST(MixedVerticalTests, NoLadderRefreshOnExitDespiteSameHorizontalHit) {
    for (const Value& ladder : {flags({true, false, false}), flags({false, true, true})}) {
        const Value t = trace(object({{"position", integer_value(2)}, {"velocity", real(kClimbCarry)}}), ladder,
                              repeated(false, 2), flags({true, false}),
                              json(R"([{"state": 1, "plane": 2.05, "direction": 1}])"));
        EXPECT_TRUE(py_eq(real(py_truthy(items(ladder)[1]) ? kClimbCarry : kRestCarry), items(key(t, "velocity")).at(1)));
    }
}

std::set<std::string> axes(const Value& profile) {
    std::set<std::string> out;
    for (const Value& e : items(key(profile, "contactEvents"))) out.insert(as_text(key(e, "axis")));
    return out;
}

TEST(MixedVerticalTests, ProfileRegeneratesAirtimeForWallAndCeilingCombinations) {
    const Value h = ev("X", 0, 1, json("[1, 0, -4, 2, 6, 4]"));
    const Value c = ev("Y", 0, 1, json("[-2, 3, -2, 3, 4, 3]"));
    ContactProfileOptions options;
    options.max_inputs = 30;
    const Value profile = contact_profile(integer_value(1), integer_value(1), {h, c}, options);
    EXPECT_TRUE(py_eq(json("3"), key(profile, "duration")));
    EXPECT_TRUE(py_eq(real(kRestCarry), items(key(profile, "velocity")).at(1)));
    EXPECT_EQ((std::set<std::string>{"X", "Y"}), axes(profile));
    const Value generated = profiles(integer_value(1), integer_value(1), {h, c, ev("Z", 1)}, 30, 3, 100);
    bool all_three = false;
    for (const Value& p : items(key(generated, "profiles")))
        all_three = all_three || axes(p) == std::set<std::string>{"X", "Y", "Z"};
    EXPECT_TRUE(all_three);
}

// PythonCompiler.check_scene's sceneCheck message, with the five seconds the tests pass.
Value check(const Value& scene, const Value& positions, const Value& movement, const Value& ground, const Value& contacts) {
    return check_scene(object({{"action", text("sceneCheck")}, {"scene", scene}, {"positions", positions},
                               {"movement", movement}, {"expectedGround", ground}, {"contacts", contacts}}),
                       5.);
}

bool feasible(const Value& checked) { return py_truthy(key(checked, "feasible")); }

Value box_scene(const Value& solids, bool flat = true) {
    Object scene = fields(json(R"({"version": 1, "profile": "minecraft-1.8.9", "bounds": [-8, -5, -8, 8, 12, 8]})"));
    put(scene, "solids", solids);
    if (flat) put(scene, "stepHeight", integer_value(0));
    return object(scene);
}

TEST(CombinationSceneTests, AdjacentLadderPartsUseExactFiniteFaceAlternatives) {
    const Value boxes = json("[[1, 0, 0, 2, 4, 1], [1, 0, 1, 2, 4, 2]]");
    Array cells;
    for (std::int64_t y = 0; y < 3; ++y)
        for (std::int64_t z = 0; z < 2; ++z) cells.push_back(array({integer_value(0), integer_value(y), integer_value(z)}));
    const Value col = items(ladder_regions(array(cells))).at(0);
    std::optional<Value> wall;
    const Value walls = climb_walls(col, boxes);
    for (const Value& w : items(walls))
        if (as_text(key(w, "axis")) == "X" && as_int(key(w, "direction")) == 1) {
            wall = w;
            break;
        }
    ASSERT_TRUE(wall);
    const Value s = json(R"({"entryState": 0, "exitState": 2, "hit": [true], "ladderTicks": [true, true],
                             "trace": {"position": [1, 1]}})");
    const Value built = schedule_constraints(s, col, *wall, items(entry_channels(col, *wall)).at(0), kNull, integer_value(0));
    Array contacts = items(items(built).at(2));
    EXPECT_EQ(2u, items(key(contacts.at(0), "boxes")).size());
    Object scene = fields(box_scene(boxes, false));
    put(scene, "ladders", array(cells));
    const Value positions = array({json("[0.6, 1, 1.5]"), array({real(1 - kHalfWidth), integer_value(1), real(1.5)})});
    const Value checked = check(object(scene), positions, json("[[0.15, 0, 0]]"), json("[false, false]"), array(contacts));
    EXPECT_TRUE(feasible(checked)) << dumps(checked, true, true);
    contacts[0] = object(with(fields(contacts[0]), "boxes", slice(boxes, 0, 1)));
    EXPECT_FALSE(feasible(check(object(scene), positions, json("[[0.15, 0, 0]]"), json("[false, false]"), array(contacts))));
}

TEST(CombinationSceneTests, CoplanarCeilingReplaysUnderEachMember) {
    const Value boxes = array({array({integer_value(-2), real(2.05 + kBodyHeight), integer_value(-2), integer_value(0),
                                      integer_value(6), integer_value(2)}),
                               array({integer_value(0), real(2.05 + kBodyHeight), integer_value(-2), integer_value(2),
                                      integer_value(6), integer_value(2)})});
    const Value scene = box_scene(boxes);
    const Value plane = at(event("Y", 0, 1, items(boxes)[0]), "plane");
    for (const auto& [x, member] : {std::pair<std::int64_t, std::size_t>{-1, 0}, {1, 1}}) {
        SCOPED_TRACE(member);
        const Value positions = array({array({integer_value(x), real(2.), integer_value(0)}),
                                       array({integer_value(x), plane, integer_value(0)})});
        const Object merged{{"state", integer_value(1)}, {"axis", integer_value(1)}, {"direction", integer_value(1)},
                            {"plane", plane}, {"boxes", boxes}};
        const Value checked = check(scene, positions, json("[[0, 0.12, 0]]"), json("[false, false]"), array({object(merged)}));
        EXPECT_TRUE(feasible(checked)) << dumps(checked, true, true);
        const Value other = object(with(merged, "boxes", array({items(boxes)[1 - member]})));
        EXPECT_FALSE(feasible(check(scene, positions, json("[[0, 0.12, 0]]"), json("[false, false]"), array({other}))));
    }
}

TEST(CombinationSceneTests, AllSameTickAxisCombinationsAndSignsAgainstSharedScene) {
    for (const std::string vertical : {"none", "ceiling", "floor"})
        for (bool xhit : {false, true})
            for (bool zhit : {false, true})
                for (std::int64_t xs : {-1, 1})
                    for (std::int64_t zs : {-1, 1}) {
                        SCOPED_TRACE(vertical + " x=" + std::to_string(xhit) + " z=" + std::to_string(zhit) +
                                     " xs=" + std::to_string(xs) + " zs=" + std::to_string(zs));
                        const double p[3] = {.45 * xs, 2., .45 * zs};
                        const double displacement[3] = {.2 * xs, vertical != "floor" ? .12 : -.12, .2 * zs};
                        Value next_p[3];
                        for (int a = 0; a < 3; ++a) next_p[a] = real(p[a] + displacement[a]);
                        Array solids, contacts;
                        for (const auto& [axis, hit, sign] : {std::tuple<std::string, bool, std::int64_t>{"X", xhit, xs},
                                                              {"Z", zhit, zs}}) {
                            if (!hit) continue;
                            Array box = items(json(axis == "X" ? "[0.85, -2, -3, 1.85, 8, 3]" : "[-3, -2, 0.85, 3, 8, 1.85]"));
                            const int a = axis == "X" ? 0 : 2;
                            if (sign < 0) {
                                const Value lo = box[a], hi = box[a + 3];
                                box[a] = negated(hi);
                                box[a + 3] = negated(lo);
                            }
                            const Object e = event(axis, 0, sign, array(box));
                            next_p[a] = at(e, "plane");
                            solids.push_back(array(box));
                            contacts.push_back(object({{"state", integer_value(1)}, {"axis", integer_value(a)},
                                                       {"direction", integer_value(sign)}, {"plane", at(e, "plane")},
                                                       {"boxes", array({array(box)})}}));
                        }
                        if (vertical != "none") {
                            const Value box = vertical == "ceiling"
                                                  ? array({integer_value(-3), real(2.05 + kBodyHeight), integer_value(-3),
                                                           integer_value(3), integer_value(6), integer_value(3)})
                                                  : json("[-3, 0, -3, 3, 1.95, 3]");
                            const Object e = event("Y", 0, vertical == "ceiling" ? 1 : -1, box);
                            next_p[1] = at(e, "plane");
                            solids.push_back(box);
                            contacts.push_back(object({{"state", integer_value(1)}, {"axis", integer_value(1)},
                                                       {"direction", at(e, "direction")}, {"plane", at(e, "plane")},
                                                       {"boxes", array({box})}}));
                        }
                        const Value scene = box_scene(array(solids));
                        const Value positions = array({array({real(p[0]), real(p[1]), real(p[2])}),
                                                       array({next_p[0], next_p[1], next_p[2]})});
                        const Value movement = array({array({real(displacement[0]), real(displacement[1]),
                                                             real(displacement[2])})});
                        const Value ground = array({boolean(false), boolean(vertical == "floor")});
                        const Value checked = check(scene, positions, movement, ground, array(contacts));
                        EXPECT_TRUE(feasible(checked)) << dumps(checked, true, true);
                        for (std::size_t index = 0; index < contacts.size(); ++index) {
                            Array missing = contacts;
                            missing.erase(missing.begin() + static_cast<std::ptrdiff_t>(index));
                            if (as_int(key(contacts[index], "axis")) != 1 || vertical == "ceiling")
                                EXPECT_FALSE(feasible(check(scene, positions, movement, ground, array(missing))));
                        }
                    }
}

TEST(CombinationSceneTests, SelectedStepIsCheckedAsStepNotAFictitiousDownwardClip) {
    const Value floor = json("[-2, 0, -2, 1, 1, 2]"), stair = json("[1, 0, -2, 3, 1.5, 2]");
    const Value scene = box_scene(array({floor, stair}), false);
    Object selected{{"state", integer_value(1)}, {"axis", integer_value(1)}, {"direction", integer_value(-1)},
                    {"plane", real(1.5)}, {"boxes", array({stair})}, {"step", boolean(true)}};
    const Value positions = json("[[0.5, 1, 0], [1.0, 1.5, 0]]");
    const Value movement = array({array({real(.5), real(kRestCarry), integer_value(0)})});
    const Value checked = check(scene, positions, movement, json("[true, true]"), array({object(selected)}));
    EXPECT_TRUE(feasible(checked)) << dumps(checked, true, true);
    put(selected, "plane", real(1.4));
    EXPECT_FALSE(feasible(check(scene, positions, movement, json("[true, true]"), array({object(selected)}))));
}

TEST(CombinationSceneTests, StepCanRetainXZContactsFromTheSelectedStepPath) {
    const Value floor = json("[-2, 0, -2, 1, 1, 3]"), stair = json("[1, 0, -2, 3, 1.5, 3]");
    const Value xwall = json("[1.5, 0, -3, 2, 6, 3]"), zwall = json("[-3, 0, 1.5, 3, 6, 2]");
    const Value scene = box_scene(array({floor, stair, xwall, zwall}), false);
    const Array selected{
        object({{"state", integer_value(1)}, {"axis", integer_value(1)}, {"direction", integer_value(-1)},
                {"plane", real(1.5)}, {"boxes", array({stair})}, {"step", boolean(true)}}),
        object({{"state", integer_value(1)}, {"axis", integer_value(0)}, {"direction", integer_value(1)},
                {"plane", real(1.5 - kHalfWidth)}, {"boxes", array({xwall})}}),
        object({{"state", integer_value(1)}, {"axis", integer_value(2)}, {"direction", integer_value(1)},
                {"plane", real(1.5 - kHalfWidth)}, {"boxes", array({zwall})}})};
    const Value positions = array({json("[0.5, 1, 0.5]"), array({real(1.5 - kHalfWidth), real(1.5), real(1.5 - kHalfWidth)})});
    const Value movement = array({array({real(.8), real(kRestCarry), real(.8)})});
    const Value checked = check(scene, positions, movement, json("[true, true]"), array(selected));
    EXPECT_TRUE(feasible(checked)) << dumps(checked, true, true);
    for (std::int64_t axis : {0, 2}) {
        Array missing;
        for (const Value& e : selected)
            if (as_int(key(e, "axis")) != axis) missing.push_back(e);
        EXPECT_FALSE(feasible(check(scene, positions, movement, json("[true, true]"), array(missing))));
    }
}

}  // namespace
}  // namespace pkc
