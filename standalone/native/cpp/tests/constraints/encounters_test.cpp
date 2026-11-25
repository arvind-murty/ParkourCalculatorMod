#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/constraints/variants.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

using Box6 = std::array<double, 6>;
using Point = std::array<double, 2>;

Value reals(const std::vector<double>& values) {
    Array out;
    for (double v : values) out.push_back(real(v));
    return array(out);
}

Value box_value(const Box6& box) { return reals(std::vector<double>(box.begin(), box.end())); }

// source()'s keyword arguments.
struct Args {
    int n = 3;
    std::optional<std::vector<double>> y;
    Point position{-1., 0.};
    Array walls;
    std::vector<Box6> boxes{{0., 0., -.2, 1., 3., .2}};
    Object profile;
    double magnitude = 1., friction = .9;
    Value state = kNull;
    std::int64_t settled = 0;
    std::optional<std::vector<std::pair<std::int64_t, std::vector<std::int64_t>>>> segment_solids;
    std::optional<Obstacles> obstacles;
    Array walk_offs;
    std::function<void()> check;  // the Python's owner.check replacement
};

Args with_box(Args a, const Box6& box) {
    a.boxes = {box};
    return a;
}

// reachable_envelopes(model, y) as the Python returns it: with its `model` entry, which the native result leaves out.
Value envelopes(const Value& model, const Value& y) {
    Object e = fields(reachable_envelopes(model, y, std::nullopt));
    e.emplace_back("model", model);
    return object(std::move(e));
}

struct Source {
    std::unique_ptr<ConstraintVariants> owner;
    Value envelopes;
};

// The Python test's source(): one ConstraintVariants over a straight-line model.
Source source(const Args& a) {
    const std::vector<double> y = a.y.value_or(std::vector<double>(a.n + 1, 1.));
    const Value model = object({{"ticks", integer_value(a.n)},
                                {"position", reals({a.position[0], a.position[1]})},
                                {"velocity", reals({0., 0.})},
                                {"magnitude", reals(std::vector<double>(a.n, a.magnitude))},
                                {"friction", reals(std::vector<double>(a.n, a.friction))},
                                {"walls", array(a.walls)},
                                {"threshold", real(0.)}});
    Object profile{{"position", reals(y)}};
    for (const auto& [k, v] : a.profile) profile.emplace_back(k, v);
    Array solids, indices;
    for (std::size_t i = 0; i < a.boxes.size(); ++i) {
        solids.push_back(box_value(a.boxes[i]));
        indices.push_back(integer_value(static_cast<std::int64_t>(i)));
    }
    VariantInputs inputs;
    inputs.route = object({});
    inputs.profile = object(profile);
    inputs.geometry = object({{"solids", array(solids)}});
    inputs.envelopes = envelopes(model, reals(y));
    inputs.scope = object({{"through", integer_value(a.n)}, {"solidIndices", array(indices)}});
    inputs.walk_offs = a.walk_offs;
    inputs.segment_solids = a.segment_solids;
    inputs.settled = a.settled;
    inputs.check = a.check;
    Source s{nullptr, inputs.envelopes};
    s.owner = std::make_unique<ConstraintVariants>(std::move(inputs), a.obstacles, a.state);
    return s;
}

std::vector<Value> drain(ConstraintVariants& owner, std::size_t limit = SIZE_MAX) {
    std::vector<Value> out;
    while (out.size() < limit)
        if (auto v = owner.next()) out.push_back(*v);
        else break;
    return out;
}

Value list_of(const std::vector<Value>& values) { return array(Array(values.begin(), values.end())); }

Array owner_items(const ConstraintVariants& owner) { return items(key(owner.state(), "items")); }

bool has(const Value& object_value, const char* name) { return get(fields(object_value), name) != nullptr; }

double d(const Value& v) {
    double out = 0.;
    numeric(v, out);
    return out;
}

// tests/support/obstacle_faces.faces: the six expanded faces of one box.
struct Face {
    char axis;
    int direction;
    double plane;
};
std::vector<Face> faces(const Box6& box) {
    Box b;
    for (int i = 0; i < 6; ++i) b[i] = flt(box[i]);
    const auto bounds = expanded_box(b);
    std::vector<Face> out;
    for (int i = 0; i < 3; ++i)
        for (int sign : {-1, 1}) out.push_back({"XYZ"[i], sign, bounds[i + (sign > 0 ? 3 : 0)].value});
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
                for (const Face& f : faces(box)) {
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
        const Value* t1 = get(row, "t1");
        const std::int64_t t = std::get<std::int64_t>((t1 ? *t1 : at(row, "offset")).data);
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

// EncounterTests.assert_paths_covered.
int assert_paths_covered(const std::vector<Value>& variants, const std::vector<Box6>& boxes, const std::vector<double>& y,
                         const Point& initial) {
    int covered = 0;
    for (int first = 0; first < 360; first += 45)
        for (int second = 0; second < 360; second += 45) {
            std::vector<Point> positions{initial};
            for (int angle : {first, second}) {
                const double r = angle * (M_PI / 180.0);  // math.radians
                positions.push_back({positions.back()[0] + 2 * std::cos(r), positions.back()[1] + 2 * std::sin(r)});
            }
            if (clear(boxes, y, positions)) {
                ++covered;
                EXPECT_TRUE(any_satisfies(variants, positions)) << first << "," << second;
            }
        }
    return covered;
}

TEST(EncounterTests, CarriedWalkOffFacesAreOneItemOverTheirOptions) {
    const Value east = json(R"({"leg": 0, "offset": 1, "mode": "X", "cmp": "GE", "rhs": -0.5, "name": "walk_off:start"})");
    const Value north = object(with(with(fields(east), "mode", text("Z")), "rhs", real(.5)));
    auto variants = [&](const Array& options, std::int64_t settled = 0) {
        Args a;
        a.obstacles = Obstacles{};
        a.settled = settled;
        a.walk_offs = {object({{"offset", integer_value(1)}, {"solids", json("[0]")}, {"options", array(options)}})};
        Source s = source(a);
        Array out;
        for (const Value& v : drain(*s.owner)) {
            Array kinds;
            for (const Value& c : items(key(v, "branchChoices"))) kinds.push_back(key(c, "kind"));
            out.push_back(array({key(v, "rows"), array(kinds)}));
        }
        return array(out);
    };
    const Value walk = json(R"(["walk_off"])");
    EXPECT_TRUE(py_eq(array({array({array({east}), walk}), array({array({north}), walk})}), variants({east, north})));
    EXPECT_TRUE(py_eq(array({array({array({east}), walk})}), variants({east})));
    EXPECT_TRUE(py_eq(json("[[[], []]]"), variants({east, north}, 2)));
}

TEST(EncounterTests, ConditionedClearBridgeDoesNotRemoveAnOppositeExitFace) {
    // Z- -> X- -> Z+; A already guarantees the X- portion. Only the Z+
    // requirement remains to be chosen for this box. It must not be rejected
    // as an impossible same-axis switch from its known Z- source geometry.
    Args a = with_box(Args{}, {0., 0., 0., 1., 3., 1.});
    for (int t : {1, 2})
        a.walls.push_back(object({{"mode", text("X")}, {"t1", integer_value(t)}, {"cmp", text("LE")}, {"rhs", real(-.4)}}));
    a.n = 3;
    a.position = {.5, -1.};
    a.magnitude = 3.;
    a.friction = 0.;
    Source s = source(a);
    const std::vector<Point> positions{{.5, -1.}, {-2.5, -1.}, {-2.5, 2.}, {.5, 2.}};
    EXPECT_TRUE(any_satisfies(drain(*s.owner), positions));
}

TEST(EncounterTests, MeaningfulVerticalWindowsCanExceedOldSwitchCounts) {
    Args a;
    a.n = 6;
    a.y = std::vector<double>{1., 5., 1., 5., 1., 5., 1.};
    Source s = source(a);
    const std::vector<Value> options = drain(*s.owner, 30);
    EXPECT_FALSE(options.empty());
    bool found = false;
    for (const Value& v : options)
        for (const Value& p : items(key(v, "selectedPassages")))
            found = found || (d(key(key(p, "blockageCounts"), "total")) > 3 && d(key(key(p, "blockageCounts"), "vertical")) > 2);
    EXPECT_TRUE(found);
}

TEST(EncounterTests, WholeOverOrUnderClearanceHasNoHorizontalRows) {
    for (double height : {5., -3.}) {
        Args a;
        a.y = std::vector<double>(4, height);
        Source s = source(a);
        const std::vector<Value> options = drain(*s.owner);
        ASSERT_EQ(1u, options.size());
        EXPECT_TRUE(py_eq(json("[]"), key(options[0], "rows")));
        EXPECT_TRUE(py_eq(json("[]"), key(options[0], "selectedPassages")));
    }
}

TEST(EncounterTests, HeadHitIsNotALandingSegmentButSelectedFloorIs) {
    const Value profile = json(R"({"grounded": [false, false, false, false, false, false, false, false], "contactEvents": [
        {"axis": "Y", "direction": 1, "offset": 1, "role": "ceiling"},
        {"axis": "Y", "direction": -1, "offset": 4, "role": "landing"}]})");
    using Segments = std::vector<std::pair<std::int64_t, std::int64_t>>;
    EXPECT_EQ((Segments{{0, 5}, {5, 7}}), landing_segments(fields(profile), 7));
    EXPECT_EQ((Segments{{0, 3}}), landing_segments(fields(profile), 3));
}

TEST(EncounterTests, WalkPausedInsideARegionItemResumesWithoutRepeats) {
    Array options;
    for (double v : {-.5, .5, 1.5})
        options.push_back(array({object({{"leg", integer_value(0)}, {"offset", integer_value(2)}, {"mode", text("X")},
                                         {"cmp", text("LE")}, {"rhs", real(v)}, {"name", text("contact:region")}})}));
    Args a;
    a.profile = {{"regionChoices", array({object({{"offset", integer_value(2)}, {"surface", text("surface:test")},
                                                  {"owner", text("c")}, {"options", array(options)}})})}};
    const std::vector<Value> expected = drain(*source(a).owner);
    EXPECT_FALSE(expected.empty());
    for (int stop = 1; stop < 60; ++stop) {
        int calls = 0;
        Args paused = a;
        paused.check = [&] {
            if (++calls == stop) throw Timeout("paused");
        };
        Source owner = source(paused);
        std::vector<Value> actual;
        try {
            while (auto v = owner.owner->next()) actual.push_back(*v);
        } catch (const Timeout&) {
        }
        Args resumed = a;
        resumed.state = json(dumps(owner.owner->state(), false, false));
        for (const Value& v : drain(*source(resumed).owner)) actual.push_back(v);
        EXPECT_TRUE(py_eq(list_of(expected), list_of(actual))) << stop;
    }
}

TEST(EncounterTests, RegionItemBeyondTheScopeIsLeftForALaterLeg) {
    Args a;
    a.profile = {{"regionChoices", json(R"([{"offset": 4, "surface": "surface:test", "owner": "c", "options": [[], []]}])")}};
    bool found = false;
    for (const Value& i : owner_items(*source(a).owner))
        found = found || py_equal(get_or_null(fields(i), "role"), text("contact_region"));
    EXPECT_FALSE(found);
}

TEST(EncounterTests, RejectedFacesOptionsAndScreenedAlternativesAreLoggedWithTheirCounts) {
    Source s = source(Args{});
    drain(*s.owner);
    const Value state = s.owner->state();
    const Value& metrics = key(state, "metrics");
    const Array& log = items(key(state, "encounterLog"));
    EXPECT_TRUE(py_eq(integer_value(static_cast<std::int64_t>(log.size())), key(metrics, "preparedEncounters")));
    std::int64_t faces_total = 0, phases_total = 0;
    for (const Value& e : log) {
        faces_total += static_cast<std::int64_t>(items(key(e, "excludedFaces")).size());
        phases_total += static_cast<std::int64_t>(items(key(e, "coveredPhases")).size());
    }
    EXPECT_TRUE(py_eq(integer_value(faces_total), key(metrics, "excludedFaces")));
    EXPECT_TRUE(py_eq(integer_value(phases_total), key(metrics, "excludedPhases")));
    std::int64_t duplicate = 0, dominated = 0;
    for (const Value& dropped : items(key(state, "droppedOptions"))) {
        duplicate += as_text(key(dropped, "reason")) == "duplicate";
        dominated += as_text(key(dropped, "reason")) == "dominated";
    }
    EXPECT_TRUE(py_eq(array({key(metrics, "duplicateOptions"), key(metrics, "dominatedOptions")}),
                      array({integer_value(duplicate), integer_value(dominated)})));
    std::vector<Value> screened;
    for (const Value& e : items(key(state, "screenExclusions")))
        if (has(e, "item")) screened.push_back(e);
    EXPECT_FALSE(screened.empty());
    const Array all = items(key(state, "items"));
    for (const Value& entry : screened) {
        EXPECT_TRUE(py_eq(json("0"), key(all.at(std::get<std::int64_t>(key(entry, "item").data)), "clusterId")));
        EXPECT_TRUE(py_truthy(key(entry, "optionRows")));
    }
}

// tests/support/checkpoint_guidance.flat_scene.
Value flat_scene() {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-10, -5, -10, 20, 12, 10],
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0.25, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "start", "goalBlock": "goal", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]}, {"id": "goal", "boxes": [[5, 0, -1, 6, 1, 1]]}],
        "movementSearch": {"types": ["normal"], "maxInputs": 30, "maxPrefixes": 96, "maxQueuedPrefixes": 128,
                           "maxChoicesPerType": 16}})"));
}

TEST(EncounterTests, LegacyLocalCapFieldsAreRemovedFromNormalizedPolicy) {
    Object request = fields(flat_scene());
    for (const char* k : {"maxContactBranches", "maxPassageCandidates"}) put(request, k, integer_value(1));
    for (const char* k : {"maxBlockagesPerObstacle", "maxHorizontalBlockagesPerObstacle", "maxVerticalBlockagesPerObstacle"})
        put(request, k, integer_value(0));
    const Value normalized = prepare_scene(object(request));
    const Value base = flat_scene();
    for (const auto& [k, v] : request)
        if (!get(fields(base), k)) EXPECT_EQ(nullptr, get(fields(normalized), k)) << k;
}

TEST(EncounterTests, SmallExactPathsAreCoveredIncludingVerticalAndReflectedGeometry) {
    // Independent Y/X/Z axis sweeps, rather than the old generator's strings.
    // Two inputs cannot complete and re-enter a box encounter in these controls.
    struct Case {
        double shift;
        int sign;
        std::vector<double> y;
    };
    for (const Case& c : std::vector<Case>{{0., 1, {1., 1., 1.}}, {13., -1, {1., 1., 1.}}, {0., 1, {1., 4., 1.}},
                                           {0., 1, {-2., 1., -2.}}}) {
        const Box6 box{c.shift, 0., -.2, c.shift + 1., 3., .2};
        const Point initial{c.sign == 1 ? c.shift - 1. : c.shift + 2., 0.};
        Args a = with_box(Args{}, box);
        a.n = 2;
        a.y = c.y;
        a.position = initial;
        a.magnitude = 2.;
        a.friction = 0.;
        const std::vector<Value> variants = drain(*source(a).owner);
        EXPECT_FALSE(variants.empty());
        EXPECT_GT(assert_paths_covered(variants, {box}, c.y, initial), 0);
    }
}

TEST(EncounterTests, FlushBoxesAreOneClusterWhosePathsAreCovered) {
    // A tall box with a lower one flush on its east side: one obstacle whose
    // sides change when the player rises above the lower box.
    const std::vector<Box6> boxes{{0., 0., -.2, 1., 3., .2}, {1., 0., -.6, 2., 1.5, .2}};
    for (const std::vector<double>& y : std::vector<std::vector<double>>{
             {1., 1., 1.}, {1., 2.5, 1.}, {1., 2.5, 2.5}, {2.5, 1., 2.5}})
        for (const Point& initial : {Point{-1., 0.}, Point{2.5, -1.5}}) {
            Args a;
            a.n = 2;
            a.y = y;
            a.boxes = boxes;
            a.position = initial;
            a.magnitude = 2.;
            a.friction = 0.;
            Source s = source(a);
            int clusters = 0;
            for (const Value& i : owner_items(*s.owner)) clusters += has(i, "clusterId");
            EXPECT_EQ(1, clusters);
            const std::vector<Value> variants = drain(*s.owner);
            EXPECT_GT(assert_paths_covered(variants, boxes, y, initial), 0);
            for (const Value& v : variants)
                for (const Value& p : items(key(v, "selectedPassages")))
                    EXPECT_TRUE(py_eq(json(R"([[0, 1], "solid:0+solid:1"])"), array({key(p, "members"), key(p, "blockId")})));
        }
}

TEST(EncounterTests, StayingWestWhileRisingOverTheLowerBoxIsOneSide) {
    // South, then west of the low box, above it (west of the tall one only),
    // and back down: the nested west sides are one side, not a revisit.
    const std::vector<Box6> boxes{{0., 0., 0., 1., 3., 1.}, {-1., 0., 0., 0., 1.5, 1.}};
    const std::vector<double> y{1., 1., 1., 2.5, 1.};
    const std::vector<Point> positions{{-.5, -1.}, {-2., -1.}, {-2., .5}, {-2., .5}, {-2., .5}};
    EXPECT_TRUE(clear(boxes, y, positions));
    Args a;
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
        EXPECT_TRUE(py_eq(array(path), held));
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

TEST(EncounterTests, AStretchBuildsItsObstacleFromReachableMembers) {
    // Two touching solids form one cluster; a stretch that reaches only the first sees it alone.
    const std::vector<Box6> boxes{{0., 0., -.2, 1., 3., .2}, {1., 0., -.2, 2., 3., .2}};
    Args a;
    a.boxes = boxes;
    Array members;
    for (const Value& i : owner_items(*source(a).owner))
        if (has(i, "clusterId")) members.push_back(key(i, "members"));
    EXPECT_TRUE(py_eq(json("[[0, 1]]"), array(members)));
    a.segment_solids = std::vector<std::pair<std::int64_t, std::vector<std::int64_t>>>{{0, {0}}};
    Array pairs;
    for (const Value& i : owner_items(*source(a).owner))
        if (has(i, "clusterId")) pairs.push_back(array({key(i, "members"), key(i, "basis")}));
    EXPECT_TRUE(py_eq(json("[[[0], [0]]]"), array(pairs)));
}

TEST(EncounterTests, SettledStretchesGetNoItem) {
    const Value airborne = json(R"({"grounded": [false, false, true, false, false]})");
    EXPECT_EQ(2, settled_through(fields(airborne), 4));
    EXPECT_EQ(4, settled_through(fields(json(R"({"grounded": [false, false, false, false, true]})")), 4));
    using Stretches = std::set<std::pair<std::int64_t, std::int64_t>>;
    auto stretches_of = [](const ConstraintVariants& owner) {
        Stretches out;
        for (const Value& i : owner_items(owner))
            if (has(i, "clusterId"))
                out.emplace(std::get<std::int64_t>(key(i, "begin").data), std::get<std::int64_t>(key(i, "end").data));
        return out;
    };
    auto stretches = [&](std::int64_t settled) {
        Args a;
        a.n = 4;
        a.profile = fields(airborne);
        a.settled = settled;
        return stretches_of(*source(a).owner);
    };
    EXPECT_EQ((Stretches{{0, 2}, {2, 4}}), stretches(0));
    EXPECT_EQ((Stretches{{2, 4}}), stretches(2));
    // A conflict-driven obstacle a re-solve hit on a settled stretch gets its item there.
    Args hit;
    hit.n = 4;
    hit.profile = fields(airborne);
    hit.settled = 2;
    hit.obstacles = Obstacles{{0, 0}};
    EXPECT_EQ((Stretches{{0, 2}}), stretches_of(*source(hit).owner));
}

TEST(EncounterTests, ConflictDrivenGeneratorEnumeratesOnlyHitObstacles) {
    const std::vector<Box6> boxes{{0., 0., -.2, 1., 3., .2}, {0., 0., 4., 1., 3., 5.}};
    Args a;
    a.boxes = boxes;
    a.obstacles = Obstacles{};
    Source s = source(a);
    Array clustered;
    for (const Value& i : owner_items(*s.owner))
        if (has(i, "clusterId")) clustered.push_back(i);
    EXPECT_TRUE(py_eq(json("[]"), array(clustered)));
    EXPECT_TRUE(py_eq(json("[]"), key(drain(*s.owner).at(0), "rows")));
    const std::unique_ptr<ConstraintVariants> hit = s.owner->with_obstacles({s.owner->obstacle_key(1, 0)});
    Array members;
    for (const Value& i : owner_items(*hit))
        if (has(i, "clusterId")) members.push_back(key(i, "members"));
    EXPECT_TRUE(py_eq(json("[[1]]"), array(members)));
    EXPECT_TRUE(py_eq(json("[[0, 1]]"), key(hit->state(), "obstacles")));
    // A saved state keeps its obstacle set.
    Args resumed = a;
    resumed.state = json(dumps(hit->state(), false, false));
    const Source r = source(resumed);
    EXPECT_EQ(std::optional<Obstacles>(Obstacles{{0, 1}}), r.owner->obstacles());
}

TEST(EncounterTests, AHitObstacleGetsThePassagesFullEnumerationGivesIt) {
    Args a;
    a.n = 4;
    a.magnitude = 1.;
    a.friction = 0.;
    const std::vector<Value> whole = drain(*source(a).owner);
    a.obstacles = Obstacles{{0, 0}};
    const std::vector<Value> hit = drain(*source(a).owner);
    auto key_of = [](const Value& v) {
        std::vector<std::string> rows;
        for (const Value& r : items(key(v, "rows"))) rows.push_back(dumps(r, true, false));
        std::sort(rows.begin(), rows.end());
        Array texts;
        for (const auto& r : rows) texts.push_back(text(r));
        return dumps(array(texts), false, false);
    };
    EXPECT_FALSE(hit.empty());
    std::set<std::string> hit_keys, whole_keys;
    for (const Value& v : hit) hit_keys.insert(key_of(v));
    for (const Value& v : whole) whole_keys.insert(key_of(v));
    EXPECT_EQ(whole_keys, hit_keys);
}

}  // namespace
}  // namespace pkc
