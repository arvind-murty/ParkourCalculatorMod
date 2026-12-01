#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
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
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "schema.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "search/application_internal.hpp"
#include "search/engine_internal.hpp"
#include "support/block_table.hpp"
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
    Object profile;
    double magnitude = 1., friction = .9;
    Value state = kNull;
    std::int64_t settled = 0;
    std::optional<std::vector<std::pair<std::int64_t, std::vector<std::int64_t>>>> segment_solids;
    std::optional<Obstacles> obstacles;
    Array walk_offs;
    std::function<void()> check;  // replaces the owner's check
    Object model_extra;           // further model keys
    std::optional<Envelopes> envelopes;  // the owner's envelopes instead of the model's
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
    inputs.envelopes = a.envelopes ? *a.envelopes : envelopes(object(model_fields), reals(y));
    inputs.scope = object({{"through", integer_value(a.n)}, {"solidIndices", array(indices)}});
    inputs.walk_offs = a.walk_offs;
    inputs.segment_solids = a.segment_solids;
    inputs.settled = a.settled;
    inputs.check = a.check;
    Source s;
    s.envelopes = inputs.envelopes;
    s.owner = std::make_unique<ConstraintVariants>(std::move(inputs), a.obstacles, a.state);
    return s;
}

using test::drain;
using test::list_of;

Array owner_items(const ConstraintVariants& owner) { return items(key(owner.state(), "items")); }

bool has(const Value& object_value, const char* name) { return get(fields(object_value), name) != nullptr; }

double d(const Value& v) {
    double out = 0.;
    numeric(v, out);
    return out;
}

// The six expanded faces of one box.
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
                const double r = angle * (M_PI / 180.0);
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
    EXPECT_TRUE(json_eq(array({array({array({east}), walk}), array({array({north}), walk})}), variants({east, north})));
    EXPECT_TRUE(json_eq(array({array({array({east}), walk})}), variants({east})));
    EXPECT_TRUE(json_eq(json("[[[], []]]"), variants({east, north}, 2)));
}

// A landing contact event on `support` with its expanded face region.
Value landing_on(const Box6& support) {
    return object({{"contactEvents",
                    array({object({{"axis", text("Y")}, {"direction", integer_value(-1)}, {"offset", integer_value(0)},
                                   {"role", text("landing")}, {"boxes", array({box_value(support)})},
                                   {"regions", array({expanded_face(items(box_value(support)), 1, flt(1e-6))})}})})}});
}

VariantItem clustered_item(ConstraintVariants& owner) {
    for (const VariantItem& i : owner.mutable_state().items)
        if (i.cluster_id) return i;
    throw std::out_of_range("no cluster item");
}

TEST(EncounterTests, KnownEntryComesFromFiniteSupportNotPostContactTravel) {
    const Box6 box{0., 0., 0., 1., 20., 1.};
    const Box6 support{0., 0., -1., 1., 1., 0.};
    Args a = with_box(Args{}, box);
    a.n = 4;
    a.position = {.5, -2.};
    a.profile = fields(landing_on(support));
    a.magnitude = 2.;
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
        bool after_begin = true, no_y = true;
        for (const Value& row : items(key(option, "rows"))) after_begin = after_begin && d(key(row, "t1")) >= d(key(item, "begin"));
        for (const Value& f : items(key(key(option, "passage"), "faces"))) no_y = no_y && as_text(key(f, "axis")) != "Y";
        EXPECT_TRUE(after_begin);
        EXPECT_TRUE(no_y);
    }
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

TEST(EncounterTests, AmbiguousSupportEntryPreservesBothAxes) {
    Args a;
    a.profile = fields(landing_on({-2., 0., -2., 0., 1., 0.}));
    a.magnitude = 2.;
    Source s = source(a);
    const Value item = to_value(s.owner->prepare_item(s.owner->mutable_state().items.back()));
    std::set<std::string> axes;
    for (const Value& i : items(key(item, "entryFaces")))
        axes.insert(as_text(key(items(key(item, "sides")).at(std::get<std::int64_t>(i.data)), "axis")));
    EXPECT_TRUE(axes.count("X") && axes.count("Z"));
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
        EXPECT_TRUE(json_eq(json("[]"), key(options[0], "rows")));
        EXPECT_TRUE(json_eq(json("[]"), key(options[0], "selectedPassages")));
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

TEST(EncounterTests, NamedProbeIsRetainedAsUnknownNotClearedByEndpointY) {
    Args a;
    a.n = 2;
    a.profile = fields(json(R"({"caseEvents": [{"input": 0, "case": "grind"}]})"));
    a.y = std::vector<double>(3, 1.);
    // The owner is built over envelopes of the model with a vertical grind probe (its constructor reads envelopes only
    // for the context digest).
    a.model_extra = {{"vertical", json(R"({"profile": "minecraft-1.8.9", "position": 1.0, "velocity": 0.0, "onGround": true,
                                           "previousHorizontalCollision": false, "threshold": 0.005,
                                           "jumpVelocity": [null, null], "sneak": [false, false],
                                           "contacts": [{"state": 1, "direction": -1, "plane": 1.0, "case": "grind"}]})")}};
    Source s = source(a);
    const Value item = to_value(s.owner->prepare_item(s.owner->mutable_state().items.at(0)));
    EXPECT_TRUE(is_truthy(key(item, "uncertain")));
    bool none_at_zero = true;
    for (const Value& p : items(key(item, "phases"))) none_at_zero = none_at_zero && std::get<std::int64_t>(key(p, "at").data) / 3 != 0;
    EXPECT_TRUE(none_at_zero);
    EXPECT_EQ(-INFINITY, s.envelopes.phases.at(0).x.y[0].value);
    EXPECT_EQ(INFINITY, s.envelopes.phases.at(0).x.y[1].value);
}

TEST(EncounterTests, DownstreamFacesUseActualConditionedBoundsAndRestoreInSibling) {
    Args a;
    a.n = 2;
    Source s = source(a);
    const Value base = to_value(s.owner->envelopes());
    const Value rows = json(R"([{"mode": "Z", "offset": 1, "cmp": "GE", "rhs": 0.8}])");
    const auto av = s.owner->analyze(constraint_rows_from_value(rows));
    const auto bv = s.owner->analyze(
        constraint_rows_from_value(json(R"([{"mode": "Z", "offset": 1, "cmp": "LE", "rhs": -0.8}])")));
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
    EXPECT_GT(av->envelopes.states.at(1).z[0].value, .79);
    EXPECT_LT(bv->envelopes.states.at(1).z[1].value, -.79);
    EXPECT_TRUE(json_eq(base, to_value(s.owner->envelopes())));
    // At state1 Z is already outside this box; its second input Y/X phases
    // are removed before any timing choices for this encounter are expanded.
    EXPECT_FALSE(contains(items(key(prepared[0], "possiblePhases")), json(R"([1, "Y"])")));
    EXPECT_FALSE(contains(items(key(prepared[0], "possiblePhases")), json(R"([1, "X"])")));
    for (const Source& preparer : preparers) {  // the owners prepare_item ran on
        const Value state = preparer.owner->state();
        const Value* option_nodes = get(fields(key(state, "metrics")), "optionNodes");
        EXPECT_TRUE(json_eq(json("0"), option_nodes ? *option_nodes : integer_value(0)));
    }
    EXPECT_FALSE(json_equal(to_value(av->envelopes), to_value(bv->envelopes)));
}

Value ge_row(std::int64_t t, const char* axis, double value, const char* name = nullptr) {
    Object row{{"leg", integer_value(0)}, {"offset", integer_value(t)}, {"mode", text(axis)}, {"cmp", text("GE")},
               {"rhs", real(value)}};
    if (name) row.emplace_back("name", text(name));
    return object(std::move(row));
}

TEST(EncounterTests, ThreeWayConflictBacktracksDespiteAllPairwiseChecksPassing) {
    Args a;
    a.friction = 0.;
    a.position = {0., 0.};
    Source s = source(a);
    const Array rows{ge_row(1, "X", .8), ge_row(2, "Z", 1.6), ge_row(3, "X", 2.15)};
    for (std::size_t i = 0; i < rows.size(); ++i)
        for (std::size_t j = i + 1; j < rows.size(); ++j)
            EXPECT_FALSE(is_truthy(
                key(s.owner->analyze(constraint_rows_from_value(array({rows[i], rows[j]})))->proof, "ruledOut")));
    EXPECT_TRUE(is_truthy(key(s.owner->analyze(constraint_rows_from_value(array(rows)))->proof, "ruledOut")));
    Array replaced;
    for (const Value& r : rows) replaced.push_back(object({{"rows", array({array({r})})}}));
    s.owner->mutable_state().items = codec::from_value<std::vector<VariantItem>>(array(replaced), "items");
    EXPECT_TRUE(drain(*s.owner).empty());
    EXPECT_TRUE(is_truthy(key(s.owner->state(), "screenExclusions")));
}

TEST(EncounterTests, RegionItemComesFirstAndIsScreenedJointlyWithLaterItems) {
    const Array rows{ge_row(1, "X", .8, "contact:region"), ge_row(2, "Z", 1.6, "contact:region"),
                     ge_row(3, "X", 2.15, "contact:region")};
    const Value near = object(with(fields(rows[0]), "cmp", text("LE")));
    const Value region = object({{"offset", integer_value(1)}, {"surface", text("surface:test")}, {"owner", text("c")},
                                 {"options", array({array({rows[0]}), array({near})})}});
    Args a;
    a.friction = 0.;
    a.position = {0., 0.};
    a.profile = {{"regionChoices", array({region})}};
    Source s = source(a);
    const std::vector<VariantItem> all = s.owner->mutable_state().items;
    std::optional<std::size_t> region_index, first_cluster;
    for (std::size_t k = 0; k < all.size(); ++k) {
        if (!region_index && all[k].role == "contact_region") region_index = k;
        if (all[k].cluster_id) first_cluster = first_cluster ? std::min(*first_cluster, k) : k;
    }
    ASSERT_TRUE(region_index && first_cluster);
    EXPECT_LT(*region_index, *first_cluster);
    EXPECT_FALSE(is_truthy(
        key(s.owner->analyze(constraint_rows_from_value(array({near, rows[1], rows[2]})))->proof, "ruledOut")));
    std::vector<VariantItem> replaced{all[*region_index]};
    for (std::size_t i = 1; i < rows.size(); ++i)
        replaced.push_back(codec::from_value<VariantItem>(object({{"rows", array({array({rows[i]})})}}), "item"));
    s.owner->mutable_state().items = replaced;
    const std::vector<Value> variants = drain(*s.owner);
    ASSERT_EQ(1u, variants.size());  // exactly one variant
    bool found = false;
    for (const Value& r : items(key(variants[0], "rows")))
        found = found || json_eq(json(R"([1, "X", "LE", 0.8])"), array({key(r, "offset"), key(r, "mode"), key(r, "cmp"), key(r, "rhs")}));
    EXPECT_TRUE(found);
    EXPECT_TRUE(is_truthy(key(s.owner->state(), "screenExclusions")));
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
        EXPECT_TRUE(json_eq(list_of(expected), list_of(actual))) << stop;
    }
}

TEST(EncounterTests, RegionItemBeyondTheScopeIsLeftForALaterLeg) {
    Args a;
    a.profile = {{"regionChoices", json(R"([{"offset": 4, "surface": "surface:test", "owner": "c", "options": [[], []]}])")}};
    bool found = false;
    for (const Value& i : owner_items(*source(a).owner))
        found = found || json_equal(get_or_null(fields(i), "role"), text("contact_region"));
    EXPECT_FALSE(found);
}

TEST(EncounterTests, RejectedFacesOptionsAndScreenedAlternativesAreLoggedWithTheirCounts) {
    Source s = source(Args{});
    drain(*s.owner);
    const Value state = s.owner->state();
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
    std::int64_t duplicate = 0, dominated = 0;
    for (const Value& dropped : items(key(state, "droppedOptions"))) {
        duplicate += as_text(key(dropped, "reason")) == "duplicate";
        dominated += as_text(key(dropped, "reason")) == "dominated";
    }
    EXPECT_TRUE(json_eq(array({key(metrics, "duplicateOptions"), key(metrics, "dominatedOptions")}),
                      array({integer_value(duplicate), integer_value(dominated)})));
    std::vector<Value> screened;
    for (const Value& e : items(key(state, "screenExclusions")))
        if (has(e, "item")) screened.push_back(e);
    EXPECT_FALSE(screened.empty());
    const Array all = items(key(state, "items"));
    for (const Value& entry : screened) {
        EXPECT_TRUE(json_eq(json("0"), key(all.at(std::get<std::int64_t>(key(entry, "item").data)), "clusterId")));
        EXPECT_TRUE(is_truthy(key(entry, "optionRows")));
    }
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
                    EXPECT_TRUE(json_eq(json(R"([[0, 1], "solid:0+solid:1"])"), array({key(p, "members"), key(p, "blockId")})));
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

TEST(EncounterTests, AStretchBuildsItsObstacleFromReachableMembers) {
    // Two touching solids form one cluster; a stretch that reaches only the first sees it alone.
    const std::vector<Box6> boxes{{0., 0., -.2, 1., 3., .2}, {1., 0., -.2, 2., 3., .2}};
    Args a;
    a.boxes = boxes;
    Array members;
    for (const Value& i : owner_items(*source(a).owner))
        if (has(i, "clusterId")) members.push_back(key(i, "members"));
    EXPECT_TRUE(json_eq(json("[[0, 1]]"), array(members)));
    a.segment_solids = std::vector<std::pair<std::int64_t, std::vector<std::int64_t>>>{{0, {0}}};
    Array pairs;
    for (const Value& i : owner_items(*source(a).owner))
        if (has(i, "clusterId")) pairs.push_back(array({key(i, "members"), key(i, "basis")}));
    EXPECT_TRUE(json_eq(json("[[[0], [0]]]"), array(pairs)));
}

TEST(EncounterTests, APhaseBuildsSidesAroundMembersItCanReach) {
    // The second solid touches the first and reaches further in Z, but lies beyond two ticks of
    // travel. Around both, the Z+ side would be a corner bounded by its X- face; around the
    // reachable solid alone it is a plain Z+ side.
    Args a;
    a.n = 2;
    a.boxes = {{0., 0., -.2, 3., 3., .2}, {3., 0., -.2, 4., 3., 2.}};
    a.magnitude = 1.;
    a.friction = 0.;
    Source s = source(a);
    const VariantItem cluster = clustered_item(*s.owner);
    EXPECT_EQ((std::vector<std::int64_t>{0, 1}), *cluster.members);
    const Value item = to_value(s.owner->prepare_item(cluster));
    std::vector<double> plain;
    for (const Value& p : items(key(item, "phases")))
        for (const auto& [index, rows] : fields(key(p, "options"))) {  // keyed by side index strings
            const Value& side = items(key(item, "sides")).at(std::stoul(index));
            Array kinds;
            for (const Value& b : items(key(side, "bounds"))) kinds.push_back(array({key(b, "axis"), key(b, "direction")}));
            if (json_equal(array(kinds), json(R"([["Z", 1]])"))) plain.push_back(d(key(items(key(side, "bounds")).at(0), "plane")));
        }
    bool near_half = false;
    for (double plane : plain) near_half = near_half || std::abs(plane - .5) < 1e-6;
    EXPECT_TRUE(near_half) << plain.size();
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
    EXPECT_TRUE(json_eq(json("[]"), array(clustered)));
    EXPECT_TRUE(json_eq(json("[]"), key(drain(*s.owner).at(0), "rows")));
    const std::unique_ptr<ConstraintVariants> hit = s.owner->with_obstacles({s.owner->obstacle_key(1, 0)});
    Array members;
    for (const Value& i : owner_items(*hit))
        if (has(i, "clusterId")) members.push_back(key(i, "members"));
    EXPECT_TRUE(json_eq(json("[[1]]"), array(members)));
    EXPECT_TRUE(json_eq(json("[[0, 1]]"), key(hit->state(), "obstacles")));
    // A saved state keeps its obstacle set.
    Args resumed = a;
    resumed.state = json(dumps(hit->state(), false, false));
    const Source r = source(resumed);
    EXPECT_EQ(std::optional<Obstacles>(Obstacles{{0, 1}}), r.owner->obstacles());
}

TEST(EncounterTests, AHitBelongsToTheStretchWhoseEncounterSweepsItsMovement) {
    // Landing at state 2: the movement from state 1 ends on the landing and is swept by the stretch before it.
    const Object airborne = fields(json(R"({"grounded": [false, false, true, false, false]})"));
    Args a;
    a.n = 4;
    a.profile = airborne;
    a.obstacles = Obstacles{};
    a.magnitude = 1.;
    a.friction = 0.;
    Source s = source(a);
    using Key = std::array<std::int64_t, 2>;
    EXPECT_EQ((std::vector<Key>{{0, 0}, {0, 0}, {2, 0}, {2, 0}}),
              (std::vector<Key>{s.owner->obstacle_key(0, 0), s.owner->obstacle_key(0, 1), s.owner->obstacle_key(0, 2),
                                s.owner->obstacle_key(0, 3)}));
    const std::unique_ptr<ConstraintVariants> hit = s.owner->with_obstacles({s.owner->obstacle_key(0, 1)});
    const Value item = to_value(hit->prepare_item(clustered_item(*hit)));
    std::set<std::int64_t> inputs;
    for (const Value& p : items(key(item, "phases"))) inputs.insert(std::get<std::int64_t>(key(p, "at").data) / 3);
    EXPECT_TRUE(inputs.count(1));
    Args settled;  // source(4, profile=airborne, obstacles=[], settled=2): the default magnitude and friction
    settled.n = 4;
    settled.profile = airborne;
    settled.obstacles = Obstacles{};
    settled.settled = 2;
    EXPECT_EQ((Key{0, 0}), source(settled).owner->obstacle_key(0, 0));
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

TEST(EncounterTests, EachLandingRectangleIsItsOwnFamily) {
    Args a;
    a.n = 4;
    a.magnitude = 1.;
    a.friction = 0.;
    Source s = source(a);
    const Interval& x = s.envelopes.states.at(4).x;
    const double middle = (x[0].value + x[1].value) / 2;
    auto rect = [&](const char* cmp) {
        return array({object({{"leg", integer_value(0)}, {"offset", integer_value(4)}, {"mode", text("X")}, {"cmp", text(cmp)},
                              {"rhs", real(middle)}})});
    };
    const Array rectangles{rect("LE"), rect("GE")};
    std::vector<VariantItem>& all = s.owner->mutable_state().items;
    all.insert(all.begin(), codec::from_value<VariantItem>(
                                object({{"rows", array(rectangles)}, {"role", text("contact_region")},
                                        {"surface", text("surface:test")}, {"owner", text("goal")},
                                        {"offset", integer_value(4)}}),
                                "item"));
    const std::vector<Value> variants = drain(*s.owner);
    auto implies = [](const Value& rows, const Value& r) {
        const std::string cmp = as_text(key(r, "cmp"));
        const double rhs = d(key(r, "rhs"));
        for (const Value& x : items(rows))
            if (json_equal(key(x, "offset"), integer_value(4)) && as_text(key(x, "mode")) == "X" && as_text(key(x, "cmp")) == cmp &&
                (cmp == "LE" ? d(key(x, "rhs")) <= rhs : d(key(x, "rhs")) >= rhs))
                return true;
        return false;
    };
    std::vector<std::size_t> chosen;
    for (const Value& v : variants) {
        std::optional<std::size_t> pick;
        for (std::size_t i = 0; i < rectangles.size() && !pick; ++i)
            if (implies(key(v, "rows"), items(rectangles[i]).at(0))) pick = i;
        ASSERT_TRUE(pick.has_value());
        chosen.push_back(*pick);
    }
    EXPECT_EQ((std::set<std::size_t>{0, 1}), std::set<std::size_t>(chosen.begin(), chosen.end()));
    for (std::size_t i = 0; i < variants.size(); ++i)
        for (std::size_t j = i + 1; j < variants.size(); ++j)
            if (chosen[i] != chosen[j]) EXPECT_FALSE(json_equal(key(variants[i], "family"), key(variants[j], "family")));
}


// ---- BlockTableEncounterTests

// BlockTableEncounterTests.assert_dropped_members_are_clear: InteractionGate.prepare is the native Gate's (its route
// carries no warmYaw, as a program without guideSeedYaw gives), segment_solids reads the core's face tables.
std::int64_t assert_dropped_members_are_clear(const Scene& scene, const std::vector<Program>& roots) {
    const Value collision = to_value(scene.collision_scene.value());
    const Array& solids = items(key(collision, "solids"));
    std::int64_t dropped = 0;
    auto core = std::make_shared<InteractionGate>(scene);
    GateCache cache;
    Compiler compiler(false);
    Gate gate(core, cache, compiler, 10);
    const auto reachable_faces = [core](const std::string& face) {
        const FaceTable& table = core->reachable_faces(face);
        Array members;
        for (std::int64_t solid : table.solids) members.push_back(Value{solid});
        return object({{"ticks", table.ticks ? Value{*table.ticks} : kNull}, {"solids", array(std::move(members))}});
    };
    const std::vector<NumBox>& boxes = core->geometry().boxes();
    for (const Program& node : test::nodes(roots, *core)) {
        const Value node_value = to_value(node);
        const std::shared_ptr<const Preparation> prepared =
            node.profile.duration ? gate.prepare(node, scene, false) : nullptr;
        if (!prepared) continue;
        const Value& profile = prepared->profiles.at(0);
        const Plan& plan = prepared->plan;
        const auto analysis = core->analyze_model(prepared->route, plan, prepared->vertical, kNull);
        const Envelopes& envelopes = analysis->envelopes;
        const std::int64_t through = plan.ticks;
        Array indices;
        for (std::size_t i = 0; i < solids.size(); ++i) indices.push_back(integer_value(static_cast<std::int64_t>(i)));
        const auto reachable =
            segment_solids(scene, program_from_value(node_value), fields(profile), through, reachable_faces);
        std::map<std::int64_t, std::set<std::int64_t>> reached;
        for (const auto& [begin, members] : reachable) reached[begin] = std::set<std::int64_t>(members.begin(), members.end());
        VariantInputs inputs;
        inputs.route = to_value(prepared->route);
        inputs.profile = profile;
        inputs.geometry = collision;
        inputs.envelopes = envelopes;
        inputs.scope = object({{"through", integer_value(through)}, {"solidIndices", array(indices)}});
        inputs.segment_solids = reachable;
        ConstraintVariants kept(std::move(inputs), std::nullopt, kNull);
        for (const VariantItem& item : kept.mutable_state().items) {
            if (!item.cluster_id) continue;
            const auto found = reached.find(*item.begin);
            if (found == reached.end()) continue;
            for (auto member : *item.members) EXPECT_TRUE(found->second.count(member));
        }
        for (const auto& [begin, end] : landing_segments(fields(profile), through)) {
            const auto found = reached.find(begin);
            if (found == reached.end()) continue;
            for (std::int64_t member = 0; member < static_cast<std::int64_t>(solids.size()); ++member) {
                if (found->second.count(member)) continue;
                // No possible phase: wherever the member is Y-active, the envelope rules it out.
                const Box bounds = expanded_box(test::box_of(solids.at(member)));
                for (std::int64_t tick = begin; tick < end; ++tick)
                    for (const char* phase : {"Y", "X", "Z"}) {
                        const PhaseBoxes& at_tick = envelopes.phases.at(tick);
                        const Interval& y = (std::string(phase) == "Y"   ? at_tick.y
                                             : std::string(phase) == "X" ? at_tick.x
                                                                         : at_tick.z).y;
                        if (boxes[member][1].value < y[1].value && y[0].value < boxes[member][4].value) {
                            const Interaction interaction = phase_alternatives(tick, bounds, {phase}, true);
                            EXPECT_TRUE(is_truthy(key(interaction_reachability(envelopes, interaction), "ruledOut")))
                                << member << " " << begin << " " << tick << " " << phase;
                        }
                    }
                ++dropped;
            }
        }
    }
    return dropped;
}

TEST(BlockTableEncounterTests, Real11MembersTheTableDropsHaveNoPossiblePhase) {
    std::int64_t dropped = 0;
    for (const auto& [scene, roots] : test::real11_inputs()) dropped += assert_dropped_members_are_clear(scene, roots);
    EXPECT_GT(dropped, 0);
}

TEST(BlockTableEncounterTests, RandomSceneMembersTheTableDropsHaveNoPossiblePhase) {
    test::Random rng(20261118);
    std::int64_t dropped = 0;
    for (int index = 0; index < 20; ++index) {
        SCOPED_TRACE(index);
        const Scene scene = prepare_scene(test::random_box_request(rng));
        dropped += assert_dropped_members_are_clear(scene, {test::empty_program(to_value(scene.initial))});
    }
    EXPECT_GT(dropped, 0);
}

}  // namespace
}  // namespace pkc
