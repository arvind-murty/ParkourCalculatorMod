#include "pkc/spatial/event_routes.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <map>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/spatial/cells.hpp"
#include "pkc/spatial/regions.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "spatial/event_route_records.hpp"
#include "support/spatial.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;
using test::with_field;

const double kHalfWidth = f32(0.6) / 2;  // half the player's width

using test::scene_for;

Scene task_scene(const Value& solids_value, const std::vector<std::string>& owners = {}) {
    Scene scene = scene_for(items(solids_value));
    for (std::size_t i = 0; i < owners.size() && i < scene.blocks.size(); ++i) scene.blocks[i].source_block = owners[i];
    scene.initial.position = {flt(.5), whole(1), flt(.5)};
    scene.start_block = "0";
    scene.goal_block = std::to_string(scene.blocks.size() - 1);
    return scene;
}

Value domain_of(const Scene& scene, const std::optional<GoalSpec>& task = {}) {
    return to_value(build_route_domain(scene, task, std::nullopt, 20000, kMovementTypes));
}

using test::decomposed;
using test::value_of;

bool contains_point(const Value& box, const std::array<double, 3>& point) {
    const Array& b = items(box);
    for (std::size_t a = 0; a < 3; ++a)
        if (!(num(b.at(a)).value <= point[a] && point[a] <= num(b.at(a + 3)).value)) return false;
    return true;
}

TEST(EventDomainTests, RimOnlyOverlapIsNotACertifiedSurfaceConnection) {
    const double gap = 2 * kHalfWidth;
    const Value solids = array({json("[0, 0, 0, 1, 1, 1]"),
                                array({real(1 + gap), integer_value(0), integer_value(0), real(2 + gap), integer_value(1),
                                       integer_value(1)})});
    const Value domain = domain_of(task_scene(solids));
    EXPECT_EQ(2u, items(key(domain, "surfaces")).size());
}

TEST(EventDomainTests, RawGraphKeepsEveryCellPortalAndPhysicalComponent) {
    const Scene scene = task_scene(json("[[0, 0, 0, 1, 1, 1], [3, 0, 0, 4, 2, 1]]"));
    const Decomposition d = decomposed(scene);
    const std::vector<SupportComponent> supports = support_components(d);
    const GeometryGraph graph = build_geometry_graph(scene, d, supports, {});
    Array air_covers, cell_bounds;
    for (const GeometryRegion& r : graph.regions)
        if (r.kind == GeometryRegionKind::air_volume) air_covers.push_back(value_of(r.cover.at(0)));
    for (const NumBox& c : d.cells) cell_bounds.push_back(value_of(c));
    EXPECT_TRUE(json_eq(array(cell_bounds), array(air_covers)));
    std::size_t open_portals = 0;
    for (const GeometryTransition& t : graph.transitions)
        if (t.kind == GeometryTransitionKind::open_portal) ++open_portals;
    EXPECT_EQ(2 * d.portals.size(), open_portals);
    Array again, first;
    for (const SupportComponent& s : support_components(d)) again.push_back(to_value(s));
    for (const SupportComponent& s : supports) first.push_back(to_value(s));
    EXPECT_TRUE(json_eq(array(again), array(first)));
    for (const GeometryTransition& t : graph.transitions)
        if (t.kind == GeometryTransitionKind::support_arrival) EXPECT_FALSE(t.patches.empty());
}

// A saved domain passes check_route_domain and compares by canonical JSON.
TEST(EventDomainTests, PortableImmutableDomainAndContentValidation) {
    const Scene scene = task_scene(json("[[0, 0, 0, 1, 1, 1], [3, 0, 0, 4, 2, 1]]"));
    const Value domain = domain_of(scene, std::optional<GoalSpec>{GoalSpec{GoalKind::landing, "1", {}, {}}});
    const Value saved = loads(dumps(domain, false, false));
    check_route_domain(codec::from_value<RouteDomain>(saved, "domain"));
    EXPECT_TRUE(test::identical(domain, saved));
    // Values are immutable: the edit builds a changed copy, so the domain is unchanged by construction.
    Object saved_scene = fields(key(saved, "scene"));
    Object initial = fields(at(saved_scene, "initial"));
    Array position = items(at(initial, "position"));
    position.at(0) = integer_value(99);
    put(initial, "position", array(position));
    put(saved_scene, "initial", object(initial));
    const Value changed = object(with(fields(saved), "scene", object(saved_scene)));
    EXPECT_TRUE(json_eq(json("0.5"), items(key(key(key(domain, "scene"), "initial"), "position")).at(0)));
    try {
        check_route_domain(codec::from_value<RouteDomain>(changed, "domain"));
        ADD_FAILURE() << "check_route_domain accepted a changed domain";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string::npos, std::string(error.what()).find("domainId")) << error.what();
    }
    EXPECT_EQ("unknown", as_text(key(key(domain, "coverage"), "enclosure")));
    // A deadline at the monotonic clock's zero: the call gets a negative budget.
    const double monotonic =
        std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    EXPECT_THROW(build_route_domain(scene, {}, 0 - monotonic, 20000, kMovementTypes), Timeout);
    EXPECT_THROW(build_route_domain(scene, {}, std::nullopt, 1, kMovementTypes), std::invalid_argument);
}

TEST(EventDomainTests, AirborneStartCannotAcquireSupportPermission) {
    Scene s = task_scene(json("[[0, 0, 0, 1, 1, 1]]"));
    s.initial.on_ground = false;
    const Decomposition d = decomposed(s);
    const GeometryGraph graph = build_geometry_graph(s, d, support_components(d), {});
    std::map<std::string, GeometryRegionKind> kinds;
    for (const GeometryRegion& r : graph.regions) kinds[r.key] = r.kind;
    EXPECT_FALSE(graph.starts.empty());
    for (const std::string& k : graph.starts) EXPECT_EQ(GeometryRegionKind::air_volume, kinds.at(k));
}

TEST(EventDomainTests, CoplanarGroupPreservesHoleProvenanceAndOwnerTask) {
    const Scene scene = task_scene(json("[[0, 0, 0, 3, 1, 1], [0, 0, 2, 3, 1, 3], [0, 0, 1, 1, 1, 2], [2, 0, 1, 3, 1, 2]]"));
    const Value data = domain_of(scene, std::optional<GoalSpec>{GoalSpec{GoalKind::landing, "1", {}, {}}});
    const Value surfaces = key(data, "surfaces");
    ASSERT_EQ(1u, items(surfaces).size());
    const Value group = items(surfaces).at(0);
    EXPECT_TRUE(json_eq(json(R"(["0", "1", "2", "3"])"), key(group, "owners")));
    const Value cover = key(group, "cover");
    EXPECT_FALSE(std::any_of(items(cover).begin(), items(cover).end(),
                             [](const Value& b) { return contains_point(b, {1.5, 1, 1.5}); }));
    const Value geometry = key(data, "geometry");
    EXPECT_EQ(4u, items(key(geometry, "supports")).size());
    const Value task = key(data, "task");
    EXPECT_TRUE(json_eq(json(R"("1")"), key(task, "block")));
}

TEST(EventDomainTests, EquivalentEncodingPreservesSemanticSurfaceGeometry) {
    const Scene a = task_scene(json("[[0, 0, 0, 2, 1, 1]]"), {"floor"});
    const Scene b = task_scene(json("[[1, 0, 0, 2, 1, 1], [0, 0, 0, 1, 1, 1]]"), {"floor", "floor"});
    auto id_cover = [](const Scene& scene) {
        const Value surfaces = key(domain_of(scene), "surfaces");
        Array out;
        for (const Value& s : items(surfaces)) out.push_back(array({key(s, "id"), key(s, "cover")}));
        return array(out);
    };
    const Value x = id_cover(a), y = id_cover(b);
    EXPECT_TRUE(json_eq(x, y));
}

TEST(EventDomainTests, RunningRowsAreSilentButLandingsRevisitsAndNamedCasesSurvive) {
    const Scene scene = task_scene(json("[[0, 0, 0, 1, 1, 1]]"));
    const RouteDomain domain = build_route_domain(scene, {}, std::nullopt, 20000, kMovementTypes);
    const Box solid = scene.collision_scene.value().solids.at(0);
    Profile profile;
    profile.duration = 4;
    profile.position = std::vector<Num>(5, whole(1));
    profile.grounded = {true, true, false, true, true};
    profile.jump = {false, true, false, false};
    for (std::int64_t i : {0, 2, 3}) {
        ContactEvent e;
        e.axis = Axis::y;
        e.direction = -1;
        e.offset = i;
        e.boxes = std::vector<Box>{solid};
        profile.contact_events.push_back(e);
    }
    CaseEvent blip;
    blip.movement_case = MovementCase::blip;
    blip.input = 3;
    blip.boxes = {solid};
    profile.case_events.push_back(blip);
    const std::vector<SupportEpisode> episodes = support_episodes(domain, profile);
    std::vector<EpisodeKind> kinds;
    for (const SupportEpisode& e : episodes) kinds.push_back(e.kind);
    EXPECT_EQ((std::vector<EpisodeKind>{EpisodeKind::support_visit, EpisodeKind::named_contact}), kinds);
    ASSERT_FALSE(episodes.empty());
    EXPECT_EQ(std::optional<std::int64_t>(3), episodes.at(0).tick);
    EXPECT_EQ(4u, support_episodes(domain, profile, {"0"}).size());
}

TEST(EventDomainTests, ObservedPassagesNameTheirMembersDomainFaces) {
    const Scene scene = task_scene(json("[[0, 0, 0, 1, 1, 1], [2, 0, 0, 3, 2, 1], [2, 0, 1, 3, 1, 2]]"));
    const RouteDomain domain = build_route_domain(scene, {}, std::nullopt, 20000, kMovementTypes);
    const auto plane = [&](std::int64_t solid, std::int64_t axis, std::int64_t side) {
        for (const DomainFeature& f : domain.features)
            if (f.solid_index == solid && f.axis == axis && f.side == side) return f.bounds[axis];
        throw std::logic_error("no such feature");
    };
    Profile profile;
    profile.duration = 4;
    profile.position = std::vector<Num>(5, whole(1));
    profile.grounded = {true, true, false, false, true};
    profile.jump = {false, true, false, false};
    // A face with no bounds matches on its own plane; a corner on each bound's; a non-member's faces never match.
    EncounterSide west;
    west.axis = EncounterAxis::x;
    west.direction = -1;
    west.plane = plane(1, 0, -1);
    EncounterSide corner;
    corner.axis = EncounterAxis::xz;
    corner.bounds = {{Axis::x, 1, plane(1, 0, 1), {1}}, {Axis::z, -1, plane(2, 2, -1), {2}}};
    EncounterSide missing;
    missing.axis = EncounterAxis::y;
    missing.direction = 1;
    missing.plane = whole(7);
    Passage first;
    first.members = {1, 2};
    first.faces = {west, corner, missing};
    first.gates = {2, 3};
    first.blockage_counts = {1, 0, 1};
    Passage second;
    second.members = {2};
    second.faces = {west};
    second.blockage_counts = {0, 0, 0};
    const ObservedRoute observed = observed_route(domain, profile, {{first, second}, {second}}, 1);
    // The feature ids for these inputs (the retired Python observed_route's, with every number a JSON real).
    const std::string west_1 = "face:78f10fdddfda451fb28a7b498b20f2a50c680f075e5d4f5e80f86eb048d51edc";
    const std::string west_2 = "face:97f491afa6e6a973f76dfbc9a856ffe0270f089f8b147d25210755d216e8f670";
    const std::vector<std::string> corner_faces = {
        "face:71eebccb164e257db91c14590563d198349413c3a176e5a3ad6fe4cebe2c912a",
        "face:fa6b5bbb333d8845ab4d166a240572a536574813740610b13a3cd1a1efe15918",
        "face:a90e9dfedcd7d942127ebb7f5805cfa6d76233da8494e56717f1fa9fd85300fc"};
    using Features = std::vector<std::vector<std::string>>;
    ASSERT_EQ(2u, observed.passage_alternatives.size());
    const std::vector<ObservedPassage>& both = observed.passage_alternatives[0];
    ASSERT_EQ(2u, both.size());
    EXPECT_EQ((Features{{west_1, west_2}, corner_faces, {}}), both[0].features);
    EXPECT_EQ((Features{{west_2}}), both[1].features);
    ASSERT_EQ(1u, observed.passage_alternatives[1].size());
    EXPECT_EQ((Features{{west_2}}), observed.passage_alternatives[1][0].features);
    EXPECT_TRUE(json_eq(json(R"({"kind": "passage", "features": [], "gates": [2, 3], "resources": {"horizontal": 1,
        "vertical": 0, "total": 1}, "classification": "selected_model", "window": [0, 4]})"),
                        with_field(codec::encode(both[0]), "features", array({}))));
    EXPECT_EQ(GuideCommitment::uncommitted, observed.optional_guide);
    EXPECT_EQ(EventValidation::fixed_model_evidence, observed.validation);
    EXPECT_EQ(1, observed.after);
}

}  // namespace
}  // namespace pkc
