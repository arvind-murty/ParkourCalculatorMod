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
#include "search/application_internal.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kHalfWidth = f32(0.6) / 2;  // scene/route.HALF_WIDTH

// tests/support/cell_geometry.scene_for.
Value scene_for(const Array& solids, const Value& bounds = json("[-5, -5, -5, 6, 6, 6]")) {
    Array blocks;
    for (std::size_t i = 0; i < solids.size(); ++i)
        blocks.push_back(object({{"id", text(std::to_string(i))}, {"sourceBlock", text(std::to_string(i))},
                                 {"solidIndex", integer_value(static_cast<std::int64_t>(i))}}));
    return object({{"collisionScene", object({{"bounds", bounds}, {"solids", array(solids)}})}, {"blocks", array(blocks)}});
}

// tests/support/route_regions.task_scene.
Value task_scene(const Value& solids_value, const std::vector<std::string>& owners = {}) {
    const Array& solids = items(solids_value);
    const Value base = scene_for(solids);
    Object scene = fields(base);
    Array blocks;
    for (std::size_t i = 0; i < solids.size(); ++i) {
        Object block = fields(items(at(scene, "blocks")).at(i));
        if (i < owners.size()) put(block, "sourceBlock", text(owners[i]));
        const Array& box = items(solids[i]);
        put(block, "top", box.at(4));
        put(block, "bounds", array({box.at(0), box.at(3), box.at(2), box.at(5)}));
        blocks.push_back(object(block));
    }
    put(scene, "blocks", array(blocks));
    put(scene, "initial", json(R"({"position": [0.5, 1, 0.5]})"));
    put(scene, "startBlock", text("0"));
    put(scene, "goalBlock", text(std::to_string(solids.size() - 1)));
    return object(scene);
}

Value domain_of(const Value& scene, const Value& task) {
    return build_route_domain(scene, task, std::nullopt, 20000, kMovementTypes);
}

Value decomposed(const Value& scene) { return decompose(scene, 20000, std::nullopt, true); }

// spatial/cells.contains(box, point).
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
    const Value domain = domain_of(task_scene(solids), kNull);
    EXPECT_EQ(2u, items(key(domain, "surfaces")).size());
}

TEST(EventDomainTests, RawGraphKeepsEveryCellPortalAndPhysicalComponent) {
    const Value scene = task_scene(json("[[0, 0, 0, 1, 1, 1], [3, 0, 0, 4, 2, 1]]"));
    const Value d = decomposed(scene);
    const Value supports = support_components(d);
    const Value graph = build_geometry_graph(scene, d, supports, kNull);
    Array air_covers, cell_bounds;
    for (const Value& r : items(key(graph, "regions")))
        if (as_text(items(r).at(1)) == "air_volume") air_covers.push_back(items(items(r).at(2)).at(0));
    for (const Value& c : items(key(d, "cells"))) cell_bounds.push_back(items(c).at(0));
    EXPECT_TRUE(py_eq(array(cell_bounds), array(air_covers)));
    std::size_t open_portals = 0;
    for (const Value& t : items(key(graph, "transitions")))
        if (as_text(items(t).at(3)) == "open_portal") ++open_portals;
    EXPECT_EQ(2 * items(key(d, "portals")).size(), open_portals);
    // The native graph has no supports field; Python's graph.supports is the support_components(d) it was given.
    EXPECT_TRUE(py_eq(support_components(d), supports));
    for (const Value& t : items(key(graph, "transitions")))
        if (as_text(items(t).at(3)) == "support_arrival") EXPECT_TRUE(py_truthy(items(t).at(6)));
}

// RouteDomain.from_dict(saved) is check_route_domain(saved) and the saved dict; RouteDomain equality is canonical JSON.
TEST(EventDomainTests, PortableImmutableDomainAndContentValidation) {
    const Value scene = task_scene(json("[[0, 0, 0, 1, 1, 1], [3, 0, 0, 4, 2, 1]]"));
    const Value domain = domain_of(scene, json(R"({"kind": "landing", "block": "1"})"));
    const Value saved = loads(dumps(domain, false, false));
    check_route_domain(saved);
    EXPECT_TRUE(test::identical(domain, saved));
    // Values are immutable: the edit builds a changed copy, so the domain is unchanged by construction.
    Object saved_scene = fields(key(saved, "scene"));
    Object initial = fields(at(saved_scene, "initial"));
    Array position = items(at(initial, "position"));
    position.at(0) = integer_value(99);
    put(initial, "position", array(position));
    put(saved_scene, "initial", object(initial));
    const Value changed = object(with(fields(saved), "scene", object(saved_scene)));
    EXPECT_TRUE(py_eq(json("0.5"), items(key(key(key(domain, "scene"), "initial"), "position")).at(0)));
    try {
        check_route_domain(changed);
        ADD_FAILURE() << "check_route_domain accepted a changed domain";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string::npos, std::string(error.what()).find("domainId")) << error.what();
    }
    EXPECT_EQ("unknown", as_text(key(key(domain, "coverage"), "enclosure")));
    // deadline=0 is the monotonic clock's zero: the native call gets deadline - time.monotonic() as its budget.
    const double monotonic =
        std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    EXPECT_THROW(build_route_domain(scene, kNull, 0 - monotonic, 20000, kMovementTypes), Timeout);
    EXPECT_THROW(build_route_domain(scene, kNull, std::nullopt, 1, kMovementTypes), std::invalid_argument);
}

TEST(EventDomainTests, AirborneStartCannotAcquireSupportPermission) {
    Object scene = fields(task_scene(json("[[0, 0, 0, 1, 1, 1]]")));
    put(scene, "initial", object(with(fields(at(scene, "initial")), "onGround", boolean(false))));
    const Value s = object(scene);
    const Value d = decomposed(s);
    const Value graph = build_geometry_graph(s, d, support_components(d), kNull);
    std::map<std::string, std::string> kinds;
    for (const Value& r : items(key(graph, "regions"))) kinds[as_text(items(r).at(0))] = as_text(items(r).at(1));
    EXPECT_TRUE(py_truthy(key(graph, "starts")));
    for (const Value& k : items(key(graph, "starts"))) EXPECT_EQ("air_volume", kinds.at(as_text(k)));
}

TEST(EventDomainTests, CoplanarGroupPreservesHoleProvenanceAndOwnerTask) {
    const Value scene = task_scene(json("[[0, 0, 0, 3, 1, 1], [0, 0, 2, 3, 1, 3], [0, 0, 1, 1, 1, 2], [2, 0, 1, 3, 1, 2]]"));
    const Value data = domain_of(scene, json(R"({"kind": "landing", "block": "1"})"));
    const Value surfaces = key(data, "surfaces");
    ASSERT_EQ(1u, items(surfaces).size());
    const Value group = items(surfaces).at(0);
    EXPECT_TRUE(py_eq(json(R"(["0", "1", "2", "3"])"), key(group, "owners")));
    const Value cover = key(group, "cover");
    EXPECT_FALSE(std::any_of(items(cover).begin(), items(cover).end(),
                             [](const Value& b) { return contains_point(b, {1.5, 1, 1.5}); }));
    const Value geometry = key(data, "geometry");
    EXPECT_EQ(4u, items(key(geometry, "supports")).size());
    const Value task = key(data, "task");
    EXPECT_TRUE(py_eq(json(R"("1")"), key(task, "block")));
}

TEST(EventDomainTests, EquivalentEncodingPreservesSemanticSurfaceGeometry) {
    const Value a = task_scene(json("[[0, 0, 0, 2, 1, 1]]"), {"floor"});
    const Value b = task_scene(json("[[1, 0, 0, 2, 1, 1], [0, 0, 0, 1, 1, 1]]"), {"floor", "floor"});
    auto id_cover = [](const Value& scene) {
        const Value surfaces = key(domain_of(scene, kNull), "surfaces");
        Array out;
        for (const Value& s : items(surfaces)) out.push_back(array({key(s, "id"), key(s, "cover")}));
        return array(out);
    };
    const Value x = id_cover(a), y = id_cover(b);
    EXPECT_TRUE(py_eq(x, y));
}

TEST(EventDomainTests, RunningRowsAreSilentButLandingsRevisitsAndNamedCasesSurvive) {
    const Value scene = task_scene(json("[[0, 0, 0, 1, 1, 1]]"));
    const Value domain = domain_of(scene, kNull);
    const Value collision = key(scene, "collisionScene");
    const Value boxes = array({items(key(collision, "solids")).at(0)});
    Array contact_events;
    for (std::int64_t i : {0, 2, 3})
        contact_events.push_back(object({{"axis", text("Y")}, {"direction", integer_value(-1)}, {"boxes", boxes},
                                         {"offset", integer_value(i)}}));
    const Value profile = object(
        {{"duration", integer_value(4)}, {"position", json("[1, 1, 1, 1, 1]")},
         {"grounded", json("[true, true, false, true, true]")}, {"jump", json("[false, true, false, false]")},
         {"contactEvents", array(contact_events)},
         {"caseEvents", array({object({{"input", integer_value(3)}, {"case", text("blip")}, {"boxes", boxes}})})}});
    const Value episodes = support_episodes(domain, profile);
    Array kinds;
    for (const Value& e : items(episodes)) kinds.push_back(key(e, "kind"));
    EXPECT_TRUE(py_eq(json(R"(["support_visit", "named_contact"])"), array(kinds)));
    ASSERT_FALSE(items(episodes).empty());
    EXPECT_TRUE(py_eq(json("3"), key(items(episodes).at(0), "tick")));
    EXPECT_EQ(4u, items(support_episodes(domain, profile, {"0"})).size());
}

}  // namespace
}  // namespace pkc
