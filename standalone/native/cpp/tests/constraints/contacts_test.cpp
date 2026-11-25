#include "pkc/constraints/contacts.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/io/store.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/search/anchors/policy.hpp"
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

// tools/paths.STANDALONE_ROOT, two levels above tests/fixtures.
Value standalone_json(const std::string& relative) {
    return read_json(std::string(PKC_TEST_FIXTURES) + "/../../" + relative);
}

using Named = std::vector<std::pair<std::string, Value>>;

// tests/unit/movement/test_block_contacts.box_scene.
Value box_scene(const Value& solids, const Named& tops) {
    Array blocks;
    for (std::size_t i = 0; i < tops.size(); ++i)
        blocks.push_back(object({{"id", text(tops[i].first)}, {"sourceBlock", text(tops[i].first)},
                                 {"solidIndex", integer_value(static_cast<std::int64_t>(i))}, {"top", tops[i].second}}));
    return object({{"collisionScene", object({{"solids", solids}})}, {"blocks", array(blocks)}});
}

// movement/program.empty_program(initial, threshold=0.) for a scene's vector initial state; the native one is private
// to search/application.cpp, so the test builds the Python's dict.
Program empty_program(const Value& initial) {
    const Object& i = fields(initial);
    const Value* ground = get(i, "onGround");
    const Value* hit = get(i, "previousHorizontalCollision");
    const Value scalar = object({{"position", items(at(i, "position")).at(1)},
                                 {"velocity", items(at(i, "velocity")).at(1)},
                                 {"onGround", ground ? *ground : boolean(true)},
                                 {"previousHorizontalCollision", hit ? *hit : boolean(false)}});
    const Object& s = fields(scalar);
    Object profile = fields(json(R"({"duration": 0, "jump": [], "sneak": [], "ladderTicks": [false], "contacts": [],
        "contactEvents": [], "caseEvents": [], "positionConstraints": [], "generatedUnits": [],
        "composition": "movement_program", "landingPhase": "post"})"));
    put(profile, "position", array({at(s, "position")}));
    put(profile, "velocity", array({at(s, "velocity")}));
    put(profile, "grounded", array({at(s, "onGround")}));
    Object program = fields(json(R"({"ladderEvents": [], "movementUnits": [], "terminal": "open",
        "terminalSupport": null, "interactions": 0, "trace": null, "threshold": 0.0})"));
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program_from_value(object(program));
}

TEST(ExposedTopTests, ExactHeightSlotKeepsItsFloor) {
    const Value scene = box_scene(array({json("[0, 0, 0, 1, 1, 1]"),
                                         array({integer_value(0), real(1 + kBodyHeight), integer_value(0), integer_value(1),
                                                integer_value(3), integer_value(1)})}),
                                  {{"floor", integer_value(1)}, {"roof", integer_value(3)}});
    const SceneGeometry geometry(key(key(scene, "collisionScene"), "solids"));
    const std::vector<FaceOption> options = scene_contact_options(scene, geometry, 1, 1, std::vector<std::int64_t>{0});
    ASSERT_EQ(1u, options.size());
    EXPECT_EQ(1u, options[0].regions.size());
}

// tests/unit/movement/test_block_contacts.boxes_request.
Value boxes_request(const Value& initial, const Value& velocity, std::int64_t yaw, const Named& blocks) {
    Array list;
    for (const auto& [id, box] : blocks) list.push_back(object({{"id", text(id)}, {"boxes", array({box})}}));
    Object request = fields(json(R"({"version": 1, "sceneModel": "collision_boxes",
        "geometryBounds": [-10, -6, -10, 20, 12, 10], "startBlock": "start", "goalBlock": "goal",
        "maxWallHits": 0, "maxContactCombinations": 0, "movementSearch": {"types": ["normal"], "maxInputs": 30}})"));
    put(request, "initial", object({{"position", initial}, {"velocity", velocity}, {"yaw", integer_value(yaw)}}));
    put(request, "blocks", array(list));
    return object(request);
}

struct Faces {
    Value result;
    std::vector<std::pair<std::string, std::string>> faces;
    std::vector<std::string> ids;
};

// WalkOffFaceTests.faces: walk_off_faces at tick 1 after landing on `start` (top 1) at tick 0, under a box envelope
// at state 1; `blocks` follow start and goal in the Python's keyword order. The Python's program is a partial dict,
// so the test builds the typed program with only the fields walk_off_faces reads.
std::optional<Faces> faces(const std::string& landing, const Named& blocks, std::pair<double, double> x = {-9., 9.},
                           std::pair<double, double> z = {-9., 9.}) {
    Named all{{"start", json("[0, 0, 0, 2, 1, 2]")}, {"goal", json("[8, -1, 8, 9, 0, 9]")}};
    all.insert(all.end(), blocks.begin(), blocks.end());
    const Value scene = prepare_scene(boxes_request(json("[1, 1, 1]"), json("[0, -0.0784000015258789, 0]"), 0, all));
    const Value& solids = key(key(scene, "collisionScene"), "solids");
    const Array& scene_blocks = items(key(scene, "blocks"));
    std::int64_t start = -1;
    for (const Value& b : scene_blocks)
        if (as_text(key(b, "id")) == "start") {
            start = as_int(key(b, "solidIndex"));
            break;
        }
    Program program;
    program.profile.grounded = {true, true};
    program.profile.ladder_ticks = {false, false};
    program.profile.position = {whole(1), whole(1)};
    ContactEvent landed;
    landed.offset = 0;
    landed.role = "landing";
    Box box;
    for (std::size_t a = 0; a < 6; ++a) box[a] = num(items(items(solids).at(start)).at(a));
    landed.boxes = std::vector<Box>{box};
    program.profile.contact_events = {landed};
    const Value state = object({{"X", array({real(x.first), real(x.second)})}, {"Z", array({real(z.first), real(z.second)})}});
    const double inf = std::numeric_limits<double>::infinity();
    const Value phase = object({{"Y", object(with(fields(state), "Y", array({real(-inf), real(inf)})))}});
    const Value envelopes = object({{"states", array({state, state})}, {"phases", array({phase, phase})}});
    Array landing_boxes;
    for (const Value& b : scene_blocks)
        if (as_text(key(b, "id")) == landing) landing_boxes.push_back(items(solids).at(as_int(key(b, "solidIndex"))));
    const std::optional<Value> found =
        walk_off_faces(scene, SceneGeometry(solids), program, 1, envelopes, array(landing_boxes));
    if (!found) return std::nullopt;
    Faces out{*found, {}, {}};
    for (const Value& r : items(key(*found, "options"))) out.faces.emplace_back(as_text(key(r, "mode")), as_text(key(r, "cmp")));
    for (const Value& b : scene_blocks)
        if (contains(items(key(*found, "solids")), key(b, "solidIndex"))) out.ids.push_back(as_text(key(b, "id")));
    std::sort(out.ids.begin(), out.ids.end());
    return out;
}

using Rows = std::vector<std::pair<std::string, std::string>>;

Value rows_value(const Rows& rows) {
    Array out;
    for (const auto& [mode, cmp] : rows) out.push_back(array({text(mode), text(cmp)}));
    return array(out);
}

TEST(WalkOffFaceTests, FacesFollowTheLandingDirectionAndSkipBlockedOnes) {
    const Named beyond{{"low", json("[4, -1, 1, 6, 0, 3]")}};
    auto with_blocks = [](Named first, const Named& rest) {
        first.insert(first.end(), rest.begin(), rest.end());
        return first;
    };
    EXPECT_EQ((Rows{{"X", "GE"}, {"Z", "GE"}, {"Z", "LE"}}), faces("low", beyond).value().faces);
    EXPECT_EQ((Rows{{"Z", "GE"}, {"Z", "LE"}}), faces("low", with_blocks({{"wall", json("[2, 0, 0, 3, 3, 2]")}}, beyond)).value().faces);
    EXPECT_EQ((Rows{{"X", "GE"}, {"Z", "GE"}, {"Z", "LE"}}),
              faces("low", with_blocks({{"wall", json("[2, 0, 0, 3, 3, 1]")}}, beyond)).value().faces);
    const Named walls{{"east", json("[2, 0, -1, 3, 3, 3]")}, {"north", json("[-1, 0, 2, 3, 3, 3]")},
                      {"south", json("[-1, 0, -1, 3, 3, 0]")}};
    EXPECT_EQ((Rows{{"X", "LE"}}), faces("low", with_blocks(walls, beyond)).value().faces);
    EXPECT_EQ(Rows{}, faces("low", with_blocks(with_blocks({{"west", json("[-1, 0, -1, 0, 3, 3]")}}, walls), beyond)).value().faces);
    const Named diagonal{{"low", json("[3, -1, 3, 5, 0, 5]")}};
    Faces f = faces("low", diagonal).value();
    EXPECT_TRUE(py_eq(json(R"([[["X", "GE"], ["Z", "GE"]], true])"), array({rows_value(f.faces), key(f.result, "diagonal")})));
    EXPECT_EQ((Rows{{"X", "LE"}, {"Z", "LE"}}),
              faces("low", with_blocks({walls[0], walls[1]}, diagonal)).value().faces);
    f = faces("floor", {{"floor", json("[-2, -1, -2, 4, 0, 4]")}}, {-1., 3.2}, {-1., 2.6}).value();
    EXPECT_TRUE(py_eq(json(R"([[["Z", "LE"], ["X", "GE"], ["X", "LE"], ["Z", "GE"]], false])"),
                      array({rows_value(f.faces), key(f.result, "diagonal")})));
    EXPECT_EQ(Rows{}, faces("low", beyond, {.5, 1.5}, {.5, 1.5}).value().faces);
}

TEST(WalkOffFaceTests, TheSupportIsTheLaunchComponentAndMustTileARectangle) {
    const Value north = json("[0, -1, 3, 2, 0, 5]");
    EXPECT_EQ(std::vector<std::string>{"start"}, faces("low", {{"far", json("[3, 0, 0, 4, 1, 2]")}, {"low", north}}).value().ids);
    const Faces f = faces("low", {{"ext", json("[2, 0, 0, 3, 1, 2]")}, {"low", north}}).value();
    Array ids;
    for (const std::string& id : f.ids) ids.push_back(text(id));
    EXPECT_TRUE(py_eq(array({json(R"(["ext", "start"])"), real(3 + kHalfWidth)}),
                      array({array(ids), items(key(f.result, "region")).at(2)})));
    EXPECT_FALSE(faces("low", {{"ext", json("[2, 0, 0, 3, 1, 1]")}, {"low", north}}).has_value());
}

TEST(BlockTableTests, FarBlockIsExcludedAndAnAdjacentOneKept) {
    const Value scene = box_scene(json("[[0, 0, 0, 1, 1, 1], [1, 0, 3, 2, 1, 4], [100, 0, 0, 101, 1, 1], [0, 30, 0, 1, 31, 1]]"),
                                  {{"start", integer_value(1)}, {"near", integer_value(1)}, {"far", integer_value(1)},
                                   {"high", integer_value(31)}});
    InteractionGate gate(scene);
    const FaceTable& table = gate.reachable_faces(std::string("start"));
    EXPECT_EQ((std::set<std::string>{"start", "near"}), table.blocks);
    EXPECT_EQ((std::set<std::int64_t>{0, 1}), table.solids);
}

// reachability/service.face_table(scene, name, {}) is the native gate's reachable_faces(name).
TEST(BlockTableTests, AFaceTableMeasuresFromEveryBlockOfTheFace) {
    const Value scene = box_scene(json("[[0, 0, 0, 1, 1, 1], [1, 0, 0, 8, 1, 1], [10, 0, 0, 11, 1, 1]]"),
                                  {{"A", integer_value(1)}, {"B", integer_value(1)}, {"far", integer_value(1)}});
    EXPECT_TRUE(InteractionGate(scene).reachable_faces(std::string("A+B")).blocks.count("far"));
    EXPECT_EQ((std::set<std::string>{"A", "B"}), InteractionGate(scene).reachable_faces(std::string("A")).blocks);
}

TEST(BlockTableTests, Real11ExtendedTableKindsForB5) {
    const Value scene = prepare_scene(key(standalone_json("cases/real11/extended-anchors.json"), "request"));
    InteractionGate gate(scene);
    const FaceTable& table = gate.reachable_faces(std::string("b5"));
    std::map<std::string, std::int64_t> solid;
    for (const Value& b : items(key(scene, "blocks"))) solid[as_text(key(b, "id"))] = as_int(key(b, "solidIndex"));
    EXPECT_EQ((std::set<std::string>{"b5", "b7", "b11", "b12", "b13a", "b13b", "b18"}), table.landing);
    std::set<std::string> stepping_only;
    for (const std::string& n : table.stepping)
        if (!table.landing.count(n)) stepping_only.insert(n);
    EXPECT_EQ((std::set<std::string>{"b19"}), stepping_only);
    std::set<std::int64_t> ceiling;
    for (const char* n : {"b8", "b9a", "b9b", "b10", "b22"}) ceiling.insert(solid.at(n));
    EXPECT_EQ(ceiling, table.ceiling_solids);
    EXPECT_EQ((std::set<std::string>{"b4", "b5", "b6", "b7", "b8", "b9a", "b9b", "b10", "b11", "b12", "b13a", "b13b", "b14",
                                     "b18", "b19", "b20", "b22"}),
              table.blocks);
}

GenerationContext context(const Program& program, InteractionGate& gate) {
    GenerationContext c;
    c.program = std::make_shared<const Program>(program);
    c.state = boundary_state(program);
    c.max_inputs = 40;
    c.threshold = Num{0., false};
    c.gate = &gate;
    return c;
}

// tests/support/block_table.generated: the choices of each open generator, with the launch face when given.
std::vector<std::vector<MovementChoice>> generated(const Program& program, InteractionGate& gate,
                                                   const std::optional<std::string>& face) {
    std::vector<std::vector<MovementChoice>> result;
    for (const char* kind : {"normal", "stepping", "ceiling"}) {
        GenerationContext c = context(program, gate);
        c.launch_face = face;
        result.push_back(generate_choices(kind, c));
    }
    return result;
}

// tests/support/block_table.nodes.
std::vector<Program> nodes(const std::vector<Program>& roots, InteractionGate& gate) {
    std::vector<Program> result;
    for (const Program& root : roots) {
        result.push_back(root);
        const std::int64_t start = root.profile.duration;
        for (const auto& kind : generated(root, gate, std::nullopt))
            for (std::size_t i = 0; i < std::min<std::size_t>(3, kind.size()); ++i) {
                std::optional<Program> child = append_choice(root, kind[i]);
                if (!child) continue;
                result.push_back(*child);
                const std::int64_t ticks = child->profile.duration;
                if (ticks >= start + 4) result.push_back(truncate_program(*child, start + (ticks - start) / 2));
            }
    }
    return result;
}

Value support_value(const MovementChoice& c) {
    return c.terminal_support.value ? text(*c.terminal_support.value) : kNull;
}

Value described(const std::vector<std::vector<MovementChoice>>& kinds) {  // [[(profile, terminalSupport)]]
    Array out;
    for (const auto& kind : kinds) {
        Array row;
        for (const MovementChoice& c : kind) row.push_back(array({to_value(c.profile), support_value(c)}));
        out.push_back(array(row));
    }
    return array(out);
}

// BlockTableTests.assert_table_keeps_every_choice.
std::int64_t assert_table_keeps_every_choice(const Value& scene, const std::vector<Program>& roots) {
    std::int64_t removed = 0;
    InteractionGate gate(scene);
    const AnchorScene anchors(scene);
    for (const Program& node : nodes(roots, gate)) {
        const std::optional<Visit> launched = anchors.launch(node);
        if (!launched) throw std::invalid_argument("TypeError: cannot unpack non-iterable NoneType object");
        const std::string& owner = launched->second;
        const Value plain = described(generated(node, gate, std::nullopt));
        const Value tabled = described(generated(node, gate, owner));
        EXPECT_TRUE(py_eq(plain, tabled)) << owner << " " << node.profile.duration;
        removed += static_cast<std::int64_t>(items(key(scene, "blocks")).size()) -
                   static_cast<std::int64_t>(gate.reachable_faces(owner).blocks.size());
    }
    return removed;
}

// tests/support/archived_events.current_events on one archived value (clearance None).
Value current_events(const Value& value) {
    if (is_list(value)) {
        Array out;
        for (const Value& item : items(value)) out.push_back(current_events(item));
        return array(out);
    }
    if (!is_object(value)) return value;
    Object o = fields(value);
    if (get(o, "airtime") && !get(o, "postExitTicks")) {
        const Value airtime = at(o, "airtime");
        erase(o, "airtime");
        put(o, "duration", airtime);
    }
    if (get(o, "box") && ((get(o, "axis") && get(o, "direction") && get(o, "offset")) || get(o, "case"))) {
        const Value box = at(o, "box");
        erase(o, "box");
        put(o, "boxes", array({box}));
        if (!get(o, "case")) {
            const std::string axis = as_text(at(o, "axis"));
            put(o, "surface", kNull);
            put(o, "regions", array({expanded_face(items(box), axis == "X" ? 0 : axis == "Y" ? 1 : 2, flt(kSolverMargin))}));
        }
    }
    const Value* reason = get(o, "reason");
    if (reason && std::holds_alternative<std::string>(reason->data) &&
        (as_text(*reason) == "earlier_floor" || as_text(*reason) == "unplanned_stair") && !get(o, "region")) {
        const Value* block = get(o, "block");
        const bool footprint = block && is_object(*block) &&
                               (get(fields(*block), "bounds") || get(fields(*block), "centerBounds") ||
                                get(fields(*block), "_derivedFootprint"));
        if (footprint) {
            const auto b = center_bounds(fields(*block));
            put(o, "region", array({pkc::value(b[0]), pkc::value(b[2]), pkc::value(b[1]), pkc::value(b[3])}));
        }
    }
    if (const Value* rows = get(o, "positionConstraints"); rows && is_list(*rows)) {
        bool landing = false;
        for (const Value& r : items(*rows))
            if (const Value* name = get(fields(r), "name"); name && py_equal(*name, text("normal:landing"))) landing = true;
        if (landing) {
            const Value* given = get(o, "constraintOwners");
            Array kept_rows, kept_owners;
            for (std::size_t i = 0; i < items(*rows).size(); ++i) {
                const Value& r = items(*rows)[i];
                const Value* name = get(fields(r), "name");
                if (name && py_equal(*name, text("normal:landing"))) continue;
                kept_rows.push_back(r);
                kept_owners.push_back(given ? items(*given).at(i) : integer_value(0));
            }
            const bool had_owners = given != nullptr;
            put(o, "positionConstraints", array(kept_rows));
            if (had_owners) put(o, "constraintOwners", array(kept_owners));
        }
    }
    for (auto& [name, item] : o) item = current_events(item);
    return object(o);
}

// tests/support/block_table.real11_inputs.
std::vector<std::pair<Value, std::vector<Program>>> real11_inputs() {
    const Value scene = prepare_scene(key(standalone_json("cases/real11/physical-anchors.json"), "request"));
    const Value fixture = standalone_json("research/linkcraft11-opening/fixtures/clock64-orchestrator.json");
    const Value ledger = standalone_json("research/orchestrator-fixes/audit/candidate-ledger.json.gz");
    std::optional<Value> original;
    for (const Value& p : items(key(ledger, "programs")))
        if (py_equal(key(p, "label"), text("P03"))) {
            original = current_events(key(key(p, "record"), "decision_program"));
            break;
        }
    Program prefix = truncate_program(program_from_value(original.value()), 21);
    prefix.terminal_support.value = "b2";
    return {{scene, {empty_program(key(scene, "initial"))}}, {prepare_scene(key(fixture, "request")), {prefix}}};
}

// tests/support/stepping_cases.fixture and fixture_names.
Value stepping_fixture(const std::string& name) {
    static const std::map<std::string, std::string> files{{"corner_blip", "corner_blip_up"},
                                                          {"corner_blip_up", "corner_blip_up-low"}};
    const auto renamed = files.find(name);
    const Value data = test::fixture("movement/stepping/" + (renamed == files.end() ? name : renamed->second) + ".json");
    return name == "corner_blip" ? object(with(fields(data), "case", text("corner_blip"))) : data;
}

std::vector<std::string> stepping_fixture_names() {
    const std::set<std::string> retired{"blip-wall", "corner_blip_up", "corner_blip_up-low"};
    std::vector<std::string> out{"corner_blip", "corner_blip_up"};
    for (const auto& entry : std::filesystem::directory_iterator(std::string(PKC_TEST_FIXTURES) + "/movement/stepping"))
        if (entry.path().extension() == ".json" && !retired.count(entry.path().stem().string()))
            out.push_back(entry.path().stem().string());
    std::sort(out.begin(), out.end());
    return out;
}

TEST(BlockTableTests, TableKeepsEveryReal11Choice) {
    for (const auto& [scene, roots] : real11_inputs()) EXPECT_GT(assert_table_keeps_every_choice(scene, roots), 0);
}

TEST(BlockTableTests, TableKeepsEverySteppingFixtureChoice) {
    for (const std::string& name : stepping_fixture_names()) {
        SCOPED_TRACE(name);
        const Value scene = prepare_scene(key(stepping_fixture(name), "request"));
        assert_table_keeps_every_choice(scene, {empty_program(key(scene, "initial"))});
    }
}

// tests/support/block_table.random_box_request on std::mt19937: the scenes differ from Python's random ones.
Value random_box_request(std::mt19937& rng) {
    auto randint = [&](std::int64_t lo, std::int64_t hi) { return std::uniform_int_distribution<std::int64_t>(lo, hi)(rng); };
    const std::int64_t start = randint(0, 10);
    std::vector<std::pair<std::int64_t, std::int64_t>> cells;
    for (std::int64_t x = -18; x < 20; x += 3)
        for (std::int64_t z = -18; z < 20; z += 3)
            if (x != 0 || z != 0) cells.emplace_back(x, z);
    std::shuffle(cells.begin(), cells.end(), rng);
    cells.resize(15);
    auto box = [](std::int64_t x0, std::int64_t y0, std::int64_t z0, std::int64_t x1, std::int64_t y1, std::int64_t z1) {
        return array({integer_value(x0), integer_value(y0), integer_value(z0), integer_value(x1), integer_value(y1),
                      integer_value(z1)});
    };
    Array blocks{object({{"id", text("start")}, {"boxes", array({box(0, start - 1, 0, 2, start, 2)})}})};
    for (std::size_t k = 0; k < cells.size(); ++k) {
        const auto [x, z] = cells[k];
        const std::int64_t top = randint(0, 10), size = randint(1, 2);
        blocks.push_back(object({{"id", text("b" + std::to_string(k))},
                                 {"boxes", array({box(x, top - 1, z, x + size, top, z + size)})}}));
    }
    blocks.back() = object(with(fields(blocks.back()), "id", text("goal")));
    Object request = fields(json(R"({"version": 1, "sceneModel": "collision_boxes",
        "geometryBounds": [-30, -20, -30, 30, 30, 30], "startBlock": "start", "goalBlock": "goal",
        "maxRunTicksPerJump": 0, "maxTotalRunTicks": 0, "maxFlightInputs": 40, "maxContactCombinations": 0,
        "maxWallHits": 0})"));
    put(request, "initial", object({{"position", array({integer_value(1), integer_value(start), integer_value(1)})},
                                    {"velocity", json("[0, -0.0784000015258789, 0]")}, {"yaw", integer_value(-90)}}));
    put(request, "blocks", array(blocks));
    return object(request);
}

TEST(BlockTableTests, TableKeepsEveryChoiceInRandomBoxScenes) {
    std::mt19937 rng(20261118);
    std::int64_t removed = 0;
    for (int index = 0; index < 20; ++index) {
        SCOPED_TRACE(index);
        const Value scene = prepare_scene(random_box_request(rng));
        removed += assert_table_keeps_every_choice(scene, {empty_program(key(scene, "initial"))});
    }
    EXPECT_GT(removed, 0);
}

TEST(RunTickChoiceTests, WithheldRunTickChoicesAreExactlyTheGroundedNoJumpOnes) {
    std::vector<std::pair<Value, std::vector<Program>>> cases = real11_inputs();
    for (const std::string& name : stepping_fixture_names()) {
        const Value scene = prepare_scene(key(stepping_fixture(name), "request"));
        cases.push_back({scene, {empty_program(key(scene, "initial"))}});
    }
    std::set<std::pair<std::string, std::optional<std::string>>> withheld;
    std::int64_t airborne = 0;
    for (const auto& [scene, roots] : cases) {
        InteractionGate gate(scene);
        for (const Program& node : nodes(roots, gate)) {
            const bool grounded = boundary_state(node).on_ground;
            airborne += !grounded;
            for (const std::string kind : {"normal", "stepping", "ceiling"}) {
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
                    if (!grounded || every[i].profile.jump.at(0)) kept.push_back(every_values[i]);
                for (std::size_t i = 0; i < every.size(); ++i)
                    if (!contains(kept, every_values[i])) dropped.push_back(&every[i]);
                Array withheld_choices;
                for (const MovementChoice& c : choices(false)) withheld_choices.push_back(array({to_value(c.profile), support_value(c)}));
                EXPECT_TRUE(py_eq(array(kept), array(withheld_choices))) << kind << " " << node.profile.duration;
                for (const MovementChoice* c : dropped) {
                    for (const CaseEvent& e : c->profile.case_events) withheld.insert({kind, e.movement_case});
                    withheld.insert({kind, std::nullopt});
                }
            }
        }
    }
    EXPECT_GT(airborne, 0);
    const std::set<std::pair<std::string, std::optional<std::string>>> wanted{{"normal", std::nullopt},
                                                                               {"stepping", "normal_step"}};
    EXPECT_TRUE(std::includes(withheld.begin(), withheld.end(), wanted.begin(), wanted.end()));
}

}  // namespace
}  // namespace pkc
