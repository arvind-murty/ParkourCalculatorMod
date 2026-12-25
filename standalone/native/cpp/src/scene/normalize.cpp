// Scene normalization.
#include "pkc/scene/normalize.hpp"

#include <algorithm>
#include <set>
#include <string>

#include "../schema.hpp"
#include "pkc/movement/ladder/settings.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/objectives.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/vertical.hpp"
#include "records.hpp"

namespace pkc {
namespace {

const char* const kAllowed[] = {
    "version", "sceneModel", "initial", "blocks", "startBlock", "goalBlock", "inputs", "maxJumps", "maxPrefixes",
    "maxQueuedPrefixes", "maxRunTicksPerJump", "maxTotalRunTicks", "maxFlightInputs", "maxContactBranches",
    "stairBoost", "supportClearance", "objective", "geometryBounds", "collisionScene", "maxBlockagesPerObstacle",
    "maxPassageCandidates", "maxHorizontalBlockagesPerObstacle", "maxVerticalBlockagesPerObstacle", "maxWallHits",
    "maxWallHitCandidates", "ceilingHits", "climbableCells", "ladderSearch", "maxContactCombinations",
    "maxCombinedEvents", "maxSteppingProfiles", "movementSearch"};

bool allowed(const std::string& key) {
    return std::any_of(std::begin(kAllowed), std::end(kAllowed), [&](const char* k) { return key == k; });
}

bool is_bool(const Value& value) { return std::holds_alternative<bool>(value.data); }

// The prepared scene; a collision scene's solids are validated here, once, before its face table is used.
Scene prepared(Object scene) {
    Scene out = scene_from_value(object(std::move(scene)));
    if (out.collision_scene) {
        const Box& b = out.collision_scene->bounds;
        for (const Box& s : out.collision_scene->solids)
            if (!(s[0] >= b[0] && s[1] >= b[1] && s[2] >= b[2] && s[3] <= b[3] && s[4] <= b[4] && s[5] <= b[5]))
                fail("Solid outside scene bounds");
    }
    return out;
}

}  // namespace

Scene prepare_scene(const Value& request) {
    if (!is_object(request)) fail("Expected a block scene");
    Object scene = fields(request);
    std::set<std::string> extra;
    for (const auto& field : scene)
        if (!allowed(field.first)) extra.insert(field.first);
    if (!extra.empty()) {
        std::string listed;
        for (const auto& key : extra) listed += (listed.empty() ? "" : ", ") + key;
        fail("Unsupported block-scene fields: " + listed);
    }
    const Value& model = get_or_null(scene, "sceneModel");
    auto* model_text = std::get_if<std::string>(&model.data);
    if (!model_text || (*model_text != "coplanar_support_planes" && *model_text != "support_planes" &&
                        *model_text != "collision_boxes"))
        fail("Declare a support_planes, coplanar_support_planes or collision_boxes scene");
    const std::string scene_model = *model_text;
    put(scene, "objective", objective_spec(get(scene, "objective")));
    const Value& blocks_value = get_or_null(scene, "blocks");
    if (!is_list(blocks_value) || items(blocks_value).size() < 2) fail("Supply at least 2 candidate supports");
    const bool solid_scene = scene_model == "collision_boxes";
    if (solid_scene) {
        integer(get_or_insert(scene, "maxWallHits", integer_value(2)), "maxWallHits", 0, 8);
        integer(get_or_insert(scene, "maxWallHitCandidates", integer_value(24)), "maxWallHitCandidates", 1, 512);
        integer(get_or_insert(scene, "maxContactCombinations", integer_value(64)), "maxContactCombinations", 0, 100000);
        integer(get_or_insert(scene, "maxSteppingProfiles", integer_value(128)), "maxSteppingProfiles", 1, 100000);
        integer(get_or_insert(scene, "maxCombinedEvents", integer_value(3)), "maxCombinedEvents", 1, 32);
        if (!is_bool(get_or_insert(scene, "ceilingHits", boolean(true)))) fail("ceilingHits must be boolean");
        scene = fields(normalize_geometry(object(std::move(scene))));
    } else if (get(scene, "collisionScene") || get(scene, "geometryBounds")) {
        fail("Full geometry requires sceneModel=collision_boxes");
    }
    const Array blocks = items(at(scene, "blocks"));
    std::vector<std::string> ids;
    for (const auto& block_value : blocks) {
        bool shaped = is_object(block_value);
        if (shaped)
            for (const auto& field : fields(block_value)) {
                const std::string& k = field.first;
                bool known = k == "id" || k == "bounds" || k == "top" ||
                             (solid_scene && k == "solidIndex");
                shaped = shaped && known;
            }
        if (!shaped) fail("Each candidate is one rectangular support with id, bounds and top");
        auto* id = std::get_if<std::string>(&get_or_null(fields(block_value), "id").data);
        if (!id || id->empty()) fail("Each candidate support needs a nonempty ID");
        // Face names join block ids with '+' and add " X+"-style suffixes and "#n" tie-breaks.
        if (id->find_first_of(" +#") != std::string::npos)
            fail("Block id '" + *id + "' contains a space, '+' or '#'");
        ids.push_back(*id);
    }
    if (std::set<std::string>(ids.begin(), ids.end()).size() != ids.size())
        fail("Candidate support IDs must be unique");
    auto named = [&](const char* key) -> const std::string* {
        auto* s = std::get_if<std::string>(&get_or_null(scene, key).data);
        return s && std::find(ids.begin(), ids.end(), *s) != ids.end() ? s : nullptr;
    };
    const std::string* start = named("startBlock");
    const std::string* goal = named("goalBlock");
    if (!start || !goal) fail("Start and goal must name candidate support IDs");
    if (*start == *goal) fail("This route search requires different start and goal supports");
    const std::string start_id = *start;
    if (!is_bool(get_or_insert(scene, "stairBoost", boolean(true)))) fail("stairBoost must be boolean");
    const Value* inputs_value = get(scene, "inputs");
    if (inputs_value && !is_object(*inputs_value)) fail("Input policy must be an object");
    Object inputs = inputs_value ? fields(*inputs_value) : Object{};
    for (const auto& field : inputs) {
        const std::string& k = field.first;
        if (k != "forward" && k != "strafe" && k != "sprint" && k != "incomingSprint" && k != "force45")
            fail("Unsupported input-policy fields");
    }
    get_or_insert(inputs, "sprint", boolean(true));
    get_or_insert(inputs, "force45", boolean(true));
    if (!json_equal(at(inputs, "sprint"), boolean(true)) || !is_bool(at(inputs, "sprint")) ||
        !json_equal(at(inputs, "force45"), boolean(true)) || !is_bool(at(inputs, "force45")))
        fail("Block search uses sprint jump and sprint 45");
    put(scene, "inputs", object(inputs));
    for (auto [key, fallback, lo, hi] : {std::tuple{"maxJumps", 4, 1, 12}, std::tuple{"maxPrefixes", 200, 1, 100000},
                                         std::tuple{"maxQueuedPrefixes", 4000, 1, 100000},
                                         std::tuple{"maxRunTicksPerJump", 6, 0, 1000},
                                         std::tuple{"maxTotalRunTicks", 12, 0, 1000},
                                         std::tuple{"maxFlightInputs", 200, 2, 200}})
        integer(get_or_insert(scene, key, integer_value(fallback)), key, lo, hi);
    for (const char* key : {"maxContactBranches", "maxBlockagesPerObstacle", "maxPassageCandidates",
                            "maxHorizontalBlockagesPerObstacle", "maxVerticalBlockagesPerObstacle",
                            "supportClearance"})
        erase(scene, key);
    // The route check reads each support's rectangle only.
    const auto support = [](const Value& block) {
        const Object& b = fields(block);
        return object({{"id", at(b, "id")}, {"bounds", at(b, "bounds")}, {"top", at(b, "top")}});
    };
    Array ordered;
    for (std::size_t i = 0; i < blocks.size(); ++i)
        if (ids[i] == start_id) {
            ordered.push_back(support(blocks[i]));
            break;
        }
    for (std::size_t i = 0; i < blocks.size(); ++i)
        if (ids[i] != start_id) ordered.push_back(support(blocks[i]));
    const auto* version = std::get_if<std::int64_t>(&get_or_null(scene, "version").data);
    if (!version || *version != 1) fail("Expected a version 1 scene");
    for (std::size_t i = 0; i < ordered.size(); ++i) prepare_support(ordered[i], i);
    if (scene_model == "coplanar_support_planes")
        for (const auto& block : blocks)
            if (!json_equal(at(fields(block), "top"), at(fields(ordered[0]), "top")))
                fail("Use sceneModel=support_planes for different support heights");
    put(scene, "inputs", prepare_inputs(object(inputs)));
    put(scene, "initial", prepare_initial(get_or_null(scene, "initial"), fields(ordered[0])));
    // Standing on the ground the vertical carry is always the rest carry; another value is a state the game never
    // produces, and it would move the first no-jump tick differently from every later grounded decision.
    const Object& initial = fields(at(scene, "initial"));
    const Value& on_ground = get_or_null(initial, "onGround");
    if ((!is_bool(on_ground) || std::get<bool>(on_ground.data)) &&
        num(items(at(initial, "velocity"))[1]) != -kGravity * kYDrag)
        fail("A grounded initial state's vertical velocity must be the rest carry " + float_text(-kGravity * kYDrag));
    if (solid_scene)
        for (const auto& field : fields(at(scene, "initial")))
            if (field.first != "position" && field.first != "velocity" && field.first != "yaw")
                fail("Collision-box avoidance requires a clear initial input state; additional resume fields need "
                     "shared movement compilation");
    if (const Value* search = get(scene, "movementSearch")) {
        static const char* const kKnown[] = {"maxInputs",        "maxPrefixes",           "maxQueuedPrefixes",
                                             "maxChoicesPerType", "maxEntryInputs",
                                             "expansionsPerProposal", "types"};
        if (!is_object(*search) || std::any_of(fields(*search).begin(), fields(*search).end(), [](const auto& f) {
                return std::none_of(std::begin(kKnown), std::end(kKnown), [&](const char* k) { return f.first == k; });
            }))
            fail("Unsupported movement search settings");
    }
    if (is_truthy(get_or_null(scene, "climbableCells"))) {
        if (!solid_scene) fail("Climbable cells require collision_boxes");
        put(scene, "ladderSearch", codec::encode(ladder_settings(get(scene, "ladderSearch"))));
        return prepared(std::move(scene));
    }
    if (get(scene, "ladderSearch")) fail("Ladder search needs supplied climbable cells");
    return prepared(std::move(scene));
}

}  // namespace pkc
