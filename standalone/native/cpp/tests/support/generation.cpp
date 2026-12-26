#include "support/generation.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "pkc/heuristics/stepping.hpp"
#include "pkc/io/store.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "support/movement.hpp"
#include "support/search.hpp"
#include "support/values.hpp"

namespace pkc::test {

Value standalone_json(const std::string& relative) {
    return read_json(std::string(PKC_TEST_FIXTURES) + "/../../" + relative);
}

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

std::vector<std::vector<MovementChoice>> generated(const Program& program, InteractionGate& gate,
                                                   const std::optional<Launch>& launch) {
    std::vector<std::vector<MovementChoice>> result;
    for (MovementType kind : {MovementType::normal, MovementType::stepping, MovementType::ceiling}) {
        GenerationContext c = context(program, gate);
        c.launch = launch;
        result.push_back(generate_choices(kind, c));
    }
    return result;
}

std::vector<ConstraintRow> without_rectangles(const GenerationContext& context, const MovementChoice& choice) {
    // Rows of one name at one state that together bound a rectangle of a top or underside hold the move on it.
    std::set<Region> rectangles;
    for (const std::int64_t sign : {-1, 1})
        for (const Face* face : context_geometry(context).contact_faces(1, sign))
            rectangles.insert(face->regions.begin(), face->regions.end());
    const std::vector<ConstraintRow>& rows = choice.profile.position_constraints;
    std::vector<ConstraintRow> out;
    for (const ConstraintRow& r : rows) {
        const std::optional<Region> held =
            r.name && r.t1 ? named_rectangle(rows, *r.t1, *r.name) : std::optional<Region>{};
        if (!held || !rectangles.count(*held)) out.push_back(r);
    }
    return out;
}

bool allowed_by(const GenerationContext& context, bool jumping, const MovementChoice& dropped,
                const MovementChoice& kept) {
    if (dropped.profile.duration != kept.profile.duration || dropped.terminal_support != kept.terminal_support ||
        without_rectangles(context, dropped) != without_rectangles(context, kept))
        return false;
    for (std::int64_t state = 0; state <= dropped.profile.duration; ++state) {
        const std::vector<ConstraintRow> held = tick_rows(kept.profile.position_constraints, state);
        if (held.empty()) continue;
        const Region a = rows_region(tick_rows(dropped.profile.position_constraints, state)), b = rows_region(held);
        const SpaceBox reach = approach_state(context, state, jumping).value();
        const std::optional<Region> left = within(a, reach);
        if (left && within(*left, b) != left) return false;
    }
    return true;
}

std::vector<Program> nodes(const std::vector<Program>& roots, InteractionGate& gate) {
    std::vector<Program> result;
    for (const Program& root : roots) {
        result.push_back(root);
        for (const auto& kind : generated(root, gate, AnchorScene(gate.scene()).launch_of(root)))
            for (std::size_t i = 0; i < std::min<std::size_t>(3, kind.size()); ++i) {
                std::optional<Program> child = append_choice(root, kind[i]);
                if (child) result.push_back(std::move(*child));
            }
    }
    return result;
}

std::vector<std::pair<Scene, std::vector<Program>>> real11_inputs() {
    const Scene scene = prepare_scene(key(standalone_json("cases/real11/physical-anchors.json"), "request"));
    const Scene opening_scene = prepare_scene(key(fixture("linkcraft11-opening/clock64-orchestrator.json"), "request"));
    // A 12-tick jump onto b1, then a 9-tick jump onto b2 that lands at tick 21.
    const Program prefix = generated(opening_scene, {{true, "b1", 12}, {true, "b2", 9}});
    return {{scene, {empty_program(to_value(scene.initial))}}, {opening_scene, {prefix}}};
}

Value random_box_request(Random& rng) {
    const std::int64_t start = rng.randint(0, 10);
    std::vector<std::pair<std::int64_t, std::int64_t>> all;
    for (std::int64_t x = -18; x < 20; x += 3)
        for (std::int64_t z = -18; z < 20; z += 3)
            if (x != 0 || z != 0) all.emplace_back(x, z);
    std::vector<std::pair<std::int64_t, std::int64_t>> cells;
    for (std::size_t i : rng.sample(all.size(), 15)) cells.push_back(all[i]);
    auto box = [](std::int64_t x0, std::int64_t y0, std::int64_t z0, std::int64_t x1, std::int64_t y1, std::int64_t z1) {
        return array({integer_value(x0), integer_value(y0), integer_value(z0), integer_value(x1), integer_value(y1),
                      integer_value(z1)});
    };
    Array blocks{object({{"id", text("start")}, {"boxes", array({box(0, start - 1, 0, 2, start, 2)})}})};
    for (std::size_t k = 0; k < cells.size(); ++k) {
        const auto [x, z] = cells[k];
        const std::int64_t top = rng.randint(0, 10), size = rng.choice(std::vector<std::int64_t>{1, 2});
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

}  // namespace pkc::test
