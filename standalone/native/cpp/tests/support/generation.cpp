#include "support/generation.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "pkc/io/store.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/vertical.hpp"
#include "support/movement.hpp"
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
    Object program = fields(json(R"({"ladderEvents": [], "movementUnits": [], "terminal": "open",
        "terminalSupport": null, "interactions": 0, "trace": null})"));
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program_from_value(object(program));
}

std::vector<std::vector<MovementChoice>> generated(const Program& program, InteractionGate& gate,
                                                   const std::optional<std::string>& face) {
    std::vector<std::vector<MovementChoice>> result;
    for (MovementType kind : {MovementType::normal, MovementType::stepping, MovementType::ceiling}) {
        GenerationContext c = context(program, gate);
        c.launch_face = face;
        result.push_back(generate_choices(kind, c));
    }
    return result;
}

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

Program at_vertical_threshold(Program recorded) {
    Profile& p = recorded.profile;
    std::vector<bool> hit(static_cast<std::size_t>(p.duration), false);
    for (const ContactEvent& e : p.contact_events)
        if (e.axis != Axis::y && e.offset >= 0 && e.offset < p.duration) hit[static_cast<std::size_t>(e.offset)] = true;
    const Trace trace = trace_ladder_schedule(recorded.initial, p.ladder_ticks, p.sneak, hit, jump_impulses(p.jump),
                                              p.contacts, kVerticalThreshold);
    if (trace.status == TraceStatus::invalid || trace.ticks != p.duration ||
        trace.on_ground != p.grounded)
        throw std::invalid_argument("the recorded program does not re-trace at the vertical threshold");
    p.position = trace.position;
    p.velocity = trace.velocity;
    p.threshold.reset();
    recorded.threshold.reset();
    recorded.trace = trace;
    return recorded;
}

std::vector<std::pair<Scene, std::vector<Program>>> real11_inputs() {
    const Scene scene = prepare_scene(key(standalone_json("cases/real11/physical-anchors.json"), "request"));
    const Value opening = fixture("linkcraft11-opening/clock64-orchestrator.json");
    const Value ledger = fixture("orchestrator-fixes/candidate-ledger.json.gz");
    std::optional<Value> original;
    for (const Value& p : items(key(ledger, "programs")))
        if (json_equal(key(p, "label"), text("P03"))) {
            original = current_events(key(key(p, "record"), "decision_program"));
            break;
        }
    const Scene opening_scene = prepare_scene(key(opening, "request"));
    Program prefix = truncate_program(
        at_vertical_threshold(program_from_value(with_event_faces(original.value(), to_value(opening_scene)))), 21);
    prefix.terminal_support = "b2";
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
