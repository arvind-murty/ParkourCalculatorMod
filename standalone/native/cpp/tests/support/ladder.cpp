#include "support/ladder.hpp"

#include <cstddef>
#include <cstdint>
#include <set>
#include <tuple>
#include <vector>

#include "gate_internal.hpp"
#include "pkc/movement/ladder/episodes.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/ladders.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/vertical.hpp"
#include "support/compiler.hpp"
#include "support/values.hpp"

namespace pkc::test {

Airborne airborne_case() {
    const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY, read after static initialization
    Object request = fields(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-8, -5, -8, 8, 12, 8],
        "blocks": [{"id": "start", "boxes": [[-1, 0, -1, 1, 1, 0]]}, {"id": "a", "boxes": [[1, 0, 0, 2, 2, 1]]},
                   {"id": "b", "boxes": [[1, 0, 2, 2, 3, 3]]}], "startBlock": "start", "goalBlock": "b",
        "climbableCells": [[0, 0, 0], [0, 1, 0], [0, 0, 2], [0, 1, 2], [0, 2, 2]],
        "maxJumps": 1, "maxRunTicksPerJump": 0, "maxTotalRunTicks": 0, "maxContactCombinations": 0})"));
    request.insert(request.begin() + 3,
                   {"initial", object({{"position", json("[0.6, 1, -0.2]")},
                                       {"velocity", array({real(.1), real(kRestCarry), real(.3)})}})});
    const Value request_value = object(request);
    const Value scene = prepare_scene(request_value);
    const Value columns = ladder_columns(key(request_value, "climbableCells"));
    const Value& solids = key(key(scene, "collisionScene"), "solids");
    Array walls;
    for (const Value& c : items(columns)) {
        const Value climb = climb_walls(c, solids);
        walls.push_back(first_where(climb, [](const Value& w) {
            return is(key(w, "axis"), "X") && py_equal(key(w, "direction"), integer_value(1));
        }));
    }
    const std::vector<std::tuple<std::size_t, std::int64_t, std::int64_t, std::int64_t, std::int64_t>> parts{
        {0, 1, 6, 0, 5}, {1, 11, 25, 10, 24}};
    Array episodes;
    for (const auto& [i, entry, leave, from, to] : parts) {
        const Value& col = items(columns).at(i);
        const Value& wall = walls.at(i);
        const Value channels = entry_channels(col, wall);
        const Value face = first_where(channels, [](const Value& f) {
            return is(key(f, "family"), "side") && py_equal(key(f, "direction"), integer_value(-1));
        });
        const Value exits = exit_faces(col, json("[0.7, 2.5]"));
        const Value exit_face = first_where(exits, [](const Value& f) {
            return is(key(f, "axis"), "Z") && py_equal(key(f, "direction"), integer_value(1));
        });
        Array hits;
        for (std::int64_t t = from; t < to; ++t) hits.push_back(integer_value(t));
        episodes.push_back(object({{"column", col}, {"wall", wall}, {"entryState", integer_value(entry)},
                                   {"exitState", integer_value(leave)}, {"hitInputs", array(hits)}, {"entryFace", face},
                                   {"exitFace", exit_face}, {"exitKind", text("top")}}));
    }
    EpisodeOptions options;
    options.max_inputs = 60;
    options.initial_velocity = real(kRestCarry);
    const Value program = compose_ladder_episodes(integer_value(1), integer_value(3), array(episodes), options);
    return {scene, array(episodes), program};
}

Value ladder_route(const Value& scene, const Value& profile, const Value& ladder_events, const std::string& target) {
    const Object& initial = fields(key(scene, "initial"));
    const Value* ground = get(initial, "onGround");
    const Value* hit = get(initial, "previousHorizontalCollision");
    Object program = fields(json(R"({"movementUnits": [], "terminal": "open", "interactions": 0, "trace": null})"));
    put(program, "initial", object({{"position", items(at(initial, "position")).at(1)},
                                    {"velocity", items(at(initial, "velocity")).at(1)},
                                    {"onGround", ground ? *ground : boolean(true)},
                                    {"previousHorizontalCollision", hit ? *hit : boolean(false)}}));
    // The typed Profile (src/program.cpp:155-173) requires keys a composed ladder profile lacks, which get
    // empty_program's values, and rejects the keys it does not describe (movementUnits; an archived profile's
    // profileKind, sourceBlock, targetBlock), which are left out.
    static const std::set<std::string> described{"duration", "position", "velocity", "grounded", "jump", "sneak",
                                                 "ladderTicks", "contacts", "contactEvents", "caseEvents",
                                                 "positionConstraints", "constraintOwners", "generatedUnits",
                                                 "regionChoices", "composition", "landingPhase", "threshold"};
    Object typed;
    for (const auto& [name, v] : fields(profile))
        if (described.count(name)) typed.emplace_back(name, v);
    for (const char* name : {"caseEvents", "positionConstraints", "generatedUnits"})
        if (!get(typed, name)) put(typed, name, array({}));
    if (!get(typed, "composition")) put(typed, "composition", text("movement_program"));
    put(program, "profile", object(typed));
    put(program, "ladderEvents", ladder_events);
    put(program, "terminalSupport", text(target));
    return compile_program(object(with(fields(scene), "goalBlock", text(target))), program_from_value(object(program)), true);
}

Value solve_branches(const Value& compiled, const Value& checks, const Value& geometry, double seconds,
                     double candidate_seconds) {
    RepairOptions options;
    options.seconds = seconds;
    options.candidate_seconds = candidate_seconds;
    options.retries = 1;
    options.geometry = geometry;
    return solve_contact_branches(key(compiled, "route"), key(compiled, "profiles"), checks, compiler(), options, nullptr);
}

}  // namespace pkc::test
