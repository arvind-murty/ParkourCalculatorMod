// tests/support/ladder_composition's builders and the ladder tests' repair call.
#pragma once

#include <string>

#include "pkc/value.hpp"

namespace pkc::test {

// tests/support/ladder_composition.airborne_case: (scene, episodes, program).
struct Airborne {
    Value scene, episodes, program;
};
Airborne airborne_case();
// tests/support/ladder_composition.ladder_route: compile_program(dict(scene, goalBlock=target),
// dict(profile=..., ladderEvents=..., terminalSupport=target)). The strict program_from_value needs the keys that
// partial dict leaves out; they get empty_program's values, which compile_program does not read (it reads profile,
// terminalSupport, ladderEvents, threshold and guideSeedYaw: movement/program.py:428-460, src/gate.cpp:13-70).
// Python copies the profile verbatim, the typed Profile cannot (see below). prepare_route and schedule read the copied
// profile, so without movementUnits they take the composition branch where Python takes the movement_program one
// (movement/ladder/events.py:31-41, route.py:344-345); the tests using this helper are disabled until N1.
Value ladder_route(const Value& scene, const Value& profile, const Value& ladder_events, const std::string& target);
// search/repair.solve_contact_branches(route, profiles, checks, compiler, seconds=..., candidate_seconds=...,
// retries=1, geometry=..., motion_bound=..., python_executable=PKC_IPOPT_PYTHON). motion_bound is read only by the
// wall-hit options, which max_wall_hits=0 turns off (search/repair.py:116), so the native options have no field for it.
Value solve_branches(const Value& compiled, const Value& checks, const Value& geometry, double seconds,
                     double candidate_seconds);

}  // namespace pkc::test
