// Shared fixtures for the movement and contact tests: tests/support/stepping_cases and the empty scalar program.
#pragma once

#include <optional>
#include <set>
#include <string>
#include <vector>

#include "pkc/movement/generation.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {
class InteractionGate;
}

namespace pkc::test {

const Value& rest_state();  // position 1., REST_CARRY, on the ground, no previous horizontal hit
// The Python's dict(profile=dict(duration=0)) as a typed program: the empty program at the scalar state.
Program scalar_program(const Value& scalar);
GenerationContext context(const Program& program, InteractionGate& gate);  // tests/support/stepping_cases._context
Value stepping_fixture(const std::string& name);  // tests/support/stepping_cases.fixture and fixture_names
// tests/support/checkpoint_guidance.landing_programs(scene, kind, goal, cases=...): programs of one `kind` choice from
// the start state that land on `goal`, completed by one normal landing when the choice ends in the air (a null gate).
std::vector<Program> landing_programs(const Value& scene, const std::string& kind, const std::string& goal = "goal",
                                      const std::optional<std::set<std::string>>& cases = std::nullopt);

}  // namespace pkc::test
