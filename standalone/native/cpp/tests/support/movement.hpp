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

const Value& rest_state();  // position 1., the rest carry, on the ground, no previous horizontal hit
// The empty program at the scalar state.
Program scalar_program(const Value& scalar);
GenerationContext context(const Program& program, InteractionGate& gate);  // at the program's boundary state
Value stepping_fixture(const std::string& name);  // a stepping case fixture by name
// Programs of one `kind` choice from
// the start state that land on `goal`, completed by one normal landing when the choice ends in the air (a null gate).
std::vector<Program> landing_programs(const Value& scene, const std::string& kind, const std::string& goal = "goal",
                                      const std::optional<std::set<std::string>>& cases = std::nullopt);

}  // namespace pkc::test
