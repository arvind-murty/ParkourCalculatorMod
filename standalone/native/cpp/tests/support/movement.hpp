// Shared fixtures for the movement and contact tests: tests/support/stepping_cases and the empty scalar program.
#pragma once

#include <string>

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

}  // namespace pkc::test
