// tests/support/ladder_composition's builders.
#pragma once

#include "pkc/value.hpp"

namespace pkc::test {

// tests/support/ladder_composition.airborne_case: (scene, episodes, program).
struct Airborne {
    Value scene, episodes, program;
};
Airborne airborne_case();

}  // namespace pkc::test
