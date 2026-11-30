// tests/support/ladder_composition's builders.
#pragma once

#include "pkc/value.hpp"

namespace pkc::test {

// An airborne ladder composition case: (scene, episodes, program).
struct Airborne {
    Value scene, episodes, program;
};
Airborne airborne_case();

}  // namespace pkc::test
