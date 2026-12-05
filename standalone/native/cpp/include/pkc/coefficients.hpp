// The movement coefficients of a plan's ticks, from the generated coefficient tables.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// A scene contact's state and axis (1 is vertical): all the coefficient compiler reads of it.
struct ContactState {
    std::int64_t state = 0, axis = 0;
};

// What the coefficient tables are looked up by: the plan's ground and jump schedule and the route's input policy. A
// shared-movement request adds the scene contacts (each wall contact stops sprinting at its state), the sneak inputs
// and whether the start is against a wall.
struct CoefficientRequest {
    std::vector<bool> grounded, jump;
    InputPolicy inputs;
    bool shared_movement = false;
    std::vector<ContactState> contacts;
    std::optional<std::vector<bool>> sneak;  // absent: no sneaking
    bool previous_horizontal_collision = false;
};

// The coefficient request of a route's scheduled plan.
CoefficientRequest coefficient_request(const Route& route, const Plan& plan);

// The input state the coefficient compiler derived for each tick.
struct CompiledMovement {
    std::string profile, compiler;
    std::vector<bool> horizontal_collision;  // one per state
    std::vector<bool> ground, sprinting, air_sprinting;
    std::vector<double> move_forward, move_strafe;
};

struct Coefficients {
    std::vector<double> magnitude, friction, base;  // per tick
    std::optional<CompiledMovement> movement;    // shared movement only
    std::string label;                           // key "model": the compiler's name
};

// Throws std::invalid_argument for a request the coefficient tables do not cover.
Coefficients compile_coefficients(const CoefficientRequest& request);

}  // namespace pkc
