// Task goals and landing prefixes of a program on a goal block.
#pragma once

#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct LandingPrefix {
    Program program;
    bool reused = false;  // the full program itself, not a truncated copy (reuse_full)
};

// The landing task {kind: landing, face}: the top face of the spec's block (null spec: the scene's goal block); an
// invalid spec throws std::invalid_argument.
Value goal_spec(const Value& scene, const Value& spec);
// The goal's key; `corridor` is the corridor's JSON, or null without one.
std::string goal_key(const Value& scene, const Value& spec, const Value& corridor);
// Whether the vertical profile ends grounded at a landing face's plane.
bool landing_satisfied(const Value& plane, const Value& vertical);
// _landing_prefixes(program, goal, reuse_full=...): each prefix ending on the goal face.
std::vector<LandingPrefix> landing_prefixes(const Program& program, const Face& goal, bool reuse_full);

}  // namespace pkc
