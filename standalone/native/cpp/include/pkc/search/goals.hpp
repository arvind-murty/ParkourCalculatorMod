// Task goals and landing prefixes of a program on a goal block.
#pragma once

#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct LandingPrefix {
    Program program;
    bool reused = false;  // the full program itself, not a truncated copy (reuse_full)
};

// The landing task (null spec: the scene's goal block); an invalid spec throws std::invalid_argument.
Value goal_spec(const Value& scene, const Value& spec);

// The goal's key; `corridor` is the corridor's JSON, or null without one.
std::string goal_key(const Value& scene, const Value& spec, const Value& corridor);

// landing_satisfied(scene, block_id, vertical).
bool landing_satisfied(const Value& scene, const std::string& block_id, const Value& vertical);

// _landing_prefixes(scene, program, block_id, reuse_full=...): each prefix ending on the block's top.
std::vector<LandingPrefix> landing_prefixes(const Value& scene, const Program& program, const std::string& block_id,
                                            bool reuse_full);

}  // namespace pkc
