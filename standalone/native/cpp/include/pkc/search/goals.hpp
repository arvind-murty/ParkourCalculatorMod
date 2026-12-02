// Task goals and landing prefixes of a program on a goal block.
#pragma once

#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/spatial/event_routes.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct EventCorridor;  // search/anchors/adapter.hpp

struct LandingPrefix {
    Program program;
    bool reused = false;  // the full program itself, not a truncated copy (reuse_full)
};

// The landing task (null spec: the scene's goal block); an invalid spec throws std::invalid_argument.
GoalSpec goal_spec(const Scene& scene, const Value& spec);

// The goal's key on the stage's corridor.
std::string goal_key(const Scene& scene, const GoalSpec& spec, const EventCorridor& corridor);

// Whether the vertical schedule ends on the ground at the top of block `block_id`.
bool landing_satisfied(const Scene& scene, const std::string& block_id, const VerticalCheck& vertical);

// _landing_prefixes(scene, program, block_id, reuse_full=...): each prefix ending on the block's top.
std::vector<LandingPrefix> landing_prefixes(const Scene& scene, const Program& program, const std::string& block_id,
                                            bool reuse_full);

}  // namespace pkc
