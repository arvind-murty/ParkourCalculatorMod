// Task goals and landing prefixes of a program on a goal face.
#pragma once

#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct EventCorridor;  // search/anchors/adapter.hpp

enum class GoalKind { landing };

// A search task's goal: a landing on a face of the scene's face table.
struct FaceGoal {
    GoalKind kind = GoalKind::landing;
    std::string face;
};

struct LandingPrefix {
    Program program;
    bool reused = false;  // the full program itself, not a truncated copy (reuse_full)
};

// The landing task: the top face of the spec's block (null spec: the scene's goal block); an invalid spec throws
// std::invalid_argument.
FaceGoal goal_spec(const Scene& scene, const Value& spec);

// The goal's key on the stage's corridor.
std::string goal_key(const Scene& scene, const FaceGoal& goal, const EventCorridor& corridor);

// Whether the program's vertical schedule ends on the goal face: on the ground at its plane, or after a blip-up onto it,
// grounded above its top (a completion: real maps' goals are loose).
bool landing_satisfied(const Face& goal, const Program& program, const VerticalCheck& vertical);

// Each prefix ending on the goal face.
std::vector<LandingPrefix> landing_prefixes(const Program& program, const Face& goal, bool reuse_full);

// The next leg's root from an arrival on its goal. A blip-up's arrival stands above the goal's top, not on it: it keeps
// no support, so the next flight launches from its pretend face (AnchorScene::takeoff_launch).
Program leg_start(Program arrival);

}  // namespace pkc
