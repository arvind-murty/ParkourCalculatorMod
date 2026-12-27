// Task goals and a program's arrival on a goal face.
#pragma once

#include <string>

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

// The landing task: the top face of the spec's block (null spec: the scene's goal block); an invalid spec throws
// std::invalid_argument.
FaceGoal goal_spec(const Scene& scene, const Value& spec);

// The goal's key on the stage's corridor.
std::string goal_key(const Scene& scene, const FaceGoal& goal, const EventCorridor& corridor);

// Whether the program's vertical schedule ends on the goal face: on the ground at its plane, or on a pretend face over
// it (retained_launch), grounded above its top (a completion: real maps' goals are loose).
bool landing_satisfied(const Face& goal, const Program& program, const VerticalCheck& vertical);

// Whether the program's last state is an arrival on the goal face: grounded at its plane, by naming it as support, a
// landing on it, or a step or blip onto it; or on a pretend face over it, whichever case left the player there (owner,
// 2026-12-27). Every move ends at its arrival, so an arrival is always the program's end; one on a pretend face names
// no support, so the search names the goal.
bool goal_arrival(const Program& program, const Face& goal);

// The next leg's root from an arrival on its goal. One on a pretend face stands above the goal's top, not on it: it
// keeps no support, so the next flight launches from that pretend face (AnchorScene::takeoff_launch).
Program leg_start(Program arrival);

}  // namespace pkc
