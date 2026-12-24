// The airtime table: every take-off's fastest airtime from a launch top onto each face it can land on.
// It is the counterpart of the face reachability table (SceneGeometry::reachable): it takes that table's faces and keeps
// each entry only where the face table's reach formula (within_reach) reaches the face at the entry's own airtime. The
// faster take-off search reads it through InteractionGate::airtimes, which keeps one table per launch.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/spatial/surfaces.hpp"

namespace pkc {

class InteractionGate;

// A take-off from a launch: a normal jump; a jump hitting the underside `via` (ceiling) or grinding it (grind); a slab
// boost or a corner jump cancel past the step neighbour `via`; a walk-off, with no jump.
enum class JumpKind { jump, ceiling, grind, slab_boost, corner_jump_cancel, walk_off };

// The fastest airtime of one kind of take-off onto `face`: every input from the jump input, or a walk-off's walk-off
// input (grounded, its Y phase already falling), through the landing input (reach_radius).
struct LaunchJump {
    JumpKind kind = JumpKind::jump;
    std::optional<std::string> via;
    std::string face;
    std::int64_t airtime = 0;
};

// Every kind's take-offs from `launch` with its feet, ordered by kind, via, then face. Ceiling and grind jumps only when
// the scene allows ceiling hits; walk-offs onto faces other than a supported launch's own (a pretend face's player falls
// onto the face under it).
std::vector<LaunchJump> launch_jumps(InteractionGate& gate, const Launch& launch);

}  // namespace pkc
