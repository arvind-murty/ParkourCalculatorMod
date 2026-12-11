// The airtime table: every jump's fastest airtime from a launch top onto each face it can land on.
// It is the counterpart of the face reachability table (SceneGeometry::reachable). The faster take-off search and
// minimum held ticks read it through InteractionGate::airtimes, which keeps one table per launch.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace pkc {

class InteractionGate;

// A jump from a launch: a normal jump; a jump hitting the underside `via` (ceiling) or grinding it (grind); a slab
// boost or a corner jump cancel past the step neighbour `via`.
enum class JumpKind { jump, ceiling, grind, slab_boost, corner_jump_cancel };

// The fastest airtime (the jump tick and the air ticks) of one kind of jump onto `face`.
struct LaunchJump {
    JumpKind kind = JumpKind::jump;
    std::optional<std::string> via;
    std::string face;
    std::int64_t airtime = 0;
};

// Every kind's jumps from `launch` with the feet at `top`, ordered by kind, via, then face; none for a program on no
// face. Ceiling and grind jumps only when the scene allows ceiling hits; a walk-off is not a jump.
std::vector<LaunchJump> launch_jumps(InteractionGate& gate, const std::optional<std::string>& launch, double top);

}  // namespace pkc
