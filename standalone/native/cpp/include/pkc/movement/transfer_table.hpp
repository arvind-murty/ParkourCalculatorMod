// The transfer table: every way to leave a launch for another face, as a tree of starts and their endings.
// Each airborne start (how the player leaves the ground) lists its endings (how its flight ends) with their fastest
// airtimes; moves that rise from the launch without an airborne start are listed apart. It holds geometry only: it
// takes the face reachability table's faces (SceneGeometry::reachable) and keeps each landing only where the face
// table's reach formula (within_reach) reaches the face at the landing's own airtime; reach from an actual arrival is
// generation's. The faster take-off search reads it
// through InteractionGate::transfers, which keeps one table per launch.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/spatial/surfaces.hpp"

namespace pkc {

class InteractionGate;

// How a transfer leaves the launch into the air: a normal jump; a jump hitting the underside `via` (ceiling) or
// grinding it (grind); a corner jump cancel past the step neighbour `via`; a walk-off, with no jump.
enum class StartKind { jump, ceiling, grind, corner_jump_cancel, walk_off };

// How an airborne start's flight ends: landing on a top.
enum class EndingKind { land };

// A move that rises from the launch onto a step neighbour with no airborne start: a slab boost.
enum class GroundKind { slab_boost };

// One ending of an airborne start: where the player ends (`target`, the launch its next move leaves from: a top's face
// at its plane, standing on it) and the fastest airtime there: every input from the start's first input (the jump
// input, or a walk-off's walk-off input, grounded with its Y phase already falling) through the landing input
// (reach_radius).
struct FlightEnding {
    EndingKind kind = EndingKind::land;
    Launch target;
    std::int64_t airtime = 0;
};

// One airborne start and its endings, ordered by kind then target.
struct AirborneStart {
    StartKind kind = StartKind::jump;
    std::optional<std::string> via;
    std::vector<FlightEnding> endings;
};

// One ground move onto its target's face (a step neighbour of the launch's face), with its airtime.
struct GroundMove {
    GroundKind kind = GroundKind::slab_boost;
    Launch target;
    std::int64_t airtime = 0;
};

// The starts, ordered by kind then via (a start with no ending is left out), and the ground moves, by kind then target.
struct TransferTable {
    std::vector<AirborneStart> starts;
    std::vector<GroundMove> ground;
};

// Every transfer from `launch` with its feet. Ceiling and grind starts only when the scene allows ceiling hits;
// walk-offs onto faces other than a supported launch's own (a pretend face's player falls onto the face under it).
TransferTable transfer_table(InteractionGate& gate, const Launch& launch);

}  // namespace pkc
