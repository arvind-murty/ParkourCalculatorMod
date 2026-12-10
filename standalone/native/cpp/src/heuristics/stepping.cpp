#include "pkc/heuristics/stepping.hpp"

namespace pkc {
namespace {

After after_of(MovementCase movement_case) {
    switch (movement_case) {
        case MovementCase::normal_step:
        case MovementCase::slab_boost:
        case MovementCase::blip:
        case MovementCase::blip_up: return After::top;
        case MovementCase::corner_blip:
        case MovementCase::corner_blip_up:
        case MovementCase::corner_jump_cancel: return After::corner;
        case MovementCase::grind:
        case MovementCase::ceiling_hit: return After::underside;
    }
    return After::top;  // unreachable: every case is listed
}

}  // namespace

Stepping stepping(const CaseEvent& event) {
    Stepping out;
    // Only the flight cases record a lower face (movement/generation).
    if (event.lower_face) out.landing = CaseLanding{*event.lower_face, event.input};
    out.after = after_of(event.movement_case);
    out.face = event.face;
    out.state = event.input + 1;
    return out;
}

}  // namespace pkc
