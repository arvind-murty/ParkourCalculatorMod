// Where a stepping case puts the player: its landing, the lower face it touches down on, and its position after.
// The position after is never a landing; each reader picks the one it needs.
// Cases: docs/design/STEPPING_CASES.md#where-a-case-puts-the-player.
#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "pkc/program.hpp"

namespace pkc {

// Where the case's rows at input + 1 put the player against its face.
enum class After {
    top,        // on or over the higher top, in its `case:region` (normal step, slab boost, blip, blip-up)
    corner,     // past the higher face's corner, beside it (corner blip, corner blip-up, corner jump cancel)
    underside,  // under the face, the head at it (grind; a ceiling hit)
};

// The lower face a flight case touches down on during `input`, where its `case:lower_landing` rows hold the player.
struct CaseLanding {
    std::string face;
    std::int64_t input = 0;
};

struct Stepping {
    std::optional<CaseLanding> landing;  // none for the ground cases
    After after = After::top;
    std::optional<std::string> face;  // the case's face: the higher top, the cornered face or the underside
    std::int64_t state = 0;           // input + 1: the case's contact, where its move ends the program
};

Stepping stepping(const CaseEvent& event);

}  // namespace pkc
