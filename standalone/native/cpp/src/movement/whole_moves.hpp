// How a transfer table's entries become whole moves: the events, support and type each start, ending and ground move
// brings, for both generators (generation.cpp from an actual arrival, generation_anywhere.cpp from anywhere).
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/movement/normal.hpp"
#include "pkc/movement/transfer_table.hpp"
#include "pkc/program.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

// An airborne start as generation builds it into a whole transfer: its contact and case events (a ceiling hit's
// contact on its hit input, a grind's, corner jump cancel's or slab boost's case on the jump input; their vertical
// contacts are the table's, in the ending's trace), the movement type of a transfer that lands after it (its
// generator's: start_generator in search/node) and of one with a blip-family ending, whether it jumps, and, for a
// grind, corner jump cancel or slab boost, the face whose edge or corner it crosses (its judged crossing, kind 2) with
// its case.
struct StartParts {
    std::vector<ContactEvent> finite;
    std::vector<CaseEvent> cases;
    MovementType land_type = MovementType::normal, blip_type = MovementType::stepping;
    bool jumping = true;
    const Face* crossed = nullptr;
    MovementCase crossing_case = MovementCase::grind;
};
StartParts start_parts(const SceneGeometry& geometry, double feet, const AirborneStart& start);

// The whole transfer through `start` and `ending`: the start's parts, then the ending's (its contact, case and rows,
// the rows already the start variant's then the ending variant's), as one choice of `type` along the ending's trace
// (the table's, shared by every variant).
std::optional<MovementChoice> whole_move(const ScalarState& initial, const StartParts& start, MovementType type,
                                         const FlightEnding& ending, ChoiceParts parts);

// A landing's parts: on `face` at tick `t` (its vertical contact on the next state is in the trace), with `rows`.
ChoiceParts landing_parts(const Face& face, std::int64_t t, std::vector<ConstraintRow> rows);

// A blip-family ending's case, and its event against `higher` from its landing on `lower`: a blip ends on the higher
// top; a blip-up and the corner cases keep the landing height (the player ends beside the face, past its corner).
MovementCase flight_case(EndingKind kind);
CaseEvent flight_event(const FlightEnding& ending, const Face& lower, const Face& higher);
ChoiceParts flight_parts(const CaseEvent& event, std::vector<ConstraintRow> rows);

// A ground move's case, and its event against `face`, the top it steps onto or over.
MovementCase ground_case(GroundKind kind);
CaseEvent ground_event(const GroundMove& move, const Face& face);
ChoiceParts ground_parts(const GroundMove& move, const Face& face, const CaseEvent& event, std::vector<ConstraintRow> rows);

}  // namespace pkc
