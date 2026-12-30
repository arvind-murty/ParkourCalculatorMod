// A blip is normal movement: which plain move does the same as one with a blip (docs/design/BACKWARD_SEARCH.md#faces-on-the-way).
#pragma once

#include <optional>
#include <string>

#include "pkc/search/backward/moves.hpp"

namespace pkc::backward {

// The lower face a move's last tick comes down on when it doesn't stay there: it keeps its height, onto a pretend face, or
// steps up onto a higher top. None for every other move.
std::optional<std::string> touched_at_the_end(const PlaceMoves& all, const PlaceMove& move);

// For such a move, the plain landing on that lower face with the same start, ticks and pushes that allows each of its paths, so
// nobody touches the face sooner by blipping. None when the moves have no such landing.
std::optional<int> plain_landing(const PlaceMoves& all, const PlaceMove& move);

}  // namespace pkc::backward
