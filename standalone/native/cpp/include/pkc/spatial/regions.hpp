// Planar covers and geometry keys.
#pragma once

#include <string>
#include <vector>

#include "pkc/spatial/cells.hpp"
#include "pkc/value.hpp"

namespace pkc {

// SHA-256 of the compact sorted-key JSON.
std::string geometry_key(const Value& value);

// The canonical closed X/Z union of the boxes that are not
// thin, on one horizontal plane.
std::vector<NumBox> canonical_cover(const std::vector<NumBox>& boxes);

}  // namespace pkc
