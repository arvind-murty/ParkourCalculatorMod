// Scene normalization.
#pragma once

#include "pkc/scene/scene.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The prepared scene of a block-scene request; climbable-cell scenes get their ladder settings. An invalid request
// throws std::invalid_argument.
Scene prepare_scene(const Value& request);

}  // namespace pkc
