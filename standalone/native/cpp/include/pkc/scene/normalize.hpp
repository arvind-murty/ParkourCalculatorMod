// Scene normalization: scene/normalize.py.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

// prepare_scene(request), climbable-cell scenes included (they get their ladder settings).
Value prepare_scene(const Value& request);

}  // namespace pkc
