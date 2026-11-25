// File-local parts of engine.cpp that the C++ tests reach.
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/value.hpp"

namespace pkc {

// search/engine.segment_solids(scene, program, profile, through, gate); reachable_faces is gate.reachable_faces.
std::vector<std::pair<std::int64_t, std::vector<std::int64_t>>> segment_solids(
    const Value& scene, const Value& program, const Object& profile, std::int64_t through,
    const std::function<Value(const std::string&)>& reachable_faces);

}  // namespace pkc
