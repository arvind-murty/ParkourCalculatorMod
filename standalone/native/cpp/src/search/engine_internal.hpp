// File-local parts of engine.cpp that the C++ tests reach.
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/constraints/variants.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The solids a program segment through state `through` can meet; reachable_faces is the gate's.
std::vector<std::pair<std::int64_t, std::vector<std::int64_t>>> segment_solids(
    const Scene& scene, const Program& program, const VariantProfile& profile, std::int64_t through,
    const std::function<const FaceTable&(const std::string&)>& reachable_faces);

}  // namespace pkc
