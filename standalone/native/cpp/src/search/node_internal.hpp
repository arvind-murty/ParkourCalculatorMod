// Pieces of node.cpp that the C++ tests reach.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/value.hpp"

namespace pkc {

// AnchorAdapter.program_allowed(program) for the view's anchors, cursor (groupEnd, anchorIndex) and task block.
bool program_allowed(const AnchorScene& scene, const std::vector<std::string>& anchors, std::int64_t group_end,
                     std::int64_t anchor_index, const std::string& task_block, const Program& program);
// AnchorAdapter.context(context)['feetAllowed'] for the view's anchors, group end and task block: false for the
// program's departed owners, the owners of the anchors past the group end and, while the group ends at an anchor, the
// task block's owner.
std::function<bool(const std::string&)> feet_allowed_fn(const AnchorScene& scene, const std::vector<std::string>& anchors,
                                                        std::int64_t group_end, const std::string& task_block,
                                                        const Program& program);
// anchors/policy.same_face_fit(point, velocity, leg, regions, magnitudes, frictions): {room, jump, fits}.
Value same_face_fit(const Array& point, const Array& velocity, const std::array<double, 2>& leg, const Array& regions,
                    const Array& magnitudes, const Array& frictions);

}  // namespace pkc
