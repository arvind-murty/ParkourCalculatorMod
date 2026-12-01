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
// The anchor adapter's feetAllowed for the view's anchors, group end and task block: false for the
// program's departed owners, the owners of the anchors past the group end and, while the group ends at an anchor, the
// task block's owner.
std::function<bool(const std::string&)> feet_allowed_fn(const AnchorScene& scene, const std::vector<std::string>& anchors,
                                                        std::int64_t group_end, const std::string& task_block,
                                                        const Program& program);
// Whether a jump from `point` with `velocity` along the guide leg fits on the same face: {room, jump, fits}.
Value same_face_fit(const std::vector<Num>& point, const std::vector<Num>& velocity, const std::array<double, 2>& leg,
                    const std::vector<Region>& regions, const std::vector<Num>& magnitudes,
                    const std::vector<Num>& frictions);

}  // namespace pkc
