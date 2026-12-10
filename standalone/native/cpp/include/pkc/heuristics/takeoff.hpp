// O11: whether a jump back onto its launch face fits there naturally; the frontier holds one that does not.
// Index: docs/design/ANCHOR_POLICY_DECISIONS.md#heuristics-index.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/program.hpp"

namespace pkc {

inline constexpr double kSameFaceFitFactor = .7;  // a same-face jump fits when the room exceeds this share of its radius

// Room ahead along the guide leg against a same-face jump's travel: fits when room exceeds kSameFaceFitFactor of
// the jump. A held fit adds the face's name and landing ticks.
struct SameFaceFit {
    double room{}, jump{};
    bool fits = false;
    std::optional<std::string> face;
    std::optional<std::int64_t> total;
};

// Whether a jump from `point` with `velocity` along `direction` (the decision's heading toward its anchor guide point)
// fits on the same face.
SameFaceFit same_face_fit(const std::vector<double>& point, const std::vector<double>& velocity,
                          const std::array<double, 2>& direction, const std::vector<Region>& regions,
                          const std::vector<double>& magnitudes, const std::vector<double>& frictions);

}  // namespace pkc
