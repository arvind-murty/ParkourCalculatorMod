// Whether a problem can be met with every tick's push at full strength
// (docs/reference/NUMERICAL_SOLVER.md#full-strength-proof).
#pragma once

#include <cstdint>
#include <functional>
#include <optional>

#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"

namespace pkc {

// undecided says nothing either way: the relaxed solve doesn't support the problem or was undecided, the parts ran out,
// or the path failed its replay.
enum class FullStrengthVerdict { impossible, possible, undecided };

struct FullStrengthProof {
    FullStrengthVerdict verdict = FullStrengthVerdict::undecided;
    std::optional<Candidate> path;  // when possible: validated, any path, not the best for the problem's objective
};

inline constexpr std::int64_t kFullStrengthParts = 300;  // 1,755 recorded whole routes took at most 43

// Tries at most `most_parts` parts, each one or two relaxed solves, and calls `check` before each, which may throw to
// stop. Reads no clock.
FullStrengthProof prove_full_strength(const Problem& problem, const std::function<void()>& check,
                                      std::int64_t most_parts = kFullStrengthParts);

}  // namespace pkc
