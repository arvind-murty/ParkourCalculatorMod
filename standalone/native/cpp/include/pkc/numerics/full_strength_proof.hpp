// Whether a problem can be met with every tick's push at full strength
// (docs/reference/NUMERICAL_SOLVER.md#full-strength-proof).
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include "pkc/numerics/model.hpp"
#include "pkc/numerics/tick_solver.hpp"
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

// The same of ticks that needn't be a whole route: `full` is each tick's push at full strength, 0 where any push within its
// radius will do. Undecided here only when a relaxed solve was or the parts ran out.
struct FullStrengthPushes {
    FullStrengthVerdict verdict = FullStrengthVerdict::undecided;
    std::vector<std::array<double, 2>> pushes;  // when possible: every tick less than 1e-5 of its push short
    // When impossible: the ticks that push over 0.1% too little when every push is pulled as far out as the limits let it, so where
    // less push may help. None when the limits can't be met with any pushes.
    std::vector<std::int64_t> short_ticks;
};
FullStrengthPushes prove_full_strength(const TickProblem& ticks, const std::vector<double>& full, const std::function<void()>& check,
                                       std::int64_t most_parts = kFullStrengthParts);

}  // namespace pkc
