// Validators on JSON values, keeping integer and real kinds (canonical digests tell 1 from 1.0).
#pragma once

#include <cmath>
#include <cstdint>
#include <string>

#include "value_ops.hpp"

namespace pkc {

inline constexpr double kTolerance = 1e-7;  // the validators' numeric tolerance
// kSolverMargin: how far inside what they plan the solver's rows keep; kReplayTolerance: the slack of every replay
// comparison against the plan.
inline constexpr double kSolverMargin = 1e-4;
inline constexpr double kReplayTolerance = 1e-4;

inline Num number(const Value& value, const std::string& name) {  // a finite number, checked
    if (auto* integer = std::get_if<std::int64_t>(&value.data)) return {static_cast<double>(*integer), true};
    if (auto* real_value = std::get_if<double>(&value.data))
        if (std::isfinite(*real_value)) return {*real_value, false};
    fail(name + " must be a finite number");
}

inline std::int64_t integer(const Value& value, const std::string& name, std::int64_t lower, std::int64_t upper) {
    auto* held = std::get_if<std::int64_t>(&value.data);
    if (!held || *held < lower || *held > upper) fail(name + " is out of range");
    return *held;
}

inline std::int64_t as_int(const Value& value) {  // an integer index
    auto* held = std::get_if<std::int64_t>(&value.data);
    if (!held) fail("expected an integer");
    return *held;
}

inline Num num(const Value& value) { return number(value, "value"); }

inline std::vector<Num> nums(const Value& values) {
    std::vector<Num> out;
    out.reserve(items(values).size());
    for (const auto& v : items(values)) out.push_back(num(v));
    return out;
}

}  // namespace pkc
