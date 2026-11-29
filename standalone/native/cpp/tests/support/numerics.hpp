// Shared builders for the numerical-model tests: tests/support/numerical_model.problem and the alarmed requests of the
// retired tests/support/post_alarm.py.
#pragma once

#include <cstdint>
#include <string>

#include "pkc/value.hpp"

namespace pkc::test {

Array repeated(std::int64_t n, const Value& item);  // [item] * n
Object problem(std::int64_t ticks = 2);             // numerical_model.problem(ticks), unprepared
Value alarmed(const std::string& kind);             // post_alarm.alarmed(kind): one alarmed fixture request, prepared
Value read(const std::string& name);  // a fixture under tests/fixtures/numerics
// {"mode": mode, "t1": t1, "cmp": cmp, "rhs": rhs}: one position wall row
Value wall(const std::string& mode, std::int64_t t1, const std::string& cmp, double rhs);
std::string worker();  // PKC_IPOPT_PYTHON's stand-in: the pkc_numerics_worker built beside the tests

}  // namespace pkc::test
