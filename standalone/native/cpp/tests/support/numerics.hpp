// Shared builders for the numerical-model tests: the model problem and the alarmed requests.
#pragma once

#include <cstdint>
#include <string>

#include "pkc/numerics/model.hpp"
#include "pkc/value.hpp"

namespace pkc::test {

Array repeated(std::int64_t n, const Value& item);  // [item] * n
Object problem(std::int64_t ticks = 2);             // a model problem over `ticks`, unprepared
Problem alarmed(const std::string& kind);             // one alarmed fixture request, prepared
Value read(const std::string& name);  // a fixture under tests/fixtures/numerics
// {"mode": mode, "t1": t1, "cmp": cmp, "rhs": rhs}: one position wall row
Value wall(const std::string& mode, std::int64_t t1, const std::string& cmp, double rhs);
std::string worker();  // the pkc_numerics_worker built beside the tests

}  // namespace pkc::test
