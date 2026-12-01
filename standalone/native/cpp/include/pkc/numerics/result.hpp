// A numerical solve's result: the IPOPT worker's (numerics/solver.hpp) or the relaxed dispatch's (numerics/disk.hpp).
#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "pkc/program.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct NumericalDiagnostics {
    std::int64_t rejected_candidates = 0;
    Value last_rejection;  // the last rejected candidate's failure, or null
    Array stderr_lines;    // the worker's last stderr lines
};

struct NumericalResult {
    std::int64_t version = 1;
    std::string status;  // feasible, unknown, error or cancelled
    bool feasible = false;
    Nullable<Candidate> candidate;
    std::string objective_mode, problem_hash;
    Num elapsed_seconds;
    Nullable<Num> first_feasible_seconds;
    Value problem;  // problem_summary
    std::string termination;
    Value worker_status;
    bool worker_launched = false;
    Nullable<std::string> error;
    Num tolerance;
    Array phases;
    std::optional<std::string> backend;  // clarabel or ipopt; absent for a plain IPOPT solve
    std::optional<Value> disk;           // the relaxed dispatch's disk record
    NumericalDiagnostics diagnostics;
    std::optional<Value> confirmation, frame_end;
    std::optional<std::string> fallback;  // why the relaxed dispatch fell back to IPOPT
};

Value to_value(const NumericalResult& result);
NumericalResult numerical_result_from_value(const Value& value);

}  // namespace pkc
