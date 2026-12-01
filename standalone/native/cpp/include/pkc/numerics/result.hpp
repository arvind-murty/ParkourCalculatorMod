// A numerical solve's result: the IPOPT worker's (numerics/solver.hpp) or the relaxed dispatch's (numerics/disk.hpp).
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The relaxed dispatch's disk record: the candidate solve's verdict and, for a replayed point, its peak relative
// deficit, the tick at the peak, the alarmed ticks and the disk objective.
struct DiskRecord {
    std::string status, outcome;
    std::int64_t iterations = 0;
    bool cached = false;
    std::optional<Num> peak_relative_deficit;
    std::optional<Nullable<std::int64_t>> peak_tick;
    std::optional<std::vector<std::int64_t>> alarm_ticks;
    std::optional<Nullable<Num>> objective;
};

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
    std::optional<DiskRecord> disk;      // the relaxed dispatch's
    NumericalDiagnostics diagnostics;
    std::optional<Value> confirmation, frame_end;
    std::optional<std::string> fallback;  // why the relaxed dispatch fell back to IPOPT
};

Value to_value(const NumericalResult& result);
NumericalResult numerical_result_from_value(const Value& value);

}  // namespace pkc
