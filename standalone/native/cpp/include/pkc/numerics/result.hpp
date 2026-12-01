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

// An alarmed relaxed point's confirmation: the point's peak deficit and its tick, its disk objective against the
// confirmed answer's (null without one) and the gap between them, material above the material gap. The post-alarm
// pipeline adds how it answered; an IPOPT confirmation has none of those keys.
struct Confirmation {
    Num peak;
    Nullable<std::int64_t> tick;
    bool cached = false;
    Num disk_objective;
    Nullable<Num> ipopt_objective, gap;
    bool material = false;
    std::optional<std::string> method;
    std::optional<std::int64_t> push_steps, probes;
    std::optional<Nullable<std::int64_t>> reversal_tick;
    std::optional<std::int64_t> raced;
    std::optional<Nullable<std::string>> quadrant;
    std::optional<std::int64_t> ipopt_calls, clarabel_solves;
};

// A full-strength (frame-end) re-solve: how the answer was found (direct, or the post-alarm pipeline's method), its
// objective before and after the IPOPT polish, and the solves it made.
struct FrameEndRecord {
    std::string method;
    Nullable<Num> push_objective, ipopt_objective;
    std::int64_t ipopt_calls = 0, clarabel_solves = 0;
    bool cached = false;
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
    std::optional<Confirmation> confirmation;
    std::optional<FrameEndRecord> frame_end;
    std::optional<std::string> fallback;  // why the relaxed dispatch fell back to IPOPT
};

Value to_value(const NumericalResult& result);
NumericalResult numerical_result_from_value(const Value& value);

}  // namespace pkc
