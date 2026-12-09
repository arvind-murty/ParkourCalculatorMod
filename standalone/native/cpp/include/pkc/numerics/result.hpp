// A numerical solve's result: the IPOPT worker's (numerics/solver.hpp) or the relaxed dispatch's (numerics/disk.hpp).
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "pkc/numerics/constraints.hpp"
#include "pkc/program.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/value.hpp"

namespace pkc {

enum class DiskOutcome { feasible, limit, infeasible };
enum class PostAlarmMethod { none, direct, push, probe, quadrant, race, decay };
enum class QuadrantVerdict { open, infeasible };
enum class NumericalStatus { feasible, unknown, error, cancelled };
// Why the relaxed dispatch handed a request to IPOPT: the disk relaxation does not support it.
enum class RelaxedFallback { unsupported };

// An IPOPT return status (an open set of names that changes across IPOPT versions; records keep the raw name) as the
// search reads it: converged, stopped by the caller, gave up without a point after its own analysis (infeasibility, a
// vanishing step, failed restoration), or anything else (a limit, an error, not started).
enum class IpoptOutcome { succeeded, stopped, gave_up, unfinished };
IpoptOutcome ipopt_outcome(std::string_view status);
inline constexpr std::string_view kIpoptStopped = "User_Requested_Stop";  // also the stop the caller asks for
inline constexpr std::string_view kIpoptNotStarted = "Not_Started";       // no phase ran
// How a numerical solve ended: the IPOPT worker's run (worker_*, first_feasible, time_limit, the transport errors), the
// relaxed disk's verdict (disk_*) or the post-alarm pipeline's answer (post_alarm_*, quadrant_infeasible).
enum class NumericalTermination {
    cancelled,
    disk_finished,
    disk_rejected,
    first_feasible,
    post_alarm_decay,
    post_alarm_none,
    post_alarm_probe,
    post_alarm_push,
    post_alarm_race,
    protocol_error,
    quadrant_infeasible,
    runtime_error,
    time_limit,
    worker_error,
    worker_finished
};

// The relaxed dispatch's disk record: the candidate solve's verdict and, for a replayed point, its peak relative
// deficit, the tick at the peak, the alarmed ticks and the disk objective.
struct DiskRecord {
    std::string status;
    DiskOutcome outcome = DiskOutcome::infeasible;
    std::int64_t iterations = 0;
    bool cached = false;
    std::optional<std::string> cached_from;  // DiskDecision::cached_from; for debug events, not recorded
    std::optional<double> peak_relative_deficit;
    std::optional<std::int64_t> peak_tick;
    std::optional<std::vector<std::int64_t>> alarm_ticks;
    std::optional<double> objective;
};

// An alarmed relaxed point's confirmation: the point's peak deficit and its tick, its disk objective against the
// confirmed answer's (null without one) and the gap between them, material above the material gap. The post-alarm
// pipeline adds how it answered; an IPOPT confirmation has none of those keys.
struct Confirmation {
    double peak{};
    std::optional<std::int64_t> tick;
    bool cached = false;
    double disk_objective{};
    std::optional<double> ipopt_objective, gap;
    bool material = false;
    std::optional<PostAlarmMethod> method;
    std::optional<std::int64_t> push_steps, probes;
    std::optional<std::int64_t> reversal_tick;
    std::optional<std::int64_t> raced;
    std::optional<QuadrantVerdict> quadrant;
    std::optional<std::int64_t> ipopt_calls, clarabel_solves;
};

// A full-strength (frame-end) re-solve: how the answer was found (direct, or the post-alarm pipeline's method), its
// objective before and after the IPOPT polish, and the solves it made.
struct FrameEndRecord {
    PostAlarmMethod method = PostAlarmMethod::direct;
    std::optional<double> push_objective, ipopt_objective;
    std::int64_t ipopt_calls = 0, clarabel_solves = 0;
    bool cached = false;
};

// A rejected worker candidate: why its facings could not be replayed, or its infeasible replay without the trajectory.
struct RejectedReplay {
    Candidate candidate;
};
using Rejection = std::variant<std::string, RejectedReplay>;

struct NumericalDiagnostics {
    std::int64_t rejected_candidates = 0;
    std::optional<Rejection> last_rejection;
    std::vector<std::string> stderr_lines;  // the worker's last stderr lines
};

// The solved problem's size, threshold and objective.
struct ProblemSummary {
    std::int64_t ticks = 0, constraints = 0, contacts = 0;
    double threshold{};
    NumericalObjective objective;
};

enum class WorkerPhaseKind { carry, zero_events, incumbent_polish, fixed_pattern };
enum class WorkerSeed { initial, fallback };

// A worker's phase message: one IPOPT run's status, iterations and seconds, the inertia pattern's zero and surviving
// branches, the phase kind and seed, the saturated ladder clamps, the clamp attempt, the constraint rows before and
// after merging equivalent ones, and the request's objective mode and stop rule.
struct WorkerPhase {
    std::string type;  // "phase"
    std::string status;
    std::int64_t iterations = 0;
    double seconds{};
    std::int64_t zeros = 0, survivors = 0;
    WorkerPhaseKind kind = WorkerPhaseKind::carry;
    WorkerSeed seed = WorkerSeed::initial;
    std::int64_t ladder_saturated = 0, cap_attempt = 0;
    bool simple_bound_extraction = false;
    std::int64_t constraint_rows_before_extraction = 0;
    WallReduction wall_reduction;
    ObjectiveMode objective_mode = ObjectiveMode::configured;
    bool stop_on_feasible = false;
};

enum class DiagnosticBackend { clarabel, ipopt };

struct NumericalResult {
    std::int64_t version = 1;
    NumericalStatus status = NumericalStatus::unknown;  // feasible, unknown, error or cancelled
    bool feasible = false;
    std::optional<Candidate> candidate;
    ObjectiveMode objective_mode = ObjectiveMode::configured;
    std::string problem_hash;
    double elapsed_seconds{};
    std::optional<double> first_feasible_seconds;
    ProblemSummary problem;
    NumericalTermination termination = NumericalTermination::worker_finished;
    std::optional<std::string> worker_status;
    bool worker_launched = false;
    std::optional<std::string> error;
    double tolerance{};
    std::vector<WorkerPhase> phases;
    std::optional<DiagnosticBackend> backend;  // absent for a plain IPOPT solve
    std::optional<DiskRecord> disk;      // the relaxed dispatch's
    NumericalDiagnostics diagnostics;
    std::optional<Confirmation> confirmation;
    std::optional<FrameEndRecord> frame_end;
    std::optional<RelaxedFallback> fallback;  // why the relaxed dispatch fell back to IPOPT
};

ProblemSummary problem_summary(const Problem& problem);

Value to_value(const NumericalResult& result);
NumericalResult numerical_result_from_value(const Value& value);

}  // namespace pkc
