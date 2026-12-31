// The acceleration-disk relaxation: its model, its solve on the tick solver (numerics/tick_solver.hpp), a Clarabel solve
// the search does not use, and the relaxed dispatch that answers a request with it unless IPOPT must decide.
#pragma once

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "pkc/envelopes.hpp"
#include "pkc/numerics/result.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/numerics/tick_solver.hpp"
#include "pkc/ordered_map.hpp"
#include "pkc/value.hpp"

namespace pkc {

// A disk content row: (X or Z, state, the other state of a difference row or null, PLUS or MINUS, cmp, rhs).
using DiskRow = std::tuple<ConstraintMode, std::int64_t, std::optional<std::int64_t>, RowOperation, Comparison, double>;

// A content's objective at `tick`: an axis and sense, or a custom yaw (MOTION: the move into the tick; COAST: the
// position plus `coast` times the velocity); an objective value's missing fields are null.
struct DiskObjective {
    std::int64_t tick = 0;
    std::optional<Axis> axis;
    std::optional<ObjectiveSense> sense;
    std::optional<double> custom_yaw;
    std::optional<NumericalObjectiveKind> type;
    std::optional<double> coast;
};

inline constexpr std::int64_t kModelVersion = 1;  // the disk content's model version

// A model's canonical disk content: what the relaxation solves.
struct DiskSpec {
    std::int64_t ticks = 0;
    std::array<double, 2> position{}, velocity{};
    std::vector<double> magnitude, friction;
    std::int64_t version = kModelVersion;
    std::vector<DiskRow> rows;  // sorted, without repeats
    std::vector<HorizontalContact> contacts;
    std::optional<std::array<std::array<double, 2>, 4>> initial_intervals;
    std::optional<DiskObjective> objective;
};

// A model's disk content, or nullopt outside the supported class. A problem's own objective wins unless its mode is
// constant_zero; `objective` (may be null) is the objective at the last state otherwise.
std::optional<DiskSpec> disk_spec(const Model& model, const std::vector<ConstraintRow>& extra_rows,
                                  const Objective* objective, bool strict);
std::optional<DiskSpec> disk_spec(const Problem& problem, const std::vector<ConstraintRow>& extra_rows,
                                  const Objective* objective, bool strict);

inline constexpr double kDiskAllowance = 1e-9;  // ALLOWANCE, added to every disk's radius

// A cut row nx*a_x[t] + nz*a_z[t] >= rhs.
struct DiskCut {
    std::int64_t tick;
    double nx, nz, rhs;
};

// The level row: `objective` >= value for MAX, <= value for MIN, apart from the content's own.
struct DiskLevel {
    DiskObjective objective;
    double value;
};

using Controls = std::vector<std::array<double, 2>>;
Controls controls_of(const std::vector<std::array<double, 2>>& points);

// The relaxation's verdict on a content: the solver's status and the outcome ('feasible', 'infeasible', or Clarabel's
// 'limit'), a feasible point's controls and objective, the iterations, and from Clarabel its timings, an exception's
// message and whether a limit was retried.
struct DiskDecision {
    std::string status;
    DiskOutcome outcome = DiskOutcome::infeasible;
    std::optional<std::vector<std::array<double, 2>>> controls;
    std::optional<double> objective;
    std::int64_t iterations = 0;
    std::optional<double> solve_seconds, assembly_seconds, setup_seconds;
    std::optional<std::string> message;
    std::optional<bool> retried;
};

// DiskProblem::run's verdict for a Clarabel status name and whether every primal value is finite: 'feasible',
// 'limit' or 'infeasible'. Exposed for the tests, which cannot make Clarabel return a chosen status.
DiskOutcome disk_outcome(const std::string& status, bool finite);
// Whether a Clarabel status name is its iteration or time limit (a limit is no verdict).
bool disk_limit(const std::string& status);

// A spec's Clarabel problem, built and set up with the cut and level rows. `run` solves it and decodes its verdict:
// feasible, limit (time or iteration limit), or infeasible for every other status. `update_q` replaces the linear
// cost for another solve. Malformed content throws std::invalid_argument.
class DiskProblem {
public:
    DiskProblem(const DiskSpec& content, double time_limit, unsigned max_iter, const std::vector<DiskCut>& cuts = {},
                const std::optional<DiskLevel>& level = std::nullopt);
    ~DiskProblem();
    DiskProblem(const DiskProblem&) = delete;
    DiskProblem& operator=(const DiskProblem&) = delete;

    DiskDecision run();
    // The solution's controls whatever the status, or nothing when one is not finite (the push steps' solve).
    std::optional<Controls> solve_controls();
    void update_q(const std::vector<double>& q);
    const std::vector<double>& cost() const { return cost_; }
    // Each tick's (a_x, a_z) columns.
    const std::vector<std::array<std::size_t, 2>>& columns() const { return columns_; }
    double assembly_seconds = 0., setup_seconds = 0.;

private:
    struct Solver;
    std::unique_ptr<Solver> solver_;
    std::vector<double> cost_;
    std::vector<std::array<std::size_t, 2>> columns_;
    double offset_ = 0., sense_ = 0.;
};

// The module's CAP and MAX_ITER, and the RETRY_CAP and RETRY_MAX_ITER of a run that hit a limit, in force.
struct DiskLimits {
    double cap = 0.1;
    unsigned max_iter = 200;
    double retry_cap = 0.5;
    unsigned retry_max_iter = 500;
};

// Clarabel's verdict and built problem from one run; a limit retries once with retry limits, and a second limit is
// infeasible. The built problem is null after an exception. No search solve uses it; the tests check the tick solver
// against it.
std::pair<DiskDecision, std::shared_ptr<DiskProblem>> disk_decide(const DiskSpec& content, double seconds,
                                                                  const DiskLimits& limits,
                                                                  const std::vector<DiskCut>& cuts = {},
                                                                  const std::optional<DiskLevel>& level = std::nullopt);

// `content` with the cuts and the level for the tick solver, positions as offsets from its start. Throws
// std::invalid_argument naming the shape for what it does not support: a start given as ranges, rows
// linking two ticks, and an objective that is MOTION or before the last tick.
TickProblem tick_problem(const DiskSpec& content, const std::vector<DiskCut>& cuts = {},
                         const std::optional<DiskLevel>& level = std::nullopt);
// The tick solver's feasible or infeasible verdict on tick_problem's problem (undecided is infeasible).
DiskDecision disk_solve(const DiskSpec& content, const std::vector<DiskCut>& cuts,
                        const std::optional<DiskLevel>& level);
// The same without cuts or a level, counted per kind ('screen', 'candidate').
DiskDecision disk_solve(const DiskSpec& content, const std::string& kind);
// Each kind's process-wide counters: solves, their outcomes, and the undecided ones among the infeasible.
using DiskStats = std::map<std::string, OrderedMap<std::int64_t>>;
DiskStats disk_stats();

// The proof that no control inside the acceleration disks meets the rows.
struct DiskRelaxationProof {
    ProofReason reason = ProofReason::disk_control_relaxation_infeasible;
    std::string relaxation = "acceleration_disk";
    std::string status;  // the screen solve's
};

// A disk screen: the screen solve's outcome and status, with the proof when infeasible.
struct DiskScreen {
    DiskOutcome outcome = DiskOutcome::infeasible;
    std::string status;
    std::optional<DiskRelaxationProof> proof;
};

// The disk screen of a model with extra rows, nullopt outside the disk class or with nothing to screen. It asks only
// whether any controls meet the rows: no objective, a problem's own included.
std::optional<DiskScreen> disk_screen(const Model& model, const std::vector<ConstraintRow>& extra_rows);

// Each tick's relative shortfall of its control below the disk, the peak, and the first tick at the peak (nullopt
// without ticks).
struct DiskDeficits {
    double peak = 0.;
    std::vector<double> values;
    std::optional<std::int64_t> tick;
};
DiskDeficits disk_deficits(const std::vector<double>& magnitude, const Controls& controls);
inline DiskDeficits disk_deficits(const Model& model, const Controls& controls) { return disk_deficits(model.magnitude, controls); }

std::vector<double> ipopt_seed(const std::vector<double>& yaw);
// The ticks whose shortfall raises the alarm (`fraction` is RelaxedServices::alarm_fraction).
std::vector<std::int64_t> alarm_ticks(const Model& model, const std::vector<double>& shortfall, double fraction);


// The relaxed dispatch's services for one call. Confirmations and frame-end answers live in the gate's cache (keyed by
// kind and fingerprint), so these read and write the gate's.
struct RelaxedServices {
    // The full IPOPT solve (numerics/solver.hpp) with the call's worker and cancellation; on_incumbent may be empty.
    std::function<NumericalResult(const Problem& problem, double seconds, bool stop_on_feasible,
                                  const std::function<void(const Candidate& candidate)>& on_incumbent)>
        full;
    std::function<bool()> cancelled;  // empty never cancels
    // The cached answer of a kind ('confirmation', 'frameEnd') for a fingerprint, or null.
    std::function<const NumericalResult*(const std::string& kind, const std::string& fingerprint)> answer;
    std::function<void(const std::string& kind, const std::string& fingerprint, const NumericalResult& result)>
        remember;
    // Test seam: the candidate disk solve; empty is disk_solve(content, "candidate").
    std::function<DiskDecision(const DiskSpec& content)> candidate_solve;
    // Test seam: true once the deadline has passed in the post-alarm pipeline's step ('' before the first step, then
    // 'push', 'probes', 'quadrant', 'race', 'decay'), asked on entering a step and at every deadline check; empty leaves
    // the deadline to the clock.
    std::function<bool(const std::string& step)> deadline_at;
    double alarm_fraction = 0.1, material_gap = 1e-4;  // the alarm fraction and material gap in force
    bool pipeline = true;  // an alarm runs the post-alarm pipeline; false sends it to IPOPT
};

enum class DispatchMode { solve, confirmed, full_strength };

// The relaxed dispatch's entry point `mode` for one request; on_incumbent may be empty.
NumericalResult relaxed_dispatch(const Problem& problem, double seconds, bool stop_on_feasible, DispatchMode mode,
                                 const std::function<void(const Candidate& candidate)>& on_incumbent,
                                 const RelaxedServices& services);

// The numerical result of a relaxed dispatch or post-alarm pipeline answer; `started` is seconds_now()'s clock.
NumericalResult decided_result(const Problem& problem, double started, NumericalStatus status,
                               const std::optional<Candidate>& candidate, NumericalTermination termination,
                               const std::optional<std::string>& solver_status,
                               const std::optional<DiskRecord>& relaxed);
double seconds_now();  // a monotonic clock

}  // namespace pkc
