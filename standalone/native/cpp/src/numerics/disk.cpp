// The acceleration-disk relaxation: its spec, tick-solver and Clarabel solves, deficits, the IPOPT seed, alarm ticks and
// the relaxed dispatch. Clarabel's constraint matrix is built in CSC layout (column-major, rows ascending, explicit
// zeros kept), so its sparsity pattern, and with it Clarabel's factorization, does not depend on the values.
#include "pkc/numerics/disk.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <tuple>
#include <optional>
#include <string_view>
#include <string>
#include <vector>

extern "C" {
#include "clarabel.h"
}

#include "../angles.hpp"
#include "../schema.hpp"
#include "records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/numerics/post_alarm.hpp"
#include "pkc/numerics/tick_solver.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/work.hpp"
#include "records.hpp"

namespace pkc {
namespace {

const double kTol = 1e-9;
const double kInfeasibilityTol = 1e-8;
const double kSeedTilt = 1e-4;

struct Block {  // rows, columns, values, rhs
    std::vector<std::size_t> rows, columns;
    std::vector<double> values, rhs;

    // `entries` in insertion order; the csc build sorts them anyway.
    void row(const std::vector<std::pair<std::size_t, double>>& entries, double value) {
        const std::size_t index = rhs.size();
        for (const auto& [column, coefficient] : entries) {
            rows.push_back(index);
            columns.push_back(column);
            values.push_back(coefficient);
        }
        rhs.push_back(value);
    }
};

std::string status_name(ClarabelSolverStatus status) {
    static const char* names[] = {"Unsolved",     "Solved",           "PrimalInfeasible",
                                  "DualInfeasible", "AlmostSolved",   "AlmostPrimalInfeasible",
                                  "AlmostDualInfeasible", "MaxIterations", "MaxTime",
                                  "NumericalError", "InsufficientProgress", "CallbackTerminated"};
    return names[status];
}

}  // namespace

double seconds_now() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct DiskProblem::Solver {
    ClarabelDefaultSolver_f64* solver = nullptr;
    ~Solver() {
        if (solver) clarabel_DefaultSolver_f64_free(solver);
    }
};

namespace {

// Minimized cost vector, world offset and sign recovering the score (cost * x = sign * (score - offset)).
struct Cost {
    std::vector<double> cost;
    double offset = 0., sign = 0.;
};

Cost cost_of(const DiskObjective* objective, std::int64_t n, std::size_t columns,
             const std::function<std::size_t(int, std::int64_t)>& pos,
             const std::function<std::size_t(int, std::int64_t)>& vel, const std::array<double, 2>& position) {
    Cost out{std::vector<double>(columns, 0.)};
    if (!objective) return out;
    const std::int64_t tick = objective->tick;
    if (tick < 0 || tick > n) return out;
    out.sign = objective->sense.value() == ObjectiveSense::maximize ? -1. : 1.;
    if (objective->custom_yaw) {
        const double angle = radians(*objective->custom_yaw);
        const double weights[2] = {-std::sin(angle), std::cos(angle)};
        const bool motion = objective->type == NumericalObjectiveKind::motion && tick > 0;
        // A coast objective adds coast * velocity (velocity columns are absolute, not offsets).
        const double coast = objective->type == NumericalObjectiveKind::coast ? objective->coast.value() : 0.;
        out.offset = motion ? 0. : weights[0] * position[0] + weights[1] * position[1];
        for (int axis = 0; axis < 2; ++axis) {
            out.cost[pos(axis, tick)] += out.sign * weights[axis];
            if (motion) out.cost[pos(axis, tick - 1)] -= out.sign * weights[axis];
            if (coast != 0.) out.cost[vel(axis, tick)] += out.sign * coast * weights[axis];
        }
    } else {
        const int axis = objective->axis.value() == Axis::x ? 0 : 1;
        out.cost[pos(axis, tick)] = out.sign;
        out.offset = position[axis];
    }
    return out;
}

}  // namespace

DiskProblem::DiskProblem(const DiskSpec& content, double time_limit, unsigned max_iter,
                         const std::vector<DiskCut>& cuts, const std::optional<DiskLevel>& level)
    : solver_(std::make_unique<Solver>()) {
    const double started = seconds_now();
    const std::int64_t n = content.ticks;
    const std::size_t width = 3 * n + 2;
    std::function<std::size_t(int, std::int64_t)> pos = [&](int axis, std::int64_t t) { return axis * width + t; };
    std::function<std::size_t(int, std::int64_t)> vel = [&](int axis, std::int64_t t) { return axis * width + n + 1 + t; };
    auto control = [&](int axis, std::int64_t t) { return axis * width + 2 * (n + 1) + t; };
    Block equalities, inequalities;
    const std::array<double, 2>& position = content.position;
    std::map<std::pair<std::int64_t, std::int64_t>, const HorizontalContact*> contacts;
    for (const HorizontalContact& c : content.contacts) contacts[{c.state, c.axis}] = &c;
    const auto& initial = content.initial_intervals;
    for (int axis = 0; axis < 2; ++axis) {
        if (!initial) {
            equalities.row({{pos(axis, 0), 1.}}, 0.);
            equalities.row({{vel(axis, 0), 1.}}, content.velocity[axis]);
        } else {
            // Interval starts are absolute; positions are offsets from `position`.
            auto bound = [&](int which) { return (*initial)[which][axis]; };
            const double origin = position[axis];
            inequalities.row({{pos(axis, 0), -1.}}, origin - bound(0));
            inequalities.row({{pos(axis, 0), 1.}}, bound(1) - origin);
            inequalities.row({{vel(axis, 0), -1.}}, -bound(2));
            inequalities.row({{vel(axis, 0), 1.}}, bound(3));
        }
        for (std::int64_t t = 0; t < n; ++t) {
            auto found = contacts.find({t + 1, axis});
            if (found == contacts.end()) {
                equalities.row({{pos(axis, t + 1), 1.}, {pos(axis, t), -1.}, {vel(axis, t), -1.}, {control(axis, t), -1.}},
                               0.);
                const double f = content.friction[t];
                equalities.row({{vel(axis, t + 1), 1.}, {vel(axis, t), -f}, {control(axis, t), -f}}, 0.);
            } else {
                const HorizontalContact& contact = *found->second;
                const double plane = contact.plane - position[axis];
                const double d = contact.direction;
                equalities.row({{pos(axis, t + 1), 1.}}, plane);
                equalities.row({{vel(axis, t + 1), 1.}}, 0.);
                inequalities.row({{pos(axis, t), d}}, d * plane);
                inequalities.row({{pos(axis, t), -d}, {vel(axis, t), -d}, {control(axis, t), -d}}, -d * plane - contact.past.value_or(kSolverMargin));
                if (contact.most) inequalities.row({{pos(axis, t), d}, {vel(axis, t), d}, {control(axis, t), d}}, d * plane + *contact.most);
            }
        }
    }
    for (const auto& [mode, t, t2, op, cmp, rhs] : content.rows) {
        const int axis = mode == ConstraintMode::x ? 0 : 1;
        std::vector<std::pair<std::size_t, double>> entries{{pos(axis, t), 1.}};
        double offset = position[axis];
        if (t2) {
            const double sign = op == RowOperation::minus ? -1. : 1.;
            const std::size_t column = pos(axis, *t2);
            auto same = std::find_if(entries.begin(), entries.end(), [&](const auto& e) { return e.first == column; });
            if (same != entries.end()) {
                same->second = same->second + sign;
            } else {
                entries.emplace_back(column, 0. + sign);
            }
            offset = offset + sign * position[axis];
        }
        if (cmp == Comparison::equal) {
            equalities.row(entries, rhs - offset);
        } else if (cmp == Comparison::less_equal) {
            inequalities.row(entries, rhs - offset);
        } else {
            for (auto& entry : entries) entry.second = -entry.second;
            inequalities.row(entries, offset - rhs);
        }
    }
    for (const DiskCut& cut : cuts)
        inequalities.row({{control(0, cut.tick), -cut.nx}, {control(1, cut.tick), -cut.nz}}, -cut.rhs);
    const std::size_t columns = 2 * width;
    if (level) {
        const Cost weights = cost_of(&level->objective, n, columns, pos, vel, position);
        const bool maximized = level->objective.sense.value() == ObjectiveSense::maximize;
        std::vector<std::pair<std::size_t, double>> entries;
        for (std::size_t i = 0; i < columns; ++i)
            if (weights.cost[i] != 0.) entries.emplace_back(i, maximized ? -weights.sign * weights.cost[i]
                                                                          : weights.sign * weights.cost[i]);
        inequalities.row(entries, maximized ? weights.offset - level->value : level->value - weights.offset);
    }
    Block disks;
    for (std::int64_t t = 0; t < n; ++t) {
        disks.rhs.insert(disks.rhs.end(), {content.magnitude[t] + kDiskAllowance, 0., 0.});
        for (int axis = 0; axis < 2; ++axis) {
            disks.rows.push_back(3 * t + 1 + axis);
            disks.columns.push_back(control(axis, t));
            disks.values.push_back(-1.);
        }
    }

    // coo -> csc: column-major, rows ascending within a column (the blocks stack in row order).
    std::vector<std::size_t> colptr(columns + 1, 0), rowval;
    std::vector<double> nzval, rhs;
    std::vector<std::vector<std::pair<std::size_t, double>>> by_column(columns);
    std::size_t offset_rows = 0;
    for (const Block* block : {&equalities, &inequalities, &disks}) {
        for (std::size_t k = 0; k < block->values.size(); ++k)
            by_column[block->columns[k]].emplace_back(block->rows[k] + offset_rows, block->values[k]);
        rhs.insert(rhs.end(), block->rhs.begin(), block->rhs.end());
        offset_rows += block->rhs.size();
    }
    for (std::size_t c = 0; c < columns; ++c) {
        std::stable_sort(by_column[c].begin(), by_column[c].end(),
                         [](const auto& a, const auto& b) { return a.first < b.first; });
        for (const auto& [r, v] : by_column[c]) {
            rowval.push_back(r);
            nzval.push_back(v);
        }
        colptr[c + 1] = rowval.size();
    }
    Cost objective = cost_of(content.objective ? &*content.objective : nullptr, n, columns, pos, vel, position);
    cost_ = std::move(objective.cost);
    offset_ = objective.offset;
    sense_ = objective.sign;
    for (std::int64_t t = 0; t < n; ++t) columns_.push_back({control(0, t), control(1, t)});

    std::vector<ClarabelSupportedConeT_f64> cones;
    auto cone = [&](ClarabelSupportedConeT_Tag tag, std::size_t dimension) {
        ClarabelSupportedConeT_f64 c{};
        c.tag = tag;
        c.zero_cone_t = dimension;  // the union's dimension field for zero/nonnegative/second-order cones
        cones.push_back(c);
    };
    if (!equalities.rhs.empty()) cone(ClarabelZeroConeT_Tag, equalities.rhs.size());
    if (!inequalities.rhs.empty()) cone(ClarabelNonnegativeConeT_Tag, inequalities.rhs.size());
    for (std::int64_t t = 0; t < n; ++t) cone(ClarabelSecondOrderConeT_Tag, 3);
    ClarabelDefaultSettings_f64 settings = clarabel_DefaultSettings_f64_default();
    settings.verbose = false;
    settings.max_threads = 1;
    settings.direct_solve_method = QDLDL;
    settings.time_limit = work_only() ? INFINITY : time_limit;  // a work-only run stops on max_iter only
    settings.max_iter = max_iter;
    settings.tol_feas = settings.tol_gap_abs = settings.tol_gap_rel = kTol;
    settings.tol_infeas_abs = settings.tol_infeas_rel = kInfeasibilityTol;
    // Same verdicts and search decisions, faster solves (research/clarabel-refinement/README.md).
    settings.iterative_refinement_enable = false;
    const double assembled = seconds_now();
    std::vector<std::uintptr_t> p_colptr(columns + 1, 0);
    ClarabelCscMatrix_f64 P, A;
    clarabel_CscMatrix_f64_init(&P, columns, columns, p_colptr.data(), nullptr, nullptr);
    std::vector<std::uintptr_t> a_colptr(colptr.begin(), colptr.end()), a_rowval(rowval.begin(), rowval.end());
    clarabel_CscMatrix_f64_init(&A, rhs.size(), columns, a_colptr.data(), a_rowval.data(), nzval.data());
    solver_->solver = clarabel_DefaultSolver_f64_new(&P, cost_.data(), &A, rhs.data(), cones.size(), cones.data(),
                                                     &settings);
    assembly_seconds = assembled - started;
    setup_seconds = seconds_now() - assembled;
}

DiskProblem::~DiskProblem() = default;

void DiskProblem::update_q(const std::vector<double>& q) {
    clarabel_DefaultSolver_f64_update_q(solver_->solver, q.data(), q.size());
}

std::optional<Controls> DiskProblem::solve_controls() {
    clarabel_DefaultSolver_f64_solve(solver_->solver);
    const ClarabelDefaultSolution_f64 solution = clarabel_DefaultSolver_f64_solution(solver_->solver);
    Controls controls;
    for (const auto& tick : columns_) {
        const double a[2] = {solution.x[tick[0]], solution.x[tick[1]]};
        if (!std::isfinite(a[0]) || !std::isfinite(a[1])) return std::nullopt;
        controls.push_back({a[0], a[1]});
    }
    return controls;
}

bool disk_limit(const std::string& status) { return status == "MaxIterations" || status == "MaxTime"; }

DiskOutcome disk_outcome(const std::string& status, bool finite) {
    if ((status == "Solved" || status == "AlmostSolved") && finite) return DiskOutcome::feasible;
    // Every status but a limit is a verdict: no undecided result reaches IPOPT.
    return disk_limit(status) ? DiskOutcome::limit : DiskOutcome::infeasible;
}

DiskDecision DiskProblem::run() {
    const double started = seconds_now();
    clarabel_DefaultSolver_f64_solve(solver_->solver);
    const double finished = seconds_now();
    const ClarabelDefaultSolution_f64 solution = clarabel_DefaultSolver_f64_solution(solver_->solver);
    const std::string status = status_name(solution.status);
    const bool finite = std::all_of(solution.x, solution.x + solution.x_length, [](double v) { return std::isfinite(v); });
    DiskDecision out;
    out.status = status;
    out.outcome = disk_outcome(status, finite);
    if (out.outcome == DiskOutcome::feasible) {
        std::vector<std::array<double, 2>>& controls = out.controls.emplace();
        for (const auto& tick : columns_) controls.push_back({solution.x[tick[0]], solution.x[tick[1]]});
        if (sense_ != 0) {
            double dot = 0.;
            for (std::size_t i = 0; i < cost_.size(); ++i) dot += cost_[i] * solution.x[i];
            out.objective = {offset_ + sense_ * dot};
        }
    }
    out.iterations = static_cast<std::int64_t>(solution.iterations);
    out.solve_seconds = finished - started;
    return out;
}

namespace {

// `own` is a problem's objective, which wins over `objective_value`.
std::optional<DiskSpec> spec(const Model& model, const NumericalObjective* own,
                             const std::vector<ConstraintRow>& extra_rows, const Objective* objective, bool strict) {
    if (model.threshold != 0) return std::nullopt;
    if (model.ladder_ticks)
        for (bool flag : *model.ladder_ticks)
            if (flag) return std::nullopt;
    if (model.inertia_pattern) return std::nullopt;
    const std::int64_t n = model.ticks;
    auto in_range = [&](const std::optional<std::int64_t>& t) { return t && *t >= 0 && *t <= n; };
    // (mode, state, t2, op, cmp, rhs) to the first row's rhs: sorted, and a row equal to an earlier one is dropped.
    using Key = std::tuple<ConstraintMode, std::int64_t, std::optional<std::int64_t>, RowOperation, Comparison, double>;
    std::map<Key, double> rows;
    auto collect = [&](const std::vector<ConstraintRow>& source) -> bool {
        for (const ConstraintRow& r : source) {
            const std::optional<std::int64_t> t = r.t1 ? r.t1 : r.offset;
            if (r.mode == ConstraintMode::x || r.mode == ConstraintMode::z) {
                if (in_range(t) && (!r.t2 || in_range(r.t2))) {
                    rows.try_emplace({r.mode, *t, r.t2, r.op.value_or(RowOperation::plus), r.cmp, r.rhs}, r.rhs);
                    continue;
                }
            }
            if (strict) return false;
        }
        return true;
    };
    if (!collect(model.walls) || !collect(extra_rows)) return std::nullopt;
    DiskSpec out;
    out.ticks = n;
    out.position = {model.position[0], model.position[1]};
    out.velocity = {model.velocity[0], model.velocity[1]};
    out.magnitude = model.magnitude;
    out.friction = model.friction;
    for (const auto& [key, rhs] : rows) {
        const auto& [mode, t, t2, op, cmp, _] = key;
        out.rows.emplace_back(mode, t, std::optional<std::int64_t>{t2}, op, cmp, rhs);
    }
    out.contacts = model.contacts;
    out.initial_intervals = {model.initial_intervals};
    if (own) {
        out.objective =
            DiskObjective{own->tick, {own->axis}, {own->sense}, {own->custom_yaw}, {own->type}, own->coast};
    } else if (objective) {
        std::optional<NumericalObjectiveKind> type;
        if (objective->coast) type = NumericalObjectiveKind::coast;
        out.objective =
            DiskObjective{n, {objective->axis}, {objective->sense}, {objective->custom_yaw}, type, objective->coast};
    }
    return out;
}

}  // namespace

std::optional<DiskSpec> disk_spec(const Model& model, const std::vector<ConstraintRow>& extra_rows,
                                  const Objective* objective, bool strict) {
    return spec(model, nullptr, extra_rows, objective, strict);
}

std::optional<DiskSpec> disk_spec(const Problem& problem, const std::vector<ConstraintRow>& extra_rows,
                                  const Objective* objective, bool strict) {
    return spec(problem, problem.objective_mode == ObjectiveMode::constant_zero ? nullptr : &problem.objective,
                extra_rows, objective, strict);
}

Controls controls_of(const std::vector<std::array<double, 2>>& points) {
    Controls out;
    for (const auto& [x, z] : points) out.push_back({x, z});
    return out;
}

DiskDeficits disk_deficits(const std::vector<double>& magnitude, const Controls& controls) {
    DiskDeficits out;
    const std::size_t count = std::min(magnitude.size(), controls.size());
    for (std::size_t t = 0; t < count; ++t) {
        const double m = magnitude[t];
        double value = 0.;
        if (m > 0) {
            const double gap = m - std::hypot(controls[t][0], controls[t][1]);
            value = (gap > 0. ? gap : 0.) / m;  // keep 0 unless gap is positive
        }
        out.values.push_back(value);
    }
    if (!out.values.empty()) {
        out.peak = out.values[0];
        for (double v : out.values)
            if (v > out.peak) out.peak = v;
        out.tick = std::find(out.values.begin(), out.values.end(), out.peak) - out.values.begin();
    }
    return out;
}

std::vector<double> ipopt_seed(const std::vector<double>& yaw) {
    std::vector<double> out;
    for (double y : yaw) out.push_back(y + degrees(kSeedTilt));
    return out;
}

std::vector<std::int64_t> alarm_ticks(const Model& model, const std::vector<double>& shortfall, double fraction) {
    const std::vector<std::optional<double>>* jumps = model.vertical ? &model.vertical->jump_velocity : nullptr;
    const bool known = jumps && !jumps->empty();
    std::vector<std::int64_t> out;
    for (std::size_t t = 0; t < shortfall.size(); ++t)
        if (shortfall[t] > fraction && known && (*jumps)[t]) out.push_back(static_cast<std::int64_t>(t));
    return out;
}

namespace {

// One run, its verdict and its built problem (null after an exception).
std::pair<DiskDecision, std::shared_ptr<DiskProblem>> attempt(const DiskSpec& content, double time_limit,
                                                              unsigned max_iter, const std::vector<DiskCut>& cuts,
                                                              const std::optional<DiskLevel>& level) {
    try {
        auto built = std::make_shared<DiskProblem>(content, time_limit, max_iter, cuts, level);
        DiskDecision result = built->run();
        result.assembly_seconds = built->assembly_seconds;
        result.setup_seconds = built->setup_seconds;
        return {std::move(result), built};
    } catch (const std::exception& error) {
        DiskDecision failed;
        failed.status = "exception";
        failed.outcome = DiskOutcome::infeasible;
        failed.message = error.what();
        return {std::move(failed), nullptr};
    }
}

}  // namespace

std::pair<DiskDecision, std::shared_ptr<DiskProblem>> disk_decide(const DiskSpec& content, double seconds,
                                                                  const DiskLimits& limits,
                                                                  const std::vector<DiskCut>& cuts,
                                                                  const std::optional<DiskLevel>& level) {
    auto result = attempt(content, std::min(limits.cap, seconds), limits.max_iter, cuts, level);
    if (result.first.outcome == DiskOutcome::limit) {
        result = attempt(content, std::min(limits.retry_cap, seconds), limits.retry_max_iter, cuts, level);
        result.first.retried = true;
        if (result.first.outcome == DiskOutcome::limit) result.first.outcome = DiskOutcome::infeasible;
    }
    return result;
}

namespace {

[[noreturn]] void reject(const char* shape) {
    throw std::invalid_argument(std::string("The relaxed solve does not support ") + shape);
}

// A supported objective as the tick solver's goal, which it always maximizes.
TickProblem::Goal tick_goal(const DiskObjective& objective, std::int64_t ticks) {
    if (objective.type == NumericalObjectiveKind::motion) reject("a MOTION objective");
    if (objective.tick != ticks) reject("an objective before the last tick");
    const double sense = objective.sense.value() == ObjectiveSense::maximize ? 1. : -1.;
    TickProblem::Goal goal;
    if (objective.custom_yaw) {
        const double angle = radians(*objective.custom_yaw);
        goal.aim = {-sense * std::sin(angle), sense * std::cos(angle)};
        if (objective.type == NumericalObjectiveKind::coast) goal.coast = objective.coast.value();
    } else {
        goal.aim[objective.axis.value() == Axis::x ? 0 : 1] = sense;
    }
    return goal;
}

// What the goal counts for the start, which TickProblem's offsets leave out.
double start_value(const TickProblem::Goal& goal, const DiskSpec& content) {
    return goal.aim[0] * content.position[0] + goal.aim[1] * content.position[1];
}

}  // namespace

TickProblem tick_problem(const DiskSpec& content, const std::vector<DiskCut>& cuts,
                         const std::optional<DiskLevel>& level) {
    if (content.initial_intervals) reject("a start given as ranges");
    TickProblem out;
    out.velocity = content.velocity;
    out.friction = content.friction;
    for (const double magnitude : content.magnitude) out.radius.push_back(magnitude + kDiskAllowance);
    for (int axis = 0; axis < 2; ++axis) {
        out.low[axis].assign(content.ticks + 1, -TickProblem::kOpen);
        out.high[axis].assign(content.ticks + 1, TickProblem::kOpen);
    }
    for (const auto& [mode, state, other, op, cmp, rhs] : content.rows) {
        if (other) reject("rows linking two ticks");
        const int axis = mode == ConstraintMode::x ? 0 : 1;
        const double limit = rhs - content.position[axis];
        double &low = out.low[axis][state], &high = out.high[axis][state];
        if (cmp != Comparison::greater_equal) high = std::min(high, limit);
        if (cmp != Comparison::less_equal) low = std::max(low, limit);
    }
    for (const HorizontalContact& c : content.contacts) {  // as DiskProblem's: in front of the wall before, past it without it
        const int axis = static_cast<int>(c.axis), direction = c.direction > 0 ? 1 : -1;
        const double plane = c.plane - content.position[axis];
        out.stops.push_back({c.state - 1, axis, plane, direction, c.past.value_or(kSolverMargin), c.most.value_or(TickProblem::kOpen)});
        double &low = out.low[axis][c.state - 1], &high = out.high[axis][c.state - 1];
        if (direction > 0) high = std::min(high, plane);
        else low = std::max(low, plane);
    }
    for (const DiskCut& cut : cuts) out.cuts.push_back({cut.tick, {cut.nx, cut.nz}, cut.rhs});
    if (level) {
        const TickProblem::Goal goal = tick_goal(level->objective, content.ticks);
        const double sense = level->objective.sense.value() == ObjectiveSense::maximize ? 1. : -1.;
        out.level = TickProblem::Level{goal, sense * level->value - start_value(goal, content)};
    }
    if (content.objective) out.goal = tick_goal(*content.objective, content.ticks);
    return out;
}

namespace {

DiskStats& stats() {
    static DiskStats counters{{"screen", {}}, {"candidate", {}}};
    return counters;
}

}  // namespace

DiskDecision disk_solve(const DiskSpec& content, const std::vector<DiskCut>& cuts,
                        const std::optional<DiskLevel>& level) {
    const TickProblem problem = tick_problem(content, cuts, level);
    TickAnswer answer = solve_ticks(problem);
    DiskDecision out;
    out.iterations = answer.rounds;
    if (answer.verdict == TickVerdict::feasible) {
        out.status = "Solved";
        out.outcome = DiskOutcome::feasible;
        if (problem.goal) {
            const double value = answer.value + start_value(*problem.goal, content);
            out.objective = content.objective->sense.value() == ObjectiveSense::maximize ? value : -value;
        }
        out.controls = std::move(answer.pushes);
    } else {
        // An undecided problem has under 1e-7 blocks of room (docs/reference/NUMERICAL_SOLVER.md#tick-solver).
        out.status = answer.verdict == TickVerdict::infeasible ? "PrimalInfeasible" : "Undecided";
        out.outcome = DiskOutcome::infeasible;
    }
    return out;
}

DiskDecision disk_solve(const DiskSpec& content, const std::string& kind) {
    DiskDecision out = disk_solve(content, std::vector<DiskCut>{}, std::nullopt);
    OrderedMap<std::int64_t>& counters = stats()[kind];
    ++counters["solved"];
    if (out.status == "Undecided") ++counters["undecided"];
    ++counters[std::string(codec::enum_name(out.outcome))];
    return out;
}

DiskStats disk_stats() { return stats(); }

std::optional<DiskScreen> disk_screen(const Model& model, const std::vector<ConstraintRow>& extra_rows) {
    const std::optional<DiskSpec> content = disk_spec(model, extra_rows, nullptr, false);
    if (!content || (content->rows.empty() && content->contacts.empty())) return std::nullopt;
    const DiskDecision result = disk_solve(*content, "screen");
    DiskScreen checked{result.outcome, result.status, std::nullopt};
    if (result.outcome == DiskOutcome::infeasible) {
        checked.proof.emplace();
        checked.proof->status = result.status;
    }
    return checked;
}

NumericalResult decided_result(const Problem& problem, double started, NumericalStatus status,
                               const std::optional<Candidate>& candidate, NumericalTermination termination,
                               const std::optional<std::string>& solver_status,
                               const std::optional<DiskRecord>& relaxed) {
    NumericalResult result;
    result.status = status;
    result.feasible = candidate.has_value();
    result.candidate = candidate;
    result.objective_mode = problem.objective_mode;
    result.problem_hash = fingerprint(problem);
    result.elapsed_seconds = seconds_now() - started;
    if (candidate) result.first_feasible_seconds = seconds_now() - started;
    result.problem = problem_summary(problem);
    result.termination = termination;
    result.worker_status = solver_status;
    result.tolerance = kReplayTolerance;
    result.backend = DiagnosticBackend::tick_solver;
    result.disk = relaxed;
    return result;
}

namespace {

bool feasible(const NumericalResult& result) { return result.status == NumericalStatus::feasible; }

// Answer an alarmed request with the post-alarm pipeline (no IPOPT), or re-solve it with IPOPT; the outcome governs
// it.
NumericalResult confirm(const Problem& problem, const Candidate& relaxed_candidate, const DiskRecord& relaxed,
                        double seconds, const std::function<void(const Candidate&)>& on_incumbent,
                        const RelaxedServices& services) {
    const std::string key = fingerprint(problem);
    const NumericalResult* stored = services.answer("confirmation", key);
    const bool cached = stored != nullptr;
    if (services.pipeline) {
        NumericalResult result;
        if (cached) {
            result = *stored;
            result.confirmation->cached = true;
            result.confirmation->tick_solves = 0;
        } else {
            result = post_alarm_run(problem, relaxed_candidate, relaxed, seconds, services);
            // Decided: an answer, a sector certificate, or no answer after every step; a deadline is not.
            if (feasible(result) || result.termination == NumericalTermination::quadrant_infeasible ||
                result.termination == NumericalTermination::post_alarm_none)
                services.remember("confirmation", key, result);
        }
        if (feasible(result) && on_incumbent) on_incumbent(*result.candidate);
        return result;
    }
    NumericalResult result;
    if (cached) {
        result = *stored;
        result.worker_launched = false;
    } else {
        // Assumption (measured, research/disk-relaxation/README.md): the disk directions are the most accurate
        // single-attempt seed. The request's fallback stays.
        Problem seeded = problem;
        seeded.yaw = ipopt_seed(relaxed_candidate.yaw);
        result = services.full(seeded, seconds, false, {});
        if (result.status == NumericalStatus::feasible ||
            (result.status == NumericalStatus::unknown &&
             result.termination == NumericalTermination::worker_finished))
            services.remember("confirmation", key, result);
    }
    Confirmation confirmation;
    confirmation.peak = relaxed.peak_relative_deficit.value();
    confirmation.tick = relaxed.peak_tick.value();
    confirmation.cached = cached;
    confirmation.disk_objective = relaxed_candidate.objective;
    if (feasible(result)) {
        double ipopt_objective = result.candidate->objective;
        const double sense = problem.objective.sense == ObjectiveSense::maximize ? 1 : -1;
        const double gap = sense * (relaxed_candidate.objective - ipopt_objective);
        confirmation.ipopt_objective = ipopt_objective;
        confirmation.gap = gap;
        confirmation.material = gap > services.material_gap;
        if (on_incumbent) on_incumbent(*result.candidate);
    }
    result.backend = DiagnosticBackend::ipopt;
    result.disk = relaxed;
    result.confirmation = std::move(confirmation);
    return result;
}

// Use the relaxed point itself when it is full strength, else the post-alarm pipeline's answer, then one
// IPOPT polish from the answer's exact facings (the SEED_TILT turn moves validated points out of IPOPT's tolerance),
// keeping the better; without an answer or a sector certificate, IPOPT from the turned disk facings
// (research/post-alarm/README.md#full-strength-acceptance-and-frame-end-re-solves).
NumericalResult full_strength(const Problem& problem, const Candidate& relaxed_point, const DiskRecord& relaxed,
                              double started, double seconds, const RelaxedServices& services) {
    FrameEndRecord record;
    std::optional<Candidate> answer;
    NumericalTermination termination = NumericalTermination::disk_finished;
    const Controls controls = controls_of(relaxed_point.controls.value());
    if (disk_deficits(problem, controls).peak < kPostAlarmFull) {
        Candidate checked = validate(problem, post_alarm_facings(problem, controls));
        if (checked.feasible) answer = std::move(checked);
    }
    if (!answer) {
        NumericalResult pushed = post_alarm_run(problem, relaxed_point, relaxed,
                                                std::max(.001, started + seconds - seconds_now()), services);
        record.method = pushed.confirmation->method.value();
        record.tick_solves = pushed.confirmation->tick_solves.value();
        if (pushed.status == NumericalStatus::cancelled ||
            pushed.termination == NumericalTermination::quadrant_infeasible) {
            pushed.frame_end = std::move(record);
            return pushed;
        }
        answer = pushed.candidate;
        termination = pushed.termination;
    }
    Problem request = problem;
    if (answer) {
        record.push_objective = answer->objective;
        request.yaw = answer->yaw;
        request.fallback_yaw.reset();
    } else {
        request.yaw = ipopt_seed(relaxed_point.yaw);
    }
    NumericalResult ipopt = services.full(request, std::max(.001, started + seconds - seconds_now()), false, {});
    record.ipopt_calls = ipopt.worker_launched;
    if (feasible(ipopt)) record.ipopt_objective = ipopt.candidate->objective;
    const double sense = problem.objective.sense == ObjectiveSense::maximize ? 1 : -1;
    if (!answer || ipopt.status == NumericalStatus::cancelled ||
        (feasible(ipopt) && sense * ipopt.candidate->objective > sense * answer->objective)) {
        ipopt.backend = DiagnosticBackend::ipopt;
        ipopt.disk = relaxed;
        ipopt.frame_end = std::move(record);
        return ipopt;
    }
    NumericalResult result =
        decided_result(problem, started, NumericalStatus::feasible, answer, termination, relaxed.status, relaxed);
    result.worker_launched = ipopt.worker_launched;
    result.frame_end = std::move(record);
    return result;
}

// Cache and return full_strength's answer for a validated relaxed point, like a confirmation.
NumericalResult frame_end(const Problem& problem, const Candidate& relaxed_candidate, const DiskRecord& relaxed,
                          double started, double seconds, const std::function<void(const Candidate&)>& on_incumbent,
                          const RelaxedServices& services) {
    const std::string key = fingerprint(problem);
    NumericalResult result;
    if (const NumericalResult* stored = services.answer("frameEnd", key)) {
        result = *stored;
        result.worker_launched = false;
        result.frame_end->cached = true;
        result.frame_end->ipopt_calls = 0;
        result.frame_end->tick_solves = 0;
    } else {
        result = full_strength(problem, relaxed_candidate, relaxed, started, seconds, services);
        if (feasible(result) || result.termination == NumericalTermination::quadrant_infeasible ||
            result.termination == NumericalTermination::worker_finished)
            services.remember("frameEnd", key, result);
    }
    if (feasible(result) && on_incumbent) on_incumbent(*result.candidate);
    return result;
}

}  // namespace

NumericalResult relaxed_dispatch(const Problem& problem, double seconds, bool stop_on_feasible, DispatchMode mode,
                                 const std::function<void(const Candidate& candidate)>& on_incumbent,
                                 const RelaxedServices& services) {
    auto full = [&](RelaxedFallback reason) {
        NumericalResult result = services.full(problem, seconds, stop_on_feasible, on_incumbent);
        result.backend = DiagnosticBackend::ipopt;
        result.fallback = reason;
        return result;
    };
    const std::optional<DiskSpec> content = disk_spec(problem, {}, nullptr, true);
    if (!content) return full(RelaxedFallback::unsupported);
    const double started = seconds_now();
    if (services.cancelled && services.cancelled())
        return decided_result(problem, started, NumericalStatus::cancelled, std::nullopt,
                              NumericalTermination::cancelled, std::nullopt, std::nullopt);
    const DiskDecision solved =
        services.candidate_solve ? services.candidate_solve(*content) : disk_solve(*content, "candidate");
    DiskRecord relaxed;
    relaxed.status = solved.status;
    relaxed.outcome = solved.outcome;
    relaxed.iterations = solved.iterations;
    const std::string& solver_status = solved.status;
    if (solved.outcome == DiskOutcome::infeasible)
        return decided_result(problem, started, NumericalStatus::unknown, std::nullopt,
                              NumericalTermination::disk_finished, solver_status, relaxed);
    Candidate candidate = validate_controls(problem, solved.controls.value());
    // The replay only fails a solved point by numerical error; it is not worth an IPOPT call (user, 2026-11-23).
    if (!candidate.feasible)
        return decided_result(problem, started, NumericalStatus::unknown, std::nullopt,
                              NumericalTermination::disk_rejected, solver_status, relaxed);
    const DiskDeficits deficits = disk_deficits(problem, controls_of(solved.controls.value()));
    relaxed.peak_relative_deficit = deficits.peak;
    relaxed.peak_tick = {deficits.tick};
    relaxed.alarm_ticks = alarm_ticks(problem, deficits.values, services.alarm_fraction);
    relaxed.objective = solved.objective;
    candidate.model = CandidateModel::relaxed_disk;
    if (mode == DispatchMode::full_strength)
        return frame_end(problem, candidate, relaxed, started, seconds, on_incumbent, services);
    if (mode == DispatchMode::confirmed && !relaxed.alarm_ticks->empty() && !stop_on_feasible)
        return confirm(problem, candidate, relaxed, seconds, on_incumbent, services);
    if (on_incumbent) on_incumbent(candidate);
    return decided_result(problem, started, NumericalStatus::feasible, candidate, NumericalTermination::disk_finished,
                          solver_status, relaxed);
}

}  // namespace pkc
