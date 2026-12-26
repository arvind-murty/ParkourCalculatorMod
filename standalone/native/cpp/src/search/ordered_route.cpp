#include "pkc/search/ordered_route.hpp"
#include "ordered_route_internal.hpp"

#include <chrono>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "../angles.hpp"
#include "../codec.hpp"
#include "result_records.hpp"
#include "../numerics/records.hpp"
#include "../schema.hpp"
#include "pkc/numerics/builders.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/validation/vertical.hpp"

namespace pkc {

namespace {

double monotonic() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// The route's solve: a feasible one's candidate and plan, and its attempt log entry.
struct RouteProbe {
    std::optional<Candidate> candidate;
    std::optional<Plan> plan;
    RouteAttempt attempt;
};

}  // namespace

std::vector<double> objective_seed(const Problem& problem) {
    const NumericalObjective& objective = problem.objective;
    double target = objective.custom_yaw ? radians(*objective.custom_yaw) + M_PI / 2
                    : objective.axis == Axis::x ? 0
                                            : M_PI / 2;
    if (objective.sense == ObjectiveSense::minimize) target += M_PI;
    const std::vector<double> &yaws = problem.yaw, &bases = problem.base;
    std::vector<double> seed;
    for (std::size_t t = 0; t < std::min(yaws.size(), bases.size()); ++t) {
        const double yaw = yaws[t];
        const double difference = target - bases[t] - radians(yaw);
        const double turn = degrees(std::atan2(std::sin(difference), std::cos(difference)));
        // Keep the integer bound on ties.
        const double offset = std::max(-10., std::min(10., turn));
        seed.push_back(yaw + (std::fabs(offset) > 1e-3 ? offset : 5.));
    }
    return seed;
}

namespace {

// Derives the route's footprints through the compiler.
void derive_footprints(Route& route, const SolveHooks& hooks, double seconds) {
    std::vector<RouteFace>& faces = route.faces;
    const std::vector<Region> footprints = hooks.derive_footprints(faces, seconds);
    if (footprints.size() != faces.size()) fail("The footprint compiler returned the wrong number of supports");
    for (std::size_t i = 0; i < faces.size(); ++i) faces[i].derived_footprint = footprints[i];
}

}  // namespace

Value to_value(const RouteBest& best) { return codec::encode(best); }
Value to_value(const SolveResult& result) { return codec::encode(result); }
RouteBest route_best_from_value(const Value& value) { return codec::from_value<RouteBest>(value, "best"); }
SolveResult solve_result_from_value(const Value& value) { return codec::from_value<SolveResult>(value, "result"); }

CandidateRank candidate_rank(const RouteBest& best, ObjectiveSense sense) {
    const std::int64_t ticks = check_range(best.plan.ticks, "plan ticks", 1, 100000);
    double v = best.candidate.objective;
    return {ticks, sense == ObjectiveSense::maximize ? -v : v};
}

bool rank_less(const CandidateRank& a, const CandidateRank& b) {
    if (std::get<0>(a) != std::get<0>(b)) return std::get<0>(a) < std::get<0>(b);
    return std::get<1>(a) < std::get<1>(b);
}

bool within_gap(const CandidateRank& rank, const CandidateRank& top, double gap) {
    return std::get<0>(rank) == std::get<0>(top) && std::get<1>(rank) - std::get<1>(top) <= gap;
}

bool competitive(const CandidateRank& point, const CandidateRank& best, double gap) {
    return !rank_less(best, point) || within_gap(point, best, gap);
}

SolveResult find_route(Route route, const SolveHooks& hooks, const RouteSearch& search) {
    const double started = monotonic();
    if (search.seconds <= 0) fail("Search seconds must be positive");
    if (search.candidate_seconds <= 0) fail("Candidate seconds must be positive");
    if (search.retries < 0 || search.retries > 10) fail("Retry count must be between zero and ten");
    if (hooks.derive_footprints && !hooks.is_cancelled())
        derive_footprints(route, hooks, std::min(search.seconds, search.candidate_seconds));
    const NumericalSolve& numerical = search.numerical ? search.numerical : hooks.solve;

    auto outcome = [](AttemptStatus status, std::optional<Candidate> candidate = std::nullopt,
                      std::optional<Plan> plan = std::nullopt) {
        RouteProbe probe{std::move(candidate), std::move(plan), {}};
        probe.attempt.status = status;
        return probe;
    };
    // The route's one numerical solve, with up to `retries` fallback attempts.
    auto evaluate = [&](double available) -> RouteProbe {
        const double start = monotonic();
        Plan scheduled = schedule(route);
        try {
            const VerticalCheck vertical = validate_vertical_schedule(route, route.profile.profile, scheduled);
            if (!vertical.feasible) {
                RouteProbe blocked = outcome(AttemptStatus::blocked, std::nullopt, scheduled);
                blocked.attempt.certificate = AttemptCertificate{CertificateReason::vertical_schedule};
                return blocked;
            }
            scheduled.vertical = with_reference(vertical);
            const Coefficients coefficients = hooks.compile(
                coefficient_request(route, scheduled), std::max(0.001, std::min(available, search.candidate_seconds)));
            Problem problem = numerical_problem(route, scheduled, coefficients, nullptr);
            if (hooks.work_proposal) hooks.work_proposal(problem);
            const bool polish = search.optimize_goal;
            const bool early_stop = search.stop_on_feasible ? *search.stop_on_feasible : !polish;
            const std::vector<double> fallback =
                polish ? objective_seed(problem) : initial_guess(route, scheduled, nullptr);
            const bool same_yaw =
                fallback.size() == problem.yaw.size() &&
                std::equal(fallback.begin(), fallback.end(), problem.yaw.begin(),
                           [](double a, double b) { return a == b; });
            if (!same_yaw) problem.fallback_yaw = fallback;

            const std::vector<RouteFace>& faces = route.faces;
            auto checked_candidate = [&](const Problem& problem_now, const Candidate& returned,
                                         std::vector<SupportFailure>* failures) -> std::optional<Candidate> {
                const bool relaxed = returned.controls.has_value();
                Candidate candidate = relaxed ? validate_controls(problem_now, *returned.controls)
                                              : validate(problem_now, returned.yaw);
                const std::vector<std::array<double, 2>>& positions = candidate.positions;
                std::vector<SupportFailure> failed;
                for (const auto& [tick, face, kind] : scheduled.support_checks) {
                    const std::array<double, 2>& p = positions.at(tick);
                    if (!supports(faces.at(face), p[0], p[1])) failed.push_back({tick, face, kind});
                }
                if (failures) failures->insert(failures->end(), failed.begin(), failed.end());
                if (!candidate.feasible || !failed.empty()) return std::nullopt;
                if (relaxed) candidate.model = returned.model;
                candidate.raw_movement = raw_movement(problem_now, candidate);
                candidate.movement = problem_now.movement;
                candidate.friction = problem_now.friction;
                return candidate;
            };
            auto publish = [&](const Candidate& candidate) {
                if (!search.on_candidate) return;
                auto checked = checked_candidate(problem, candidate, nullptr);
                if (!checked) return;
                RouteBest found;
                found.candidate = std::move(*checked);
                found.problem_hash = std::optional<std::string>{fingerprint(problem)};
                found.plan = scheduled;
                found.route = route;
                search.on_candidate(std::move(found));
            };
            std::vector<NumericalDiagnostic> diagnostics;
            auto logged = [&](AttemptStatus status, std::optional<Candidate> candidate = std::nullopt,
                              std::optional<Plan> plan = std::nullopt) {
                RouteProbe probe = outcome(status, std::move(candidate), std::move(plan));
                probe.attempt.diagnostics = diagnostics;
                return probe;
            };
            for (std::int64_t attempt = 0; attempt <= search.retries; ++attempt) {
                if (hooks.is_cancelled()) return outcome(AttemptStatus::cancelled);
                const double remaining = available - (monotonic() - start);
                if (remaining <= 0) break;
                const double budget = std::min(search.candidate_seconds * static_cast<double>(attempt + 1), remaining);
                if (attempt) problem.yaw = fallback;
                if (hooks.work_before_solve) hooks.work_before_solve(problem);
                const NumericalResult result = numerical(problem, budget, early_stop, publish);
                NumericalDiagnostic& diagnostic = diagnostics.emplace_back();
                diagnostic.status = result.status;
                diagnostic.termination = result.termination;
                diagnostic.elapsed_seconds = result.elapsed_seconds;
                diagnostic.error = result.error;
                diagnostic.problem_hash = fingerprint(problem);
                diagnostic.request = problem;
                if (std::isfinite(budget)) diagnostic.call_options.seconds = budget;
                diagnostic.call_options.stop_on_feasible = early_stop;
                diagnostic.objective_mode = ObjectiveMode::configured;
                diagnostic.worker_launched = result.worker_launched;
                diagnostic.worker_status = result.worker_status;
                diagnostic.backend = result.backend;
                diagnostic.disk = result.disk;
                diagnostic.confirmation = result.confirmation;
                diagnostic.fallback = result.fallback;
                diagnostic.frame_end = result.frame_end;
                if (result.status == NumericalStatus::cancelled) return logged(AttemptStatus::cancelled);
                if (result.feasible) {
                    std::vector<SupportFailure> failed;
                    auto candidate = checked_candidate(problem, *result.candidate, &failed);
                    diagnostic.support_failures = std::move(failed);
                    if (candidate) {
                        RouteProbe feasible = logged(AttemptStatus::feasible, std::move(*candidate), scheduled);
                        feasible.attempt.problem_hash = fingerprint(problem);
                        return feasible;
                    }
                }
                if (result.status == NumericalStatus::error) {
                    RouteProbe failed = logged(AttemptStatus::error);
                    failed.attempt.error = result.error;
                    return failed;
                }
            }
            RouteProbe unknown = logged(AttemptStatus::unknown, std::nullopt, scheduled);
            unknown.attempt.problem_hash = fingerprint(problem);
            return unknown;
        } catch (const Timeout& error) {
            RouteProbe unknown = outcome(AttemptStatus::unknown);
            unknown.attempt.error = error.what();
            return unknown;
        } catch (const Unsupported&) {
            throw;
        } catch (const std::invalid_argument& error) {
            RouteProbe failed = outcome(AttemptStatus::error);
            failed.attempt.error = error.what();
            return failed;
        } catch (const std::runtime_error& error) {
            RouteProbe failed = outcome(AttemptStatus::error);
            failed.attempt.error = error.what();
            return failed;
        }
    };
    const double deadline = started + search.seconds;
    std::optional<Termination> stopped;
    auto interrupted = [&] {
        if (hooks.is_cancelled())
            stopped = Termination::cancelled;
        else if (monotonic() >= deadline)
            stopped = Termination::deadline;
        return stopped.has_value();
    };
    std::vector<RouteAttempt> attempts, unresolved;
    std::optional<RouteBest> best;
    if (!interrupted()) {
        RouteProbe result = evaluate(std::max(0.001, deadline - monotonic()));
        const AttemptStatus status = result.attempt.status;
        attempts.push_back(result.attempt);
        if (status == AttemptStatus::unknown) unresolved.push_back(result.attempt);
        if (status == AttemptStatus::error) stopped = Termination::error;
        if (status == AttemptStatus::cancelled) stopped = Termination::cancelled;
        if (status == AttemptStatus::feasible) {
            RouteBest found;
            found.candidate = std::move(*result.candidate);
            found.problem_hash = std::optional<std::string>{result.attempt.problem_hash};
            found.plan = std::move(*result.plan);
            found.route = route;
            best = std::move(found);
        }
        if (!stopped) interrupted();
    }
    bool declared = false;
    for (const RouteFace& f : route.faces) declared = declared || f.center_bounds;
    SolveResult out;
    out.status = best                                ? NumericalStatus::feasible
                 : stopped == Termination::cancelled ? NumericalStatus::cancelled
                 : stopped == Termination::error     ? NumericalStatus::error
                                                     : NumericalStatus::unknown;
    out.best = std::move(best);
    out.unknown_attempts = static_cast<std::int64_t>(unresolved.size());
    out.unresolved = std::move(unresolved);
    out.attempts = std::move(attempts);
    out.termination = stopped.value_or(Termination::search_exhausted);
    out.elapsed_seconds = monotonic() - started;
    out.validation_level = declared ? "continuous_horizontal_declared_regions_with_supplied_airtimes"
                                    : "continuous_horizontal_support_with_supplied_airtimes";
    out.game_replay = "not_run";
    return out;
}

}  // namespace pkc
