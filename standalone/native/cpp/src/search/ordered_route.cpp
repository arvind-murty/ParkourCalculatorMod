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

std::int64_t sum(const std::vector<std::int64_t>& values, std::size_t from = 0) {
    std::int64_t total = 0;
    for (std::size_t i = from; i < values.size(); ++i) total += values[i];
    return total;
}

std::int64_t step_kinds(const Route& route) {
    return std::count(route.kinds.begin(), route.kinds.end(), RouteKind::step);
}

}  // namespace

std::vector<Num> objective_seed(const Problem& problem) {
    const NumericalObjective& objective = problem.objective;
    double target = objective.custom_yaw ? radians(objective.custom_yaw->value) + M_PI / 2
                    : objective.axis == Axis::x ? 0
                                            : M_PI / 2;
    if (objective.sense == ObjectiveSense::minimize) target += M_PI;
    const std::vector<Num> &yaws = problem.yaw, &bases = problem.base;
    std::vector<Num> seed;
    for (std::size_t t = 0; t < std::min(yaws.size(), bases.size()); ++t) {
        const Num yaw = yaws[t];
        const double difference = target - bases[t].value - radians(yaw.value);
        const double turn = degrees(std::atan2(std::sin(difference), std::cos(difference)));
        // Keep the integer bound on ties.
        const Num offset = num_max(whole(-10), num_min(whole(10), flt(turn)));
        seed.push_back(add(yaw, std::fabs(offset.value) > 1e-3 ? offset : whole(5)));
    }
    return seed;
}

namespace {

// Derives the route's footprints through the compiler.
void derive_footprints(Route& route, const SolveHooks& hooks, double seconds) {
    std::vector<RouteBlock>& blocks = route.blocks;
    const std::vector<Region> footprints = hooks.derive_footprints(blocks, seconds);
    if (footprints.size() != blocks.size()) fail("The footprint compiler returned the wrong number of supports");
    bool standing = false;
    for (std::size_t i = 0; i < blocks.size(); ++i) {
        blocks[i].derived_footprint = footprints[i];
        standing = standing || blocks[i].standing_bounds;
    }
    if (standing) {
        const std::vector<Region> standing_footprints = hooks.derive_standing_footprints(blocks, seconds);
        for (std::size_t i = 0; i < std::min(blocks.size(), standing_footprints.size()); ++i)
            blocks[i].derived_standing_footprint = standing_footprints[i];
    }
}

}  // namespace

SolveResult search_allocations(const Route& route, const RouteEvaluate& evaluate, double seconds, bool improve,
                              bool rank_equal_cost, const SolveHooks& hooks) {
    if (seconds <= 0) fail("Search seconds must be positive");
    const double started = monotonic(), deadline = started + seconds;
    std::vector<RouteAttempt> attempts, unresolved;
    std::optional<RouteBest> best;
    std::int64_t backtracks = 0;
    std::optional<std::string> stopped;
    std::vector<std::int64_t> minima;
    for (const auto& bounds : route.run_bounds) minima.push_back(bounds[0]);
    const std::int64_t max_total = route.max_total_run_ticks;
    const auto legs = route.airtimes.size();
    const ObjectiveSense sense = route.objective.sense;

    auto interrupted = [&] {
        if (hooks.is_cancelled()) {
            stopped = "cancelled";
            return true;
        }
        if (monotonic() >= deadline) {
            stopped = "deadline";
            return true;
        }
        return false;
    };
    auto probe = [&](const std::vector<std::int64_t>& allocation, ScheduleStage stage, const Candidate* parent) {
        RouteProbe result = evaluate(allocation, stage, parent, std::max(0.001, deadline - monotonic()));
        RouteAttempt& logged = result.attempt;
        try {
            (void)codec::enum_name(logged.status);
        } catch (const std::invalid_argument&) {
            fail("Invalid candidate evaluator result");
        }
        logged.allocation = allocation;
        logged.stage = stage;
        logged.leg = static_cast<std::int64_t>(allocation.size()) - 1;
        attempts.push_back(logged);
        if (logged.status == AttemptStatus::unknown) unresolved.push_back(logged);
        return result;
    };
    std::function<void(const std::vector<std::int64_t>&, const Candidate*)> visit =
        [&](const std::vector<std::int64_t>& prefix, const Candidate* parent) {
            const std::size_t index = prefix.size();
            const std::int64_t lo = route.run_bounds[index][0], hi = route.run_bounds[index][1];
            for (std::int64_t extra = lo; extra <= hi; ++extra) {
                if (interrupted()) return;
                std::vector<std::int64_t> allocation = prefix;
                allocation.push_back(extra);
                const std::int64_t cost = sum(allocation);
                const std::int64_t floor = cost + sum(minima, index + 1);
                if (floor > max_total) break;
                if (best && (floor > best->cost || (!rank_equal_cost && floor == best->cost))) break;
                const Candidate* seed = parent;
                RouteProbe run;
                if (extra) {
                    run = probe(allocation, ScheduleStage::run, parent);
                    const AttemptStatus status = run.attempt.status;
                    if (status == AttemptStatus::error) {
                        stopped = "error";
                        return;
                    }
                    if (status == AttemptStatus::cancelled) {
                        stopped = "cancelled";
                        return;
                    }
                    if (status == AttemptStatus::blocked || status == AttemptStatus::unknown) break;
                    seed = run.candidate ? &*run.candidate : nullptr;
                }
                if (interrupted()) return;
                const RouteProbe result = probe(allocation, ScheduleStage::jump, seed);
                const AttemptStatus status = result.attempt.status;
                if (status == AttemptStatus::error) {
                    stopped = "error";
                    return;
                }
                if (status == AttemptStatus::cancelled) {
                    stopped = "cancelled";
                    return;
                }
                if (status != AttemptStatus::feasible) continue;
                if (index + 1 == legs) {
                    const bool better_objective =
                        rank_equal_cost && best && cost == best->cost &&
                        (sense == ObjectiveSense::maximize ? 1 : -1) *
                                (result.candidate->objective.value - best->candidate.objective.value) > 0;
                    if (!best || cost < best->cost || better_objective) {
                        RouteBest found;
                        found.allocation = allocation;
                        found.cost = cost;
                        found.candidate = *result.candidate;
                        found.problem_hash = Nullable<std::string>{result.attempt.problem_hash};
                        found.plan = *result.plan;
                        best = std::move(found);
                    }
                    if (!rank_equal_cost && (!improve || cost == sum(minima))) {
                        stopped = improve ? "lower_bound_reached" : "first_feasible";
                        return;
                    }
                } else {
                    visit(allocation, result.candidate ? &*result.candidate : nullptr);
                    if (stopped) return;
                }
            }
            ++backtracks;
        };
    visit({}, nullptr);
    if (!stopped) interrupted();
    const std::int64_t lower = sum(minima);
    std::vector<RouteAttempt> cheaper, equal;
    for (const RouteAttempt& item : unresolved) {
        const std::int64_t floor = sum(item.allocation) + sum(minima, item.allocation.size());
        if (!best || floor < best->cost) cheaper.push_back(item);
        if (best && floor == best->cost) equal.push_back(item);
    }
    bool declared = false;
    for (const RouteBlock& b : route.blocks) declared = declared || b.center_bounds;
    const NumericalStatus status = best                    ? NumericalStatus::feasible
                                   : stopped == "cancelled" ? NumericalStatus::cancelled
                                   : stopped == "error"     ? NumericalStatus::error
                                                            : NumericalStatus::unknown;
    SolveResult out;
    out.status = status;
    out.minimum_proven = best && best->cost == lower;
    out.best.value = std::move(best);
    out.lower_bound = lower;
    out.unresolved = std::move(cheaper);
    out.unknown_attempts = static_cast<std::int64_t>(unresolved.size());
    out.attempts = std::move(attempts);
    out.backtracks = backtracks;
    out.unresolved_equal_cost = std::move(equal);
    out.termination = stopped ? *stopped : "search_exhausted";
    out.elapsed_seconds = flt(monotonic() - started);
    out.search_policy = "first-failure-increment-backtrack";
    out.validation_level = declared ? "continuous_horizontal_declared_regions_with_supplied_airtimes"
                                    : "continuous_horizontal_support_with_supplied_airtimes";
    out.game_replay = "not_run";
    return out;
}

Value to_value(const RouteBest& best) { return codec::encode(best); }
Value to_value(const SolveResult& result) { return codec::encode(result); }
RouteBest route_best_from_value(const Value& value) { return codec::from_value<RouteBest>(value, "best"); }
SolveResult solve_result_from_value(const Value& value) { return codec::from_value<SolveResult>(value, "result"); }

CandidateRank candidate_rank(const RouteBest& best, ObjectiveSense sense) {
    const std::int64_t ticks = check_range(best.plan.ticks, "plan ticks", 1, 100000);
    const Num& v = best.candidate.objective;
    return {ticks, sense == ObjectiveSense::maximize ? Num{-v.value, v.integral} : v};
}

bool rank_less(const CandidateRank& a, const CandidateRank& b) {
    if (std::get<0>(a) != std::get<0>(b)) return std::get<0>(a) < std::get<0>(b);
    return std::get<1>(a).value < std::get<1>(b).value;
}

bool within_gap(const CandidateRank& rank, const CandidateRank& top, double gap) {
    return std::get<0>(rank) == std::get<0>(top) && std::get<1>(rank).value - std::get<1>(top).value <= gap;
}

SolveResult find_route(Route route, const SolveHooks& hooks, const RouteSearch& search) {
    const double started = monotonic();
    if (search.seconds <= 0) fail("Search seconds must be positive");
    if (search.candidate_seconds <= 0) fail("Candidate seconds must be positive");
    if (search.retries < 0 || search.retries > 10) fail("Retry count must be between zero and ten");
    if (hooks.derive_footprints && !hooks.is_cancelled())
        derive_footprints(route, hooks, std::min(search.seconds, search.candidate_seconds));
    const auto legs = route.airtimes.size();
    const NumericalSolve& numerical = search.numerical ? search.numerical : hooks.solve;

    auto outcome = [](AttemptStatus status, std::optional<Candidate> candidate = std::nullopt,
                      std::optional<Plan> plan = std::nullopt) {
        RouteProbe probe{std::move(candidate), std::move(plan), {}};
        probe.attempt.status = status;
        return probe;
    };
    auto evaluate = [&](const std::vector<std::int64_t>& allocation, ScheduleStage stage, const Candidate* parent,
                        double available) -> RouteProbe {
        const double start = monotonic();
        Plan scheduled = schedule(route, allocation, stage);
        if (!scheduled.ticks) {
            const std::array<Num, 3>& position = route.initial.position;
            Candidate start;
            start.positions = {{position[0], position[2]}};
            return outcome(AttemptStatus::feasible, std::move(start), scheduled);
        }
        try {
            if (route.vertical_profiles && !route.vertical_profiles->empty()) {
                const VerticalCheck vertical = validate_vertical_schedule(route, *route.vertical_profiles, scheduled);
                if (!vertical.feasible) {
                    RouteProbe blocked = outcome(AttemptStatus::blocked, std::nullopt, scheduled);
                    blocked.attempt.certificate = AttemptCertificate{"vertical_schedule"};
                    return blocked;
                }
                scheduled.vertical = with_reference(vertical);
            }
            const Coefficients coefficients = hooks.compile(
                coefficient_request(route, scheduled), std::max(0.001, std::min(available, search.candidate_seconds)));
            Problem problem = numerical_problem(route, scheduled, coefficients, parent);
            if (hooks.work_proposal) hooks.work_proposal(problem);
            const bool polish = search.optimize_goal && stage == ScheduleStage::jump && allocation.size() == legs;
            const bool early_stop = search.stop_on_feasible ? *search.stop_on_feasible : !polish;
            const std::vector<Num> fallback =
                polish ? objective_seed(problem) : initial_guess(route, scheduled, nullptr);
            const bool same_yaw =
                fallback.size() == problem.yaw.size() &&
                std::equal(fallback.begin(), fallback.end(), problem.yaw.begin(),
                           [](const Num& a, const Num& b) { return a.value == b.value; });
            if (!same_yaw) problem.fallback_yaw = fallback;

            const std::vector<RouteBlock>& blocks = route.blocks;
            auto checked_candidate = [&](const Problem& problem_now, const Candidate& returned,
                                         std::vector<SupportFailure>* failures) -> std::optional<Candidate> {
                const bool relaxed = returned.controls.has_value();
                Candidate candidate = relaxed ? validate_controls(problem_now, *returned.controls)
                                              : validate(problem_now, returned.yaw);
                const std::vector<std::array<Num, 2>>& positions = candidate.positions;
                std::vector<SupportFailure> failed;
                for (const auto& [tick, block, kind] : scheduled.support_checks) {
                    const std::array<Num, 2>& p = positions.at(tick);
                    if (!supports(blocks.at(block), p[0].value, p[1].value, kind))
                        failed.push_back({tick, block, kind});
                }
                for (const auto& [tick, block] : scheduled.exit_checks) {
                    const std::array<Num, 2>& p = positions.at(tick);
                    if (supports(blocks.at(block), p[0].value, p[1].value, SupportKind::run))
                        failed.push_back({tick, block, RunOffFailure::still_supported});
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
                if (!search.on_candidate || stage != ScheduleStage::jump || allocation.size() != legs) return;
                auto checked = checked_candidate(problem, candidate, nullptr);
                if (!checked) return;
                RouteBest found;
                found.allocation = allocation;
                found.cost = sum(allocation);
                found.candidate = std::move(*checked);
                found.problem_hash = Nullable<std::string>{fingerprint(problem)};
                found.plan = scheduled;
                found.ground_run_ticks = sum(allocation) + step_kinds(route);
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
                if (std::isfinite(budget)) diagnostic.call_options.seconds.value = flt(budget);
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
                    auto candidate = checked_candidate(problem, *result.candidate.value, &failed);
                    diagnostic.support_failures = std::move(failed);
                    if (candidate) {
                        RouteProbe feasible = logged(AttemptStatus::feasible, std::move(*candidate), scheduled);
                        feasible.attempt.problem_hash = fingerprint(problem);
                        return feasible;
                    }
                }
                if (result.status == NumericalStatus::error) {
                    RouteProbe failed = logged(AttemptStatus::error);
                    failed.attempt.error = result.error.value;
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
    const double remaining = std::max(1e-9, search.seconds - (monotonic() - started));
    SolveResult result = search_allocations(route, evaluate, remaining, search.improve, search.rank_equal_cost, hooks);
    result.elapsed_seconds = flt(monotonic() - started);
    const std::int64_t mandatory = step_kinds(route);
    result.mandatory_ground_ticks = mandatory;
    if (result.best.value) {
        result.best.value->ground_run_ticks = result.best.value->cost + mandatory;
        result.best.value->route = route;
    }
    return result;
}

}  // namespace pkc
