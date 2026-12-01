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

double d(const Value& v) {
    double out = 0.;
    if (!numeric(v, out)) fail("expected a number");
    return out;
}

Num any_num(const Value& v) {
    if (auto* integer = std::get_if<std::int64_t>(&v.data)) return whole(*integer);
    return flt(d(v));
}

Array listed(const Object& object, const char* key) {
    const Value* value = get(object, key);
    return value ? items(*value) : Array{};
}

std::int64_t sum(const std::vector<std::int64_t>& values, std::size_t from = 0) {
    std::int64_t total = 0;
    for (std::size_t i = from; i < values.size(); ++i) total += values[i];
    return total;
}

Value ints(const std::vector<std::int64_t>& values) {
    Array out;
    for (auto v : values) out.push_back(integer_value(v));
    return array(std::move(out));
}

std::int64_t step_kinds(const Route& route) {
    return std::count(route.kinds.begin(), route.kinds.end(), "step");
}

}  // namespace

std::vector<Num> objective_seed(const Problem& problem) {
    const NumericalObjective& objective = problem.objective;
    double target = objective.custom_yaw ? radians(objective.custom_yaw->value) + M_PI / 2
                    : objective.axis == "X" ? 0
                                            : M_PI / 2;
    if (objective.sense == "MIN") target += M_PI;
    const std::vector<Num> &yaws = problem.yaw, &bases = problem.base;
    std::vector<Num> seed;
    for (std::size_t t = 0; t < std::min(yaws.size(), bases.size()); ++t) {
        const Num yaw = yaws[t];
        const double difference = target - bases[t].value - radians(yaw.value);
        const double turn = degrees(std::atan2(std::sin(difference), std::cos(difference)));
        // max(-10, min(10, turn)) keeps the integer bound on ties.
        const Num offset = num_max(whole(-10), num_min(whole(10), flt(turn)));
        seed.push_back(add(yaw, std::fabs(offset.value) > 1e-3 ? offset : whole(5)));
    }
    return seed;
}

namespace {

// Derives the route's footprints through the compiler.
void derive_footprints(Route& route, const SolveHooks& hooks, double seconds) {
    const Value footprints = hooks.derive_footprints(to_value(route), seconds);
    std::vector<RouteBlock>& blocks = route.blocks;
    if (items(footprints).size() != blocks.size()) fail("The footprint compiler returned the wrong number of supports");
    bool standing = false;
    for (std::size_t i = 0; i < blocks.size(); ++i) {
        const Value& footprint = items(footprints)[i];
        if (!is_list(footprint) || items(footprint).size() != 4) fail("Invalid derived footprint");
        for (const auto& v : items(footprint)) number(v, "derived footprint");
        blocks[i].derived_footprint = codec::from_value<Region>(footprint, "derived footprint");
        standing = standing || blocks[i].standing_bounds;
    }
    if (standing) {
        const Value standing_footprints = hooks.derive_standing_footprints(to_value(route), seconds);
        for (std::size_t i = 0; i < std::min(blocks.size(), items(standing_footprints).size()); ++i)
            blocks[i].derived_standing_footprint =
                codec::from_value<Region>(items(standing_footprints)[i], "derived standing footprint");
    }
}

}  // namespace

// search_allocations(route, evaluate, ...).
SolveResult search_allocations(const Route& route, const RouteEvaluate& evaluate, double seconds, bool improve,
                              bool rank_equal_cost, const SolveHooks& hooks) {
    if (seconds <= 0) fail("Search seconds must be positive");
    const double started = monotonic(), deadline = started + seconds;
    Array attempts;
    std::vector<Value> unresolved;  // the attempt records
    std::optional<RouteBest> best;
    std::int64_t backtracks = 0;
    std::optional<std::string> stopped;
    std::vector<std::int64_t> minima;
    for (const auto& bounds : route.run_bounds) minima.push_back(bounds[0]);
    const std::int64_t max_total = route.max_total_run_ticks;
    const auto legs = route.airtimes.size();
    const std::string sense = route.objective.sense;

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
    auto probe = [&](const std::vector<std::int64_t>& allocation, const std::string& stage, const Candidate* parent) {
        RouteProbe result = evaluate(allocation, stage, parent, std::max(0.001, deadline - monotonic()));
        static const char* kStatuses[] = {"feasible", "unknown", "blocked", "error", "cancelled"};
        bool known = false;
        for (const char* s : kStatuses) known = known || result.status == s;
        if (!known) fail("Invalid candidate evaluator result");
        Object record{{"status", text(result.status)}};
        record.insert(record.end(), result.details.begin(), result.details.end());
        put(record, "allocation", ints(allocation));
        put(record, "stage", text(stage));
        put(record, "leg", integer_value(static_cast<std::int64_t>(allocation.size()) - 1));
        const Value logged = object(std::move(record));
        attempts.push_back(logged);
        if (result.status == "unknown") unresolved.push_back(logged);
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
                    run = probe(allocation, "run", parent);
                    const std::string& status = run.status;
                    if (status == "error") {
                        stopped = "error";
                        return;
                    }
                    if (status == "cancelled") {
                        stopped = "cancelled";
                        return;
                    }
                    if (status == "blocked" || status == "unknown") break;
                    seed = run.candidate ? &*run.candidate : nullptr;
                }
                if (interrupted()) return;
                const RouteProbe result = probe(allocation, "jump", seed);
                const std::string& status = result.status;
                if (status == "error") {
                    stopped = "error";
                    return;
                }
                if (status == "cancelled") {
                    stopped = "cancelled";
                    return;
                }
                if (status != "feasible") continue;
                if (index + 1 == legs) {
                    const bool better_objective =
                        rank_equal_cost && best && cost == best->cost &&
                        (sense == "MAX" ? 1 : -1) *
                                (result.candidate->objective.value - best->candidate.objective.value) > 0;
                    if (!best || cost < best->cost || better_objective)
                        best = RouteBest{allocation, cost, *result.candidate,
                                         get_or_null(result.details, "problemHash"), *result.plan};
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
    Array cheaper, equal;
    for (const auto& item : unresolved) {
        std::vector<std::int64_t> allocation;
        for (const auto& v : items(at(fields(item), "allocation"))) allocation.push_back(as_int(v));
        const std::int64_t floor = sum(allocation) + sum(minima, allocation.size());
        if (!best || floor < best->cost) cheaper.push_back(item);
        if (best && floor == best->cost) equal.push_back(item);
    }
    bool declared = false;
    for (const RouteBlock& b : route.blocks) declared = declared || b.center_bounds;
    const std::string status = best ? "feasible" : stopped == "cancelled" ? "cancelled" : stopped == "error" ? "error" : "unknown";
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
    out.source = route.source.value_or(kNull);
    out.validation_level = declared ? "continuous_horizontal_declared_regions_with_supplied_airtimes"
                                    : "continuous_horizontal_support_with_supplied_airtimes";
    out.game_replay = "not_run";
    return out;
}

Value to_value(const RouteBest& best) { return codec::encode(best); }
Value to_value(const SolveResult& result) { return codec::encode(result); }
RouteBest route_best_from_value(const Value& value) { return codec::from_value<RouteBest>(value, "best"); }
SolveResult solve_result_from_value(const Value& value) { return codec::from_value<SolveResult>(value, "result"); }

Value candidate_rank(const RouteBest& best, const Value& objective) {
    const Num& v = best.candidate.objective;
    const bool max = as_text(at(fields(objective), "sense")) == "MAX";
    return array({integer_value(best.plan.ticks), value(max ? Num{-v.value, v.integral} : v)});
}

Value candidate_rank(const Value& best_value, const Value& objective) {
    const Object& best = fields(best_value);
    const std::int64_t ticks = integer(at(fields(at(best, "plan")), "ticks"), "total ticks", 1, 100000);
    const Num v = number(at(fields(at(best, "candidate")), "objective"), "candidate objective");
    const bool max = as_text(at(fields(objective), "sense")) == "MAX";
    return array({integer_value(ticks), value(max ? Num{-v.value, v.integral} : v)});
}

bool rank_less(const Value& a, const Value& b) {
    const Array &x = items(a), &y = items(b);
    for (std::size_t i = 0; i < std::min(x.size(), y.size()); ++i) {
        if (d(x[i]) < d(y[i])) return true;
        if (d(y[i]) < d(x[i])) return false;
    }
    return x.size() < y.size();
}

SolveResult find_route(const Value& request, const SolveHooks& hooks, const RouteSearch& search) {
    const double started = monotonic();
    Route route = prepare_route(request);
    if (search.seconds <= 0) fail("Search seconds must be positive");
    if (search.candidate_seconds <= 0) fail("Candidate seconds must be positive");
    if (search.retries < 0 || search.retries > 10) fail("Retry count must be between zero and ten");
    if (hooks.derive_footprints && !hooks.is_cancelled())
        derive_footprints(route, hooks, std::min(search.seconds, search.candidate_seconds));
    const Value route_value = to_value(route);
    const auto legs = route.airtimes.size();
    const NumericalSolve& numerical = search.numerical ? search.numerical : hooks.solve;

    auto evaluate = [&](const std::vector<std::int64_t>& allocation, const std::string& stage, const Candidate* parent,
                        double available) -> RouteProbe {
        const double start = monotonic();
        Plan scheduled = schedule(route, allocation, stage);
        if (!scheduled.ticks) {
            const std::array<Num, 3>& position = route.initial.position;
            Candidate start;
            start.positions = {{position[0], position[2]}};
            return {"feasible", std::move(start), scheduled, Object{}};
        }
        try {
            if (route.vertical_profiles && !route.vertical_profiles->empty()) {
                const VerticalCheck vertical = validate_vertical_schedule(route, array(*route.vertical_profiles), scheduled);
                if (!vertical.feasible)
                    return {"blocked", std::nullopt, scheduled,
                            Object{{"certificate", object({{"reason", text("vertical_schedule")}})}}};
                scheduled.vertical = with_reference(vertical);
            }
            const Value plan_value = to_value(scheduled);
            const Object& plan = fields(plan_value);
            const Value coefficients =
                hooks.compile(route_value, plan_value, std::max(0.001, std::min(available, search.candidate_seconds)));
            Problem problem = numerical_problem(route, scheduled, coefficients, parent);
            if (hooks.work_proposal) hooks.work_proposal(problem);
            const bool polish = search.optimize_goal && stage == "jump" && allocation.size() == legs;
            const bool early_stop = search.stop_on_feasible ? *search.stop_on_feasible : !polish;
            const std::vector<Num> fallback =
                polish ? objective_seed(problem) : nums(initial_guess(route, scheduled, nullptr));
            if (!json_equal(numbers(fallback), numbers(problem.yaw))) problem.fallback_yaw = fallback;

            const std::vector<RouteBlock>& blocks = route.blocks;
            auto checked_candidate = [&](const Problem& problem_now, const Candidate& returned,
                                         Array* failures) -> std::optional<Candidate> {
                const bool relaxed = returned.controls.has_value();
                Candidate candidate = relaxed ? validate_controls(problem_now, codec::encode(*returned.controls))
                                              : validate(problem_now, numbers(returned.yaw));
                const std::vector<std::array<Num, 2>>& positions = candidate.positions;
                Array failed;
                for (const auto& c : listed(plan, "supportChecks")) {
                    const Array& check = items(c);
                    const auto tick = as_int(check[0]);
                    const std::array<Num, 2>& p = positions.at(tick);
                    if (!supports(blocks.at(as_int(check[1])), p[0].value, p[1].value, as_text(check[2])))
                        failed.push_back(object({{"state", check[0]}, {"block", check[1]}, {"kind", check[2]}}));
                }
                for (const auto& c : listed(plan, "exitChecks")) {
                    const Array& check = items(c);
                    const std::array<Num, 2>& p = positions.at(as_int(check[0]));
                    if (supports(blocks.at(as_int(check[1])), p[0].value, p[1].value, "run"))
                        failed.push_back(object({{"state", check[0]}, {"block", check[1]},
                                                 {"kind", text("run_off_still_supported")}}));
                }
                if (failures) failures->insert(failures->end(), failed.begin(), failed.end());
                if (!candidate.feasible || !failed.empty()) return std::nullopt;
                if (relaxed) candidate.model = returned.model;
                candidate.raw_movement = raw_movement(problem_now, candidate);
                if (problem_now.movement) candidate.movement = codec::encode(*problem_now.movement);
                candidate.friction = problem_now.friction;
                return candidate;
            };
            auto publish = [&](const Candidate& candidate) {
                if (!search.on_candidate || stage != "jump" || allocation.size() != legs) return;
                auto checked = checked_candidate(problem, candidate, nullptr);
                if (!checked) return;
                search.on_candidate(RouteBest{allocation, sum(allocation), std::move(*checked),
                                              text(fingerprint(problem)), scheduled,
                                              sum(allocation) + step_kinds(route), route_value});
            };
            Array diagnostics;
            for (std::int64_t attempt = 0; attempt <= search.retries; ++attempt) {
                if (hooks.is_cancelled()) return {"cancelled", std::nullopt, std::nullopt, Object{}};
                const double remaining = available - (monotonic() - start);
                if (remaining <= 0) break;
                const double budget = std::min(search.candidate_seconds * static_cast<double>(attempt + 1), remaining);
                if (attempt) problem.yaw = fallback;
                if (hooks.work_before_solve) hooks.work_before_solve(problem);
                const NumericalResult result = numerical(problem, budget, early_stop, publish);
                Object diagnostic{{"status", text(result.status)},
                                  {"termination", text(result.termination)},
                                  {"elapsedSeconds", value(result.elapsed_seconds)},
                                  {"error", result.error},
                                  {"problemHash", text(fingerprint(problem))},
                                  {"request", to_value(problem)},
                                  // A work-only run's unlimited budget is null, as on the wire.
                                  {"callOptions", object({{"seconds", std::isfinite(budget) ? real(budget) : Value{nullptr}},
                                                          {"stopOnFeasible", boolean(early_stop)}})},
                                  {"objectiveMode", text("configured")},
                                  {"workerLaunched", boolean(result.worker_launched)},
                                  {"workerStatus", result.worker_status}};
                if (result.backend) diagnostic.emplace_back("backend", text(*result.backend));
                if (result.disk) diagnostic.emplace_back("disk", *result.disk);
                if (result.confirmation) diagnostic.emplace_back("confirmation", *result.confirmation);
                if (result.fallback) diagnostic.emplace_back("fallback", text(*result.fallback));
                if (result.frame_end) diagnostic.emplace_back("frameEnd", *result.frame_end);
                diagnostics.push_back(object(std::move(diagnostic)));
                if (result.status == "cancelled")
                    return {"cancelled", std::nullopt, std::nullopt, Object{{"diagnostics", array(diagnostics)}}};
                if (result.feasible) {
                    Array failed;
                    auto candidate = checked_candidate(problem, *result.candidate.value, &failed);
                    diagnostics.back() = object(with(fields(diagnostics.back()), "supportFailures", array(failed)));
                    if (candidate)
                        return {"feasible", std::move(*candidate), scheduled,
                                Object{{"problemHash", text(fingerprint(problem))},
                                       {"diagnostics", array(diagnostics)}}};
                }
                if (result.status == "error")
                    return {"error", std::nullopt, std::nullopt,
                            Object{{"diagnostics", array(diagnostics)}, {"error", result.error}}};
            }
            return {"unknown", std::nullopt, scheduled,
                    Object{{"diagnostics", array(diagnostics)}, {"problemHash", text(fingerprint(problem))}}};
        } catch (const Timeout& error) {
            return {"unknown", std::nullopt, std::nullopt, Object{{"error", text(error.what())}}};
        } catch (const Unsupported&) {
            throw;
        } catch (const std::invalid_argument& error) {
            return {"error", std::nullopt, std::nullopt, Object{{"error", text(error.what())}}};
        } catch (const std::runtime_error& error) {
            return {"error", std::nullopt, std::nullopt, Object{{"error", text(error.what())}}};
        }
    };
    const double remaining = std::max(1e-9, search.seconds - (monotonic() - started));
    SolveResult result = search_allocations(route, evaluate, remaining, search.improve, search.rank_equal_cost, hooks);
    result.elapsed_seconds = flt(monotonic() - started);
    const std::int64_t mandatory = step_kinds(route);
    result.mandatory_ground_ticks = mandatory;
    if (result.best.value) {
        result.best.value->ground_run_ticks = result.best.value->cost + mandatory;
        result.best.value->route = route_value;
    }
    return result;
}

}  // namespace pkc
