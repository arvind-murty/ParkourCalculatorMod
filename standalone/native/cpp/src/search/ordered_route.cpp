#include "pkc/search/ordered_route.hpp"
#include "ordered_route_internal.hpp"

#include <chrono>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "../angles.hpp"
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

}  // namespace

Value objective_seed(const Object& problem) {
    const Object& objective = fields(at(problem, "objective"));
    const Value& custom = get_or_null(objective, "customYaw");
    double target = !is_null(custom) ? radians(d(custom)) + M_PI / 2 : as_text(at(objective, "axis")) == "X" ? 0 : M_PI / 2;
    if (as_text(at(objective, "sense")) == "MIN") target += M_PI;
    const Array &yaws = items(at(problem, "yaw")), &bases = items(at(problem, "base"));
    Array seed;
    for (std::size_t t = 0; t < std::min(yaws.size(), bases.size()); ++t) {
        const Num yaw = any_num(yaws[t]);
        const double difference = target - d(bases[t]) - radians(yaw.value);
        const double turn = degrees(std::atan2(std::sin(difference), std::cos(difference)));
        // max(-10, min(10, turn)) keeps the integer bound on ties.
        const Num offset = num_max(whole(-10), num_min(whole(10), flt(turn)));
        seed.push_back(value(add(yaw, std::fabs(offset.value) > 1e-3 ? offset : whole(5))));
    }
    return array(std::move(seed));
}

namespace {

// Derives the route's footprints through the compiler.
void derive_footprints(Object& route, const SolveHooks& hooks, double seconds) {
    const Value footprints = hooks.derive_footprints(object(route), seconds);
    Array blocks = items(at(route, "blocks"));
    if (items(footprints).size() != blocks.size()) fail("The footprint compiler returned the wrong number of supports");
    for (std::size_t i = 0; i < blocks.size(); ++i) {
        const Value& footprint = items(footprints)[i];
        if (!is_list(footprint) || items(footprint).size() != 4) fail("Invalid derived footprint");
        for (const auto& v : items(footprint)) number(v, "derived footprint");
        blocks[i] = object(with(fields(blocks[i]), "_derivedFootprint", footprint));
    }
    put(route, "blocks", array(blocks));
}

}  // namespace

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

Value find_route(const Value& request, const SolveHooks& hooks, const RouteSearch& search) {
    const double started = monotonic();
    Object route = fields(prepare_route(request));
    if (search.seconds <= 0) fail("Search seconds must be positive");
    if (search.candidate_seconds <= 0) fail("Candidate seconds must be positive");
    if (search.retries < 0 || search.retries > 10) fail("Retry count must be between zero and ten");
    if (hooks.derive_footprints && !hooks.is_cancelled())
        derive_footprints(route, hooks, std::min(search.seconds, search.candidate_seconds));
    const Value route_value = object(route);
    const NumericalSolve& numerical = search.numerical ? search.numerical : hooks.solve;

    // The route's one numerical solve, with up to `retries` fallback attempts.
    auto evaluate = [&](double available) -> Value {
        const double start = monotonic();
        Object plan = fields(schedule(route_value));
        try {
            const Value vertical = validate_vertical_schedule(route_value, at(route, "profile"), object(plan));
            const Object& v = fields(vertical);
            if (!is_truthy(at(v, "feasible")))
                return object({{"status", text("blocked")}, {"plan", object(plan)},
                               {"certificate", object({{"reason", text("vertical_schedule")}})}});
            Object reference = fields(at(v, "vertical"));
            put(reference, "referencePosition", at(v, "y"));
            put(reference, "referenceVelocity", at(v, "vy"));
            put(plan, "vertical", object(std::move(reference)));
            const Value plan_value = object(plan);
            const Value coefficients =
                hooks.compile(route_value, plan_value, std::max(0.001, std::min(available, search.candidate_seconds)));
            Object problem = fields(numerical_problem(route_value, plan_value, coefficients, nullptr));
            if (hooks.work_proposal) hooks.work_proposal(object(problem));
            const bool polish = search.optimize_goal;
            const bool early_stop = search.stop_on_feasible ? *search.stop_on_feasible : !polish;
            const Value fallback = polish ? objective_seed(problem) : initial_guess(route_value, plan_value, nullptr);
            if (!json_equal(fallback, at(problem, "yaw"))) put(problem, "fallbackYaw", fallback);

            const Array& blocks = items(at(route, "blocks"));
            auto checked_candidate = [&](const Object& problem_now, const Value& returned_value,
                                         Array* failures) -> std::optional<Object> {
                const Object& returned = fields(returned_value);
                const bool relaxed = get(returned, "controls") != nullptr;
                const Value problem_v = object(problem_now);
                Object candidate = fields(relaxed ? validate_controls(problem_v, at(returned, "controls"))
                                                  : validate(problem_v, at(returned, "yaw")));
                const Array& positions = items(at(candidate, "positions"));
                Array failed;
                for (const auto& c : listed(plan, "supportChecks")) {
                    const Array& check = items(c);
                    const auto tick = as_int(check[0]);
                    const Array& p = items(positions.at(tick));
                    if (!supports(fields(blocks.at(as_int(check[1]))), d(p[0]), d(p[1])))
                        failed.push_back(object({{"state", check[0]}, {"block", check[1]}, {"kind", check[2]}}));
                }
                if (failures) failures->insert(failures->end(), failed.begin(), failed.end());
                if (!is_truthy(at(candidate, "feasible")) || !failed.empty()) return std::nullopt;
                Array raw;
                if (relaxed) {
                    put(candidate, "model", at(returned, "model"));
                    const Array &velocity = items(at(candidate, "velocity")), &controls = items(at(candidate, "controls"));
                    for (std::size_t t = 0; t < std::min(velocity.size(), controls.size()); ++t) {
                        Array row;
                        const Array &v = items(velocity[t]), &c = items(controls[t]);
                        for (std::size_t a = 0; a < std::min(v.size(), c.size()); ++a)
                            row.push_back(value(add(any_num(v[a]), any_num(c[a]))));
                        raw.push_back(array(std::move(row)));
                    }
                } else {
                    const Array &velocity = items(at(candidate, "velocity")), &yaw = items(at(candidate, "yaw"));
                    const Array &base = items(at(problem_now, "base")), &magnitude = items(at(problem_now, "magnitude"));
                    const double threshold = d(at(problem_now, "threshold"));
                    for (std::size_t t = 0; t < yaw.size(); ++t) {
                        const double angle = d(base[t]) + radians(d(yaw[t]));
                        Array row;
                        const Array& v = items(velocity[t]);
                        for (std::size_t a = 0; a < v.size(); ++a) {
                            const Num kept = std::fabs(d(v[a])) >= threshold ? any_num(v[a]) : whole(0);
                            row.push_back(value(add(kept, mul(any_num(magnitude[t]),
                                                              flt(a == 0 ? std::cos(angle) : std::sin(angle))))));
                        }
                        raw.push_back(array(std::move(row)));
                    }
                }
                put(candidate, "rawMovement", array(std::move(raw)));
                if (const Value* movement = get(problem_now, "movement")) put(candidate, "movement", *movement);
                put(candidate, "friction", at(problem_now, "friction"));
                return candidate;
            };
            auto publish = [&](const Value& candidate) {
                if (!search.on_candidate) return;
                auto checked = checked_candidate(problem, candidate, nullptr);
                if (!checked) return;
                search.on_candidate(object({{"candidate", object(std::move(*checked))},
                                            {"plan", plan_value},
                                            {"problemHash", text(fingerprint(object(problem)))},
                                            {"route", route_value}}));
            };
            Array diagnostics;
            for (std::int64_t attempt = 0; attempt <= search.retries; ++attempt) {
                if (hooks.is_cancelled()) return object({{"status", text("cancelled")}});
                const double remaining = available - (monotonic() - start);
                if (remaining <= 0) break;
                const double budget = std::min(search.candidate_seconds * static_cast<double>(attempt + 1), remaining);
                if (attempt) put(problem, "yaw", fallback);
                if (hooks.work_before_solve) hooks.work_before_solve(object(problem));
                const Value result_value = numerical(object(problem), budget, early_stop, publish);
                const Object& result = fields(result_value);
                Object diagnostic{{"status", at(result, "status")},
                                  {"termination", get_or_null(result, "termination")},
                                  {"elapsedSeconds", get_or_null(result, "elapsedSeconds")},
                                  {"error", get_or_null(result, "error")},
                                  {"problemHash", text(fingerprint(object(problem)))},
                                  {"request", object(problem)},
                                  // A work-only run's unlimited budget is null, as on the wire.
                                  {"callOptions", object({{"seconds", std::isfinite(budget) ? real(budget) : Value{nullptr}},
                                                          {"stopOnFeasible", boolean(early_stop)}})},
                                  {"objectiveMode", text("configured")},
                                  {"workerLaunched", get_or_null(result, "workerLaunched")},
                                  {"workerStatus", get_or_null(result, "workerStatus")}};
                for (const char* key : {"backend", "disk", "confirmation", "fallback", "frameEnd"})
                    if (const Value* v = get(result, key)) diagnostic.emplace_back(key, *v);
                diagnostics.push_back(object(std::move(diagnostic)));
                if (as_text(at(result, "status")) == "cancelled")
                    return object({{"status", text("cancelled")}, {"diagnostics", array(diagnostics)}});
                if (is_truthy(at(result, "feasible"))) {
                    Array failed;
                    auto candidate = checked_candidate(problem, at(result, "candidate"), &failed);
                    diagnostics.back() = object(with(fields(diagnostics.back()), "supportFailures", array(failed)));
                    if (candidate)
                        return object({{"status", text("feasible")}, {"candidate", object(std::move(*candidate))},
                                       {"plan", plan_value}, {"problemHash", text(fingerprint(object(problem)))},
                                       {"diagnostics", array(diagnostics)}});
                }
                if (as_text(at(result, "status")) == "error")
                    return object({{"status", text("error")}, {"diagnostics", array(diagnostics)},
                                   {"error", get_or_null(result, "error")}});
            }
            return object({{"status", text("unknown")}, {"plan", plan_value}, {"diagnostics", array(diagnostics)},
                           {"problemHash", text(fingerprint(object(problem)))}});
        } catch (const Timeout& error) {
            return object({{"status", text("unknown")}, {"error", text(error.what())}});
        } catch (const Unsupported&) {
            throw;
        } catch (const std::invalid_argument& error) {
            return object({{"status", text("error")}, {"error", text(error.what())}});
        } catch (const std::runtime_error& error) {
            return object({{"status", text("error")}, {"error", text(error.what())}});
        }
    };
    const double deadline = started + search.seconds;
    std::optional<std::string> stopped;
    auto interrupted = [&] {
        if (hooks.is_cancelled())
            stopped = "cancelled";
        else if (monotonic() >= deadline)
            stopped = "deadline";
        return stopped.has_value();
    };
    Array attempts, unresolved;
    std::optional<Object> best;
    if (!interrupted()) {
        const Value result = evaluate(std::max(0.001, deadline - monotonic()));
        const Object& r = fields(result);
        const Value& status = get_or_null(r, "status");
        static const char* kStatuses[] = {"feasible", "unknown", "blocked", "error", "cancelled"};
        bool known = false;
        for (const char* s : kStatuses) known = known || json_equal(status, text(s));
        if (!known) fail("Invalid candidate evaluator result");
        Object record;
        for (const auto& field : r)
            if (field.first != "candidate" && field.first != "plan") record.push_back(field);
        const Value logged = object(std::move(record));
        attempts.push_back(logged);
        const std::string& outcome = as_text(status);
        if (outcome == "unknown") unresolved.push_back(logged);
        if (outcome == "error" || outcome == "cancelled") stopped = outcome;
        if (outcome == "feasible")
            best = Object{{"candidate", at(r, "candidate")}, {"problemHash", get_or_null(r, "problemHash")},
                          {"plan", get_or_null(r, "plan")}, {"route", route_value}};
        if (!stopped) interrupted();
    }
    bool declared = false;
    for (const auto& b : items(at(route, "blocks"))) declared = declared || get(fields(b), "centerBounds");
    const std::string status = best ? "feasible" : stopped == "cancelled" ? "cancelled" : stopped == "error" ? "error" : "unknown";
    const auto unknown = static_cast<std::int64_t>(unresolved.size());
    return object({{"status", text(status)},
                   {"best", best ? object(std::move(*best)) : Value{nullptr}},
                   {"unresolved", array(std::move(unresolved))},
                   {"unknownAttempts", integer_value(unknown)},
                   {"attempts", array(std::move(attempts))},
                   {"termination", text(stopped ? *stopped : "search_exhausted")},
                   {"elapsedSeconds", real(monotonic() - started)},
                   {"source", get_or_null(route, "source")},
                   {"validationLevel", text(declared ? "continuous_horizontal_declared_regions_with_supplied_airtimes"
                                                     : "continuous_horizontal_support_with_supplied_airtimes")},
                   {"gameReplay", text("not_run")}});
}

}  // namespace pkc
