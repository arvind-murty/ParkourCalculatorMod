#include "support/repair.hpp"

#include <algorithm>

#include "pkc/search/repair.hpp"
#include "schema.hpp"
#include "search/result_records.hpp"
#include "work_records.hpp"
#include "support/values.hpp"

namespace pkc::test {
namespace {

// `stub`'s fields over `defaults`, objects merged key by key.
Value merged(const Value& defaults, const Value& stub) {
    if (!is_object(defaults) || !is_object(stub)) return stub;
    Object out = fields(defaults);
    for (const auto& [k, v] : fields(stub)) {
        const Value* known = get(out, k);
        put(out, k, known ? merged(*known, v) : v);
    }
    return object(std::move(out));
}

// An attempt stub over a default attempt, each of its diagnostic stubs over a default diagnostic.
Value attempt(const Value& stub) {
    Object out = fields(merged(codec::encode(RouteAttempt{}), stub));
    if (const Value* diagnostics = get(out, "diagnostics")) {
        Array completed;
        for (const Value& d : items(*diagnostics)) completed.push_back(merged(codec::encode(NumericalDiagnostic{}), d));
        put(out, "diagnostics", array(std::move(completed)));
    }
    return object(std::move(out));
}

// A repair state stub over a default state, its branches, completed branches and generator state over theirs.
Value repair_state_stub(const Value& stub) {
    Object out = fields(merged(to_value(RepairState{}), stub));
    const Value branch = codec::encode(RepairBranch{}), completed = codec::encode(CompletedBranch{});
    for (const auto& [name, defaults] :
         {std::pair{"pending", branch}, {"unresolved", branch}, {"completed", completed}}) {
        Array filled;
        for (const Value& item : items(at(out, name))) filled.push_back(merged(defaults, item));
        put(out, name, array(std::move(filled)));
    }
    for (const char* name : {"inFlight", "incumbent"})
        if (!is_null(at(out, name))) put(out, name, merged(branch, at(out, name)));
    if (const Value* generation = get(out, "constraintGeneration"))
        put(out, "constraintGeneration", merged(codec::encode(ConstraintVariants::State{}), *generation));
    return object(std::move(out));
}

const Value kEvent = json(R"({"leg": 0, "landed": 0, "jump": 0, "landing": null, "runTicks": 0, "kind": "jump"})");

}  // namespace

Route repair_route(const Value& stub) { return route_from_value(merged(to_value(Route{}), stub)); }

Array authored_gate_timeline(const Array& passages, const Array& events) {
    const auto order = [](const std::string& axis) { return axis == "Y" ? 0 : axis == "X" ? 1 : axis == "Z" ? 2 : -1; };
    std::vector<Object> timeline;
    for (const auto& p_value : passages) {
        const Object& passage = fields(p_value);
        const Array& faces = items(at(passage, "faces"));
        const std::int64_t leg = as_int(at(passage, "leg"));
        if (leg >= static_cast<std::int64_t>(events.size())) continue;
        const Object& event = fields(events[leg]);
        if (is_null(at(event, "landing"))) continue;
        const Array& gates = items(at(passage, "gates"));
        for (std::size_t i = 0; i + 1 < faces.size() && i < gates.size(); ++i) {
            const Object &first = fields(faces[i]), &second = fields(faces[i + 1]);
            const std::string &fa = as_text(at(first, "axis")), &sa = as_text(at(second, "axis"));
            if (order(fa) < 0 || order(sa) < 0) fail("Unknown face axis '" + (order(fa) < 0 ? fa : sa) + "'");
            const std::int64_t state = as_int(at(event, "jump")) + as_int(gates[i]);
            const Value& block = get_or_null(passage, "blockId");
            const Value& solid = get_or_null(passage, "solidIndex");
            const Value block_id = get(passage, "blockId") ? block
                : text("solid:" + (is_null(solid) ? std::string("null") : std::to_string(as_int(solid))));
            timeline.push_back({{"blockId", block_id}, {"solidIndex", solid}, {"leg", at(passage, "leg")},
                                {"firstState", integer_value(state)},
                                {"secondState", integer_value(state + (order(fa) > order(sa)))},
                                {"type", text(fa + "->" + sa)},
                                {"kind", text(fa == "Y" || sa == "Y" ? "vertical" : "horizontal")}});
        }
    }
    std::stable_sort(timeline.begin(), timeline.end(), [](const Object& a, const Object& b) {
        for (const char* key : {"firstState", "secondState", "blockId", "leg"})
            if (int c = json_compare(at(a, key), at(b, key))) return c < 0;
        return false;
    });
    Array out;
    for (auto& g : timeline) out.push_back(object(std::move(g)));
    return out;
}

Candidate candidate(const Value& stub) { return candidate_from_value(merged(to_value(Candidate{}), stub)); }

RouteBest route_best(const Value& stub) {
    Object best = fields(stub);
    const Value* stub_plan = get(best, "plan");
    Object plan = fields(merged(to_value(Plan{}), stub_plan ? *stub_plan : object({})));
    Array events;
    for (const Value& e : items(at(plan, "events"))) events.push_back(merged(kEvent, e));
    put(plan, "events", array(std::move(events)));
    const Value* stub_route = get(best, "route");
    const std::optional<Route> route =
        stub_route && !is_null(*stub_route) ? std::optional<Route>(repair_route(*stub_route)) : std::nullopt;
    erase(best, "route");
    RouteBest out = route_best_from_value(merged(to_value(RouteBest{}), object(with(with(best, "plan", object({})),
                                                                                         "candidate", object({})))));
    out.plan = plan_from_value(object(std::move(plan)));
    out.route = route;
    const Value* stub_candidate = get(best, "candidate");
    out.candidate = candidate(stub_candidate ? *stub_candidate : object({}));
    return out;
}

std::shared_ptr<const RepairState> repair_state(const Value& saved) {
    if (is_null(saved)) return nullptr;
    return codec::from_value<std::shared_ptr<const RepairState>>(repair_state_stub(saved), "repairState");
}

SolveResult solve_result(const Value& stub) {
    const Value& best = get_or_null(fields(stub), "best");
    Object fixed = with(fields(stub), "best", kNull);
    for (const char* name : {"attempts", "unresolved", "unresolvedEqualCost"})
        if (const Value* listed = get(fixed, name)) {
            Array attempts;
            for (const Value& a : items(*listed)) attempts.push_back(attempt(a));
            put(fixed, name, array(std::move(attempts)));
        }
    if (const Value* repair = get(fixed, "repairState"); repair && !is_null(*repair))
        put(fixed, "repairState", repair_state_stub(*repair));
    if (const Value* work = get(fixed, "work")) put(fixed, "work", merged(codec::encode(WorkSummary{}), *work));
    SolveResult out = solve_result_from_value(merged(to_value(SolveResult{}), object(std::move(fixed))));
    if (!is_null(best)) out.best.value = route_best(best);
    return out;
}

}  // namespace pkc::test

namespace pkc::test::repair_resume {

Value route() {
    Route r;
    r.initial.position = {flt(.5), whole(1), flt(.5)};
    r.initial.velocity = {whole(0), whole(0), whole(0)};
    r.objective = {Axis::x, ObjectiveSense::maximize, std::nullopt};
    return to_value(r);
}

Value best(const Value& value) {
    return object({{"allocation", json("[0]")}, {"cost", integer_value(0)}, {"plan", json(R"({"ticks": 2, "events": []})")},
                   {"candidate", object({{"yaw", array({value, value})}, {"positions", json("[[0, 0], [0, 0], [0, 0]]")},
                                         {"velocity", json("[[0, 0], [0, 0], [0, 0]]")}, {"friction", json("[0, 0]")},
                                         {"objective", value}})}});
}

Value outcome(const Value& value) {
    return object({{"status", text("feasible")},
                   {"termination", text("search_exhausted")},
                   {"attempts", json("[]")},
                   {"best", best(value)}});
}

VerticalCheck vertical() {
    VerticalCheck check;
    check.feasible = true;
    check.y = {whole(1), whole(1), whole(1)};
    check.vy = {whole(0), whole(0), whole(0)};
    check.on_ground = {true, true, true};
    return check;
}

Filter accepts(bool accepted) {
    return [accepted](const Plan&, const Candidate&, const VerticalCheck&) {
        FilterVerdict verdict;
        verdict.accepted = accepted;
        return verdict;
    };
}

Value invoke(const Value& request, const Find& find, const Filter& filter_candidate, Extra extra) {
    const std::shared_ptr<SearchWork> work = extra.work ? extra.work : std::make_shared<SearchWork>(1);
    SolveHooks hooks;
    hooks.work_check = [work] { work->check(); };
    hooks.work_accepted = [work] { work->accepted(); };
    hooks.cancelled = extra.cancelled;
    RepairOptions o;
    o.seconds = 1;
    o.candidate_seconds = .1;
    o.retries = 0;
    o.rank_equal_cost = true;
    o.optimize_goal = true;
    o.candidate_filter = filter_candidate;
    o.resume_state = repair_state(extra.resume_state);
    if (!is_null(extra.repair_scope))
        o.repair_scope = codec::from_value<RepairScope>(merged(codec::encode(RepairScope{}), extra.repair_scope),
                                                       "repairScope");
    if (extra.on_progress)
        o.on_progress = [&extra](const std::shared_ptr<const RepairState>& state) {
            extra.on_progress(to_value(*state));
        };
    o.route_search = [&](const Route& r_route, const SolveHooks&, const RouteSearch& search, bool) {
        const Value r = to_value(r_route);
        work->before_solve();
        return solve_result(find(r, search));
    };
    o.vertical_check = [](const Route&, const std::vector<LegProfile>&, const Plan&) { return vertical(); };
    return to_value(solve_contact_branches(repair_route(request), {}, {}, hooks, o, nullptr));
}

}  // namespace pkc::test::repair_resume
