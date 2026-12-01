#include "support/repair.hpp"

#include <cmath>

#include "pkc/search/repair.hpp"
#include "support/values.hpp"

namespace pkc::test::repair_resume {

Value route() {
    return json(R"({"constraints": [], "passages": [], "hitEvents": [], "maxTotalRunTicks": 0,
                    "initial": {"position": [0.5, 1, 0.5], "velocity": [0, 0, 0]}, "objective": {"axis": "X", "sense": "MAX"}})");
}

Value best(const Value& value) {
    return object({{"allocation", json("[0]")}, {"cost", integer_value(0)}, {"plan", json(R"({"ticks": 2, "events": []})")},
                   {"candidate", object({{"yaw", array({value, value})}, {"positions", json("[[0, 0], [0, 0], [0, 0]]")},
                                         {"objective", value}})}});
}

Value outcome(const Value& value) {
    return object({{"status", text("feasible")}, {"termination", text("done")}, {"attempts", json("[]")}, {"best", best(value)}});
}

Value vertical() {
    return json(R"({"feasible": true, "vertical": {}, "y": [1, 1, 1], "vy": [0, 0, 0], "onGround": [true, true, true]})");
}

Filter accepts(bool accepted) {
    return [accepted](const Value&, const Value&, const Value&) { return object({{"accepted", boolean(accepted)}}); };
}

Value invoke(const Value& request, const Find& find, const Filter& filter_candidate, Extra extra) {
    const std::shared_ptr<SearchWork> work = extra.work ? extra.work : std::make_shared<SearchWork>(1);
    SolveHooks hooks;
    hooks.work_check = [work] { work->check(); };
    hooks.work_accepted = [work](const Value&) { work->accepted(); };
    hooks.cancelled = extra.cancelled;
    RepairOptions o;
    o.seconds = INFINITY;  // unbounded: the faked solves, not machine load, decide the outcome
    o.candidate_seconds = INFINITY;
    o.retries = 0;
    o.rank_equal_cost = true;
    o.optimize_goal = true;
    o.candidate_filter = filter_candidate;
    o.resume_state = extra.resume_state;
    o.repair_scope = extra.repair_scope;
    o.on_progress = extra.on_progress;
    o.route_search = [&](const Value& r, const SolveHooks&, const RouteSearch& search, bool) {
        work->before_solve();
        return find(r, search);
    };
    o.vertical_check = [](const Value&, const Value&, const Value&) { return vertical(); };
    return solve_contact_branches(request, json("[]"), json("[]"), hooks, o, nullptr);
}

}  // namespace pkc::test::repair_resume
