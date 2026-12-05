// The post-alarm pipeline. Its constants were measured in research/post-alarm/README.md.
#include "pkc/numerics/post_alarm.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <queue>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>

#include "../angles.hpp"
#include "../schema.hpp"
#include "records.hpp"
#include "pkc/validation/numerical.hpp"

namespace pkc {
namespace {

const double G = 1e-2;  // an answer this close to its node's bound stops the push and needs no probe
const double W0 = .3, RAMP = 1.2, W_MAX = 1e3, MOMENTUM = .5;
const int PUSH_CAP = 10;
const int QUADRANT_BUDGET = 7;    // Clarabel solves of the sector check
const double QUADRANT_FULL = 1e-7;  // a sector solution this little short ends the check open
const double LEVEL_STEP = 1e-2;
const int LEVEL_PROBES = 3, PROBE_CAP = 5;
const std::int64_t RACE_WINDOW = 6;
const double RACE_CUT = .5;
const int RACE_STEPS = 5, RACE_FINISH_CAP = 30;
const double SHORT = 1e-3;  // a tick this short is a reversal candidate whatever its kind
const int DECAY_CAP = 30;

// The termination of an answer found by `method`; only push, probe, race and decay answer.
NumericalTermination termination_for(PostAlarmMethod method) {
    switch (method) {
    case PostAlarmMethod::push: return NumericalTermination::post_alarm_push;
    case PostAlarmMethod::probe: return NumericalTermination::post_alarm_probe;
    case PostAlarmMethod::race: return NumericalTermination::post_alarm_race;
    case PostAlarmMethod::decay: return NumericalTermination::post_alarm_decay;
    default: throw std::logic_error("A post-alarm answer without an answering method");
    }
}

struct Stop {  // Deadline passed or caller cancelled
    NumericalTermination reason;  // time_limit or cancelled
};

DiskSpec without_objective(DiskSpec content) {
    content.objective.reset();
    return content;
}

// The problem's disk content; the pipeline runs only on problems inside the disk class.
DiskSpec content_of(const Problem& problem) {
    std::optional<DiskSpec> content = disk_spec(problem, {}, nullptr, true);
    if (!content) throw std::invalid_argument("The post-alarm pipeline needs a problem in the disk class");
    return *content;
}

double objective_of(const Candidate& candidate) { return candidate.objective.value; }

// Clarabel problem the push steps re-solve with new linear costs: the request's rows plus cuts and a level row.
struct Node {
    bool feasible = false;
    Controls central, disk;
    double bound = 0.;
    std::shared_ptr<DiskProblem> built;
};

struct PushState {  // (y, w, last_full, best, history)
    Controls y;
    double w = W0;
    std::optional<Controls> last_full;
    std::optional<Candidate> best;
    std::vector<std::optional<double>> history;
};

struct Pushed {  // (best accepted if any, last iterate, steps, state)
    std::optional<Candidate> best;
    std::optional<Controls> last;
    int steps = 0;
    PushState state;
};

class Pipeline {
public:
    Pipeline(const Problem& problem, const Candidate& relaxed_candidate, const DiskRecord& relaxed, double seconds,
             const RelaxedServices& services)
        : started(seconds_now()),
          sense(problem.objective.sense == ObjectiveSense::maximize ? 1 : -1),
          problem_(problem), relaxed_candidate_(relaxed_candidate), relaxed_(relaxed), services_(services),
          deadline_(started + seconds), content_(content_of(problem)) {
        exact_ = content_;
        for (Num& m : exact_.magnitude) m = flt(m.value - kDiskAllowance);
    }

    std::pair<std::optional<Candidate>, NumericalTermination> answer();

    double started;
    int sense;
    int clarabel = 0;
    std::optional<Candidate> best;  // the best answer so far, which a deadline does not discard
    // info
    PostAlarmMethod method = PostAlarmMethod::none;
    int push_steps = 0, probes_made = 0, raced = 0;
    std::optional<std::int64_t> reversal_tick;
    std::optional<QuadrantVerdict> quadrant_verdict;

private:
    bool step_deadline() const { return services_.deadline_at && services_.deadline_at(step_); }

    void check() const {
        if (services_.cancelled && services_.cancelled()) throw Stop{NumericalTermination::cancelled};
        if (seconds_now() >= deadline_ || step_deadline()) throw Stop{NumericalTermination::time_limit};
    }

    void enter(const char* step) {
        step_ = step;
        if (step_deadline()) throw Stop{NumericalTermination::time_limit};
    }

    std::pair<DiskDecision, std::shared_ptr<DiskProblem>> decide(const DiskSpec& content,
                                                          const std::vector<DiskCut>& cuts = {},
                                                          const std::optional<DiskLevel>& level = std::nullopt) {
        check();
        auto result = disk_decide(content, deadline_ - seconds_now(), services_.limits, cuts, level);
        clarabel += 1 + static_cast<int>(result.first.retried.value_or(false));
        const std::string& status = result.first.status;
        if (status == "MaxIterations" || status == "MaxTime") check();  // a limit the deadline cut short is no verdict
        return result;
    }

    Node node(const DiskSpec& content, const std::vector<DiskCut>& cuts = {},
              const std::optional<DiskLevel>& level = std::nullopt,
              const std::optional<std::pair<double, Controls>>& disk_point = std::nullopt) {
        Node out;
        const auto central = decide(without_objective(content), cuts, level);
        if (central.first.outcome != DiskOutcome::feasible) return out;
        out.central = controls_of(central.first.controls.value.value());
        if (disk_point) {
            // The request's own disk solve already gave the bound and its point (setup reuse).
            std::tie(out.bound, out.disk) = *disk_point;
            try {
                out.built = std::make_shared<DiskProblem>(content, services_.limits.cap, services_.limits.max_iter);
            } catch (const std::exception&) {
                return out;
            }
        } else {
            auto result = decide(content, cuts, level);
            out.built = result.second;
            const DiskDecision& r = result.first;
            if (r.outcome != DiskOutcome::feasible) return out;
            out.bound = r.objective.value.value().value;
            out.disk = controls_of(r.controls.value.value());
        }
        out.feasible = true;
        return out;
    }

    // Minimizes w*cost - sum_t y_t.u_t; the point whatever the status when finite (the validator judges it).
    std::optional<Controls> step(Node& node, const Controls& y, double w) {
        check();
        std::vector<double> q = node.built->cost();
        for (double& v : q) v = w * v;
        const auto& columns = node.built->columns();
        for (std::size_t t = 0; t < std::min(y.size(), columns.size()); ++t)
            for (int a = 0; a < 2; ++a) q[columns[t][a]] -= y[t][a];
        node.built->update_q(q);
        ++clarabel;
        return node.built->solve_controls();
    }

    bool better(double value, const std::optional<Candidate>& other) const {
        return !other || sense * value > sense * objective_of(*other);
    }

    double peak(const Controls& controls) const {
        return disk_deficits(problem_, controls).peak;
    }

    // The validated candidate of a full-strength point, if any.
    std::optional<Candidate> accept(const Controls& controls) const {
        if (peak(controls) >= kPostAlarmFull) return std::nullopt;
        Candidate candidate = validate(problem_, post_alarm_facings(problem_, controls));
        if (!candidate.feasible) return std::nullopt;
        return candidate;
    }

    // The penalty push from `start`, or continuing an earlier push's `state`, stopped within G of the node's bound,
    // after a gain under G/10 over 3 steps, or at the cap. `decaying` halves w after every step short of full strength
    // until the first full-strength one: at W0 the objective can hold ticks short indefinitely.
    Pushed push(Node& node, const Controls* start, int cap, bool decaying = false, const PushState* state = nullptr) {
        PushState s = state ? *state : PushState{*start, W0, {}, {}, {}};
        Pushed out;
        for (int k = 0; k < cap; ++k) {
            auto point = step(node, s.y, s.w);
            if (!point) break;
            out.last = *point;
            ++out.steps;
            const Controls& u = *point;
            std::optional<Candidate> accepted = accept(u);
            if (accepted && better(objective_of(*accepted), s.best)) s.best = std::move(accepted);
            s.history.push_back(s.best ? std::optional<double>(objective_of(*s.best)) : std::nullopt);
            if (s.best && sense * (node.bound - objective_of(*s.best)) <= G) break;
            const std::size_t n = s.history.size();
            if (s.best && n > 3 && s.history[n - 4] && sense * (objective_of(*s.best) - *s.history[n - 4]) < G / 10)
                break;
            const bool full = peak(u) < kPostAlarmFull;
            if (s.last_full) {
                if (full) {
                    s.w = std::min(s.w * RAMP, W_MAX);
                    Controls y;
                    for (std::size_t t = 0; t < std::min(u.size(), s.last_full->size()); ++t)
                        y.push_back({u[t][0] + MOMENTUM * (u[t][0] - (*s.last_full)[t][0]),
                                     u[t][1] + MOMENTUM * (u[t][1] - (*s.last_full)[t][1])});
                    s.y = std::move(y);
                    s.last_full = u;
                } else {
                    s.w = s.w / 2;
                    s.y = *s.last_full;
                }
            } else {
                if (full) {
                    s.last_full = u;
                } else if (decaying) {
                    s.w = s.w / 2;
                }
                s.y = u;
            }
        }
        out.best = s.best;
        out.state = std::move(s);
        return out;
    }

    // 'infeasible' when every full-strength completion is excluded, else 'open': branch on the worst tick's direction
    // (4 quadrants, then halves), each sector relaxed to its chord, diving on the parent's peak shortfall.
    QuadrantVerdict quadrant() {
        enter("quadrant");
        const DiskSpec free = without_objective(content_);
        const std::vector<Num>& magnitude = problem_.magnitude;
        using Entry = std::tuple<double, std::int64_t, Sectors>;
        auto later = [](const Entry& a, const Entry& b) {
            return std::tie(std::get<0>(a), std::get<1>(a)) > std::tie(std::get<0>(b), std::get<1>(b));
        };
        std::priority_queue<Entry, std::vector<Entry>, decltype(later)> heap(later);
        heap.emplace(0., 0, Sectors{});
        std::int64_t counter = 1;
        int solves = 0;
        while (!heap.empty()) {
            if (solves >= QUADRANT_BUDGET) return QuadrantVerdict::open;
            const Sectors sectors = std::get<2>(heap.top());
            heap.pop();
            const auto result = decide(free, sector_cuts(sectors, magnitude));
            ++solves;
            const DiskDecision& r = result.first;
            if (r.outcome != DiskOutcome::feasible) continue;
            const std::vector<std::array<Num, 2>>& controls = r.controls.value.value();
            const DiskDeficits deficit = disk_deficits(problem_, controls_of(controls));
            const double worst = deficit.peak;
            if (worst <= QUADRANT_FULL) return QuadrantVerdict::open;
            const std::int64_t tick = deficit.tick.value();
            const std::array<Num, 2>& point = controls.at(static_cast<std::size_t>(tick));
            for (auto& child : sector_children(sectors, tick, {point[0].value, point[1].value}))
                heap.emplace(worst, counter++, std::move(child));
        }
        return QuadrantVerdict::infeasible;
    }

    // Objective-cut probes: push inside objective >= best+LEVEL_STEP (MAX) while best is more than G below the bound.
    // The level row holds the objective, so the probe push decays.
    Candidate probes(const Node& plain, Candidate found_best) {
        enter("probes");
        while (probes_made < LEVEL_PROBES && sense * (plain.bound - objective_of(found_best)) > G) {
            ++probes_made;
            const DiskLevel level{content_.objective.value(), objective_of(found_best) + sense * LEVEL_STEP};
            Node probe = node(exact_, {}, level);
            if (!probe.feasible) break;
            const Pushed pushed = push(probe, &probe.central, PROBE_CAP, true);
            if (!pushed.best || sense * objective_of(*pushed.best) <= sense * objective_of(found_best)) break;
            found_best = *pushed.best;
            best = pushed.best;
            method = PostAlarmMethod::probe;
        }
        return found_best;
    }

    // Reversal race: each jump tick near an alarm tick, and the disk point's most short tick whatever its kind, turned
    // against the disk point's direction. Candidates are screened with RACE_STEPS push steps in order of their cut
    // node's bound until no remaining bound can beat the answer; only when no screen answers does the best-bound
    // candidate's push go on, to RACE_FINISH_CAP steps.
    std::optional<Candidate> race(const Node& plain) {
        enter("race");
        const std::int64_t ticks = problem_.ticks;
        const std::vector<Nullable<Num>>* jumps = problem_.vertical ? &problem_.vertical->jump_velocity : nullptr;
        auto is_jump = [&](std::int64_t t) { return jumps && !jumps->empty() && jumps->at(t).value; };
        std::set<std::int64_t> candidates;
        for (const std::int64_t a : relaxed_.alarm_ticks.value()) {
            for (std::int64_t t = std::max<std::int64_t>(0, a - RACE_WINDOW); t < std::min(ticks, a + RACE_WINDOW + 1); ++t)
                if (is_jump(t)) candidates.insert(t);
        }
        const std::vector<double> shortfall = disk_deficits(problem_, plain.disk).values;
        std::int64_t top = 0;
        for (std::int64_t t = 1; t < ticks; ++t)
            if (shortfall[t] > shortfall[top]) top = t;
        if (shortfall[top] >= SHORT) candidates.insert(top);
        const std::vector<Num>& magnitude = problem_.magnitude;
        std::vector<std::pair<std::int64_t, Node>> nodes;
        for (std::int64_t t : candidates) {
            const double direction = std::atan2(plain.disk[t][1], plain.disk[t][0]) + M_PI;
            const DiskCut cut{t, std::cos(direction), std::sin(direction), RACE_CUT * magnitude[t].value};
            Node cut_node = node(exact_, {cut});
            if (cut_node.feasible) nodes.emplace_back(t, std::move(cut_node));
        }
        std::stable_sort(nodes.begin(), nodes.end(),
                         [&](const auto& a, const auto& b) { return -sense * a.second.bound < -sense * b.second.bound; });
        std::optional<Candidate> found;
        std::optional<PushState> first;
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            auto& [t, cut_node] = nodes[i];
            Pushed pushed = push(cut_node, &cut_node.central, RACE_STEPS);
            ++raced;
            if (!first) first = pushed.state;
            if (pushed.best && better(objective_of(*pushed.best), found)) {
                found = best = pushed.best;
                method = PostAlarmMethod::race;
                reversal_tick = t;
            }
            if (found && (i + 1 == nodes.size() || sense * (objective_of(*found) - nodes[i + 1].second.bound) >= 0))
                break;
        }
        if (!found && !nodes.empty()) {
            auto& [t, cut_node] = nodes[0];
            const Pushed pushed = push(cut_node, nullptr, RACE_FINISH_CAP - RACE_STEPS, false, &*first);
            if (pushed.best) {
                found = best = pushed.best;
                method = PostAlarmMethod::race;
                reversal_tick = t;
            }
        }
        return found;
    }

    const Problem& problem_;
    const Candidate& relaxed_candidate_;
    const DiskRecord& relaxed_;
    const RelaxedServices& services_;
    double deadline_;
    DiskSpec content_, exact_;  // the problem's content, and with the disks at their exact radius
    std::string step_;  // the step deadline_at is asked about
};

// The best accepted candidate if any, and the termination.
std::pair<std::optional<Candidate>, NumericalTermination> Pipeline::answer() {
    const std::pair<double, Controls> alarmed_point{relaxed_.objective.value().value.value().value,
                                                    controls_of(relaxed_candidate_.controls.value())};
    Node plain = node(exact_, {}, std::nullopt, alarmed_point);
    if (!plain.feasible) return {std::nullopt, NumericalTermination::post_alarm_none};
    Controls start = plain.central;
    if (problem_.warm_yaw && !problem_.warm_yaw->empty()) {
        // A child starts its shared prefix from the parent's answer at full strength.
        const std::vector<Num> &magnitude = problem_.magnitude, &base = problem_.base, &yaw = *problem_.warm_yaw;
        Controls warmed;
        for (std::size_t t = 0; t < std::min({magnitude.size(), base.size(), yaw.size()}); ++t) {
            const double m = magnitude[t].value, b = base[t].value, y = yaw[t].value;
            warmed.push_back({m * std::cos(b + radians(y)), m * std::sin(b + radians(y))});
        }
        for (std::size_t t = yaw.size(); t < start.size(); ++t) warmed.push_back(start[t]);
        start = std::move(warmed);
    }
    enter("push");
    Pushed pushed = push(plain, &start, PUSH_CAP);
    push_steps = pushed.steps;
    if (pushed.best) {
        best = pushed.best;
        method = PostAlarmMethod::push;
        return {probes(plain, *pushed.best), termination_for(method)};
    }
    quadrant_verdict = quadrant();
    if (*quadrant_verdict == QuadrantVerdict::infeasible) {
        method = PostAlarmMethod::quadrant;
        return {std::nullopt, NumericalTermination::quadrant_infeasible};
    }
    if (const std::optional<Candidate> raced_answer = race(plain)) {
        // The race answer is held below its cut node's bound; the probes are not.
        return {probes(plain, *raced_answer), termination_for(method)};
    }
    // A restart, not the first push's state: continuing a stalled push answers fewer requests.
    enter("decay");
    pushed = push(plain, &plain.central, DECAY_CAP, true);
    if (pushed.best) {
        best = pushed.best;
        method = PostAlarmMethod::decay;
        return {pushed.best, termination_for(PostAlarmMethod::decay)};
    }
    return {std::nullopt, NumericalTermination::post_alarm_none};
}

}  // namespace

NumericalResult post_alarm_run(const Problem& problem, const Candidate& relaxed_candidate, const DiskRecord& relaxed,
                               double seconds, const RelaxedServices& services) {
    Pipeline pipeline(problem, relaxed_candidate, relaxed, seconds, services);
    std::optional<Candidate> found;
    NumericalTermination termination = NumericalTermination::post_alarm_none;
    bool cancelled = false;
    try {
        std::tie(found, termination) = pipeline.answer();
    } catch (const Stop& stop) {
        cancelled = stop.reason == NumericalTermination::cancelled;
        found = pipeline.best;
        termination = found ? termination_for(pipeline.method) : stop.reason;
    }
    if (cancelled) found.reset();
    const NumericalStatus status =
        cancelled ? NumericalStatus::cancelled : found ? NumericalStatus::feasible : NumericalStatus::unknown;
    NumericalResult result =
        decided_result(problem, pipeline.started, status, found, termination, relaxed.status, relaxed);
    // numerical_counts (search/engine.hpp) counts a confirmation without ipoptCalls as one IPOPT call.
    Confirmation confirmation;
    confirmation.peak = relaxed.peak_relative_deficit.value();
    confirmation.tick = relaxed.peak_tick.value();
    confirmation.disk_objective = relaxed_candidate.objective;
    confirmation.method = pipeline.method;
    confirmation.push_steps = pipeline.push_steps;
    confirmation.probes = pipeline.probes_made;
    confirmation.reversal_tick = Nullable<std::int64_t>{pipeline.reversal_tick};
    confirmation.raced = pipeline.raced;
    confirmation.quadrant = Nullable<QuadrantVerdict>{pipeline.quadrant_verdict};
    confirmation.ipopt_calls = 0;
    confirmation.clarabel_solves = pipeline.clarabel;
    if (found) {
        const double gap = pipeline.sense * (objective_of(relaxed_candidate) - objective_of(*found));
        confirmation.ipopt_objective.value = found->objective;
        confirmation.gap.value = flt(gap);
        confirmation.material = gap > services.material_gap;
    }
    result.confirmation = std::move(confirmation);
    return result;
}

std::vector<Num> post_alarm_facings(const Model& model, const Controls& controls) {
    const std::vector<Num>& base = model.base;
    std::vector<Num> out;
    for (std::size_t t = 0; t < std::min(controls.size(), base.size()); ++t)
        out.push_back(flt(degrees(std::atan2(controls[t][1], controls[t][0]) - base[t].value)));
    return out;
}

std::vector<DiskCut> sector_cuts(const Sectors& sectors, const std::vector<Num>& magnitude) {
    std::vector<DiskCut> out;
    for (const auto& [t, sector] : sectors) {
        const auto [lo, hi] = sector;
        out.push_back({t, std::cos((lo + hi) / 2), std::sin((lo + hi) / 2),
                       magnitude[t].value * std::cos((hi - lo) / 2)});
    }
    return out;
}

std::vector<Sectors> sector_children(const Sectors& sectors, std::int64_t tick, const std::array<double, 2>& controls) {
    auto found = std::find_if(sectors.begin(), sectors.end(), [&](const auto& s) { return s.first == tick; });
    auto with_sector = [&](std::pair<double, double> sector) {  // {**sectors, t: sector}
        Sectors out = sectors;
        auto same = std::find_if(out.begin(), out.end(), [&](const auto& s) { return s.first == tick; });
        if (same != out.end()) {
            same->second = sector;
        } else {
            out.emplace_back(tick, sector);
        }
        return out;
    };
    if (found == sectors.end()) {
        const double angle = std::atan2(controls[1], controls[0]);
        std::vector<Sectors> out;
        for (int k = 0; k < 4; ++k)
            out.push_back(with_sector({angle - M_PI / 4 + k * M_PI / 2, angle + M_PI / 4 + k * M_PI / 2}));
        return out;
    }
    const auto [lo, hi] = found->second;
    return {with_sector({lo, (lo + hi) / 2}), with_sector({(lo + hi) / 2, hi})};
}

}  // namespace pkc
