// The full-strength proof: splits the direction of the tick that is shortest until no part has an answer or one is full.
#include "pkc/numerics/full_strength_proof.hpp"

#include <array>
#include <cmath>
#include <queue>
#include <tuple>
#include <utility>
#include <vector>

#include "pkc/numerics/disk.hpp"
#include "pkc/numerics/post_alarm.hpp"
#include "pkc/numerics/tick_solver.hpp"

namespace pkc {
namespace {

const double kShort = 1e-5;       // a part whose ticks are all less short than this holds a path worth finishing
const double kNoticed = 1e-3;     // a tick shorter than this counts as short (FullStrengthPushes::short_ticks)
const double kFinished = 1e-8;   // where finishing stops: far under the replay's tolerance
const int kFinishPulls = 10;
const double kFinishGap = 1e-10;  // as the post-alarm pipeline's push steps: a small pull hardly counts in the gap
const double kNoDirection = 1e-3;  // a push under this share of the full one has no direction to be pulled along

// Every full-strength path within some ticks' ranges of direction.
struct Part {
    Sectors sectors;
    double shortfall = 0.;  // of the tick that was split to make it
    std::int64_t depth = 0, order = 0;
};
struct Later {  // the deepest first, then the least short, then the oldest
    bool operator()(const Part& a, const Part& b) const {
        return std::make_tuple(-a.depth, a.shortfall, a.order) > std::make_tuple(-b.depth, b.shortfall, b.order);
    }
};

// Each push's own direction, for the solver to pull it outward along.
Controls outward(const std::vector<double>& full, const Controls& pushes) {
    Controls out;
    for (std::size_t t = 0; t < pushes.size(); ++t) {
        const double size = std::hypot(pushes[t][0], pushes[t][1]);
        if (full[t] <= 0.) {
            out.push_back({0., 0.});
        } else if (size < kNoDirection * full[t]) {
            out.push_back({std::sqrt(.5), std::sqrt(.5)});
        } else {
            out.push_back({pushes[t][0] / size, pushes[t][1] / size});
        }
    }
    return out;
}

// The path of pushes that are all but full, pulled as close to full as they go, when its replay holds.
std::optional<Candidate> finished(const Problem& problem, TickProblem ticks, Controls pushes, double shortfall) {
    ticks.gap_wanted = kFinishGap;
    for (int k = 0; shortfall > kFinished && k < kFinishPulls; ++k) {
        ticks.pull = outward(problem.magnitude, pushes);
        TickAnswer pulled = solve_ticks(ticks);
        if (pulled.verdict != TickVerdict::feasible) break;
        const double left = disk_deficits(problem, pulled.pushes).peak;
        if (left >= shortfall) break;
        shortfall = left;
        pushes = std::move(pulled.pushes);
    }
    Candidate path = validate(problem, post_alarm_facings(problem, pushes));
    if (!path.feasible) return std::nullopt;
    return path;
}

// Pushes that are all but full, with the part's own problem and how short the shortest is.
struct Found {
    FullStrengthVerdict verdict = FullStrengthVerdict::undecided;
    TickProblem ticks;
    Controls pushes;
    double shortfall = 0.;
    std::vector<std::int64_t> short_ticks;  // of the whole problem's own answer
};

Found split(const TickProblem& whole, const std::vector<double>& full, const std::function<void()>& check, std::int64_t most_parts) {
    std::priority_queue<Part, std::vector<Part>, Later> parts;
    parts.push({});
    std::int64_t made = 0;
    std::vector<std::int64_t> short_ticks;
    for (std::int64_t tried = 0; !parts.empty(); ++tried) {
        if (tried >= most_parts) return {};
        check();
        const Part part = parts.top();
        parts.pop();
        TickProblem ticks = whole;
        for (const DiskCut& cut : sector_cuts(part.sectors, full)) ticks.cuts.push_back({cut.tick, {cut.nx, cut.nz}, cut.rhs});
        TickAnswer answer = solve_ticks(ticks);
        if (answer.verdict == TickVerdict::infeasible) continue;
        if (answer.verdict == TickVerdict::undecided) return {};
        // Without a pull any push that meets the limits will do, and most stay short that needn't.
        ticks.pull = outward(full, answer.pushes);
        if (TickAnswer pulled = solve_ticks(ticks); pulled.verdict == TickVerdict::feasible) answer = std::move(pulled);
        const DiskDeficits deficits = disk_deficits(full, answer.pushes);
        if (deficits.peak <= kShort) return {FullStrengthVerdict::possible, std::move(ticks), std::move(answer.pushes), deficits.peak, {}};
        if (part.depth == 0)
            for (std::size_t t = 0; t < full.size(); ++t)
                if (deficits.values[t] > kNoticed) short_ticks.push_back(static_cast<std::int64_t>(t));
        const std::int64_t tick = deficits.tick.value();
        for (Sectors& sectors : sector_children(part.sectors, tick, answer.pushes[static_cast<std::size_t>(tick)]))
            parts.push({std::move(sectors), deficits.peak, part.depth + 1, ++made});
    }
    return {FullStrengthVerdict::impossible, {}, {}, 0., std::move(short_ticks)};
}

}  // namespace

FullStrengthProof prove_full_strength(const Problem& problem, const std::function<void()>& check,
                                      std::int64_t most_parts) {
    std::optional<DiskSpec> content = disk_spec(problem, {}, nullptr, true);
    if (!content) return {};
    content->objective.reset();  // whether a path exists doesn't depend on it
    Found found = split(tick_problem(*content), problem.magnitude, check, most_parts);
    if (found.verdict != FullStrengthVerdict::possible) return {found.verdict, std::nullopt};
    std::optional<Candidate> path = finished(problem, std::move(found.ticks), std::move(found.pushes), found.shortfall);
    if (!path) return {};
    return {FullStrengthVerdict::possible, std::move(path)};
}

FullStrengthPushes prove_full_strength(const TickProblem& ticks, const std::vector<double>& full, const std::function<void()>& check,
                                       std::int64_t most_parts) {
    Found found = split(ticks, full, check, most_parts);
    return {found.verdict, std::move(found.pushes), std::move(found.short_ticks)};
}

}  // namespace pkc
