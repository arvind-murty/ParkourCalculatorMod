// The worker's phase schedule.
#include "pkc/numerics/continuation.hpp"
#include "continuation_internal.hpp"

#include <optional>
#include <set>
#include <vector>

#include "pkc/validation/numerical.hpp"

namespace pkc {
namespace {

// The yaw list as a set key, its floats compared by value.
std::vector<double> key(const std::vector<double>& yaw) {
    std::vector<double> out;
    for (const auto& v : yaw) out.push_back(v);
    return out;
}

bool succeeded(const std::string& status) { return ipopt_outcome(status) == IpoptOutcome::succeeded; }

}  // namespace

std::string run(const Problem& problem, const Phase& phase,
                const std::function<std::vector<Branches>(const std::vector<double>&)>& infer,
                const std::function<void(const std::vector<double>&)>& emit, const std::function<double()>& clock) {
    const double end = clock() + (problem.seconds ? *problem.seconds : INFINITY);
    const bool stop = problem.stop_on_feasible;
    const std::vector<double>& initial = problem.yaw;
    ContinuationIncumbent incumbent(problem, emit);
    incumbent.consider(initial);
    const std::string stopped(kIpoptStopped);
    if (incumbent.best && stop) return stopped;
    const std::vector<Branches> free(static_cast<std::size_t>(problem.ticks), {2, 2});
    std::string status(kIpoptNotStarted);
    std::set<std::vector<double>> polished;
    auto on_candidate = [&](const std::vector<double>& yaw) { return incumbent.consider(yaw); };

    auto solve_phase = [&](const std::vector<double>& yaw, const std::vector<Branches>& pattern, double deadline,
                           double fraction, WorkerPhaseKind kind,
                           WorkerSeed seed) -> std::pair<std::vector<double>, bool> {
        const double remaining = deadline - clock();
        if (remaining <= 0.05) return {yaw, false};
        auto [result, phase_status] = phase(problem, yaw, pattern, remaining * fraction, stop, on_candidate,
                                            kind, seed);
        status = phase_status;
        incumbent.consider(result);
        return {result, true};
    };

    if (problem.inertia_pattern) {
        solve_phase(initial, *problem.inertia_pattern, end, 1, WorkerPhaseKind::fixed_pattern, WorkerSeed::initial);
        return status;
    }

    std::vector<std::pair<WorkerSeed, std::vector<double>>> seeds{{WorkerSeed::initial, initial}};
    if (problem.fallback_yaw) {
        const std::vector<double>& fallback = *problem.fallback_yaw;
        if (key(fallback) != key(initial)) seeds.emplace_back(WorkerSeed::fallback, fallback);
    }
    if (problem.threshold == 0) {
        for (std::size_t index = 0; index < seeds.size(); ++index) {
            const auto& [name, seed] = seeds[index];
            incumbent.consider(seed);
            if (incumbent.best && stop) return stopped;
            const double remaining = end - clock();
            const double deadline = index + 1 < seeds.size() ? clock() + remaining * .4 : end;
            solve_phase(seed, free, deadline, 1, WorkerPhaseKind::carry, name);
        }
        return status;
    }
    for (std::size_t index = 0; index < seeds.size(); ++index) {
        const auto& [name, seed] = seeds[index];
        const double remaining = end - clock();
        const double deadline = index + 1 < seeds.size() ? clock() + remaining * 0.4 : end;
        incumbent.consider(seed);
        std::vector<double> yaw;
        if (!incumbent.best || index > 0) {
            auto [carried, ran] = solve_phase(seed, free, deadline, 0.3, WorkerPhaseKind::carry, name);
            yaw = carried;
            if (ran) {
                if (incumbent.best && stop) return stopped;
                std::vector<Branches> zeros = infer(yaw);
                for (auto& row : zeros)
                    for (auto& branch : row) branch = branch == 0 ? 0 : 2;
                yaw = solve_phase(yaw, zeros, deadline, 0.35, WorkerPhaseKind::zero_events, name).first;
            }
        } else {
            yaw = seed;
        }
        for (int round = 0; round < 3; ++round) {
            std::vector<Branches> pattern;
            WorkerPhaseKind kind;
            if (incumbent.best) {
                if (stop) return stopped;
                if (polished.count(key(incumbent.best->yaw))) break;
                yaw = incumbent.best->yaw;
                pattern = incumbent.pattern();
                kind = WorkerPhaseKind::incumbent_polish;
            } else {
                pattern = infer(yaw);
                kind = WorkerPhaseKind::fixed_pattern;
            }
            auto [next, ran] = solve_phase(yaw, pattern, deadline, 1, kind, name);
            yaw = next;
            if (ran && succeeded(status) && incumbent.best && incumbent.pattern() == pattern)
                polished.insert(key(incumbent.best->yaw));
            if (!ran || succeeded(status) || ipopt_outcome(status) == IpoptOutcome::stopped) break;
        }
    }
    return status;
}

}  // namespace pkc
