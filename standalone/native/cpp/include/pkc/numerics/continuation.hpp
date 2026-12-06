// The worker's phase schedule.
#pragma once

#include <functional>
#include <string>
#include <utility>

#include "pkc/numerics/model.hpp"
#include "pkc/numerics/result.hpp"

namespace pkc {

using Phase = std::function<std::pair<std::vector<double>, std::string>(
    const Problem& problem, const std::vector<double>& yaw, const std::vector<Branches>& pattern, double seconds,
    bool stop, const std::function<bool(const std::vector<double>&)>& on_candidate, WorkerPhaseKind kind,
    WorkerSeed seed)>;

// Infer the replay's inertia pattern; emit improving facings and return the last IPOPT status.
std::string run(const Problem& problem, const Phase& phase,
                const std::function<std::vector<Branches>(const std::vector<double>&)>& infer,
                const std::function<void(const std::vector<double>&)>& emit, const std::function<double()>& clock);

}  // namespace pkc
