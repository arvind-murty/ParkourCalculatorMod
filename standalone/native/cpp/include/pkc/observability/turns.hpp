// Compact resume-safe observations of each decision check; they never influence decisions.
#pragma once

#include <cstdint>
#include <string>

#include "pkc/program.hpp"
#include "pkc/search/dfs_state.hpp"
#include "pkc/value.hpp"

namespace pkc {

// Records one decision check's observation; `metrics` (the check's work) may be absent.
void observe(Observations& state, const GuidePlan& guides, const Program& program, std::int64_t span,
             std::int64_t start, const std::string& model, const std::string& status, const Num& elapsed,
             const std::string& kind, const std::optional<WorkSummary>& metrics, const QueryService& service);

// Replays a validated point into the ancestor's observations.
void replay(Observations& state, const GuidePlan& guides, const std::string& ancestor, std::int64_t span,
            const std::vector<Num>& point, const std::string& model);

}  // namespace pkc
