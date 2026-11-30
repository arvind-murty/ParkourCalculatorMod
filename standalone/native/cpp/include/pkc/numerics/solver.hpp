// One IPOPT solve in a pkc_numerics_worker process over its JSON-lines protocol, the
// request's own seed and every returned candidate checked by the scalar validator.
#pragma once

#include <functional>
#include <optional>
#include <string>

#include "pkc/value.hpp"

namespace pkc {

// Solves `request` with the IPOPT worker at `worker`; an empty `cancelled` never cancels and on_incumbent may be empty.
// A malformed request throws std::invalid_argument.
Value solve_numerical(const Value& request, std::optional<double> seconds, std::optional<bool> stop_on_feasible,
                      const std::string& worker, const std::function<bool()>& cancelled,
                      const std::function<void(const Value& candidate)>& on_incumbent);

}  // namespace pkc
