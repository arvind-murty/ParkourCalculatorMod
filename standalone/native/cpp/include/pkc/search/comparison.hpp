// Intermediate movement ordering, the comparison policy and deferral assessment, on JSON labels.
#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

inline constexpr std::int64_t kComparisonPolicyVersion = 1;  // the comparison policy version

// comparison_label(program, start=..., through=..., identity=..., mode=..., context=..., evidence=...);
// `mode` is 'ordinary' or 'turnaround'.
Value comparison_label(const Program& program, std::int64_t start, std::optional<std::int64_t> through,
                       const std::string& identity, const std::string& mode, const Object& context,
                       const Object& evidence);
Value priority_key(const Value& label);  // [T, -J, tickCost, id]
// Compares `candidate` with `peer`; `peer` and `incumbent` may be null.
Value compare_candidates(const Value& candidate, const Value& peer, const Object& context, const Value& incumbent);
// The deferral decision for `label` against its peers, with its peerChecks count; `peers` is the peer index.
Value assess(const Value& label, const Value& peers, const Object& context);
// Keeps the label in the peer index; whether its entry changed.
bool remember_peer(Value& peers, const Value& label);

}  // namespace pkc
