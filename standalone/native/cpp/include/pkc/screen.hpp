// The interaction gate's screen on a prepared program (reachability/service.hpp): the coefficient request, the
// analysis model, its envelopes and the required-contact proof.
#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "pkc/gate.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

inline constexpr std::int64_t kProofPolicy = 5;  // the version stamped on gate proofs

// The coefficient request of a preparation.
Value coefficient_request(const Preparation& prepared);

// The analysis model of a preparation with its coefficients; an open terminal drops the goal's landing rows.
Model analysis_model(const Preparation& prepared, const Value& coefficient, bool open_terminal);
// A prepared program's analysis: `key` is the analysis key the gate derived from the preparation key.
struct GateAnalysis {
    std::string key;
    Model model;
    Value envelopes, coefficient, y;  // envelopes carry modelKey, not the model itself
};

GateAnalysis analyze_prepared(const Preparation& prepared, const Value& coefficient, bool open_terminal,
                              std::optional<std::int64_t> parent_ticks, std::string key);

// The rejection proof of the contacts the analysed program still requires, or null.
Value required_proof(const GateAnalysis& analysis, const Program& program);

}  // namespace pkc
