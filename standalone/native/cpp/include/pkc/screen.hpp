// The interaction gate's screen on a prepared program (reachability/service.hpp): the analysis model, its envelopes
// and the required-contact proof.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "pkc/envelopes.hpp"
#include "pkc/gate.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

inline constexpr std::int64_t kProofPolicy = 5;  // the version stamped on gate proofs

// The analysis model of a preparation with its coefficients; an open terminal drops the goal's landing rows.
Model analysis_model(const Preparation& prepared, const Coefficients& coefficients, bool open_terminal);
// A program's or a route's analysis: `key` is the analysis key the gate derived from the preparation key, or the
// model's context key.
struct GateAnalysis {
    std::string key;
    Model model;
    // A prepared program's carry the model key; a route's (InteractionGate::analyze_model) the model.
    Envelopes envelopes;
    Coefficients coefficients;
    std::vector<double> y;
};

GateAnalysis analyze_prepared(const Preparation& prepared, const Coefficients& coefficients, bool open_terminal,
                              std::optional<std::int64_t> parent_ticks, std::string key);

// A window of an interaction query: a tick and its Y, X or Z phase.
struct InteractionWindow {
    std::int64_t tick = 0;
    MovementPhase phase = MovementPhase::y;
};
enum class InteractionRole { required_contact, unwanted_contact, approach_prerequisite };
enum class InteractionStatus { unknown, absent, not_ruled_out };

// Whether the context's motion can touch `box` in the windows, asked in a role.
struct InteractionQuery {
    Box box{};
    InteractionRole role = InteractionRole::required_contact;
    std::optional<bool> interior;  // default: true for an unwanted contact only
    std::optional<std::int64_t> owner;  // the solid's index
    std::vector<InteractionWindow> windows;
};
enum class InteractionReason { all_scoped_phases_excluded, interaction_retained, unknown_motion_family };

// The query's verdict: absent when every window's phase is ruled out, valid only in its exact context.
struct InteractionProof {
    std::int64_t policy = 0;
    std::string id, context;
    InteractionRole role = InteractionRole::required_contact;
    bool ruled_out = false;
    InteractionStatus status = InteractionStatus::unknown;
    InteractionReason reason = InteractionReason::unknown_motion_family;
    std::vector<ReachVerdict> phases;  // each window's, at its tick and phase
    std::optional<std::int64_t> owner;
    bool interior = false;
    std::string invalidation = "exact_context_only";
};
// One interaction query against `envelopes`; `context` is the key of the envelopes' context, which the proof is valid
// in.
InteractionProof query_interaction(const InteractionQuery& query, const Envelopes& envelopes,
                                   const std::string& context);

// Why a program cannot go on: a contact it requires is unreachable (required_interaction_unreachable at an input, with
// the boxes and the reach verdict or interaction proof), its run-off cannot leave the launch support
// (launch_support_not_left at an input, with the solids), its vertical schedule fails (vertical_schedule), its choice
// does not compose (composition_rejected), or the disk relaxation is infeasible (disk_control_relaxation_infeasible,
// with the relaxation and the solve status).
struct ProgramProof {
    ProofReason reason = ProofReason::required_interaction_unreachable;
    std::optional<std::int64_t> input;
    std::optional<std::vector<Box>> boxes;
    std::optional<std::variant<ReachVerdict, InteractionProof>> proof;
    std::optional<std::vector<std::int64_t>> solids;
    std::optional<std::string> relaxation, status;
};

// The rejection proof of the contacts the analysed program still requires, if any.
std::optional<ProgramProof> required_proof(const GateAnalysis& analysis, const Program& program);

}  // namespace pkc
