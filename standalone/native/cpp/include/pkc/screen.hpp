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

// The analysis model of a preparation with its coefficients.
Model analysis_model(const Preparation& prepared, const Coefficients& coefficients);
// A program's analysis: `key` is the analysis key the gate derived from the preparation key, or for the transfer
// bound's open analysis the model's context key.
struct GateAnalysis {
    std::string key;
    Envelopes envelopes;  // carrying their model, which the solve's conditioned rebuilds and encounters read
    Coefficients coefficients;
    std::vector<double> y;
};

GateAnalysis analyze_prepared(const Preparation& prepared, const Coefficients& coefficients,
                              std::optional<std::int64_t> parent_ticks, std::string key);

// A window of an interaction query: a tick and its Y, X or Z phase.
struct InteractionWindow {
    std::int64_t tick = 0;
    MovementPhase phase = MovementPhase::y;
};
enum class InteractionRole { required_contact, unwanted_contact, approach_prerequisite };
enum class InteractionStatus { unknown, absent, not_ruled_out };

// Whether the context's motion can touch a collision `box`, or a cover `rectangle` of a `face` of the table (its
// player-space contact `region`), in the windows, asked in a role.
struct InteractionQuery {
    std::optional<Box> box;
    std::optional<std::string> face;
    std::optional<Rect> rectangle;
    std::optional<Box> region;
    InteractionRole role = InteractionRole::required_contact;
    std::optional<bool> interior;  // default: true for an unwanted contact only
    std::optional<std::int64_t> owner;  // the solid's index
    std::vector<InteractionWindow> windows;
};
enum class InteractionReason { all_scoped_phases_excluded, interaction_retained, unknown_motion_family };

// The query's verdict: absent when every window's phase is ruled out, valid only in its exact context.
struct InteractionProof {
    std::int64_t policy = 0;
    std::string context;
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
// The id a record cites the query's proof by: a digest, so built only for a proof that is cited.
std::string interaction_proof_id(const InteractionQuery& query, const std::string& context);

// Why a program cannot go on: a contact it requires is unreachable (required_interaction_unreachable at an input, with
// its face, or its boxes for ladder geometry, and the reach verdict or interaction proof), its run-off cannot leave the
// launch face (launch_support_not_left at an input, with the face), its vertical schedule fails (vertical_schedule),
// or the disk relaxation is infeasible (disk_control_relaxation_infeasible, with the relaxation and the solve status).
struct ProgramProof {
    ProofReason reason = ProofReason::required_interaction_unreachable;
    std::optional<std::int64_t> input;
    std::optional<std::string> face;
    std::optional<std::vector<Box>> boxes;
    std::optional<std::variant<ReachVerdict, InteractionProof>> proof;
    std::optional<std::string> relaxation, status;
};

// The rejection proof of the contacts the analysed program still requires, if any. Each event's face is checked by its
// cover rectangles' contact regions: only those holding the program's rectangle there (a contact's, or a case's
// position after), all of them for an event without one (a corner case); an event without a face of the table (ladder
// geometry) by its boxes.
std::optional<ProgramProof> required_proof(const GateAnalysis& analysis, const Program& program,
                                           const SceneGeometry& geometry);

}  // namespace pkc
