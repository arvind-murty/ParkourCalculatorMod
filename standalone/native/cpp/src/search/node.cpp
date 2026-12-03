// One movement type of an expansion that is not an ordinary decision's: the per-proposal loop with the DFS's screen,
// eligibility, time, hard and run bounds and configuration.
#include "pkc/search/node.hpp"
#include "node_internal.hpp"

#include <algorithm>
#include <cmath>

#include "../program_records.hpp"
#include "../screen_records.hpp"
#include "anchors/guide_records.hpp"
#include "comparison_records.hpp"
#include "exclusion_records.hpp"
#include "../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/movement/cases.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/reachability/viability.hpp"
#include "pkc/search/bounds/remaining.hpp"
#include "pkc/search/frontier.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/feasibility.hpp"
#include "pkc/search/goals.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

// Whether a program's restoredRun note names this frame: a restored run is never bounded again in its frame.
bool restored_here(const Program& p, std::int64_t frame_id) {
    return p.notes.restored_run && p.notes.restored_run->frame == frame_id;
}

Nullable<std::string> present(const std::optional<Nullable<std::string>>& v) {
    return v.value_or(Nullable<std::string>{});
}

// An advantageous entry's key: the canonical [kind, name] list text, name null when absent.
std::string entry_key(const std::string& kind, const std::optional<std::string>& name) {
    return "[" + json_quote(kind) + ", " + (name ? json_quote(*name) : "null") + "]";
}

bool key_kind_is(const AdvantageousEntry& entry, std::string_view expected) {
    const std::string& k = entry.key;
    const std::size_t i = k.find('"');
    if (i == std::string::npos || k.size() <= i + 1 + expected.size()) return false;
    return k.compare(i + 1, expected.size(), expected) == 0 && k[i + 1 + expected.size()] == '"';
}

bool supported_by(const Program& p, const std::vector<std::string>& names) {
    return p.terminal_support.value &&
           std::find(names.begin(), names.end(), *p.terminal_support.value) != names.end();
}

std::string pair_key(const NodeFrame& f, std::int64_t k) {
    const std::vector<std::string>& names = f.guide_plan.anchors;
    return names.at(static_cast<std::size_t>(k)) + "→" + names.at(static_cast<std::size_t>(k + 1));
}

bool latched(const NodeFrame& f, std::int64_t k) { return f.hard_latches.count(pair_key(f, k)) > 0; }

ExclusionProof incumbent_proof(const ComparisonDecision& decision, std::int64_t T,
                               std::optional<RemainingBound> bound = std::nullopt) {
    ExclusionProof proof;
    proof.reason = decision.reason.value();
    proof.elapsed_inputs = T;
    proof.incumbent_tick = decision.incumbent_T.value();
    proof.remaining_bound = std::move(bound);
    return proof;
}

bool entry_possible(const Profile& profile, const std::array<double, 4>& bounds) {
    double x[2] = {bounds[0], bounds[1]}, z[2] = {bounds[2], bounds[3]};
    auto apply = [&](ConstraintMode mode, Comparison cmp, double rhs) {
        double* interval = mode == ConstraintMode::x ? x : z;
        if (cmp == Comparison::greater_equal || cmp == Comparison::equal) interval[0] = std::max(interval[0], rhs);
        if (cmp == Comparison::less_equal || cmp == Comparison::equal) interval[1] = std::min(interval[1], rhs);
    };
    for (const auto& r : profile.position_constraints)
        if (r.t1 == 0) apply(r.mode, r.cmp, r.rhs.value);
    for (const auto& e : profile.contact_events) {
        if (!e.regions || e.regions->empty()) continue;
        const std::int64_t offset =
            e.offset + (e.axis == Axis::z || (e.axis == Axis::y && e.role == ContactRole::step));
        if (offset != 0) continue;
        for (const ConstraintRow& r :
             finite_rows(e.axis == Axis::x ? 0 : e.axis == Axis::y ? 1 : 2, bounding_region(*e.regions), offset))
            apply(r.mode, r.cmp, r.rhs.value);
    }
    return x[0] <= x[1] && z[0] <= z[1];
}

}  // namespace

std::string NodeSearch::candidate_key(const Program& program) const {
    Program physical = program;
    physical.repair_state.reset();
    return digest(text(program_search_key(physical)));
}

std::optional<ExclusionProof> NodeSearch::time_bound(const Program& program) const {
    const NodeFrame& f = frame;
    if (!f.incumbent) return std::nullopt;
    ComparisonLabel label;
    label.T = program.profile.duration;
    ComparisonDecision decision = compare_candidates(label, nullptr, ComparisonContext{}, f.incumbent);
    if (decision.action == ComparisonAction::exclude_bound) return incumbent_proof(decision, label.T);
    const std::int64_t span = std::min(anchors->audit(program, f.anchors).reached, f.group_end);
    const RemainingBound bound = remaining_bound(f.guide_plan, span, program, f.motion, f.transfers, f.hard_latches);
    label.remaining_finish_bound = RemainingFinishBound{bound.remaining_ticks, bound.proof_ids};
    decision = compare_candidates(label, nullptr, ComparisonContext{}, f.incumbent);
    if (decision.action == ComparisonAction::exclude_bound) return incumbent_proof(decision, label.T, bound);
    return std::nullopt;
}

std::optional<ExclusionProof> NodeSearch::hard_bound(const Program& program) const {
    const NodeFrame& f = frame;
    const std::int64_t first = f.anchor_index, last = f.group_end;
    bool any = false;
    for (std::int64_t k = first; k <= last; ++k) any = any || latched(f, k);
    if (!any) return std::nullopt;
    const Audit arrivals = anchors->audit(program, f.anchors);
    const bool completed = supported_by(program, f.goal_blocks);
    const std::vector<std::string>& names = f.guide_plan.anchors;
    for (std::int64_t k = first; k <= std::min(arrivals.reached, last); ++k) {
        if (!latched(f, k)) continue;
        const std::int64_t start = k == first ? f.span_start : arrivals.ticks.at(k - 1);
        TransferStructure transfer =
            anchors->transfer_structure(program, start, names[static_cast<std::size_t>(k)],
                                        names[static_cast<std::size_t>(k + 1)],
                                        k == last ? completed : k < arrivals.reached, k < last);
        if (!transfer.valid) {
            ExclusionProof proof;
            proof.reason = ExclusionReason::global_single_jump_latch;
            proof.span = pair_key(f, k);
            proof.revision = f.latch_revision;
            proof.transfer = std::move(transfer);
            return proof;
        }
    }
    return std::nullopt;
}

std::optional<ExclusionProof> NodeSearch::run_bound(Program& program, NodeEffects& effects) const {
    const NodeFrame& f = frame;
    if (!f.minimum_run_pruning) return std::nullopt;
    if (restored_here(program, f.frame_id)) return std::nullopt;
    bool hard_latched = true;
    for (std::int64_t k = f.anchor_index; k <= f.group_end; ++k) hard_latched = hard_latched && latched(f, k);
    if (!hard_latched || !supported_by(program, f.goal_blocks)) return std::nullopt;
    ComparisonContext context{ComparisonBackend::automatic_anchor, true, true, {}};
    if (f.comparison_context_set) context.id.value = f.comparison_context_id;
    // the tick label, which sets the frame's comparisonContextId on first use
    effects.comparison_context_used = true;
    f.comparison_context_set = true;
    const bool complete = supported_by(program, f.goal_blocks) && program.profile.grounded.back();
    const std::string identity = candidate_key(program);
    const bool turnaround = program.notes.priority_turnaround.value_or(false);
    ComparisonLabel label = comparison_label(
        program, f.span_start, std::nullopt, identity,
        turnaround ? ComparisonMode::turnaround : ComparisonMode::ordinary);
    label.comparison_context = f.comparison_context_id;
    label.basis = complete ? ComparisonBasis::anchor_arrival : ComparisonBasis::open_prefix;
    label.scope = Nullable<ScopeRequest>{program.solve_scope};
    label.milestone = f.goal_block;
    label.landing_phase = program.profile.landing_phase;
    label.validated = false;
    const SearchNotes::ComparisonCacheToken token{f.frame_id, f.tick_peer_revision, f.latch_revision, label.id,
                                                  std::string(codec::enum_name(label.mode))};
    SearchNotes& notes = program.notes;
    if (notes.comparison_cache_token == token && notes.comparison_decision) {
        ++effects.cache_hits;
    } else {
        ComparisonDecision assessed = assess(label, f.tick_peers, context);
        ++effects.assessments;
        effects.peer_checks += assessed.peer_checks.value_or(0);
        notes.comparison_cache_token = token;
        notes.comparison_decision = std::make_shared<const ComparisonDecision>(std::move(assessed));
    }
    const ComparisonDecision& decision = *notes.comparison_decision;
    effects.comparison_decisions.emplace_back(std::to_string(f.frame_id) + ":" + label.id, decision);
    if (decision.action != ComparisonAction::defer_preparation) return std::nullopt;
    ExclusionProof proof;
    proof.reason = ExclusionReason::higher_ticks_without_structural_advantage;
    proof.heuristic = true;
    proof.comparison = decision;
    reserve(program, proof, effects);
    return proof;
}

void NodeSearch::reserve(const Program& program, const ExclusionProof& proof, NodeEffects& effects) const {
    const NodeFrame& f = frame;
    const std::string identity = candidate_key(program);
    if (frame.excluded_runs.count(identity)) return;
    frame.excluded_runs.insert(identity);
    // At the node that reserved it: a linked program's own decision node, else (a proposal screened before it was
    // linked) the node being expanded, else the frame start.
    const Nullable<std::string> decision = program.notes.decision_node.value_or(f.expanding_node);
    const std::optional<bool>& turnaround = program.notes.priority_turnaround;
    MinimumRunExclusion reserved;
    reserved.frame = f.frame_id;
    reserved.candidate = identity;
    reserved.proof = proof;
    reserved.program = program;
    reserved.span = f.anchor_index;
    reserved.decision = decision.value && !decision.value->empty() ? *decision.value : kFrameStart;
    reserved.is_turnaround = turnaround.value_or(false);
    reserved.latch_revision = f.latch_revision;
    effects.minimum_run_exclusions.push_back(std::move(reserved));
}

std::optional<ExclusionProof> NodeSearch::reserve_slower(Program& program, NodeEffects& effects) const {
    // In the final frame a node already as slow as the best finish cannot beat it: it is a reserve until that finish
    // fails its frame-end re-solve (user, 2026-11-24).
    const NodeFrame& f = frame;
    if (restored_here(program, f.frame_id)) return std::nullopt;
    if (!f.frame_best || program.profile.duration < *f.frame_best) return std::nullopt;
    ExclusionProof proof;
    proof.reason = ExclusionReason::frame_best_reached;
    proof.elapsed_inputs = program.profile.duration;
    proof.frame_best_tick = *f.frame_best;
    reserve(program, proof, effects);
    return proof;
}

bool NodeSearch::eligible(Program& program, NodeEffects& effects) const { return !ineligibility(program, effects); }

std::optional<ExclusionProof> NodeSearch::ineligibility(Program& program, NodeEffects& effects) const {
    if (std::optional<ExclusionProof> proof = time_bound(program)) {
        effects.time_bound_exclusions.push_back({candidate_key(program), *proof});
        return proof;
    }
    if (std::optional<ExclusionProof> latch = hard_bound(program)) return latch;
    if (std::optional<ExclusionProof> slower = reserve_slower(program, effects)) return slower;
    if (std::optional<ExclusionProof> run = run_bound(program, effects)) return run;
    return refusal(program);
}

bool program_allowed(const AnchorScene& scene, const std::vector<std::string>& anchors, std::int64_t group_end,
                     std::int64_t anchor_index, const std::string& task_block, const Program& program) {
    const std::string target = group_end < static_cast<std::int64_t>(anchors.size())
                                   ? anchors[group_end]
                                   : task_block;
    const bool landed = program.terminal_support.value && scene.owner(*program.terminal_support.value) == scene.owner(target);
    const std::int64_t reached = landed ? std::min<std::int64_t>(group_end + 1, anchors.size()) : anchor_index;
    return !scene.audit(program, anchors, reached).reason;
}

std::function<bool(const std::string&)> feet_allowed_fn(const AnchorScene& scene, const std::vector<std::string>& anchors,
                                                        std::int64_t group_end, const std::string& task_block,
                                                        const Program& program) {
    std::set<std::string> excluded;
    for (const auto& d : scene.visit_state(program).departed) excluded.insert(d);
    for (std::size_t a = group_end + 1; a < anchors.size(); ++a) excluded.insert(scene.owner(anchors[a]));
    if (group_end < static_cast<std::int64_t>(anchors.size())) excluded.insert(scene.owner(task_block));
    return [excluded](const std::string& name) { return !excluded.count(name); };
}

SameFaceFit same_face_fit(const std::vector<Num>& point, const std::vector<Num>& velocity,
                          const std::array<double, 2>& leg, const std::vector<Region>& regions,
                          const std::vector<Num>& magnitudes, const std::vector<Num>& frictions) {
    const auto [dx, dz] = leg;
    const std::array<double, 2> u = leg_class(dx, dz).heading;
    const double px = point[0].value, pz = point[1].value;
    double room = -INFINITY;
    for (const Region& r : regions)
        for (double x : {r[0].value, r[2].value})
            for (double z : {r[1].value, r[3].value}) room = std::max(room, (x - px) * u[0] + (z - pz) * u[1]);
    double speed = velocity[0].value * dx + velocity[1].value * dz, radius = 0.;
    for (std::size_t t = 0; t < magnitudes.size(); ++t) {
        const double move = speed + magnitudes[t].value + 0.;  // travel_radii
        radius += move;
        speed = frictions[t].value * move;
    }
    return {flt(room), flt(radius), room > kSameFaceFitFactor * radius};
}

bool NodeSearch::admitted(const Program& program) const { return !refusal(program); }

std::optional<ExclusionProof> NodeSearch::refusal(const Program& program) const {
    std::optional<ExclusionReason> reason = caps_refusal(frame.caps, program);
    if (!reason && !program_allowed(*anchors, frame.anchors, frame.group_end, frame.anchor_index, frame.task_block,
                                    program))
        reason = ExclusionReason::stage_policy;
    if (!reason) return std::nullopt;
    ExclusionProof proof;
    proof.reason = *reason;
    return proof;
}

std::optional<ScreenProof> NodeSearch::screen(Program& program, NodeEffects& effects) const {
    if (screen_fn) return screen_fn(program, effects);
    const NodeFrame& f = frame;
    std::optional<Program> projected;
    if (program.notes.owned_endpoint != program.profile.duration) {
        for (const auto& block : f.goal_blocks)
            for (auto& prefix : landing_prefixes(f.scene, program, block, false))
                if (!projected || prefix.program.profile.duration < projected->profile.duration)
                    projected = std::move(prefix.program);
    }
    Program& bounded = projected ? *projected : program;
    std::optional<ExclusionProof> bound = time_bound(bounded);
    if (!bound) bound = hard_bound(bounded);
    if (!bound) bound = reserve_slower(bounded, effects);
    if (!bound) bound = run_bound(bounded, effects);
    if (bound) return *bound;
    std::vector<std::string> required;
    if (f.goal_kind == GoalKind::landing && !supported_by(bounded, f.goal_blocks)) required.push_back(f.goal_block);
    Viability viability = prefix_viability(f.scene, bounded, required, f.max_inputs, f.types);
    ++effects.viability_checked;
    if (viability.dead) {
        ++effects.viability_excluded;
        return viability;
    }
    auto shared = std::make_shared<const Program>(program);
    auto [proof, selection] =
        gate->check_program(shared, anchors->program_objective(program, f.guide_plan, f.anchors));
    if (selection) {
        std::vector<WalkOff> walk_offs = program.walk_offs.value_or(std::vector<WalkOff>{});
        walk_offs.push_back(std::move(*selection));
        program.walk_offs = std::move(walk_offs);
    }
    if (proof) return *proof;
    return std::nullopt;
}

namespace {

std::vector<MovementChoice> choices_of(const NodeSearch& search, MovementType kind, const GenerationContext& context) {
    return search.choices_fn ? search.choices_fn(kind, context) : generate_choices(kind, context);
}

// The generator context of an expansion: `program` is the context's program, `decision` the decision expanding.
GenerationContext expansion_context(const NodeSearch& search, const std::shared_ptr<const Program>& program,
                                    const Program& decision, std::int64_t settings_max_inputs, bool run_ticks,
                                    const std::function<void()>& budget) {
    const NodeFrame& f = search.frame;
    GenerationContext context;
    context.program = program;
    context.state = boundary_state(*program);
    context.max_inputs = settings_max_inputs - program->profile.duration;
    context.threshold = Num{0., false};
    context.run_tick_choices = run_ticks;
    context.gate = search.gate;
    context.check_budget = budget;
    context.frame_id = f.frame_id;
    context.decision_point = decision.notes.decision_point;
    context.region_items = true;
    if (auto launch = search.anchors->launch(*program)) context.launch_face = launch->second;
    context.feet_allowed_fn = feet_allowed_fn(*search.anchors, f.anchors, f.group_end, f.task_block, *program);
    if (!decision.notes.decision_turnaround.value_or(false)) {
        const std::int64_t k = std::min(search.anchors->audit(decision, f.anchors).reached, f.group_end);
        const std::vector<GuidePoint>& points = f.guide_plan.points;
        if (k + 1 < static_cast<std::int64_t>(points.size())) {
            const GuidePoint &a = points[static_cast<std::size_t>(k)], &b = points[static_cast<std::size_t>(k + 1)];
            const double dx = b[0].value - a[0].value, dz = b[2].value - a[2].value;
            const double length = std::hypot(dx, dz);
            if (length > 1e-12) {
                const std::vector<Num>& point = decision.notes.decision_point.value();
                context.forward = Forward{{point.at(0).value, point.at(1).value},
                                          leg_class(dx / length, dz / length).allowed, f.turnaround_margin};
            }
        }
    }
    return context;
}

FrontierExclusion exclusion(const Program& program, ScreenProof proof, std::optional<ExclusionScope> scope) {
    return {digest(text(program_physics_key(program))), program.profile.duration, scope, std::move(proof)};
}

struct Composed {  // a propose_choices proposal
    std::optional<Program> full, owned;
    bool projected = false;
};

Composed compose(const NodeSearch& search, const Program& parent, const MovementChoice& choice,
                 const std::vector<std::string>& supports, std::int64_t settings_max_inputs) {
    Composed out;
    out.full = append_choice(parent, choice, settings_max_inputs);
    if (!out.full) return out;
    const SearchNotes& from = parent.notes;
    SearchNotes& notes = out.full->notes;
    if (from.decision_point) notes.decision_point = from.decision_point;
    if (from.decision_velocity) notes.decision_velocity = from.decision_velocity;
    if (from.decision_point_source) notes.decision_point_source = from.decision_point_source;
    if (from.decision_point_tick) notes.decision_point_tick = from.decision_point_tick;
    if (from.decision_turnaround) notes.decision_turnaround = from.decision_turnaround;
    if (from.restored_run) notes.restored_run = from.restored_run;
    notes.priority_turnaround = from.decision_turnaround.value_or(false);
    std::optional<LandingPrefix> best;  // the owned projection: the arrival with the least (duration, terminalSupport)
    for (const auto& block : supports)
        for (auto& prefix : landing_prefixes(search.frame.scene, *out.full, block, true))
            if (!best || std::make_pair(prefix.program.profile.duration, *prefix.program.terminal_support.value) <
                             std::make_pair(best->program.profile.duration, *best->program.terminal_support.value))
                best = std::move(prefix);
    if (!best) {
        out.owned = out.full;
    } else if (best->reused) {
        out.full->notes.owned_endpoint = best->program.profile.duration;
        out.owned = out.full;
    } else {
        best->program.notes.owned_endpoint = best->program.profile.duration;
        out.owned = std::move(best->program);
        out.projected = true;
    }
    return out;
}

enum class CheckedOutcome { screened, rejected, seen, accepted };

const char* checked_name(CheckedOutcome outcome) {
    switch (outcome) {
    case CheckedOutcome::screened: return "screened";
    case CheckedOutcome::rejected: return "rejected";
    case CheckedOutcome::seen: return "seen";
    case CheckedOutcome::accepted: return "accepted";
    }
    return "accepted";
}

ProposalOutcome proposal_outcome(CheckedOutcome outcome, bool held = false) {
    switch (outcome) {
    case CheckedOutcome::screened: return ProposalOutcome::screened;
    case CheckedOutcome::rejected: return ProposalOutcome::rejected;
    case CheckedOutcome::seen: return ProposalOutcome::seen;
    case CheckedOutcome::accepted: return held ? ProposalOutcome::held : ProposalOutcome::queued;
    }
    return ProposalOutcome::queued;
}

struct Checked {  // check_child: both screens and acceptance, without frontier state
    CheckedOutcome outcome = CheckedOutcome::accepted;
    std::vector<FrontierExclusion> exclusions;
    std::int64_t screened = 0, policy_rejections = 0;
    // For the search records: the screen's or eligibility's proof (an invalid proposal's reason), and the candidate id
    // of a program the check reserved (it may be the projected arrival).
    std::optional<ScreenProof> proof;
    std::optional<std::string> reserve;
};

Checked check(const NodeSearch& search, Composed& proposal, const std::array<double, 4>& initial_bounds,
              const std::set<std::string>& seen, const std::set<std::string>* queued, NodeEffects& effects) {
    Checked out;
    const std::size_t reserved = effects.minimum_run_exclusions.size();
    const auto note_reserve = [&] {
        if (effects.minimum_run_exclusions.size() > reserved)
            out.reserve = effects.minimum_run_exclusions.back().candidate;
    };
    if (proposal.owned) {  // assess_proposal
        std::optional<ScreenProof> proof = search.screen(*proposal.owned, effects);
        if (!proof && proposal.projected && !search.screen_fn) {
            std::optional<ProgramProof> full_proof =
                search.gate->check_program(std::make_shared<const Program>(*proposal.full), std::nullopt).first;
            if (full_proof)
                out.exclusions.push_back(
                    exclusion(*proposal.full, std::move(*full_proof), ExclusionScope::unused_extension));
        }
        if (proof) {
            out.screened = 1;
            out.exclusions.push_back(exclusion(*proposal.owned, *proof, ExclusionScope::owned_proposal));
            out.outcome = CheckedOutcome::screened;
            out.proof = std::move(proof);
            note_reserve();
            return out;
        }
    }
    if (!proposal.owned || !entry_possible(proposal.owned->profile, initial_bounds)) {
        out.outcome = CheckedOutcome::rejected;
        out.proof = ProgramProof{proposal.owned ? "entry_impossible" : "no_program"};
    } else if (std::optional<ExclusionProof> refused = search.ineligibility(*proposal.owned, effects)) {
        out.policy_rejections = 1;
        out.exclusions.push_back({digest(text(program_search_key(*proposal.owned))), proposal.owned->profile.duration,
                                  std::nullopt, ProgramProof{"search_policy"}});
        out.outcome = CheckedOutcome::rejected;
        out.proof = std::move(*refused);
    } else {
        const std::string key = program_search_key(*proposal.owned);
        out.outcome = seen.count(key) || (queued && queued->count(key)) ? CheckedOutcome::seen
                                                                        : CheckedOutcome::accepted;
    }
    note_reserve();
    return out;
}

// A checked proposal's fate at generation; an accepted one's is refined by where it goes (queued, held, a run base).
SearchEventKind checked_fate(const Checked& checked) {
    if (checked.outcome == CheckedOutcome::rejected)
        return checked.policy_rejections ? SearchEventKind::policy_rejected : SearchEventKind::invalid;
    if (checked.outcome == CheckedOutcome::seen) return SearchEventKind::duplicate;
    return checked.outcome == CheckedOutcome::screened ? SearchEventKind::screened : SearchEventKind::accepted;
}

// Whether the choice is a held side variant (queue_child holds it behind the forward sides).
bool held_side(const MovementChoice& choice) {
    return choice.side_variant && !choice.side_variant->forward;
}

// The search-records candidate event of a checked proposal: `program` is the checked program (the linked child once
// accepted), `parent` the program the move is composed onto (a minimum-run base for those moves).
CandidateEvent candidate_event(const NodeSearch& search, const Program& parent, const MovementChoice& choice,
                      const Composed& proposal, const Program* program, const Checked& checked,
                      CandidateRule rule, SearchEventKind fate) {
    CandidateEvent event;
    for (const CaseEvent& e : choice.profile.case_events) event.movement.cases.push_back(e.movement_case);
    std::size_t run = 0;
    while (run < choice.profile.jump.size() && !choice.profile.jump[run]) ++run;
    const auto node = [](const Program& p) {
        return p.notes.decision_node.value_or(Nullable<std::string>{});
    };
    event.frame = search.frame.frame_id;
    event.parent_node = node(parent).value.value_or(kFrameStart);
    event.parent_ticks = parent.profile.duration;
    event.rule = std::move(rule);
    event.movement.type = choice.unit.type;
    event.movement.ticks = choice.profile.duration;
    event.movement.run_ticks = static_cast<std::int64_t>(run);
    event.movement.jump = run < choice.profile.jump.size();
    event.movement.support = parent.terminal_support;
    if (choice.side_variant) event.movement.side.value = choice.side_variant->side;
    if (program) {
        event.candidate.value = search.candidate_key(*program);
        event.physics_id.value = digest(text(program_physics_key(*program)));
        event.node = node(*program);
        event.movement.target = program->terminal_support;
        event.move_key.value = move_key(parent, *program);
    }
    event.fate = fate;
    event.proof = checked.proof;
    event.reserve = checked.reserve;
    for (const FrontierExclusion& e : checked.exclusions)
        if (e.scope == ExclusionScope::unused_extension) event.unused_extension_proof = e.proof;
    if (proposal.projected && proposal.full) event.full_move_key = move_key(parent, *proposal.full);
    return event;
}

std::optional<std::string> terminal_face(const NodeSearch& search, const Program& p) {
    if (!p.terminal_support.value) return std::nullopt;
    return search.anchors->support_face(*p.terminal_support.value);
}

// The merged top faces a grounded program stands on at its feet.
std::vector<FaceOption> program_faces(const NodeSearch& search, const Program& program) {
    std::vector<FaceOption> out;
    const auto found = search.anchors->launch(program);
    if (!found) return out;
    for (const auto& o : search.gate->top_faces())
        if (o.plane.value == program.profile.position.back().value &&
            face_name(o, search.gate->owners()) == found->second)
            out.push_back(o);
    return out;
}

std::optional<FaceOption> launch_face(const NodeSearch& search, const Program& decision) {
    const std::vector<Num>& point = decision.notes.decision_point.value();
    const double x = point.at(0).value, z = point.at(1).value;
    std::optional<FaceOption> best;
    double best_key = INFINITY;
    for (auto& o : program_faces(search, decision)) {
        double key = INFINITY;
        for (const Region& r : o.regions)
            key = std::min(key, std::hypot(std::max({r[0].value - x, 0., x - r[2].value}),
                                             std::max({r[1].value - z, 0., z - r[3].value})));
        if (!best || key < best_key) {
            best = o;
            best_key = key;
        }
    }
    return best;
}

// landings_of(child, decision): {face: program} of an accepted child's earliest landing on each face, in order found.
// A grounded child's is its own; an airborne one's are its own proposals' (screened, effects into `effects`).
std::vector<std::pair<std::optional<std::string>, Program>> landings_of(
    const NodeSearch& search, const Program& child, const Program& decision, const std::vector<std::string>& supports,
    std::int64_t settings_max_inputs, const std::array<double, 4>& initial_bounds, const std::set<std::string>& seen,
    const std::set<std::string>* queued, NodeEffects& effects, const std::function<void()>& budget) {
    std::vector<std::pair<std::optional<std::string>, Program>> landings;
    if (child.profile.grounded.back()) {
        landings.emplace_back(terminal_face(search, child), child);
        return landings;
    }
    auto shared = std::make_shared<const Program>(child);
    const GenerationContext inner = expansion_context(search, shared, decision, settings_max_inputs, true, budget);
    std::vector<Composed> proposed;
    for (const auto& type : search.frame.types)
        for (const auto& choice : choices_of(search, type, inner)) {
            Composed c = compose(search, child, choice, supports, settings_max_inputs);
            if (c.owned && c.owned->profile.grounded.back()) proposed.push_back(std::move(c));
        }
    std::stable_sort(proposed.begin(), proposed.end(), [](const Composed& a, const Composed& b) {
        return a.owned->profile.duration < b.owned->profile.duration;
    });
    for (auto& c : proposed) {
        const auto face = terminal_face(search, *c.owned);
        if (std::any_of(landings.begin(), landings.end(), [&](const auto& l) { return l.first == face; })) continue;
        const Checked landing = check(search, c, initial_bounds, seen, queued, effects);
        if ((landing.outcome == CheckedOutcome::accepted || landing.outcome == CheckedOutcome::seen) &&
            c.owned->profile.grounded.back()) {
            const auto landed_face = terminal_face(search, *c.owned);
            if (std::none_of(landings.begin(), landings.end(), [&](const auto& l) { return l.first == landed_face; }))
                landings.emplace_back(landed_face, std::move(*c.owned));
        }
    }
    return landings;
}

// Links the child to its decision: its decision fields (set only when absent).
void link(const NodeSearch& search, const Program& parent, bool meaningful, Program& child, bool complete) {
    const SearchNotes& from = parent.notes;
    SearchNotes& notes = child.notes;
    // An absent parent note reads as null, as get_or_null does.
    if (!notes.decision_depth) notes.decision_depth = from.decision_depth.value_or(0) + (meaningful ? 1 : 0);
    if (!notes.last_solved_depth) notes.last_solved_depth = from.last_solved_depth.value_or(0);
    if (!notes.decision_parent) notes.decision_parent = present(meaningful ? from.decision_node : from.decision_parent);
    if (!notes.decision_node)
        notes.decision_node = meaningful ? Nullable<std::string>{node_identity(child, search.frame.policy_context)}
                                         : present(from.decision_node);
    if (meaningful && !complete) notes.needs_node_solve = true;
}

}  // namespace

Expansion expand_type(const NodeSearch& search, const Program& parent_program, MovementType kind, std::int64_t cursor,
                      const std::vector<std::string>& stop_supports, const std::array<double, 4>& initial_bounds,
                      std::int64_t settings_max_inputs, std::int64_t choices_per_type, bool ready, bool ordinary,
                      std::set<std::string> seen, const std::function<void()>& budget) {
    const NodeFrame& f = search.frame;
    auto parent = std::make_shared<const Program>(parent_program);
    const GenerationContext context = expansion_context(search, parent, *parent, settings_max_inputs, !ordinary, budget);
    const std::vector<MovementChoice> choices = choices_of(search, kind, context);
    const std::vector<std::string> supports =
        stop_supports.empty() ? std::vector<std::string>{f.scene.goal_block} : stop_supports;
    auto complete = [&](const Program& p) {
        return p.profile.grounded.back() && supported_by(p, supports) && p.profile.duration > 0;
    };
    const std::string next_owner = ordinary ? search.anchors->next_anchor(*parent, f.anchors, f.task_block) : std::string();
    auto target_keys = [&](const Program& child) {
        std::vector<std::string> keys;
        for (const auto& [kind_name, name] : search.anchors->advantageous_targets(*parent, child, next_owner))
            keys.push_back(entry_key(kind_name, name));
        return keys;
    };
    const std::optional<std::string> own_face = terminal_face(search, *parent);
    Expansion expansion;
    std::vector<ProposalRecord>& records = expansion.records;
    auto emits = [&](std::int64_t ordinal) { return ready && (ordinal + 1) % choices_per_type == 0; };
    for (std::size_t ordinal = 0; ordinal < choices.size(); ++ordinal) {
        budget();
        if (static_cast<std::int64_t>(ordinal) < cursor) continue;
        ProposalRecord record;
        record.ordinal = static_cast<std::int64_t>(ordinal);
        Composed proposal = compose(search, *parent, choices[ordinal], supports, settings_max_inputs);
        const Checked checked = check(search, proposal, initial_bounds, seen, nullptr, record.effects);
        record.exclusions = checked.exclusions;
        record.screened = checked.screened;
        record.policy_rejections = checked.policy_rejections;
        record.outcome = proposal_outcome(checked.outcome);
        if (checked.outcome == CheckedOutcome::accepted) {
            Program child = std::move(*proposal.owned);
            // Found before any frontier state changes (landings_of and the same-face fit).
            std::vector<std::pair<std::optional<std::string>, std::int64_t>> landed;  // face, ticks after the decision
            Nullable<SameFaceFit> fit;
            const bool grounded = child.profile.grounded.back();
            std::vector<std::string> targets;
            bool lands = false;
            if (ordinary) {
                targets = target_keys(child);
                lands = grounded || !targets.empty();  // grounded or lands_later
            }
            if (ordinary && lands) {
                const std::int64_t start = parent->profile.duration;
                const auto landings = landings_of(search, child, *parent, supports, settings_max_inputs, initial_bounds,
                                                  seen, nullptr, record.effects, budget);
                for (const auto& [face, landing] : landings)
                    landed.emplace_back(face, landing.profile.duration - start);
                // A jump landing back on its launch face waits unless it naturally fits there (O11).
                const auto launch = landings.empty() || !child.profile.jump.at(start) ? std::nullopt : launch_face(search, *parent);
                bool back = launch.has_value();
                for (const auto& [_, landing] : landings) {
                    if (!back) break;
                    const auto faces = program_faces(search, landing);
                    back = faces.size() == 1 && faces[0].surface == launch->surface;
                }
                if (back) {
                    std::size_t first = 0;
                    for (std::size_t i = 1; i < landings.size(); ++i)
                        if (landings[i].second.profile.duration < landings[first].second.profile.duration) first = i;
                    const Program& landing = landings[first].second;
                    // the same-face fit: null without a guide leg or a physics model.
                    const std::int64_t k = std::min(search.anchors->audit(*parent, f.anchors).reached, f.group_end);
                    const std::vector<GuidePoint>& points = f.guide_plan.points;
                    std::optional<std::array<double, 2>> leg;
                    if (k + 1 < static_cast<std::int64_t>(points.size())) {
                        const GuidePoint &a = points[static_cast<std::size_t>(k)];
                        const GuidePoint &b = points[static_cast<std::size_t>(k + 1)];
                        const double dx = b[0].value - a[0].value, dz = b[2].value - a[2].value;
                        const double length = std::hypot(dx, dz);
                        if (length > 1e-12) leg = std::array<double, 2>{dx / length, dz / length};
                    }
                    auto analysis = search.gate->analysis(std::make_shared<const Program>(landing));
                    if (leg && analysis) {
                        const std::vector<Num> &magnitude = analysis->model.magnitude,
                                               &friction = analysis->model.friction;
                        const std::size_t begin = std::min<std::size_t>(start, magnitude.size());
                        const std::size_t end = std::max(begin, std::min<std::size_t>(landing.profile.duration, magnitude.size()));
                        SameFaceFit fitted = same_face_fit(
                            parent->notes.decision_point.value(), parent->notes.decision_velocity.value(), *leg,
                            launch->regions, std::vector<Num>(magnitude.begin() + begin, magnitude.begin() + end),
                            std::vector<Num>(friction.begin() + begin, friction.begin() + end));
                        fitted.face = face_name(*launch, search.gate->owners());
                        fitted.total = landings[first].second.profile.duration - start;
                        fit.value = std::move(fitted);
                    }
                }
            }
            record.meaningful = meaningful_choice(choices[ordinal]);
            record.side_variant = choices[ordinal].side_variant;
            link(search, *parent, record.meaningful, child, complete(child));
            seen.insert(program_search_key(child));
            const bool held = fit.value && !fit.value->fits;
            record.outcome = proposal_outcome(checked.outcome, held);
            if (!held) ready = ready || complete(child);
            if (ordinary) {
                ProposalRecord::Ordinary found{std::move(targets), {}, {}, std::move(fit)};
                if (lands)  // the expansion's landings on other faces than the decision's
                    for (const auto& [owner, ticks] : landed)
                        if (owner && !(own_face && *owner == *own_face)) found.landings.push_back({ticks, *owner});
                for (const auto& l : landed)
                    if (!found.landed.value || l.second < *found.landed.value) found.landed.value = l.second;
                record.ordinary = std::move(found);
            }
            record.child = std::move(child);
        }
        if (search.records) {
            SearchEventKind fate = checked_fate(checked);
            if (record.outcome == ProposalOutcome::held) fate = SearchEventKind::held_same_face;
            if (record.outcome == ProposalOutcome::queued)
                fate = held_side(choices[ordinal]) ? SearchEventKind::held_side : SearchEventKind::queued;
            const Program* program = record.child ? &*record.child : proposal.owned ? &*proposal.owned : nullptr;
            record.candidate =
                candidate_event(search, *parent, choices[ordinal], proposal, program, checked,
                                ExpansionRule{kind, record.ordinal}, fate);
            if (record.outcome == ProposalOutcome::held)
                record.candidate->fit = record.ordinary->fit;
        }
        records.push_back(std::move(record));
        if (emits(records.back().ordinal)) return expansion;
    }
    expansion.finished = true;
    return expansion;
}

std::vector<AdvantageousEntry> advantageous_candidates(InteractionGate& gate, const AnchorScene& anchors,
                                                       const std::optional<std::string>& launch, const Num& top,
                                                       const std::string& next_owner,
                                                       const std::vector<MovementType>& types, const Num& threshold) {
    const Scene& scene = gate.scene();
    auto enabled = [&](MovementType type) { return std::find(types.begin(), types.end(), type) != types.end(); };
    std::map<std::string, Num> tops;
    for (const Support& b : scene.blocks) tops.emplace(b.id, b.top);
    std::map<std::vector<double>, std::string> by_box;  // box_owners: the last block on a box names it
    const std::vector<Box>& solids = scene.collision_scene.value().solids;
    for (const Support& b : scene.blocks) {
        std::vector<double> key;
        for (const Num& v : solids.at(b.solid_index.value())) key.push_back(v.value);
        by_box[key] = anchors.owner(b.id);
    }
    const std::vector<FaceOption> undersides = enabled(MovementType::ceiling) && scene.ceiling_hits.value_or(true)
                                                   ? scene_contact_options(gate.scene(), gate.geometry(), 1, -1)
                                                   : std::vector<FaceOption>{};
    auto rest = [](const Num& y) { return ScalarState{true, y, false, Num{-kGravity * kYDrag, false}}; };
    auto landing = [](const Trace& trace, const std::vector<double>& heights) {
        std::optional<std::int64_t> best;
        for (double u : heights)
            if (auto t = first_descent(trace, u); t && (!best || *t + 1 < *best)) best = *t + 1;
        return best;
    };
    auto heights_of = [&](const std::set<std::string>& names, const std::function<bool(const std::string&)>& keep) {
        std::vector<double> out;
        for (const auto& n : names)
            if (keep(n)) out.push_back(tops.at(n).value);
        return out;
    };
    // jumps(launch, top): (kind, name) -> A, in first-added order
    std::vector<std::pair<std::pair<std::string, std::string>, std::int64_t>> found;
    auto add_jump = [&](std::string kind, std::string name, std::optional<std::int64_t> airtime) {
        if (!airtime) return;
        for (auto& [key, a] : found)
            if (key.first == kind && key.second == name) {
                if (*airtime < a) a = *airtime;
                return;
            }
        found.push_back({{std::move(kind), std::move(name)}, *airtime});
    };
    const FaceTable& kinds = gate.reachable_faces(launch);
    const std::vector<double> landing_tops = heights_of(kinds.landing, [](const std::string&) { return true; });
    const Trace trace = replay(rest(top), 200, true, {}, {}, threshold);
    // case_profile(top, u, a case at input 0)'s duration: the ticks a jump with `contact` takes to land on height u.
    auto case_airtime = [&](VerticalContact contact, const Num& u) -> std::optional<std::int64_t> {
        contact.state = 1;
        contact.direction = -1;
        contact.plane = top;
        std::vector<Nullable<Num>> jump(200);
        jump[0].value = flt(kJumpVelocity);
        TraceOptions options;
        options.target_top = u;
        options.min_landing_state = 2;
        options.stop_on_landing = true;
        const Trace t = trace_ladder_schedule(rest(top), std::vector<bool>(201, false), std::vector<bool>(200, false),
                                              std::vector<bool>(200, false), jump, {contact}, threshold, options);
        if (t.status == TraceStatus::invalid || !t.on_ground.back() ||
            std::fabs(t.position.back().value - u.value) > 1e-8)
            return std::nullopt;
        return t.ticks;
    };
    if (enabled(MovementType::normal))
        add_jump("anchor", next_owner,
                 landing(trace, heights_of(kinds.landing, [&](const std::string& b) { return anchors.owner(b) == next_owner; })));
    for (const auto& option : undersides) {
        if (std::none_of(option.members.begin(), option.members.end(), [&](std::int64_t i) { return kinds.ceiling_solids.count(i); }))
            continue;
        std::set<std::string> owners;
        for (const Box& b : option.boxes) {
            std::vector<double> key;
            for (const Num& v : b) key.push_back(v.value);
            if (auto o = by_box.find(key); o != by_box.end()) owners.insert(o->second);
        }
        std::string names;
        for (const auto& o : owners) names += (names.empty() ? "" : "+") + o;
        const double plane = option.plane.value;
        std::optional<std::int64_t> hit;
        for (std::size_t h = 0; h < trace.movement.size(); ++h)
            if (trace.movement[h].value > 0 && trace.position[h].value <= plane && plane < trace.position[h + 1].value) {
                hit = static_cast<std::int64_t>(h);
                break;
            }
        if (hit) {
            VerticalContact contact;
            contact.state = *hit + 1;
            contact.plane = option.plane;
            contact.direction = 1;
            add_jump("ceiling", names, landing(replay(rest(top), 200, true, {contact}, {}, threshold), landing_tops));
        }
        const Num clearance = sub(option.plane, top);
        if (0 <= clearance.value && clearance.value < f32(.42)) {
            // case_profile(top, u, grind at input 0): the duration of a grind landing on each top
            std::optional<std::int64_t> best;
            for (const auto& [name, u] : tops) {
                if (!kinds.landing.count(name)) continue;
                VerticalContact grind;
                grind.movement_case = MovementCase::grind;
                grind.clearance = clearance;
                const std::optional<std::int64_t> duration = case_airtime(grind, u);
                if (duration && (!best || *duration < *best)) best = duration;
            }
            add_jump("grind", names, best);
        }
    }
    // corner_airtime(name, t): the fastest corner jump cancel past a convex corner of block `name` onto a ledge at or
    // below the feet: case_profile(top, ledge, the cancel at input 0)'s duration.
    auto corner_airtime = [&](const std::string& name) {
        GenerationContext context;
        context.gate = &gate;
        std::optional<std::int64_t> best;
        for (const Support& block : scene.blocks) {
            if (block.id != name) continue;
            const std::int64_t index = block.solid_index.value();
            std::vector<Box> boxes;
            for (const auto& option : gate.top_faces())
                if (std::count(option.members.begin(), option.members.end(), index)) {
                    boxes = option.boxes;
                    break;
                }
            for (std::int64_t xdir : {-1, 1})
                for (std::int64_t zdir : {-1, 1}) {
                    if (!convex_corner(context, block, xdir, zdir, top.value)) continue;
                    for (double u : corner_ledges(context, solids.at(index), xdir, zdir, top.value, boxes)) {
                        VerticalContact cancel;
                        cancel.movement_case = MovementCase::corner_jump_cancel;
                        cancel.higher_height = block.top;
                        const std::optional<std::int64_t> duration = case_airtime(cancel, flt(u));
                        if (duration && (!best || *duration < *best)) best = duration;
                    }
                }
        }
        return best;
    };
    if (enabled(MovementType::stepping))
        for (const auto& b : kinds.stepping)
            if (f32(.42) < tops.at(b).value - top.value && tops.at(b).value - top.value <= f32(.6)) {
                add_jump("slab_boost", anchors.support_face(b), 2);
                add_jump("corner_jump_cancel", anchors.support_face(b), corner_airtime(b));
            }
    std::map<std::string, AdvantageousEntry> entries;  // sorted by key
    auto add = [&](const std::string& key, std::int64_t airtime, Nullable<std::string> via,
                   std::optional<std::int64_t> limit) {
        auto it = entries.find(key);
        if (it != entries.end() && airtime >= it->second.airtime) return;
        entries[key] = AdvantageousEntry{key, airtime, std::move(via), limit};
    };
    for (const auto& [key, airtime] : found) add(entry_key(key.first, key.second), airtime, {}, std::nullopt);
    const Trace fall = replay(rest(top), 200, false, {}, {}, threshold);
    std::set<std::string> candidates(kinds.landing.begin(), kinds.landing.end());
    candidates.insert(kinds.stepping.begin(), kinds.stepping.end());
    for (const auto& b : candidates) {
        const std::string name = anchors.support_face(b);
        const double u = tops.at(b).value;
        if (launch && name == *launch) continue;
        if (enabled(MovementType::normal) && kinds.landing.count(b) &&
            (u < top.value || (u == top.value && name == next_owner))) {
            const auto t = first_descent(fall, u);
            const auto limit = landing(trace, heights_of(kinds.landing, [&](const std::string& c) { return anchors.support_face(c) == name; }));
            if (!t || !limit) continue;
            add(entry_key("landing", name), *t, {name}, *limit);
        } else if (enabled(MovementType::stepping) && kinds.stepping.count(b) &&
                   0 < u - top.value && u - top.value <= f32(.6)) {
            add(entry_key("step", name), 0, {name}, std::nullopt);
        }
    }
    std::vector<AdvantageousEntry> out;
    for (auto& [_, entry] : entries) out.push_back(std::move(entry));
    return out;
}

MinimumRuns minimum_runs(const NodeSearch& search, const Program& program,
                         const std::optional<OrderedMap<std::vector<ReachedBy>>>& reached_runs,
                         const std::optional<std::vector<ExpansionLanding>>& expansion_landings,
                         const std::vector<std::string>& stop_supports,
                         const std::array<double, 4>& initial_bounds, std::int64_t settings_max_inputs,
                         const std::set<std::string>& seen, const std::function<void()>& budget) {
    const NodeFrame& f = search.frame;
    const std::int64_t max_runs = max_advantageous_run_ticks();
    const std::vector<std::string> supports =
        stop_supports.empty() ? std::vector<std::string>{f.scene.goal_block} : stop_supports;
    auto complete = [&](const Program& p) {
        return p.profile.grounded.back() && supported_by(p, supports) && p.profile.duration > 0;
    };
    MinimumRuns out;
    const std::optional<MinimumRunSearch>& held = program.notes.minimum_run_search;
    const Nullable<std::string> node = held ? held->node : present(program.notes.decision_node);
    const std::string upcoming = search.anchors->next_anchor(program, f.anchors, f.task_block);
    const std::optional<std::string> here = terminal_face(search, program);
    auto lands = [&](const Program& child) { return child.profile.grounded.back() ? terminal_face(search, child) : std::nullopt; };
    auto target_keys = [&](const Program& base, const Program& child) {
        const std::string next = search.anchors->next_anchor(base, f.anchors, f.task_block);
        std::set<std::string> keys;
        for (const auto& [kind, name] : search.anchors->advantageous_targets(base, child, next))
            keys.insert(entry_key(kind, name));
        return keys;
    };
    auto lands_later = [&](const Program& base, const Program& child) {
        return !child.profile.grounded.back() && !target_keys(base, child).empty();
    };
    std::set<std::string> queued_ids;

    struct Item {
        std::shared_ptr<const Program> base;
        MovementChoice choice;
        Composed proposal;
        bool checked = false, has_child = false;
        std::string reason;  // "": no reason
        std::optional<std::set<std::string>> keys;
        std::optional<std::size_t> candidate;  // its event in out.candidates
    };
    std::vector<std::vector<std::shared_ptr<const Program>>> bases{{std::make_shared<const Program>(program)}};
    std::vector<std::shared_ptr<std::vector<Item>>> levels;

    // `role` and `level` (the run-tick bases below the item) describe the check for the search records: `base` for a
    // run-tick base, `move` for an entry's move, `scan` for a scanned landing.
    auto check_item = [&](Item& item, MinimumRunRole role, std::size_t level,
                          const AdvantageousEntry* entry = nullptr) -> Item& {  // check(item)
        if (!item.checked) {
            const Checked c = check(search, item.proposal, initial_bounds, seen, &queued_ids, out.effects);
            out.exclusions.push_back({c.exclusions, c.screened, c.policy_rejections});
            if (c.outcome == CheckedOutcome::accepted || c.outcome == CheckedOutcome::seen) {
                item.has_child = true;
                link(search, *item.base, meaningful_choice(item.choice), *item.proposal.owned, complete(*item.proposal.owned));
            }
            item.reason = c.outcome == CheckedOutcome::accepted ? "" : checked_name(c.outcome);
            item.checked = true;
            if (search.records) {
                // An accepted move's fate is set where it is queued (enqueue); a base stays a base.
                const SearchEventKind fate = c.outcome != CheckedOutcome::accepted ? checked_fate(c)
                    : role == MinimumRunRole::base ? SearchEventKind::run_base : SearchEventKind::accepted;
                MinimumRunRule rule{role, static_cast<std::int64_t>(level), std::nullopt};
                if (entry) rule.entry = entry->key;
                item.candidate = out.candidates.size();
                out.candidates.push_back(candidate_event(search, *item.base, item.choice, item.proposal,
                                                         item.proposal.owned ? &*item.proposal.owned : nullptr, c,
                                                         std::move(rule), fate));
            }
        }
        return item;
    };
    // A queued move's final fate at generation in its candidate event.
    auto settle = [&](const Item& item, SearchEventKind fate) {
        if (!item.candidate) return;
        CandidateEvent& event = out.candidates[*item.candidate];
        if (event.fate == SearchEventKind::accepted) event.fate = fate;
    };
    std::function<std::vector<Item>&(std::size_t)> level = [&](std::size_t k) -> std::vector<Item>& {
        while (levels.size() <= k) {
            if (levels.size() == bases.size()) {
                std::set<std::string> ids;
                std::vector<std::shared_ptr<const Program>> found;
                for (auto& item : *levels.back()) {
                    const Program* child = item.proposal.owned ? &*item.proposal.owned : nullptr;
                    if (item.choice.profile.jump.at(0) || meaningful_choice(item.choice) || (lands(*child) == upcoming))
                        continue;
                    check_item(item, MinimumRunRole::base, levels.size() - 1);
                    if (item.has_child) {
                        const std::string key = program_search_key(*item.proposal.owned);
                        if (ids.insert(key).second) found.push_back(std::make_shared<const Program>(*item.proposal.owned));
                    }
                }
                bases.push_back(std::move(found));
            }
            auto items = std::make_shared<std::vector<Item>>();
            for (const auto& base : bases[levels.size()]) {
                const GenerationContext context = expansion_context(search, base, program, settings_max_inputs, true, budget);
                for (const auto& type : f.types)
                    for (auto& choice : choices_of(search, type, context)) {
                        Composed c = compose(search, *base, choice, supports, settings_max_inputs);
                        if (!c.owned) continue;
                        Item item;
                        item.base = base;
                        item.choice = std::move(choice);
                        item.proposal = std::move(c);
                        items->push_back(std::move(item));
                    }
            }
            levels.push_back(items);
        }
        return *levels[k];
    };
    std::map<std::string, std::vector<std::pair<std::optional<std::string>, std::int64_t>>> peeked;
    auto landing = [&](const Program& child) -> const std::vector<std::pair<std::optional<std::string>, std::int64_t>>& {
        const std::string key = program_search_key(child);
        auto found = peeked.find(key);
        if (found == peeked.end()) {
            std::vector<std::pair<std::optional<std::string>, std::int64_t>> times;
            for (auto& [owner, landed] : landings_of(search, child, program, supports, settings_max_inputs, initial_bounds,
                                                     seen, nullptr, out.effects, budget))
                times.emplace_back(owner, landed.profile.duration - program.profile.duration);
            found = peeked.emplace(key, std::move(times)).first;
        }
        return found->second;
    };
    struct Found {
        Item* item;
    };
    // The found children's earliest landing (total ticks) and its airtime past the k runs; null without a landing.
    auto built = [&](std::int64_t k, const std::vector<Found>& found) -> std::pair<Nullable<std::int64_t>,
                                                                                    Nullable<std::int64_t>> {
        std::optional<std::int64_t> best;
        for (const auto& f2 : found)
            for (const auto& [_, t] : landing(*f2.item->proposal.owned))
                if (!best || t < *best) best = t;
        if (!best) return {};
        return {{*best}, {*best - k}};
    };
    auto decision_node = [](const Item& item) { return present(item.proposal.owned->notes.decision_node); };
    using Landed = std::shared_ptr<std::vector<LandedOwner>>;
    using Kept = std::shared_ptr<std::vector<KeptRun>>;
    auto enqueue = [&](Item& item, const Landed& landed) {
        const Program& child = *item.proposal.owned;
        const std::string key = program_search_key(child);
        if (item.reason.empty() && !queued_ids.count(key)) {
            out.queued.push_back({child, meaningful_choice(item.choice), key, item.base, item.choice.side_variant});
            queued_ids.insert(key);
            settle(item, held_side(item.choice) ? SearchEventKind::held_side : SearchEventKind::queued);
        } else if (item.reason.empty()) {
            settle(item, SearchEventKind::duplicate);
        }
        if (child.profile.grounded.back() || lands_later(*item.base, child))
            for (const auto& [owner, _] : landing(child))
                if (owner) landed->push_back({*owner, decision_node(item)});
    };
    auto realize = [&](const AdvantageousEntry& entry, std::int64_t k) {
        std::vector<Found> found;
        for (auto& item : level(k)) {
            const Program& child = *item.proposal.owned;
            const bool jump = item.choice.profile.jump.at(0);
            bool wanted;
            if (!entry.via.value) {
                if (jump && !item.keys) item.keys = target_keys(*item.base, child);
                wanted = jump && item.keys->count(entry.key);
            } else {
                const auto target = lands(child);
                const std::string& via = *entry.via.value;
                wanted = !jump && target == via && (via == upcoming || meaningful_choice(item.choice));
            }
            if (wanted && check_item(item, MinimumRunRole::move, static_cast<std::size_t>(k), &entry).has_child)
                found.push_back({&item});
        }
        return found;
    };
    auto runs = [&](const AdvantageousEntry& entry, std::int64_t k) {
        return key_kind_is(entry, "landing") || key_kind_is(entry, "step") ? k + 1 : k;
    };
    auto nodes_of = [&](const std::vector<Found>& found) {
        std::vector<Nullable<std::string>> nodes;
        for (const auto& f2 : found) nodes.push_back(decision_node(*f2.item));
        return nodes;
    };
    auto record = [&](const std::string& key, Nullable<std::int64_t> airtime, Nullable<std::int64_t> k,
                      Nullable<std::int64_t> total, Nullable<std::int64_t> limit, std::int64_t lower,
                      std::int64_t number, MinimumRunOutcome outcome, std::vector<Nullable<std::string>> nodes = {}) {
        out.log.push_back({node, key, k, total, airtime, limit, lower, number, outcome, std::move(nodes)});
    };
    struct Reserve {
        MinimumRunSearch search;
        std::vector<Nullable<std::string>> watch;
        Kept kept;
        Landed landed;
    };
    std::vector<Reserve> reserves;
    auto reserve = [&](std::vector<Nullable<std::string>> watch, MinimumRunSearch search, Kept kept = nullptr,
                       Landed landed = nullptr) {
        search.node = node;
        reserves.push_back({std::move(search), std::move(watch), std::move(kept), std::move(landed)});
    };
    using Landings = std::vector<ExpansionLanding>;
    auto source = [&](const Landings& landings,
                      const std::set<std::string>& dead) -> std::optional<std::pair<std::int64_t, std::string>> {
        for (int pass = 0; pass < 2; ++pass) {
            std::optional<std::pair<std::int64_t, std::string>> best;
            for (const ExpansionLanding& l : landings) {
                if (pass == 0 ? l.owner != upcoming : dead.count(l.owner)) continue;
                const std::pair<std::int64_t, std::string> t{l.ticks, l.owner};
                if (!best || t < *best) best = t;
            }
            if (best) return best;
        }
        return std::nullopt;
    };
    auto candidates = [&] {
        return advantageous_candidates(*search.gate, *search.anchors, terminal_face(search, program),
                                       program.profile.position.back(), upcoming, f.types, Num{0., false});
    };
    // A held search's next run count of `entry`, or its first count from `start`.
    auto next_search = [](const AdvantageousEntry& entry, std::int64_t start, std::int64_t N, std::int64_t number) {
        MinimumRunSearch search;
        search.kind = MinimumRunSearchKind::next;
        search.entry = entry;
        search.start = start;
        search.landing_limit = N;
        search.round = number;
        return search;
    };
    auto take_entry = [&](const AdvantageousEntry& entry, std::int64_t start, std::int64_t N, std::int64_t number,
                          const Landed& landed) {
        const std::int64_t A = entry.airtime;
        for (std::int64_t k = start; k <= max_runs; ++k) {
            if (k + A >= N) break;
            const auto found = realize(entry, k);
            if (found.empty()) continue;
            const std::vector<Nullable<std::string>> nodes = nodes_of(found);
            for (const auto& f2 : found) enqueue(*f2.item, landed);
            const auto [total, built_A] = built(k, found);
            record(entry.key, built_A, {k}, total, {N}, 0, number, MinimumRunOutcome::kept, nodes);
            if (k + 1 <= max_runs && k + 1 + A < N) reserve(nodes, next_search(entry, k + 1, N, number));
            return;
        }
        record(entry.key, {A}, {}, {}, {N}, 0, number, MinimumRunOutcome::unreached);
    };
    auto jumped = [&] {
        std::set<std::optional<std::string>> faces;
        for (auto& item : level(0))
            if (item.choice.profile.jump.at(0)) faces.insert(lands(*item.proposal.owned));
        return faces;
    };
    std::function<void(const std::set<std::string>&, std::int64_t, std::int64_t, const Kept&, std::int64_t,
                       const Landed&, const Landings&, bool)>
        round_ = [&](const std::set<std::string>& dead, std::int64_t lower, std::int64_t N, const Kept& kept,
                     std::int64_t number, const Landed& landed, const Landings& landings, bool widen) {
            struct Pair {
                std::int64_t total, A;
                std::string key;
                std::int64_t k;
                AdvantageousEntry entry;
            };
            std::vector<Pair> pairs;
            std::optional<std::set<std::optional<std::string>>> reachable;
            for (AdvantageousEntry entry : candidates()) {
                const bool is_step = key_kind_is(entry, "step");
                const std::int64_t A = entry.airtime;
                std::vector<std::int64_t> counts;
                if (!entry.via.value) {
                    for (std::int64_t k = 1; k <= max_runs; ++k)
                        if (lower <= k + A && k + A < N) counts.push_back(k);
                } else if (lower) {
                    continue;  // run-offs and step-ups are offered once per decision, in its first round
                } else if (is_step) {
                    counts = {0, 1};
                } else {
                    std::int64_t limit = entry.limit.value();
                    for (const ExpansionLanding& l : landings)
                        if (l.owner == *entry.via.value) limit = std::min(limit, l.ticks);
                    entry.limit = limit;
                    if (!reachable) reachable = jumped();
                    if (reachable->count(entry.via.value))
                        for (std::int64_t k = 0; k < max_runs; ++k)
                            if (k + 1 + A < limit) counts.push_back(k);
                }
                for (auto k : counts) pairs.push_back({runs(entry, k) + A, A, entry.key, k, entry});
            }
            std::stable_sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) {
                return std::tie(a.total, a.A, a.key, a.k) < std::tie(b.total, b.A, b.key, b.k);
            });
            std::set<std::string> resolved;
            std::vector<std::pair<std::vector<std::string>, std::vector<HeldEntry>>> beaten;
            for (const auto& pair : pairs) {
                if (resolved.count(pair.key)) continue;
                const bool jump_entry = !pair.entry.via.value;
                std::set<std::string> beater_nodes;
                bool beaten_here = false;
                for (const KeptRun& m : *kept) {
                    if (jump_entry && m.total <= pair.total && m.airtime <= pair.A &&
                        !(m.total == pair.total && m.airtime == pair.A)) {
                        beaten_here = true;
                        for (const Nullable<std::string>& n2 : m.nodes) beater_nodes.insert(n2.value.value());
                    }
                }
                if (beaten_here) {
                    resolved.insert(pair.key);
                    record(pair.key, {pair.A}, {runs(pair.entry, pair.k)}, {pair.total}, {N}, lower, number,
                           MinimumRunOutcome::dominated);
                    std::vector<std::string> watch(beater_nodes.begin(), beater_nodes.end());
                    auto it = std::find_if(beaten.begin(), beaten.end(), [&](const auto& b) { return b.first == watch; });
                    if (it == beaten.end()) {
                        beaten.push_back({watch, {}});
                        it = std::prev(beaten.end());
                    }
                    it->second.push_back({pair.entry, pair.k});
                    continue;
                }
                const auto found = realize(pair.entry, pair.k);
                if (found.empty()) continue;
                resolved.insert(pair.key);
                const std::vector<Nullable<std::string>> nodes = nodes_of(found);
                for (const auto& f2 : found) enqueue(*f2.item, landed);
                if (!jump_entry) {
                    record(pair.key, {pair.A}, {runs(pair.entry, pair.k)}, {pair.total}, {pair.entry.limit}, lower,
                           number, MinimumRunOutcome::kept, nodes);
                    continue;
                }
                const auto [landed_total, landed_A] = built(pair.k, found);
                record(pair.key, landed_A, {pair.k}, landed_total, {N}, lower, number, MinimumRunOutcome::kept, nodes);
                if (landed_total.value)
                    kept->push_back({pair.key, *landed_total.value, *landed_A.value, nodes});
                if (pair.k + 1 <= max_runs && pair.k + 1 + pair.A < N)
                    reserve(nodes, next_search(pair.entry, pair.k + 1, N, number));
            }
            for (const auto& pair : pairs)
                if (resolved.insert(pair.key).second) {
                    const Nullable<std::int64_t> limit =
                        pair.entry.limit ? Nullable<std::int64_t>{pair.entry.limit}
                                         : !pair.entry.via.value ? Nullable<std::int64_t>{N} : Nullable<std::int64_t>{};
                    record(pair.key, {pair.A}, {}, {}, limit, lower, number, MinimumRunOutcome::unreached);
                }
            for (auto& [watch, entries] : beaten) {
                MinimumRunSearch dominated;
                dominated.kind = MinimumRunSearchKind::dominated;
                dominated.entries = std::move(entries);
                dominated.landing_limit = N;
                dominated.round = number;
                std::vector<Nullable<std::string>> watched;
                for (const std::string& n2 : watch) watched.push_back({n2});
                reserve(std::move(watched), std::move(dominated));
            }
            if (widen) {
                const std::string blocked = source(landings, dead)->second;
                if (blocked != upcoming) {
                    std::vector<Nullable<std::string>> watch;
                    for (const ExpansionLanding& l : landings)
                        if (l.owner == blocked) watch.push_back(l.node.value());
                    for (const LandedOwner& l : *landed)
                        if (l.owner == blocked) watch.push_back(l.node);
                    MinimumRunSearch widened;
                    widened.kind = MinimumRunSearchKind::widen;
                    widened.dead = std::vector<std::string>(dead.begin(), dead.end());
                    widened.landings = landings;
                    widened.lower = N;
                    widened.round = number + 1;
                    reserve(std::move(watch), std::move(widened), kept, landed);
                }
            }
        };
    auto scan = [&](const std::set<std::string>& dead, std::int64_t start, std::int64_t lower, const Kept& kept,
                    std::int64_t number, const Landed& landed, const Landings& landings) {
        struct Lander {
            Item* item;
            std::string owner;
            std::int64_t ticks;
        };
        auto landers = [&](std::int64_t k, const std::function<bool(const std::string&)>& wanted) {
            std::vector<Lander> found;
            for (auto& item : level(k)) {
                const Program& child = *item.proposal.owned;
                const bool jump = item.choice.profile.jump.at(0);
                if (jump && k == 0) continue;
                if (!child.profile.grounded.back()) {
                    if (jump && lands_later(*item.base, child) &&
                        check_item(item, MinimumRunRole::scan, static_cast<std::size_t>(k)).has_child) {
                        std::optional<std::pair<std::int64_t, std::string>> best;
                        for (const auto& [owner, t] : landing(*item.proposal.owned))
                            if (owner && wanted(*owner) && (!best || std::make_pair(t, *owner) < *best)) best = std::make_pair(t, *owner);
                        if (best) found.push_back({&item, best->second, best->first});
                    }
                    continue;
                }
                const auto target = lands(child);
                if (!target || !wanted(*target) ||
                    (!jump && (k == max_runs || (*target != upcoming && !meaningful_choice(item.choice)))))
                    continue;
                if (check_item(item, MinimumRunRole::scan, static_cast<std::size_t>(k)).has_child)
                    found.push_back({&item, *target, item.proposal.owned->profile.duration - program.profile.duration});
            }
            return found;
        };
        std::vector<Lander> found;
        std::string target_name;
        std::int64_t k = 0;
        bool hit = false;
        const std::vector<std::pair<std::string, std::function<bool(const std::string&)>>> targets{
            {"next", [&](const std::string& o) { return o == upcoming; }},
            {"block", [&](const std::string& o) { return !dead.count(o) && (!here || o != *here) && o != upcoming; }}};
        for (const auto& [name, wanted] : targets) {
            for (k = start; k <= max_runs; ++k) {
                found = landers(k, wanted);
                if (!found.empty()) break;
            }
            if (!found.empty()) {
                target_name = name;
                hit = true;
                break;
            }
        }
        if (!hit) {
            record("[" + json_quote("scan") + "]", {}, {}, {}, {}, lower, number, MinimumRunOutcome::unreached);
            return;
        }
        std::vector<Nullable<std::string>> nodes;
        for (const auto& l : found) nodes.push_back(decision_node(*l.item));
        for (const auto& l : found) enqueue(*l.item, landed);
        auto scan_runs = [&](const Item& item) { return item.choice.profile.jump.at(0) ? k : k + 1; };
        const Lander* fastest = &found.front();
        for (const auto& l : found)
            if (l.ticks < fastest->ticks) fastest = &l;
        const std::int64_t N = fastest->ticks, R = scan_runs(*fastest->item);
        for (const auto& l : found)
            kept->push_back(
                {entry_key("scan", l.owner), l.ticks, l.ticks - scan_runs(*l.item), {decision_node(*l.item)}});
        record(entry_key("scan", target_name), {N - R}, {R}, {N}, {N}, lower, number, MinimumRunOutcome::kept, nodes);
        if (k + 1 <= max_runs) {
            std::set<std::string> next_dead = dead;
            if (target_name != "next")
                for (const auto& l : found) next_dead.insert(l.owner);
            MinimumRunSearch scanned;
            scanned.kind = MinimumRunSearchKind::scan;
            scanned.target = target_name;
            scanned.dead = std::vector<std::string>(next_dead.begin(), next_dead.end());
            scanned.start = k + 1;
            scanned.lower = N;
            scanned.round = number + 1;
            reserve(nodes, std::move(scanned), kept, landed);
        }
        round_(dead, lower, N, kept, number, landed, landings, false);
    };
    if (held && held->kind == MinimumRunSearchKind::next) {
        take_entry(held->entry.value(), held->start.value(), held->landing_limit.value(), held->round,
                   std::make_shared<std::vector<LandedOwner>>());
    } else if (held && held->kind == MinimumRunSearchKind::dominated) {
        for (const HeldEntry& h2 : held->entries.value())
            take_entry(h2.entry, h2.start, held->landing_limit.value(), held->round,
                       std::make_shared<std::vector<LandedOwner>>());
    } else if (held && held->kind == MinimumRunSearchKind::scan) {
        const std::vector<std::string>& dead = held->dead.value();
        scan({dead.begin(), dead.end()}, held->start.value(), held->lower.value(),
             std::make_shared<std::vector<KeptRun>>(held->kept.value()), held->round,
             std::make_shared<std::vector<LandedOwner>>(held->landed.value()), {});
    } else {
        Landings landings;
        std::int64_t lower = 0, number = 0;
        Kept kept;
        Landed landed;
        std::set<std::string> dead;
        if (held && held->kind == MinimumRunSearchKind::widen) {
            landings = held->landings.value();
            lower = held->lower.value();
            kept = std::make_shared<std::vector<KeptRun>>(held->kept.value());
            landed = std::make_shared<std::vector<LandedOwner>>(held->landed.value());
            number = held->round;
            dead = {held->dead.value().begin(), held->dead.value().end()};
            dead.insert(source(landings, dead)->second);
        } else {
            landings = expansion_landings.value();
            landed = std::make_shared<std::vector<LandedOwner>>();
            kept = std::make_shared<std::vector<KeptRun>>();
            std::set<std::string> entries;
            for (const AdvantageousEntry& entry : candidates())
                if (!entry.via.value) entries.insert(entry.key);
            for (const auto& [key, reached] : reached_runs.value().items) {
                if (!entries.count(key)) continue;
                std::optional<std::int64_t> A;
                std::vector<Nullable<std::string>> nodes;
                for (const auto& [reached_node, ticks] : reached) {
                    nodes.push_back(reached_node);
                    if (ticks.value && (!A || *ticks.value < *A)) A = *ticks.value;
                }
                if (A) kept->push_back({key, *A, *A, std::move(nodes)});
            }
        }
        const auto found = source(landings, dead);
        if (!found) {
            scan(dead, 0, lower, kept, number, landed, landings);
        } else {
            round_(dead, lower, found->first, kept, number, landed, landings, true);
        }
    }
    for (auto& r : reserves) {
        if (r.kept) r.search.kept = *r.kept;
        if (r.landed) r.search.landed = *r.landed;
        out.reserves.push_back({std::move(r.search), std::move(r.watch)});
    }
    return out;
}

}  // namespace pkc
