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
#include "../value_ops.hpp"
#include "pkc/heuristics/backward.hpp"
#include "pkc/heuristics/held_ticks.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/movement/cases.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/transfer_table.hpp"
#include "pkc/search/bounds/remaining.hpp"
#include "pkc/search/frontier.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/feasibility.hpp"
#include "pkc/search/goals.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

// Whether a program's restoredRun note names this frame: a restored run is never bounded again in its frame.
bool restored_here(const Program& p, std::int64_t frame_id) {
    return p.notes.restored_run && p.notes.restored_run->frame == frame_id;
}

// A decision link's node: none when the link is not set (absent) or set to no node (null).
std::optional<std::string> present(const std::optional<std::optional<std::string>>& v) {
    return v.value_or(std::optional<std::string>{});
}

bool supported_by(const Program& p, const std::vector<std::string>& names) {
    return p.terminal_support &&
           std::find(names.begin(), names.end(), *p.terminal_support) != names.end();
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
    // A contact's rectangle at the first state is among these rows (its program's own).
    for (const auto& r : profile.position_constraints)
        if (r.t1 == 0) apply(r.mode, r.cmp, r.rhs);
    return x[0] <= x[1] && z[0] <= z[1];
}

}  // namespace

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
    const bool completed = supported_by(program, {f.goal_face});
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
    if (!hard_latched || !supported_by(program, {f.goal_face})) return std::nullopt;
    ComparisonContext context{ComparisonBackend::automatic_anchor, true, true, {}};
    if (f.comparison_context_set) context.id = f.comparison_context_id;
    // the tick label, which sets the frame's comparisonContextId on first use
    effects.comparison_context_used = true;
    f.comparison_context_set = true;
    const bool complete = supported_by(program, {f.goal_face}) && program.profile.grounded.back();
    const std::string identity = program_key(program);
    const bool turnaround = program.notes.priority_turnaround.value_or(false);
    ComparisonLabel label = comparison_label(
        program, f.span_start, std::nullopt, identity,
        turnaround ? ComparisonMode::turnaround : ComparisonMode::ordinary);
    label.comparison_context = f.comparison_context_id;
    label.basis = complete ? ComparisonBasis::anchor_arrival : ComparisonBasis::open_prefix;
    label.milestone = f.goal_face;
    label.landing_phase = program.profile.landing_phase;
    label.validated = false;
    const SearchNotes::ComparisonCacheToken token{f.frame_id, f.tick_peer_revision, f.latch_revision, label.id,
                                                  label.mode};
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
    const std::string identity = program_key(program);
    if (frame.excluded_runs.count(identity)) return;
    frame.excluded_runs.insert(identity);
    // At the node that reserved it: a linked program's own decision node, else (a proposal screened before it was
    // linked) the node being expanded, else the frame start.
    const std::optional<std::string> decision = program.notes.decision_node.value_or(f.expanding_node);
    const std::optional<bool>& turnaround = program.notes.priority_turnaround;
    MinimumRunExclusion reserved;
    reserved.frame = f.frame_id;
    reserved.candidate = identity;
    reserved.proof = proof;
    reserved.program = program;
    reserved.span = f.anchor_index;
    reserved.decision = decision && !decision->empty() ? *decision : kFrameStart;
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
        effects.time_bound_exclusions.push_back({program_key(program), *proof});
        return proof;
    }
    if (std::optional<ExclusionProof> latch = hard_bound(program)) return latch;
    if (std::optional<ExclusionProof> slower = reserve_slower(program, effects)) return slower;
    if (std::optional<ExclusionProof> run = run_bound(program, effects)) return run;
    return refusal(program);
}

bool program_allowed(const AnchorScene& scene, const std::vector<std::string>& anchors, std::int64_t group_end,
                     std::int64_t anchor_index, const std::string& task_face, const Program& program) {
    const std::string target = group_end < static_cast<std::int64_t>(anchors.size())
                                   ? anchors[group_end]
                                   : task_face;
    const bool landed = program.terminal_support == target;
    const std::int64_t reached = landed ? std::min<std::int64_t>(group_end + 1, anchors.size()) : anchor_index;
    return !scene.audit(program, anchors, reached).reason;
}

std::function<bool(const std::string&)> feet_allowed_fn(const AnchorScene& scene, const std::vector<std::string>& anchors,
                                                        std::int64_t group_end, const std::string& task_face,
                                                        const Program& program) {
    std::set<std::string> excluded;
    for (const auto& d : scene.visit_state(program).departed) excluded.insert(d);
    for (std::size_t a = group_end + 1; a < anchors.size(); ++a) excluded.insert(anchors[a]);
    if (group_end < static_cast<std::int64_t>(anchors.size())) excluded.insert(task_face);
    return [excluded](const std::string& name) { return !excluded.count(name); };
}

bool NodeSearch::admitted(const Program& program) const { return !refusal(program); }

std::optional<ExclusionProof> NodeSearch::refusal(const Program& program) const {
    std::optional<ExclusionReason> reason = caps_refusal(frame.caps, program);
    if (!reason && !program_allowed(*anchors, frame.anchors, frame.group_end, frame.anchor_index, frame.task_face,
                                    program))
        reason = ExclusionReason::stage_policy;
    if (!reason) return std::nullopt;
    ExclusionProof proof;
    proof.reason = *reason;
    return proof;
}

std::optional<ScreenProof> NodeSearch::screen(Program& program, NodeEffects& effects) const {
    if (screen_fn) return screen_fn(program, effects);
    std::optional<ExclusionProof> bound = time_bound(program);
    if (!bound) bound = hard_bound(program);
    if (!bound) bound = reserve_slower(program, effects);
    if (!bound) bound = run_bound(program, effects);
    if (bound) return *bound;
    // check_program builds this program's analysis, which the hop hold's natural fit reads (never building one), so
    // nothing passes this screen without it.
    if (std::optional<ProgramProof> proof = gate->check_program(std::make_shared<const Program>(program))) return *proof;
    return std::nullopt;
}

namespace {

struct Heading {
    std::array<double, 2> unit;  // [x, z]
    std::vector<NumBox> target;  // the guide set it aims at
    std::string face;            // the target's face
};

// The direction a decision heads: from its decision point toward the anchor guide its objective aims at
// (decision_target); none with no guide left or the point on it.
std::optional<Heading> heading(const NodeSearch& search, const Program& decision) {
    const NodeFrame& f = search.frame;
    const std::int64_t reached = std::min(search.anchors->audit(decision, f.anchors).reached, f.group_end);
    if (reached + 1 >= static_cast<std::int64_t>(f.guide_plan.points.size())) return std::nullopt;  // none left
    const std::vector<double>& point = decision.notes.decision_point.value();
    const GuidePoint from{point.at(0), 0., point.at(1)};
    const std::optional<GuidePoint> target = decision_target(f.guide_plan, reached, from);
    if (!target) return std::nullopt;
    const double dx = (*target)[0] - point.at(0), dz = (*target)[2] - point.at(1);
    const double length = std::hypot(dx, dz);
    if (length <= 1e-12) return std::nullopt;
    const auto i = static_cast<std::size_t>(decision_index(f.guide_plan, reached, from).value());
    return Heading{{dx / length, dz / length}, f.guide_plan.sets[i], f.guide_plan.anchors[i]};
}

// The guide set of the decision's next anchor (heading's index before its turn rule); none with no anchor left.
std::optional<std::vector<NumBox>> anchor_guide_set(const NodeSearch& search, const Program& decision) {
    const NodeFrame& f = search.frame;
    const std::int64_t reached = std::min(search.anchors->audit(decision, f.anchors).reached, f.group_end);
    if (reached + 1 >= static_cast<std::int64_t>(f.guide_plan.points.size())) return std::nullopt;
    return f.guide_plan.sets[static_cast<std::size_t>(reached + 1)];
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
    context.run_tick_choices = run_ticks;
    context.gate = search.gate;
    context.check_budget = budget;
    context.frame_id = f.frame_id;
    context.decision_point = decision.notes.decision_point;
    context.deferred_side = decision.notes.deferred_side;
    context.launch = search.anchors->launch_of(*program);
    context.feet_allowed_fn = feet_allowed_fn(*search.anchors, f.anchors, f.group_end, f.task_face, *program);
    if (!decision.notes.decision_turnaround.value_or(false))
        if (const auto toward = heading(search, decision)) {
            const std::vector<double>& point = decision.notes.decision_point.value();
            context.forward = Forward{{point.at(0), point.at(1)}, leg_class(toward->unit[0], toward->unit[1]).allowed,
                                      toward->target, toward->face, f.backward_rules};
        }
    return context;
}

// A choice of a measured move (a first choice, a continuation, or null for a plain run, which has no case) and the
// duration of the program it was appended to: a case's or a contact's position is the choice's whose own event it is.
struct Owner {
    const MovementChoice* choice = nullptr;
    std::int64_t offset = 0;
};

// A region a move's constructed rows bind at the absolute `state`: a landing contact's, a ceiling hit's (`ceiling`), or
// a stepping case's position before its input (`step` set, not `after`) or after it. `face` holds the region on its
// top or underside (a ground case's band carries its launch face as a label), none for the area past a corner unless
// a landing's rows bind there; `regions` are its rectangles within every row at `state` and within the program's own
// envelopes there, empty when nothing is left.
struct RegionCheck {
    std::int64_t state = 0;
    std::optional<std::string> face;
    std::vector<Region> regions;
    std::optional<std::size_t> step;  // the case event's index in the program's profile
    bool after = false;
    const Owner* owner = nullptr;
    bool ceiling = false;
};

// The regions bound in `program`'s move from its input `begin`, in state order: each stepping case's position before its
// input (a flight case's lower landing rows, a ground case's band within a jump tick of its position after) and after
// it (its top's region rows, or the area past a corner), each landing contact's region rows, and a ceiling hit's
// rectangle at its hit. A grind's underside binds none. A landing on a case's top, or where a corner's area is, at
// that case's position after is that position, counted once (a slab boost's; a corner jump cancel's flush landing).
// `owners` are the move's choices in order (its first choice then its continuation, or a run's plain run): a case's
// or a contact's position is the choice's whose own event it is, and a ground case's band and a corner's area come
// from that choice's own rows. Each position is then held within every row the move binds at its state and within
// `reach`, the program's own envelopes (its analysis), every side (user: reach bounds every side, and overlapping
// moves' rows only narrow). A position at or past the envelopes' contradiction keeps nothing; one past envelopes
// without a contradiction is an error. `support` labels a ground case's band.
std::vector<RegionCheck> region_checks(const Program& program, std::int64_t begin,
                                       const std::optional<std::string>& support, const Route& route,
                                       const std::vector<Owner>& owners, const Envelopes& reach) {
    const Profile& profile = program.profile;
    const std::vector<ConstraintRow>& rows = profile.position_constraints;
    // The owner of the composed case `e`, matched by shifted input and case, with its own event.
    const auto case_owner = [&](const CaseEvent& e) -> std::pair<const Owner*, const CaseEvent*> {
        for (const Owner& o : owners)
            if (o.choice)
                for (const CaseEvent& local : o.choice->profile.case_events)
                    if (o.offset + local.input == e.input && local.movement_case == e.movement_case)
                        return {&o, &local};
        fail("A measured case at input " + std::to_string(e.input) + " has no owning choice");
    };
    // The owner of the composed vertical contact `e` (a landing or a ceiling hit) whose rows bind at `state`: the
    // choice whose own contact it is (a flight's continuation lands from the prefix's last state on), or a plain run.
    const auto contact_owner = [&](const ContactEvent& e, std::int64_t state) -> const Owner* {
        for (const Owner& o : owners) {
            if (!o.choice) return &o;
            const std::vector<ContactEvent>& own = o.choice->profile.contact_events;
            if (std::any_of(own.begin(), own.end(), [&](const ContactEvent& local) {
                    return local.axis == Axis::y && local.direction == e.direction && local.face == e.face &&
                           o.offset + contact_region_offset(local) == state;
                }))
                return &o;
        }
        fail("A measured contact at state " + std::to_string(state) + " has no owning choice");
    };
    std::vector<RegionCheck> out;
    for (std::size_t i = 0; i < profile.case_events.size(); ++i) {
        const CaseEvent& e = profile.case_events[i];
        const Stepping s = stepping(e);
        if (e.input < begin || s.after == After::underside) continue;
        const auto [owner, local] = case_owner(e);
        const std::vector<ConstraintRow>& own = owner->choice->profile.position_constraints;
        RegionCheck before{e.input, std::nullopt, {}, i, false, owner};
        if (s.landing) {
            before.face = s.landing->face;
            before.regions = case_regions(landing_rows(e, rows));
        } else {
            // The band: the input moves at most one jump tick, so the position before is within kJumpTick of the
            // position after on every side (the launch support is a state earlier, so it never cuts it).
            before.face = support;
            Region band = rows_region(after_rows(*local, own));
            for (std::size_t k = 0; k < 2; ++k) band[k] -= kJumpTick, band[k + 2] += kJumpTick;
            before.regions = {band};
        }
        out.push_back(std::move(before));
        RegionCheck after{s.state, std::nullopt, {}, i, true, owner};
        if (s.after == After::top) {
            after.face = s.face.value();
            after.regions = case_regions(after_rows(e, rows));
        } else {  // past a corner: open on its far Z side until the reach closes it
            after.regions = {rows_region(after_rows(*local, own))};
        }
        out.push_back(std::move(after));
    }
    for (const ContactEvent& e : route.profile.profile.contact_events) {
        if (e.axis != Axis::y || !e.face || e.offset < begin) continue;
        const std::int64_t state = contact_region_offset(e);
        if (e.direction == 1) {  // a ceiling hit: its rectangle at its hit
            RegionCheck hit{state, e.face, contact_regions(profile, e), std::nullopt, false, contact_owner(e, state)};
            hit.ceiling = true;
            out.push_back(std::move(hit));
            continue;
        }
        const auto same = std::find_if(out.begin(), out.end(), [&](const RegionCheck& c) {
            return c.after && c.state == state && (c.face == e.face || !c.face);
        });
        if (same == out.end()) {
            out.push_back({state, e.face, contact_regions(profile, e), std::nullopt, false, contact_owner(e, state)});
        } else if (!same->face) {  // a corner's area where the landing's rows bind: that landing's face
            same->face = e.face;
            same->regions = contact_regions(profile, e);
        }
    }
    for (RegionCheck& c : out) {
        std::vector<Region> kept;
        if (!(reach.contradiction && c.state >= reach.contradiction->state)) {  // no path reaches a contradiction
            if (c.state >= static_cast<std::int64_t>(reach.states.size()))
                fail("A measured position at state " + std::to_string(c.state) + " is past its program's envelopes");
            const Region bounds = rows_region(tick_rows(rows, c.state));
            for (const Region& r : c.regions)
                if (const std::optional<Region> part = within(r, bounds))
                    if (const std::optional<Region> in = within_reach(*part, reach.states[c.state]))
                        kept.push_back(*in);
        }
        c.regions = std::move(kept);
    }
    std::stable_sort(out.begin(), out.end(), [](const RegionCheck& a, const RegionCheck& b) { return a.state < b.state; });
    return out;
}

// The natural fit on `check`'s regions from `decision`'s point and velocity toward `target`, over the program's inputs
// from the decision to the check's state, by its compiled per-tick magnitude and friction (`ticks`, as its model has
// them), its room through `via` when given. A check with no regions, or not after the decision within those inputs,
// is an error: missing data never passes.
NaturalFit check_fit(const Program& decision, const Coefficients& ticks, const std::vector<NumBox>& target,
                     const RegionCheck& check, const std::vector<Region>& via) {
    const std::int64_t begin = decision.profile.duration;
    if (check.regions.empty() || check.state <= begin ||
        check.state > static_cast<std::int64_t>(ticks.magnitude.size()))
        fail("A natural fit at state " + std::to_string(check.state) + " has no region or no inputs from the decision");
    const auto slice = [&](const std::vector<double>& v) {
        return std::vector<double>(v.begin() + begin, v.begin() + check.state);
    };
    return natural_fit(decision.notes.decision_point.value(), decision.notes.decision_velocity.value(), check.regions,
                       target, slice(ticks.magnitude), slice(ticks.friction), via);
}

// The analysis the screen left in the gate's cache for `program`, with its preparation; never built here (owner: only
// existing envelopes), so a program without one is an error.
std::pair<std::shared_ptr<const GatePrepared>, std::shared_ptr<const GateAnalysis>> screened_analysis(
    const NodeSearch& search, const std::shared_ptr<const Program>& program) {
    auto found = search.gate->cached_analysis(program);
    if (!found.second) fail("A measured program has no cached analysis: " + program_key(*program));
    return found;
}

// The fit at `check` toward `target`, its room through `via` when given: neutral and unmeasured at the decision
// itself, where there is no travel yet.
FitMeasure fit_measure(const Program& decision, const Coefficients& ticks, const std::vector<NumBox>& target,
                       const RegionCheck& check, const std::vector<Region>& via = {}) {
    FitMeasure out{check.state, std::nullopt, check.state == decision.profile.duration};
    if (!out.neutral) out.fit = check_fit(decision, ticks, target, check, via);
    return out;
}

// The one natural-fit measurement of a jump, shared by measure_moves and the hop hold (O11): `program`'s stepping
// positions and destination toward `target`, each within the program's own envelopes (its screened analysis), and a
// ceiling hit's rectangle at its hit, every later position's room running through it. `program` is the `first` choice
// appended to `base` (the decision, or a run-prepared base on its face), and for a flight `continuation` appended to
// `prefix`. It stops at its first position the reach leaves empty (`unreachable`: the move is pruned).
TransferFit measure_jump(const NodeSearch& search, const Program& decision, const std::vector<NumBox>& target,
                         const Program& base, const std::shared_ptr<const Program>& program,
                         const MovementChoice& first, const std::shared_ptr<const Program>& prefix,
                         const MovementChoice* continuation) {
    const auto [prepared, analysis] = screened_analysis(search, program);
    std::vector<Owner> owners{{&first, base.profile.duration}};
    if (continuation) owners.push_back({continuation, prefix->profile.duration});
    TransferFit fit;
    const std::vector<RegionCheck> checks = region_checks(*program, base.profile.duration, base.terminal_support,
                                                          prepared->result.route, owners, analysis->envelopes);
    const Coefficients& ticks = analysis->coefficients;
    const RegionCheck* ceiling = nullptr;  // a whole move has one start, so at most one hit
    // The destination is the move's last region: its landing's, or a case's position after. A move ends at its first
    // landing, so no other landing region precedes it, and it never ends at its ceiling hit.
    for (std::size_t i = 0; i < checks.size(); ++i) {
        const RegionCheck& check = checks[i];
        const bool last = i + 1 == checks.size();
        if (check.regions.empty()) {
            fit.unreachable = TransferFit::Position{check.state, check.face};
            return fit;
        }
        if (check.ceiling) {
            if (ceiling || last) fail("A measured move has two ceiling hits or ends at one: " + program_key(*program));
            ceiling = &check;
            fit.ceiling = fit_measure(decision, ticks, target, check);
            continue;
        }
        const std::vector<Region> via =
            ceiling && check.state > ceiling->state ? ceiling->regions : std::vector<Region>{};
        if (check.step) {
            const CaseEvent& e = program->profile.case_events[*check.step];
            fit.cases.push_back({e.input, check.after, fit_measure(decision, ticks, target, check, via)});
            if (last) fit.destination_case = fit.cases.size() - 1;
        } else if (last) {
            fit.landing = fit_measure(decision, ticks, target, check, via);
        }
    }
    return fit;
}

// The destination's measure: the final landing's, else that of the case position the jump ends at; null with neither.
const FitMeasure* destination(const TransferFit& fit) {
    if (fit.landing) return &*fit.landing;
    if (fit.destination_case) return &fit.cases.at(*fit.destination_case).measure;
    return nullptr;
}

// A hop back onto the decision's face: `program` jumps on its input `start` and ends on the decision's named support.
bool hops_back(const Program& program, std::int64_t start, const Program& decision) {
    return decision.terminal_support && program.profile.jump.at(start) &&
           program.terminal_support == decision.terminal_support;
}

std::vector<MovementChoice> choices_of(const NodeSearch& search, MovementType kind, const GenerationContext& context) {
    return search.choices_fn ? search.choices_fn(kind, context) : generate_choices(kind, context);
}

// Visits the forward choices of the frame's types after `program` in an expansion of `decision`, in type and
// generation order. Backward variants are skipped: the search holds them in reserve, they are not the program's moves.
void for_each_forward_choice(const NodeSearch& search, const std::shared_ptr<const Program>& program,
                             const Program& decision, std::int64_t settings_max_inputs,
                             const std::function<void()>& budget,
                             const std::function<void(MovementChoice& choice)>& visit) {
    const GenerationContext context = expansion_context(search, program, decision, settings_max_inputs, true, budget);
    for (const auto& type : search.frame.types)
        for (auto& choice : choices_of(search, type, context))
            if (!choice.backward_verdict) visit(choice);
}

// A plain run: one grounded input with no jump, case or other contact (meaningful_choice false) that stays on the base's
// named support. meaningful_choice sees only the choice, so it cannot tell a run from a one-input crossing onto another
// face, which stands on that face at its first input; only the supports do. An unsupported base has no plain run.
bool plain_run(const Program& base, const MovementChoice& choice, const Program& child) {
    return choice.profile.duration == 1 && !meaningful_choice(choice) && base.terminal_support &&
           child.terminal_support == base.terminal_support;
}

// Whether `choice`, appended to `base` as `child`, forms a decision node: every choice but a plain run, so a walk-off
// (a one-input crossing or step-up included) is one.
bool forms_node(const Program& base, const MovementChoice& choice, const Program& child) {
    return !plain_run(base, choice, child);
}

// The movement type whose generator builds a transfer table start.
MovementType start_generator(StartKind kind) {
    switch (kind) {
    case StartKind::jump:
    case StartKind::walk_off: return MovementType::normal;
    case StartKind::ceiling:
    case StartKind::grind: return MovementType::ceiling;
    case StartKind::corner_jump_cancel: return MovementType::stepping;
    }
    return MovementType::normal;
}

FrontierExclusion exclusion(const Program& program, ScreenProof proof, std::optional<ExclusionScope> scope) {
    return {program_key(program), program.profile.duration, scope, std::move(proof), {}};
}

// The proposal of `choice` on `parent`, with the decision notes it inherits. Every move ends at its arrival, and one on
// the frame's goal names the goal as its support (a blip-up names none of its own).
std::optional<Program> compose(const NodeSearch& search, const Program& parent, const MovementChoice& choice,
                               std::int64_t settings_max_inputs) {
    std::optional<Program> out = append_choice(parent, choice, settings_max_inputs);
    if (!out) return out;
    const SearchNotes& from = parent.notes;
    SearchNotes& notes = out->notes;
    if (from.decision_point) notes.decision_point = from.decision_point;
    if (from.decision_velocity) notes.decision_velocity = from.decision_velocity;
    if (from.decision_point_source) notes.decision_point_source = from.decision_point_source;
    if (from.decision_point_tick) notes.decision_point_tick = from.decision_point_tick;
    if (from.deferred_side) notes.deferred_side = from.deferred_side;
    if (from.decision_turnaround) notes.decision_turnaround = from.decision_turnaround;
    if (from.restored_run) notes.restored_run = from.restored_run;
    notes.priority_turnaround = from.decision_turnaround.value_or(false);
    const Face& goal = search.gate->geometry().face(search.frame.goal_face);
    if (goal_arrival(*out, goal)) out->terminal_support = goal.name;
    return out;
}

enum class CheckedOutcome { screened, rejected, seen, accepted };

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
    // of a program the check reserved.
    std::optional<ScreenProof> proof;
    std::optional<std::string> reserve;
    // The program's key, once it passes the screens (accepted or seen). Linking the child changes only its search notes,
    // which the key leaves out, so whoever queues, holds or records it reads the key here.
    std::optional<std::string> identity;
};

// `held`: a backward variant being held, checked solve-free (entry and seen): the take screens it later, and policy
// stays out so a held program never counts as a peer.
Checked check(const NodeSearch& search, std::optional<Program>& proposal, const std::array<double, 4>& initial_bounds,
              const std::set<std::string>& seen, const std::set<std::string>* queued, NodeEffects& effects,
              bool held = false) {
    Checked out;
    const std::size_t reserved = effects.minimum_run_exclusions.size();
    const auto note_reserve = [&] {
        if (effects.minimum_run_exclusions.size() > reserved)
            out.reserve = effects.minimum_run_exclusions.back().candidate;
    };
    if (proposal && !held) {  // assess_proposal
        if (std::optional<ScreenProof> proof = search.screen(*proposal, effects)) {
            out.screened = 1;
            out.exclusions.push_back(exclusion(*proposal, *proof, ExclusionScope::owned_proposal));
            out.outcome = CheckedOutcome::screened;
            out.proof = std::move(proof);
            note_reserve();
            return out;
        }
    }
    if (!proposal || !entry_possible(proposal->profile, initial_bounds)) {
        out.outcome = CheckedOutcome::rejected;
        ProgramProof proof;
        proof.reason = proposal ? ProofReason::entry_impossible : ProofReason::no_program;
        out.proof = std::move(proof);
    } else if (std::optional<ExclusionProof> refused = held ? std::nullopt : search.ineligibility(*proposal, effects)) {
        out.policy_rejections = 1;
        ProgramProof refused_proof;
        refused_proof.reason = ProofReason::search_policy;
        out.exclusions.push_back({program_key(*proposal), proposal->profile.duration,
                                  std::nullopt, std::move(refused_proof), {}});
        out.outcome = CheckedOutcome::rejected;
        out.proof = std::move(*refused);
    } else {
        out.identity = program_key(*proposal);
        out.outcome = seen.count(*out.identity) || (queued && queued->count(*out.identity)) ? CheckedOutcome::seen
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
// accepted), `parent` the program the move is composed onto (a faster take-off's run-tick base for those moves).
CandidateEvent candidate_event(const NodeSearch& search, const Program& parent, const MovementChoice& choice,
                      const Program* program, const Checked& checked, CandidateRule rule, SearchEventKind fate) {
    CandidateEvent event;
    for (const CaseEvent& e : choice.profile.case_events) event.movement.cases.push_back(e.movement_case);
    std::size_t run = 0;
    while (run < choice.profile.jump.size() && !choice.profile.jump[run]) ++run;
    const auto node = [](const Program& p) {
        return p.notes.decision_node.value_or(std::optional<std::string>{});
    };
    event.frame = search.frame.frame_id;
    event.parent_node = node(parent).value_or(kFrameStart);
    event.parent_ticks = parent.profile.duration;
    event.rule = std::move(rule);
    event.movement.type = choice.unit.type;
    event.movement.ticks = choice.profile.duration;
    event.movement.run_ticks = static_cast<std::int64_t>(run);
    event.movement.jump = run < choice.profile.jump.size();
    event.movement.support = parent.terminal_support;
    if (choice.side_variant)
        for (const SideCrossing& crossing : choice.side_variant->crossings)
            event.movement.sides.push_back(crossing.side);
    if (!choice.backward.empty()) event.backward_rules = choice.backward;
    if (program) {
        event.candidate = checked.identity ? *checked.identity : program_key(*program);
        event.sibling = sibling_key(*program);
        event.node = node(*program);
        event.movement.target = program->terminal_support;
        event.move_key = move_key(parent, *program);
        const bool turnaround = program->notes.priority_turnaround.value_or(false);
        event.label = comparison_label(*program, search.frame.span_start, std::nullopt, *event.candidate,
                                       turnaround ? ComparisonMode::turnaround : ComparisonMode::ordinary);
    }
    event.fate = fate;
    event.proof = checked.proof;
    event.reserve = checked.reserve;
    return event;
}


// A child's landing: its face, its program and, for an airborne child, the continuation that lands it.
struct Landing {
    std::optional<std::string> face;
    Program program;
    std::optional<MovementChoice> continuation;
};

// Earliest landing on each face, in order found: grounded uses the child, airborne screens its proposals into
// `effects`.
std::vector<Landing> landings_of(const NodeSearch& search, const Program& child, const Program& decision,
                                 std::int64_t settings_max_inputs, const std::array<double, 4>& initial_bounds,
                                 const std::set<std::string>& seen, const std::set<std::string>* queued,
                                 NodeEffects& effects, const std::function<void()>& budget) {
    std::vector<Landing> landings;
    if (child.profile.grounded.back()) {
        landings.push_back({child.terminal_support, child, std::nullopt});
        return landings;
    }
    std::vector<std::pair<std::optional<Program>, MovementChoice>> proposed;
    const auto shared = std::make_shared<const Program>(child);
    for_each_forward_choice(search, shared, decision, settings_max_inputs, budget, [&](MovementChoice& choice) {
        std::optional<Program> c = compose(search, child, choice, settings_max_inputs);
        if (c && c->profile.grounded.back()) proposed.emplace_back(std::move(c), choice);
    });
    std::stable_sort(proposed.begin(), proposed.end(), [](const auto& a, const auto& b) {
        return a.first->profile.duration < b.first->profile.duration;
    });
    for (auto& [c, choice] : proposed) {
        const auto face = c->terminal_support;
        if (std::any_of(landings.begin(), landings.end(), [&](const Landing& l) { return l.face == face; })) continue;
        const Checked landing = check(search, c, initial_bounds, seen, queued, effects);
        if ((landing.outcome == CheckedOutcome::accepted || landing.outcome == CheckedOutcome::seen) &&
            c->profile.grounded.back()) {
            const auto landed_face = c->terminal_support;
            if (std::none_of(landings.begin(), landings.end(), [&](const Landing& l) { return l.face == landed_face; }))
                landings.push_back({landed_face, std::move(*c), std::move(choice)});
        }
    }
    return landings;
}

// Links the child, whose program key is `identity`, to its decision: its decision fields (set only when absent).
void link(const NodeSearch& search, const Program& parent, bool meaningful, Program& child, const std::string& identity,
          bool complete) {
    const SearchNotes& from = parent.notes;
    SearchNotes& notes = child.notes;
    // A parent note not yet set counts as none.
    if (!notes.decision_depth) notes.decision_depth = from.decision_depth.value_or(0) + (meaningful ? 1 : 0);
    if (!notes.last_solved_depth) notes.last_solved_depth = from.last_solved_depth.value_or(0);
    if (!notes.decision_parent) notes.decision_parent = present(meaningful ? from.decision_node : from.decision_parent);
    if (!notes.decision_node)
        notes.decision_node = meaningful
                                  ? std::optional<std::string>{node_identity(identity, search.frame.policy_context)}
                                  : present(from.decision_node);
    if (meaningful && !complete) notes.needs_node_solve = true;
}

}  // namespace

Expansion expand_type(const NodeSearch& search, const Program& parent_program, MovementType kind, std::int64_t cursor,
                      const std::array<double, 4>& initial_bounds,
                      std::int64_t settings_max_inputs, std::int64_t choices_per_type, bool ready, bool ordinary,
                      const std::set<std::string>& seen, const std::function<void()>& budget) {
    const NodeFrame& f = search.frame;
    // This batch's own children, checked beside `seen`: that set grows with the whole search, so it is never copied.
    std::set<std::string> added;
    auto parent = std::make_shared<const Program>(parent_program);
    const GenerationContext context = expansion_context(search, parent, *parent, settings_max_inputs, !ordinary, budget);
    const std::vector<MovementChoice> choices = choices_of(search, kind, context);
    const std::vector<std::string> supports{f.goal_face};
    auto complete = [&](const Program& p) {
        return p.profile.grounded.back() && supported_by(p, supports) && p.profile.duration > 0;
    };
    const std::string next_owner = ordinary ? search.anchors->next_anchor(*parent, f.anchors, f.task_face) : std::string();
    auto target_keys = [&](const Program& child) {
        const std::set<EntryKey> keys = search.anchors->advantageous_targets(*parent, child, next_owner);
        return std::vector<EntryKey>(keys.begin(), keys.end());
    };
    const std::optional<std::string> own_face = parent->terminal_support;
    Expansion expansion;
    std::vector<ProposalRecord>& records = expansion.records;
    auto emits = [&](std::int64_t ordinal) { return ready && (ordinal + 1) % choices_per_type == 0; };
    for (std::size_t ordinal = 0; ordinal < choices.size(); ++ordinal) {
        budget();
        if (static_cast<std::int64_t>(ordinal) < cursor) continue;
        ProposalRecord record;
        record.ordinal = static_cast<std::int64_t>(ordinal);
        std::optional<Program> proposal = compose(search, *parent, choices[ordinal], settings_max_inputs);
        const std::optional<BackwardVerdict>& backward = choices[ordinal].backward_verdict;
        Checked checked = check(search, proposal, initial_bounds, seen, &added, record.effects, backward.has_value());
        record.exclusions = checked.exclusions;
        record.screened = checked.screened;
        record.policy_rejections = checked.policy_rejections;
        record.outcome = proposal_outcome(checked.outcome);
        if (checked.outcome == CheckedOutcome::accepted && backward) {
            // A backward variant is held unscreened, restored after the decision's other moves and reserves and
            // screened when taken (search/frontier.cpp): it has no landings, sets no N and makes nothing ready.
            Program child = std::move(*proposal);
            record.meaningful = forms_node(*parent, choices[ordinal], child);
            record.identity = checked.identity.value();
            link(search, *parent, record.meaningful, child, record.identity, complete(child));
            child.notes.held_backward = backward;
            added.insert(record.identity);
            record.outcome = ProposalOutcome::held_backward;
            record.child = std::move(child);
        } else if (checked.outcome == CheckedOutcome::accepted) {
            Program child = std::move(*proposal);
            // Found before any frontier state changes (landings_of and a hop's natural fit).
            std::vector<std::pair<std::optional<std::string>, std::int64_t>> landed;  // face, ticks after the decision
            std::optional<HopFit> fit;
            std::optional<TransferFit::Position> unreachable;  // a hop's position out of reach
            const bool grounded = child.profile.grounded.back();
            std::vector<EntryKey> targets;
            bool lands = false;
            if (ordinary) {
                targets = target_keys(child);
                lands = grounded || !targets.empty();  // grounded or lands_later
            }
            if (ordinary && lands) {
                const std::int64_t start = parent->profile.duration;
                std::vector<Landing> landings = landings_of(search, child, *parent, settings_max_inputs, initial_bounds,
                                                            seen, &added, record.effects, budget);
                for (const Landing& l : landings) landed.emplace_back(l.face, l.program.profile.duration - start);
                // A jump landing back on its launch face waits unless it naturally fits there (O11).
                const bool back =
                    !landings.empty() && std::all_of(landings.begin(), landings.end(), [&](const Landing& l) {
                        return hops_back(l.program, start, *parent);
                    });
                if (back) {
                    // One landing per face, so a hop has one. It is measured as the prepared fit measures a jump
                    // (measure_jump) on the analysis the screen just built for it, its first choice from this
                    // expansion's context and an airborne child as the prefix its continuation lands from: its fit is
                    // its destination's (and its ceiling's), its total every input to the landing. Null without the
                    // next anchor's guide set.
                    Landing& landing = landings.front();
                    const std::int64_t total = landing.program.profile.duration - start;
                    const auto program = std::make_shared<const Program>(std::move(landing.program));
                    const auto prefix = landing.continuation ? std::make_shared<const Program>(child) : nullptr;
                    const MovementChoice* continuation = landing.continuation ? &*landing.continuation : nullptr;
                    if (const std::optional<std::vector<NumBox>> anchor_set = anchor_guide_set(search, *parent)) {
                        const TransferFit measured = measure_jump(search, *parent, *anchor_set, *context.program,
                                                                  program, choices[ordinal], prefix, continuation);
                        unreachable = measured.unreachable;
                        if (!unreachable) {
                            const FitMeasure* at = destination(measured);
                            // A ceiling hit binding at the decision itself is neutral: no travel yet, so it fits.
                            if (!at || !at->fit ||
                                (measured.ceiling && !measured.ceiling->neutral && !measured.ceiling->fit))
                                fail("A hop's natural fit is unmeasured: " + program_key(*program));
                            fit = HopFit{*at->fit, *parent->terminal_support, total,
                                         measured.ceiling ? measured.ceiling->fit : std::nullopt};
                        }
                    }
                }
            }
            if (unreachable) {
                // The hop cannot be where its rows put it: screened like a screen's proof (user: an empty position
                // prunes the move), neither queued nor held.
                ProgramProof proof;
                proof.reason = ProofReason::fit_position_unreachable;
                proof.input = unreachable->state;
                proof.face = unreachable->face;
                checked.exclusions.push_back(exclusion(child, proof, ExclusionScope::owned_proposal));
                checked.screened = 1;
                checked.outcome = CheckedOutcome::screened;
                checked.proof = std::move(proof);
                record.exclusions = checked.exclusions;
                record.screened = checked.screened;
                record.outcome = ProposalOutcome::screened;
                proposal = std::move(child);  // the screened proposal its record names
            } else {
                record.meaningful = forms_node(*parent, choices[ordinal], child);
                record.side_variant = choices[ordinal].side_variant;
                record.identity = checked.identity.value();
                link(search, *parent, record.meaningful, child, record.identity, complete(child));
                added.insert(record.identity);
                const bool held = fit && !hop_fits(*fit);
                record.outcome = proposal_outcome(checked.outcome, held);
                if (!held) ready = ready || complete(child);
                if (ordinary) {
                    ProposalRecord::Ordinary found{std::move(targets), {}, {}, std::move(fit)};
                    if (lands)  // the expansion's landings on other faces than the decision's
                        for (const auto& [owner, ticks] : landed)
                            if (owner && !(own_face && *owner == *own_face))
                                found.landings.push_back({ticks, *owner, std::nullopt});
                    for (const auto& l : landed)
                        if (!found.landed || l.second < *found.landed) found.landed = l.second;
                    record.ordinary = std::move(found);
                }
                record.child = std::move(child);
            }
        }
        if (search.records) {
            SearchEventKind fate = checked_fate(checked);
            if (record.outcome == ProposalOutcome::held) fate = SearchEventKind::held_same_face;
            if (record.outcome == ProposalOutcome::held_backward) fate = SearchEventKind::held_backward;
            if (record.outcome == ProposalOutcome::queued)
                fate = held_side(choices[ordinal]) ? SearchEventKind::held_side : SearchEventKind::queued;
            const Program* program = record.child ? &*record.child : proposal ? &*proposal : nullptr;
            record.candidate =
                candidate_event(search, *parent, choices[ordinal], program, checked, ExpansionRule{kind, record.ordinal},
                                fate);
            if (record.outcome == ProposalOutcome::held) {
                record.candidate->fit = record.ordinary->fit->fit;
                record.candidate->ceiling_fit = record.ordinary->fit->ceiling;
            }
            record.candidate->backward = backward;
        }
        records.push_back(std::move(record));
        if (emits(records.back().ordinal)) return expansion;
    }
    expansion.finished = true;
    return expansion;
}

HeldScreen screen_held(const NodeSearch& search, Program& program) {
    HeldScreen out;
    out.proof = search.screen(program, out.effects);
    if (out.proof) out.exclusions.push_back(exclusion(program, *out.proof, ExclusionScope::owned_proposal));
    program.notes.held_backward.reset();
    return out;
}

namespace {

// The moves after one grounded base, in type, choice and continuation order, each passed to `move` (duplicates
// included), and each plain run's program to `run` when it is set.
void moves_from(const NodeSearch& search, const std::shared_ptr<const Program>& base, const Program& decision,
                std::int64_t settings_max_inputs, const std::function<void()>& budget,
                const std::function<void(Program&& run)>& run, const std::function<void(CompletedMove&& move)>& move) {
    // Every move ends grounded: a direct one is finished only then, and a flight's continuation always lands.
    const auto finish = [&](Program program, std::shared_ptr<const Program> prefix, const MovementChoice& first,
                            const MovementChoice* continuation) {
        std::string visited = search.anchors->launch(program).value().second;
        move({std::move(visited), std::move(program), std::move(prefix), first,
              continuation ? std::optional<MovementChoice>(*continuation) : std::nullopt, std::nullopt});
    };
    for_each_forward_choice(search, base, decision, settings_max_inputs, budget, [&](MovementChoice& first) {
        budget();
        std::optional<Program> child = append_choice(*base, first, settings_max_inputs);
        if (!child) return;
        if (child->profile.grounded.back()) {
            // A plain run is prepended to a later move; every other grounded child is a move.
            if (!plain_run(*base, first, *child)) finish(std::move(*child), nullptr, first, nullptr);
            else if (run) run(std::move(*child));
            return;
        }
        // The airborne prefix (a ceiling hit, grind or corner jump cancel) is shared by its landings, never a move.
        const auto prefix = std::make_shared<const Program>(std::move(*child));
        for_each_forward_choice(search, prefix, decision, settings_max_inputs, budget, [&](MovementChoice& second) {
            budget();
            if (std::optional<Program> landed = append_choice(*prefix, second, settings_max_inputs))
                finish(std::move(*landed), prefix, first, &second);
        });
    });
}

// The two preparation limits on one launch face L, from the shortest chains of one and two jumps with L's own returns
// as the only setup jumps. H, `hop`, is the shortest return the decision itself generates: a move whose first input
// jumps, landing back on L, its inputs from the decision. Generation's reach decides it (a two-input corner jump cancel
// returns only where L lies past the corner), not a guide, solve or natural fit. Plain runs stay below H and within the
// take-off cap, and a prepared return to L has to finish before two such hops (2H). Without a return only the cap
// applies.
struct PreparationLimits {
    std::int64_t runs = 0;             // the most plain runs on L; none on no named face
    std::optional<std::int64_t> pair;  // 2H, which a prepared return's runs and duration stay below
};

PreparationLimits preparation_limits(const Program& decision, std::optional<std::int64_t> hop) {
    if (!decision.terminal_support) return {};
    if (!hop) return {max_takeoff_run_ticks(), std::nullopt};
    return {std::min(max_takeoff_run_ticks(), *hop - 1), 2 * *hop};
}

}  // namespace

std::vector<CompletedMove> complete_moves(const NodeSearch& search, const Program& base, const Program& decision,
                                          std::int64_t settings_max_inputs, const std::function<void()>& budget) {
    std::vector<CompletedMove> out;
    std::set<std::string> keys;
    moves_from(search, std::make_shared<const Program>(base), decision, settings_max_inputs, budget, nullptr,
               [&](CompletedMove&& move) {
                   if (keys.insert(program_key(move.program)).second) out.push_back(std::move(move));
               });
    return out;
}

std::vector<PreparedMoves> moves_after_runs(const NodeSearch& search, const Program& decision,
                                            std::int64_t settings_max_inputs, const std::function<void()>& budget) {
    std::optional<PreparationLimits> limits;  // set by the decision's own moves, the first level
    std::optional<std::int64_t> shortest;     // the decision's shortest return to L
    std::vector<PreparedMoves> out;
    std::set<std::string> keys;  // the call's moves
    // Each base with the base its last plain run was appended to (none at p = 0).
    using Base = std::pair<std::shared_ptr<const Program>, std::shared_ptr<const Program>>;
    std::vector<Base> level{{std::make_shared<const Program>(decision), nullptr}};
    for (std::int64_t runs = 0; !level.empty(); ++runs) {
        std::vector<Base> next;  // the bases one plain run on, each history once
        std::set<std::string> next_keys;
        for (const Base& entry : level) {
            const std::shared_ptr<const Program>& base = entry.first;
            const auto grow = [&](Program&& child) {
                // A return lasts at least two inputs, so the first level's run is within the limit on a named face.
                const bool within = limits ? runs < limits->runs : decision.terminal_support.has_value();
                if (within && child.profile.duration < settings_max_inputs &&
                    next_keys.insert(program_key(child)).second)
                    next.emplace_back(std::make_shared<const Program>(std::move(child)), base);
            };
            PreparedMoves found{base, entry.second, {}, std::nullopt};
            moves_from(search, base, decision, settings_max_inputs, budget, grow, [&](CompletedMove&& move) {
                // A prepared jump back onto L is compared with two shortest hops; every other move takes the runs'
                // limit alone.
                const bool hop = hops_back(move.program, base->profile.duration, decision);
                const std::int64_t inputs = move.program.profile.duration - decision.profile.duration;
                if (runs == 0 && hop && (!shortest || inputs < *shortest)) shortest = inputs;
                if (runs > 0 && hop && limits->pair && inputs >= *limits->pair) return;
                if (keys.insert(program_key(move.program)).second) found.moves.push_back(std::move(move));
            });
            if (!found.moves.empty()) out.push_back(std::move(found));
        }
        if (!limits) limits = preparation_limits(decision, shortest);
        level = std::move(next);
    }
    return out;
}

std::optional<bool> case_fits(const TransferFit& fit, std::int64_t input) {
    bool found = false, fits = true;
    for (const CaseFit& c : fit.cases) {
        if (c.input != input) continue;
        found = true;
        if (c.measure.neutral) continue;
        const bool fit = c.measure.fit.value().fits;  // missing data throws, whatever came before
        fits = fits && fit;
    }
    if (!found) return std::nullopt;
    return fits;
}

bool hop_fits(const HopFit& fit) { return fit.fit.fits && (!fit.ceiling || fit.ceiling->fits); }

std::vector<PreparedMoves> measure_moves(const NodeSearch& search, const Program& decision,
                                         std::vector<PreparedMoves> groups, const std::function<void()>& budget) {
    const std::optional<std::vector<NumBox>> target = anchor_guide_set(search, decision);
    if (!target || !decision.notes.decision_point || !decision.notes.decision_velocity) return groups;
    const NodeFrame& f = search.frame;
    const std::string next = search.anchors->next_anchor(decision, f.anchors, f.task_face);
    const auto empty = [](const RegionCheck& c) { return c.regions.empty(); };
    std::vector<PreparedMoves> out;
    for (PreparedMoves& group : groups) {
        const Program& base = *group.base;
        const std::int64_t start = base.profile.duration;
        if (start > decision.profile.duration) {
            // The last plain run's support contact on L: the only region its input's rows bind, within the base's own
            // envelopes.
            budget();
            const auto [prepared, analysis] = screened_analysis(search, group.base);
            const std::vector<Owner> owners{{nullptr, group.from->profile.duration}};
            const std::vector<RegionCheck> run = region_checks(base, start - 1, base.terminal_support,
                                                               prepared->result.route, owners, analysis->envelopes);
            if (std::any_of(run.begin(), run.end(), empty)) continue;  // every move starts after that run
            if (!run.empty()) group.run_fit = fit_measure(decision, analysis->coefficients, *target, run.back());
        }
        // A jump, unless it reaches the next anchor: that is the jump the preparation is for.
        const auto measured = [&](const CompletedMove& move) {
            if (!move.first.profile.jump.at(0)) return false;
            const std::vector<Visit> visits = search.anchors->visits(move.program);
            return std::none_of(visits.begin(), visits.end(),
                                [&](const Visit& v) { return v.first > start && v.second == next; });
        };
        std::vector<CompletedMove> kept;
        for (CompletedMove& move : group.moves) {
            if (measured(move)) {
                budget();
                move.fit = measure_jump(search, decision, *target, base, std::make_shared<const Program>(move.program),
                                        move.first, move.prefix, move.continuation ? &*move.continuation : nullptr);
                if (move.fit->unreachable) continue;
            }
            kept.push_back(std::move(move));
        }
        if (kept.empty()) continue;
        group.moves = std::move(kept);
        out.push_back(std::move(group));
    }
    return out;
}

std::vector<TakeoffEntry> faster_takeoff_entries(InteractionGate& gate, const std::optional<Launch>& launch,
                                                       const std::string& next_owner,
                                                       const std::vector<MovementType>& types) {
    const double top = launch ? launch->feet : 0.;  // read only with a launch
    auto enabled = [&](MovementType type) { return std::find(types.begin(), types.end(), type) != types.end(); };
    std::map<EntryKey, TakeoffEntry> entries;  // sorted by key
    auto add = [&](const EntryKey& key, std::int64_t airtime, std::optional<std::string> via,
                   std::optional<std::int64_t> limit) {
        auto it = entries.find(key);
        if (it != entries.end() && airtime >= it->second.airtime) return;
        entries[key] = TakeoffEntry{key, airtime, std::move(via), limit};
    };
    // From the transfer table: a normal jump onto the next owner, per underside or step neighbour its fastest ceiling
    // jump, grind or corner jump cancel onto any face, the walk-offs, and the ground moves. Only landings are read: the
    // take-off search offers no blip.
    const TransferTable& table = gate.transfers(launch);
    std::map<std::string, std::int64_t> jumps_onto;  // a normal jump's airtime onto each face, enabled or not
    const AirborneStart* walk_offs = nullptr;
    for (const AirborneStart& start : table.starts) {
        if (start.kind == StartKind::jump)
            for (const FlightEnding& ending : start.endings)
                if (ending.kind == EndingKind::land) jumps_onto.emplace(ending.target.face, ending.airtime);
        if (!enabled(start_generator(start.kind))) continue;
        if (start.kind == StartKind::walk_off) {
            walk_offs = &start;
            continue;
        }
        for (const FlightEnding& ending : start.endings) {
            if (ending.kind != EndingKind::land) continue;
            switch (start.kind) {
            case StartKind::jump:
                if (ending.target.face == next_owner)
                    add(EntryKey{EntryKind::anchor, next_owner}, ending.airtime, std::nullopt, std::nullopt);
                break;
            case StartKind::ceiling: add(EntryKey{EntryKind::ceiling, start.via}, ending.airtime, {}, {}); break;
            case StartKind::grind: add(EntryKey{EntryKind::grind, start.via}, ending.airtime, {}, {}); break;
            case StartKind::corner_jump_cancel:
                add(EntryKey{EntryKind::corner_jump_cancel, start.via}, ending.airtime, {}, {});
                break;
            case StartKind::walk_off: break;
            }
        }
    }
    // Slab boosts, and step-ups (a walking step onto a step neighbour: its step input is its airtime 1).
    if (enabled(MovementType::stepping))
        for (const GroundMove& move : table.ground) {
            const std::string& face = move.target.face;
            if (move.kind == GroundKind::slab_boost) add(EntryKey{EntryKind::slab_boost, face}, move.airtime, {}, {});
            else add(EntryKey{EntryKind::step, face}, move.airtime, {face}, std::nullopt);
        }
    // Run-offs walk off onto lower landings, or the next owner at the take-off height. A run-off competes with the
    // jump-now landing on the same face, whose airtime limits it.
    if (walk_offs)
        for (const FlightEnding& walk_off : walk_offs->endings) {
            const std::string& face = walk_off.target.face;
            const double u = walk_off.target.feet;
            const auto limit = jumps_onto.find(face);
            if (walk_off.kind != EndingKind::land || !(u < top || (u == top && face == next_owner)) ||
                limit == jumps_onto.end())
                continue;
            add(EntryKey{EntryKind::landing, face}, walk_off.airtime, {face}, limit->second);
        }
    std::vector<TakeoffEntry> out;
    for (auto& [_, entry] : entries) out.push_back(std::move(entry));
    return out;
}

FasterTakeoffs faster_takeoffs(const NodeSearch& search, const Program& program,
                         const std::optional<OrderedMap<std::vector<ReachedBy>, EntryKey>>& reached_runs,
                         const std::optional<std::vector<ExpansionLanding>>& expansion_landings,
                         const std::array<double, 4>& initial_bounds, std::int64_t settings_max_inputs,
                         const std::set<std::string>& seen, const std::function<void()>& budget) {
    const NodeFrame& f = search.frame;
    // A pretend face holds no runs: every take-off leaves on the next input (k = 0), a jump-now being the expansion's.
    const std::optional<Launch> launch = search.anchors->takeoff_launch(program);
    const bool pretend = launch && !launch->supported;
    const std::int64_t max_runs = pretend ? 0 : max_takeoff_run_ticks();
    const std::vector<std::string> supports{f.goal_face};
    auto complete = [&](const Program& p) {
        return p.profile.grounded.back() && supported_by(p, supports) && p.profile.duration > 0;
    };
    FasterTakeoffs out;
    const std::optional<TakeoffSearch>& held = program.notes.takeoff_search;
    const std::optional<std::string> node = held ? held->node : present(program.notes.decision_node);
    const std::string upcoming = search.anchors->next_anchor(program, f.anchors, f.task_face);
    const std::optional<std::string> here = program.terminal_support;
    auto lands = [&](const Program& child) {
        return child.profile.grounded.back() ? child.terminal_support : std::nullopt;
    };
    auto target_keys = [&](const Program& base, const Program& child) {
        const std::string next = search.anchors->next_anchor(base, f.anchors, f.task_face);
        return search.anchors->advantageous_targets(base, child, next);
    };
    auto lands_later = [&](const Program& base, const Program& child) {
        return !child.profile.grounded.back() && !target_keys(base, child).empty();
    };
    std::set<std::string> queued_ids;

    struct Item {
        std::shared_ptr<const Program> base;
        MovementChoice choice;
        std::optional<Program> proposal;
        bool checked = false, has_child = false;
        CheckedOutcome outcome = CheckedOutcome::accepted;  // once checked
        std::string identity;  // the proposal's program key, once it has a child
        std::optional<std::set<EntryKey>> keys;
        std::optional<std::size_t> candidate;  // its event in out.candidates
    };
    std::vector<std::vector<std::shared_ptr<const Program>>> bases{{std::make_shared<const Program>(program)}};
    std::vector<std::shared_ptr<std::vector<Item>>> levels;

    // `role` and `k` (the run ticks before the item's choice) describe the check for the search records: `base` for a
    // run-tick base, `move` for an entry's move, `scan` for a scanned landing.
    auto check_item = [&](Item& item, TakeoffRole role, std::size_t k,
                          const TakeoffEntry* entry = nullptr) -> Item& {
        if (!item.checked) {
            const Checked c = check(search, item.proposal, initial_bounds, seen, &queued_ids, out.effects);
            out.exclusions.push_back({c.exclusions, c.screened, c.policy_rejections});
            if (c.outcome == CheckedOutcome::accepted || c.outcome == CheckedOutcome::seen) {
                item.has_child = true;
                item.identity = c.identity.value();
                link(search, *item.base, forms_node(*item.base, item.choice, *item.proposal), *item.proposal,
                     item.identity, complete(*item.proposal));
            }
            item.outcome = c.outcome;
            item.checked = true;
            if (search.records) {
                // An accepted move's fate is set where it is queued (enqueue); a base stays a base.
                const SearchEventKind fate = c.outcome != CheckedOutcome::accepted ? checked_fate(c)
                    : role == TakeoffRole::base ? SearchEventKind::run_base : SearchEventKind::accepted;
                TakeoffRule rule{role, static_cast<std::int64_t>(k), std::nullopt};
                if (entry) rule.entry = entry->key;
                item.candidate = out.candidates.size();
                out.candidates.push_back(candidate_event(search, *item.base, item.choice,
                                                         item.proposal ? &*item.proposal : nullptr, c,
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
    // The rectangles of the launch face `p` last held the player in (movement/generation); a base always stands there.
    auto held_on_launch = [&](const std::shared_ptr<const Program>& p) {
        const GenerationContext context = expansion_context(search, p, program, settings_max_inputs, true, budget);
        const std::optional<std::vector<Region>> held =
            last_held_rectangles(context, context_geometry(context).face(launch.value().face));
        if (!held) fail("A run-tick base holds the player in no rectangle of its face: " + program_key(*p));
        return *held;
    };
    std::map<const Program*, std::vector<Region>> parents_held;  // by base
    // Whether a plain run's tick holds the player in a rectangle its base did not last hold them in: only then can the
    // screen tell something a later transfer's own screen would not (owner, 2026-12-25: "screening run ticks on the
    // same rectangle is pretty retarded. it only really matters for switching rectangles").
    auto switched = [&](const Item& item) {
        auto parent = parents_held.find(item.base.get());
        if (parent == parents_held.end())
            parent = parents_held.emplace(item.base.get(), held_on_launch(item.base)).first;
        // Not owned: the context reading it lives only inside held_on_launch.
        const std::shared_ptr<const Program> child(std::shared_ptr<const Program>{}, &*item.proposal);
        for (const Region& r : held_on_launch(child))
            if (std::find(parent->second.begin(), parent->second.end(), r) == parent->second.end()) return true;
        return false;
    };
    std::function<std::vector<Item>&(std::size_t)> level = [&](std::size_t k) -> std::vector<Item>& {
        while (levels.size() <= k) {
            if (levels.size() == bases.size()) {
                std::set<std::string> ids;
                std::vector<std::shared_ptr<const Program>> found;
                for (auto& item : *levels.back()) {
                    const Program* child = item.proposal ? &*item.proposal : nullptr;
                    if (forms_node(*item.base, item.choice, *item.proposal) || lands(*child) == upcoming) continue;
                    if (switched(item)) {
                        check_item(item, TakeoffRole::base, levels.size() - 1);
                    } else {
                        // Unchecked: each transfer built after it is checked whole, its run ticks included.
                        item.identity = program_key(*item.proposal);
                        link(search, *item.base, false, *item.proposal, item.identity, complete(*item.proposal));
                        item.has_child = true;
                    }
                    if (item.has_child && ids.insert(item.identity).second)
                        found.push_back(std::make_shared<const Program>(*item.proposal));
                }
                bases.push_back(std::move(found));
            }
            auto items = std::make_shared<std::vector<Item>>();
            for (const auto& base : bases[levels.size()])
                for_each_forward_choice(search, base, program, settings_max_inputs, budget, [&](MovementChoice& choice) {
                    std::optional<Program> c = compose(search, *base, choice, settings_max_inputs);
                    if (!c) return;
                    Item item;
                    item.base = base;
                    item.choice = std::move(choice);
                    item.proposal = std::move(c);
                    items->push_back(std::move(item));
                });
            levels.push_back(items);
        }
        return *levels[k];
    };
    std::map<std::string, std::vector<std::pair<std::optional<std::string>, std::int64_t>>> peeked;
    // A checked item's child's landings.
    auto landing = [&](const Item& item) -> const std::vector<std::pair<std::optional<std::string>, std::int64_t>>& {
        auto found = peeked.find(item.identity);
        if (found == peeked.end()) {
            std::vector<std::pair<std::optional<std::string>, std::int64_t>> times;
            for (const Landing& l : landings_of(search, *item.proposal, program, settings_max_inputs, initial_bounds,
                                                seen, nullptr, out.effects, budget))
                times.emplace_back(l.face, l.program.profile.duration - program.profile.duration);
            found = peeked.emplace(item.identity, std::move(times)).first;
        }
        return found->second;
    };
    struct Found {
        Item* item;
    };
    // The found children's earliest landing (total ticks) and its airtime past the k runs; null without a landing.
    auto built = [&](std::int64_t k, const std::vector<Found>& found) -> std::pair<std::optional<std::int64_t>,
                                                                                    std::optional<std::int64_t>> {
        std::optional<std::int64_t> best;
        for (const auto& f2 : found)
            for (const auto& [_, t] : landing(*f2.item))
                if (!best || t < *best) best = t;
        if (!best) return {};
        return {{*best}, {*best - k}};
    };
    auto decision_node = [](const Item& item) { return present(item.proposal->notes.decision_node); };
    using Landed = std::shared_ptr<std::vector<LandedOwner>>;
    using Kept = std::shared_ptr<std::vector<KeptRun>>;
    auto enqueue = [&](Item& item, const Landed& landed) {
        const Program& child = *item.proposal;
        const bool accepted = item.outcome == CheckedOutcome::accepted;
        if (accepted && queued_ids.insert(item.identity).second) {
            out.queued.push_back({child, forms_node(*item.base, item.choice, *item.proposal), item.identity, item.base,
                                  item.choice.side_variant});
            settle(item, held_side(item.choice) ? SearchEventKind::held_side : SearchEventKind::queued);
        } else if (accepted) {
            settle(item, SearchEventKind::duplicate);
        }
        if (child.profile.grounded.back() || lands_later(*item.base, child))
            for (const auto& [owner, _] : landing(item))
                if (owner) landed->push_back({*owner, decision_node(item)});
    };
    auto realize = [&](const TakeoffEntry& entry, std::int64_t k) {
        std::vector<Found> found;
        for (auto& item : level(k)) {
            const Program& child = *item.proposal;
            const bool jump = item.choice.profile.jump.at(0);
            bool wanted;
            if (!entry.via) {
                if (jump && !item.keys) item.keys = target_keys(*item.base, child);
                wanted = jump && item.keys->count(entry.key);
            } else {
                const auto target = lands(child);
                const std::string& via = *entry.via;
                wanted = !jump && target == via &&
                         (via == upcoming || forms_node(*item.base, item.choice, *item.proposal));
            }
            if (wanted && check_item(item, TakeoffRole::move, static_cast<std::size_t>(k), &entry).has_child)
                found.push_back({&item});
        }
        return found;
    };
    auto nodes_of = [&](const std::vector<Found>& found) {
        std::vector<std::optional<std::string>> nodes;
        for (const auto& f2 : found) nodes.push_back(decision_node(*f2.item));
        return nodes;
    };
    auto record = [&](const EntryKey& key, std::optional<std::int64_t> airtime, std::optional<std::int64_t> k,
                      std::optional<std::int64_t> total, std::optional<std::int64_t> limit, std::int64_t lower,
                      std::int64_t number, TakeoffOutcome outcome,
                      std::vector<std::optional<std::string>> nodes = {}) {
        out.log.push_back({node, key, k, total, airtime, limit, lower, number, outcome, std::move(nodes), {}, {}});
    };
    struct Reserve {
        TakeoffSearch search;
        std::vector<std::optional<std::string>> watch;
        Kept kept;
        Landed landed;
    };
    std::vector<Reserve> reserves;
    auto reserve = [&](std::vector<std::optional<std::string>> watch, TakeoffSearch search, Kept kept = nullptr,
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
        return faster_takeoff_entries(*search.gate, launch, upcoming, f.types);
    };
    // A held search's next run count of `entry`, or its first count from `start`.
    auto next_search = [](const TakeoffEntry& entry, std::int64_t start, std::int64_t N, std::int64_t number) {
        TakeoffSearch search;
        search.kind = TakeoffSearchKind::next;
        search.entry = entry;
        search.start = start;
        search.landing_limit = N;
        search.round = number;
        return search;
    };
    auto take_entry = [&](const TakeoffEntry& entry, std::int64_t start, std::int64_t N, std::int64_t number,
                          const Landed& landed) {
        const std::int64_t A = entry.airtime;
        for (std::int64_t k = start; k <= max_runs; ++k) {
            if (k + A >= N) break;
            const auto found = realize(entry, k);
            if (found.empty()) continue;
            const std::vector<std::optional<std::string>> nodes = nodes_of(found);
            for (const auto& f2 : found) enqueue(*f2.item, landed);
            const auto [total, built_A] = built(k, found);
            record(entry.key, built_A, {k}, total, {N}, 0, number, TakeoffOutcome::kept, nodes);
            if (k + 1 <= max_runs && k + 1 + A < N) reserve(nodes, next_search(entry, k + 1, N, number));
            return;
        }
        record(entry.key, {A}, {}, {}, {N}, 0, number, TakeoffOutcome::unreached);
    };
    auto jumped = [&] {
        std::set<std::optional<std::string>> faces;
        for (auto& item : level(0))
            if (item.choice.profile.jump.at(0)) faces.insert(lands(*item.proposal));
        return faces;
    };
    std::function<void(const std::set<std::string>&, std::int64_t, std::int64_t, const Kept&, std::int64_t,
                       const Landed&, const Landings&, bool)>
        round_ = [&](const std::set<std::string>& dead, std::int64_t lower, std::int64_t N, const Kept& kept,
                     std::int64_t number, const Landed& landed, const Landings& landings, bool widen) {
            struct Pair {
                std::int64_t total, A;
                EntryKey key;
                std::int64_t k;
                TakeoffEntry entry;
            };
            std::vector<Pair> pairs;
            std::optional<std::set<std::optional<std::string>>> reachable;
            for (TakeoffEntry entry : candidates()) {
                const bool is_step = entry.key.kind == EntryKind::step;
                const std::int64_t A = entry.airtime;
                std::vector<std::int64_t> counts;
                if (!entry.via) {
                    for (std::int64_t k = 1; k <= max_runs; ++k)
                        if (lower <= k + A && k + A < N) counts.push_back(k);
                } else if (lower) {
                    continue;  // run-offs and step-ups are offered once per decision, in its first round
                } else if (is_step) {
                    counts = pretend ? std::vector<std::int64_t>{0} : std::vector<std::int64_t>{0, 1};
                } else {
                    std::int64_t limit = entry.limit.value();
                    for (const ExpansionLanding& l : landings)
                        if (l.owner == *entry.via) limit = std::min(limit, l.ticks);
                    entry.limit = limit;
                    if (!reachable) reachable = jumped();
                    // A run-off's walk-off input counts in max_runs; from a pretend face it is the leaving input itself.
                    if (reachable->count(entry.via))
                        for (std::int64_t k = 0; k < (pretend ? 1 : max_runs); ++k)
                            if (k + A < limit) counts.push_back(k);
                }
                // A step-up's step input and a run-off's walk-off input are the first input of their airtimes.
                for (auto k : counts) pairs.push_back({k + A, A, entry.key, k, entry});
            }
            std::stable_sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) {
                return std::tie(a.total, a.A, a.key, a.k) < std::tie(b.total, b.A, b.key, b.k);
            });
            std::set<EntryKey> resolved;
            std::vector<std::pair<std::vector<std::string>, std::vector<HeldEntry>>> beaten;
            for (const auto& pair : pairs) {
                if (resolved.count(pair.key)) continue;
                const bool jump_entry = !pair.entry.via;
                std::set<std::string> beater_nodes;
                bool beaten_here = false;
                for (const KeptRun& m : *kept) {
                    if (jump_entry && m.total <= pair.total && m.airtime <= pair.A &&
                        !(m.total == pair.total && m.airtime == pair.A)) {
                        beaten_here = true;
                        for (const std::optional<std::string>& n2 : m.nodes) beater_nodes.insert(n2.value());
                    }
                }
                if (beaten_here) {
                    resolved.insert(pair.key);
                    record(pair.key, {pair.A}, {pair.k}, {pair.total}, {N}, lower, number,
                           TakeoffOutcome::dominated);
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
                const std::vector<std::optional<std::string>> nodes = nodes_of(found);
                for (const auto& f2 : found) enqueue(*f2.item, landed);
                if (!jump_entry) {
                    record(pair.key, {pair.A}, {pair.k}, {pair.total}, {pair.entry.limit}, lower,
                           number, TakeoffOutcome::kept, nodes);
                    continue;
                }
                const auto [landed_total, landed_A] = built(pair.k, found);
                record(pair.key, landed_A, {pair.k}, landed_total, {N}, lower, number, TakeoffOutcome::kept, nodes);
                if (landed_total)
                    kept->push_back({pair.key, *landed_total, *landed_A, nodes});
                if (pair.k + 1 <= max_runs && pair.k + 1 + pair.A < N)
                    reserve(nodes, next_search(pair.entry, pair.k + 1, N, number));
            }
            for (const auto& pair : pairs)
                if (resolved.insert(pair.key).second) {
                    const std::optional<std::int64_t> limit =
                        pair.entry.limit ? std::optional<std::int64_t>{pair.entry.limit}
                        : !pair.entry.via ? std::optional<std::int64_t>{N}
                                          : std::optional<std::int64_t>{};
                    record(pair.key, {pair.A}, {}, {}, limit, lower, number, TakeoffOutcome::unreached);
                }
            for (auto& [watch, entries] : beaten) {
                TakeoffSearch dominated;
                dominated.kind = TakeoffSearchKind::dominated;
                dominated.entries = std::move(entries);
                dominated.landing_limit = N;
                dominated.round = number;
                std::vector<std::optional<std::string>> watched;
                for (const std::string& n2 : watch) watched.push_back({n2});
                reserve(std::move(watched), std::move(dominated));
            }
            if (widen) {
                const std::string blocked = source(landings, dead)->second;
                if (blocked != upcoming) {
                    std::vector<std::optional<std::string>> watch;
                    for (const ExpansionLanding& l : landings)
                        if (l.owner == blocked) watch.push_back(l.node.value());
                    for (const LandedOwner& l : *landed)
                        if (l.owner == blocked) watch.push_back(l.node);
                    TakeoffSearch widened;
                    widened.kind = TakeoffSearchKind::widen;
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
                const Program& child = *item.proposal;
                const bool jump = item.choice.profile.jump.at(0);
                if (jump && k == 0) continue;
                if (!child.profile.grounded.back()) {
                    if (jump && lands_later(*item.base, child) &&
                        check_item(item, TakeoffRole::scan, static_cast<std::size_t>(k)).has_child) {
                        std::optional<std::pair<std::int64_t, std::string>> best;
                        for (const auto& [owner, t] : landing(item))
                            if (owner && wanted(*owner) && (!best || std::make_pair(t, *owner) < *best)) best = std::make_pair(t, *owner);
                        if (best) found.push_back({&item, best->second, best->first});
                    }
                    continue;
                }
                const auto target = lands(child);
                // Bug S38 (DEFERRED_WORK.md): a pretend face's max_runs is 0, so this drops all its falls and steps.
                if (!target || !wanted(*target) ||
                    (!jump && (k == max_runs ||
                               (*target != upcoming && !forms_node(*item.base, item.choice, *item.proposal)))))
                    continue;
                if (check_item(item, TakeoffRole::scan, static_cast<std::size_t>(k)).has_child)
                    found.push_back({&item, *target, item.proposal->profile.duration - program.profile.duration});
            }
            return found;
        };
        std::vector<Lander> found;
        ScanTarget target = ScanTarget::next;
        std::int64_t k = 0;
        bool hit = false;
        const std::vector<std::pair<ScanTarget, std::function<bool(const std::string&)>>> targets{
            {ScanTarget::next, [&](const std::string& o) { return o == upcoming; }},
            {ScanTarget::block,
             [&](const std::string& o) { return !dead.count(o) && (!here || o != *here) && o != upcoming; }}};
        for (const auto& [candidate, wanted] : targets) {
            for (k = start; k <= max_runs; ++k) {
                found = landers(k, wanted);
                if (!found.empty()) break;
            }
            if (!found.empty()) {
                target = candidate;
                hit = true;
                break;
            }
        }
        if (!hit) {
            record(EntryKey{EntryKind::scan, std::nullopt}, {}, {}, {}, {}, lower, number,
                   TakeoffOutcome::unreached);
            return;
        }
        std::vector<std::optional<std::string>> nodes;
        for (const auto& l : found) nodes.push_back(decision_node(*l.item));
        for (const auto& l : found) enqueue(*l.item, landed);
        // A jump's or a run-off's airtime starts after the k run ticks (a run-off's with its walk-off input).
        const Lander* fastest = &found.front();
        for (const auto& l : found)
            if (l.ticks < fastest->ticks) fastest = &l;
        const std::int64_t N = fastest->ticks, R = k;
        for (const auto& l : found)
            kept->push_back({EntryKey{EntryKind::scan, l.owner}, l.ticks, l.ticks - k, {decision_node(*l.item)}});
        record(EntryKey{EntryKind::scan, std::string(codec::enum_name(target))}, {N - R}, {R}, {N}, {N}, lower,
               number, TakeoffOutcome::kept, nodes);
        if (k + 1 <= max_runs) {
            std::set<std::string> next_dead = dead;
            if (target != ScanTarget::next)
                for (const auto& l : found) next_dead.insert(l.owner);
            TakeoffSearch scanned;
            scanned.kind = TakeoffSearchKind::scan;
            scanned.target = target;
            scanned.dead = std::vector<std::string>(next_dead.begin(), next_dead.end());
            scanned.start = k + 1;
            scanned.lower = N;
            scanned.round = number + 1;
            reserve(nodes, std::move(scanned), kept, landed);
        }
        round_(dead, lower, N, kept, number, landed, landings, false);
    };
    if (held && held->kind == TakeoffSearchKind::next) {
        take_entry(held->entry.value(), held->start.value(), held->landing_limit.value(), held->round,
                   std::make_shared<std::vector<LandedOwner>>());
    } else if (held && held->kind == TakeoffSearchKind::dominated) {
        for (const HeldEntry& h2 : held->entries.value())
            take_entry(h2.entry, h2.start, held->landing_limit.value(), held->round,
                       std::make_shared<std::vector<LandedOwner>>());
    } else if (held && held->kind == TakeoffSearchKind::scan) {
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
        if (held && held->kind == TakeoffSearchKind::widen) {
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
            std::set<EntryKey> entries;
            for (const TakeoffEntry& entry : candidates())
                if (!entry.via) entries.insert(entry.key);
            for (const auto& [key, reached] : reached_runs.value().items) {
                if (!entries.count(key)) continue;
                std::optional<std::int64_t> A;
                std::vector<std::optional<std::string>> nodes;
                for (const auto& [reached_node, ticks] : reached) {
                    nodes.push_back(reached_node);
                    if (ticks && (!A || *ticks < *A)) A = *ticks;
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
