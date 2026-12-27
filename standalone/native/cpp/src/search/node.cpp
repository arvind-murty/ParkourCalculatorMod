// One movement type of an expansion that is not an ordinary decision's: the per-proposal loop with the DFS's screen,
// eligibility, time, hard and run bounds and configuration.
#include "pkc/search/node.hpp"
#include "node_internal.hpp"

#include <algorithm>
#include <cmath>
#include <deque>

#include "../angles.hpp"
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
    ExclusionProof proof;
    if (!within_caps(frame.caps, program))
        proof.reason = ExclusionReason::initial_jump_inputs;
    else if (!program_allowed(*anchors, frame.anchors, frame.group_end, frame.anchor_index, frame.task_face, program))
        proof.reason = ExclusionReason::stage_policy;
    else
        return std::nullopt;
    return proof;
}

std::optional<ScreenProof> NodeSearch::screen(Program& program, NodeEffects& effects) const {
    if (screen_fn) return screen_fn(program, effects);
    std::optional<ExclusionProof> bound = time_bound(program);
    if (!bound) bound = hard_bound(program);
    if (!bound) bound = reserve_slower(program, effects);
    if (!bound) bound = run_bound(program, effects);
    if (bound) return *bound;
    if (std::optional<ProgramProof> proof = gate->check_program(std::make_shared<const Program>(program))) return *proof;
    return std::nullopt;
}

namespace {

struct Heading {
    std::array<double, 2> unit;  // [x, z]
    std::vector<NumBox> target;  // the guide set it aims at
    std::string face;            // the target's face
};

// The last anchor `program` reached, within the frame's encounter group.
std::int64_t reached_anchor(const NodeSearch& search, const Program& program) {
    return std::min(search.anchors->audit(program, search.frame.anchors).reached, search.frame.group_end);
}

// The direction a decision heads: from its decision point toward the anchor guide its objective aims at
// (decision_target); none with no guide left or the point on it.
std::optional<Heading> heading(const NodeSearch& search, const Program& decision) {
    const NodeFrame& f = search.frame;
    const std::int64_t reached = reached_anchor(search, decision);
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
    const std::int64_t reached = reached_anchor(search, decision);
    if (reached + 1 >= static_cast<std::int64_t>(f.guide_plan.points.size())) return std::nullopt;
    return f.guide_plan.sets[static_cast<std::size_t>(reached + 1)];
}

// The generator context of an expansion: `program` is the context's program, `decision` the decision expanding.
GenerationContext expansion_context(const NodeSearch& search, const std::shared_ptr<const Program>& program,
                                    const Program& decision, bool run_ticks,
                                    const std::function<void()>& budget) {
    const NodeFrame& f = search.frame;
    GenerationContext context;
    context.program = program;
    context.state = boundary_state(*program);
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
            BackwardRules rules = f.backward_rules;
            // A solve lands as far forward as it can, but its last move can usually go up to 30% less (what a natural
            // fit allows), so a region back by no more than that is not backward.
            if (rules.closer_margin && decision.notes.last_move)
                rules.closer_margin = std::max(*rules.closer_margin, (1. - kNaturalFitFactor) * *decision.notes.last_move);
            context.forward = Forward{{point.at(0), point.at(1)}, leg_class(toward->unit[0], toward->unit[1]).allowed,
                                      toward->target, toward->face, rules};
        }
    return context;
}

// A region a move's constructed rows bind at the absolute `state`: a landing contact's, a ceiling hit's (`ceiling`), or
// a stepping case's position before its input (`step` set, not `after`) or after it. `face` holds the region on its
// top or underside (a ground case's band carries its launch face as a label), none for the area past a corner unless
// a landing's rows bind there; `regions` are its rectangles within every row at `state`.
struct RegionCheck {
    std::int64_t state = 0;
    std::optional<std::string> face;
    std::vector<Region> regions;
    std::optional<std::size_t> step;  // the case event's index in the program's profile
    bool after = false;
    bool ceiling = false;
};

// The regions bound in `program`'s move from its input `begin`, in state order: each stepping case's position before its
// input (a flight case's lower landing rows, a ground case's band within a jump tick of its position after) and after
// it (its top's region rows, or the area past a corner), each landing contact's region rows, and a ceiling hit's
// rectangle at its hit. A grind's underside binds none. A landing on a case's top, or where a corner's area is, at
// that case's position after is that position, counted once (a slab boost's; a corner jump cancel's flush landing).
// `choice` is the move's one choice, appended at `begin` (null for a plain run, which has no case): every case and
// contact is its own, and a ground case's band and a corner's area come from its own rows. Each position is then held
// within every row the move binds at its state (user: overlapping moves' rows only narrow), whether or not the player
// reaches all of it: the relaxed solve judges reach. `support` labels a ground case's band.
std::vector<RegionCheck> region_checks(const Program& program, std::int64_t begin,
                                       const std::optional<std::string>& support, const Route& route,
                                       const MovementChoice* choice) {
    const Profile& profile = program.profile;
    const std::vector<ConstraintRow>& rows = profile.position_constraints;
    // The choice's own event for the composed case `e`, matched by shifted input and case.
    const auto own_case = [&](const CaseEvent& e) -> const CaseEvent& {
        if (choice)
            for (const CaseEvent& local : choice->profile.case_events)
                if (begin + local.input == e.input && local.movement_case == e.movement_case) return local;
        fail("A measured case at input " + std::to_string(e.input) + " is not its move's own");
    };
    std::vector<RegionCheck> out;
    for (std::size_t i = 0; i < profile.case_events.size(); ++i) {
        const CaseEvent& e = profile.case_events[i];
        const Stepping s = stepping(e);
        if (e.input < begin || s.after == After::underside) continue;
        const CaseEvent& local = own_case(e);
        const std::vector<ConstraintRow>& own = choice->profile.position_constraints;
        RegionCheck before{e.input, std::nullopt, {}, i, false};
        if (s.landing) {
            before.face = s.landing->face;
            before.regions = case_regions(landing_rows(e, rows));
        } else {
            // The band: the input moves at most one jump tick, so the position before is within kJumpTick of the
            // position after on every side (the launch support is a state earlier, so it never cuts it).
            before.face = support;
            Region band = rows_region(after_rows(local, own));
            for (std::size_t k = 0; k < 2; ++k) band[k] -= kJumpTick, band[k + 2] += kJumpTick;
            before.regions = {band};
        }
        out.push_back(std::move(before));
        RegionCheck after{s.state, std::nullopt, {}, i, true};
        if (s.after == After::top) {
            after.face = s.face.value();
            after.regions = case_regions(after_rows(e, rows));
        } else {  // past a corner: open on its far Z side
            after.regions = {rows_region(after_rows(local, own))};
        }
        out.push_back(std::move(after));
    }
    for (const ContactEvent& e : route.profile.profile.contact_events) {
        if (e.axis != Axis::y || !e.face || e.offset < begin) continue;
        const std::int64_t state = contact_region_offset(e);
        if (e.direction == 1) {  // a ceiling hit: its rectangle at its hit
            RegionCheck hit{state, e.face, contact_regions(profile, e), std::nullopt, false};
            hit.ceiling = true;
            out.push_back(std::move(hit));
            continue;
        }
        const auto same = std::find_if(out.begin(), out.end(), [&](const RegionCheck& c) {
            return c.after && c.state == state && (c.face == e.face || !c.face);
        });
        if (same == out.end()) {
            out.push_back({state, e.face, contact_regions(profile, e), std::nullopt, false});
        } else if (!same->face) {  // a corner's area where the landing's rows bind: that landing's face
            same->face = e.face;
            same->regions = contact_regions(profile, e);
        }
    }
    for (RegionCheck& c : out) {
        std::vector<Region> kept;
        const Region bounds = rows_region(tick_rows(rows, c.state));
        for (const Region& r : c.regions)
            if (const std::optional<Region> part = within(r, bounds)) kept.push_back(*part);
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

// The fit at `check` toward `target`, its room through `via` when given: neutral and unmeasured at the decision
// itself, where there is no travel yet.
FitMeasure fit_measure(const Program& decision, const Coefficients& ticks, const std::vector<NumBox>& target,
                       const RegionCheck& check, const std::vector<Region>& via = {}) {
    FitMeasure out{check.state, std::nullopt, check.state == decision.profile.duration};
    if (!out.neutral) out.fit = check_fit(decision, ticks, target, check, via);
    return out;
}

// The one natural-fit measurement of a jump, shared by measure_moves and the hop hold (O11): `program`'s stepping
// positions and destination toward `target`, by its rows alone, and a ceiling hit's rectangle at its hit, every later
// position's room running through it. `program` is the `first` choice appended to `base` (the decision, or a
// run-prepared base on its face).
TransferFit measure_jump(const NodeSearch& search, const Program& decision, const std::vector<NumBox>& target,
                         const Program& base, const std::shared_ptr<const Program>& program,
                         const MovementChoice& first) {
    const std::shared_ptr<const GatePrepared> prepared = search.gate->prepared(program);
    const Route& route = prepared->result.route;
    TransferFit fit;
    const std::vector<RegionCheck> checks =
        region_checks(*program, base.profile.duration, base.terminal_support, route, &first);
    const std::shared_ptr<const Coefficients> compiled = search.gate->coefficients(route, prepared->result.plan);
    const Coefficients& ticks = *compiled;
    const RegionCheck* ceiling = nullptr;  // a whole move has one start, so at most one hit
    // The destination is the move's last region: its landing's, or a case's position after. A move ends at its first
    // landing, so no other landing region precedes it, and it never ends at its ceiling hit.
    for (std::size_t i = 0; i < checks.size(); ++i) {
        const RegionCheck& check = checks[i];
        const bool last = i + 1 == checks.size();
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

// The face `child` hops back onto (O11): it jumps on its first input after `decision` and ends on the face the decision
// stands on, a pretend face standing for the face it lies over. None for any other move.
std::optional<std::string> hop_face(const NodeSearch& search, const Program& child, const Program& decision) {
    if (!child.profile.jump.at(decision.profile.duration)) return std::nullopt;
    const std::optional<Launch> from = search.anchors->takeoff_launch(decision), to = search.anchors->takeoff_launch(child);
    if (!from || !to || from->face != to->face) return std::nullopt;
    return to->face;
}

// Where a hop back lands on its face: its destination or, for one that blips past a corner onto a pretend face, its
// landing on the face below. The area past the corner lies over no face, so its room says nothing about the hop.
const FitMeasure* hop_landing(const Program& child, const TransferFit& fit) {
    if (child.terminal_support || !fit.destination_case) return destination(fit);
    const std::int64_t input = fit.cases.at(*fit.destination_case).input;
    const bool past_corner = std::any_of(child.profile.case_events.begin(), child.profile.case_events.end(),
                                         [&](const CaseEvent& e) { return e.input == input && stepping(e).after == After::corner; });
    if (!past_corner) return destination(fit);
    for (const CaseFit& c : fit.cases)
        if (c.input == input && !c.after) return &c.measure;
    return nullptr;
}

std::vector<MovementChoice> choices_of(const NodeSearch& search, MovementType kind, const GenerationContext& context) {
    return search.choices_fn ? search.choices_fn(kind, context) : generate_choices(kind, context);
}

// Visits the forward choices of the frame's types for `context` (expansion_context), in type and generation order.
// Backward variants are skipped: the search holds them in reserve, they are not the program's moves.
void for_each_forward_choice(const NodeSearch& search, const GenerationContext& context,
                             const std::function<void(MovementChoice& choice)>& visit) {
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

// The face `program` stands on at its end, as the take-off search names landing faces (face_key of
// AnchorScene::takeoff_launch): none on no face.
std::optional<EntryKey> landing_face(const NodeSearch& search, const Program& program) {
    const std::optional<Launch> launch = search.anchors->takeoff_launch(program);
    return launch ? std::optional<EntryKey>{face_key(*launch)} : std::nullopt;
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
std::optional<Program> compose(const NodeSearch& search, const Program& parent, const MovementChoice& choice) {
    std::optional<Program> out = append_choice(parent, choice);
    if (!out) return out;
    const SearchNotes& from = parent.notes;
    SearchNotes& notes = out->notes;
    if (from.decision_point) notes.decision_point = from.decision_point;
    if (from.decision_velocity) notes.decision_velocity = from.decision_velocity;
    if (from.decision_point_source) notes.decision_point_source = from.decision_point_source;
    if (from.decision_point_tick) notes.decision_point_tick = from.decision_point_tick;
    if (from.last_move) notes.last_move = from.last_move;
    if (from.deferred_side) notes.deferred_side = from.deferred_side;
    if (from.decision_turnaround) notes.decision_turnaround = from.decision_turnaround;
    if (from.restored_run) notes.restored_run = from.restored_run;
    if (from.held_hops) notes.held_hops = from.held_hops;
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
    // The program's keys, once it passes the screens (accepted or seen). Linking the child changes only its search
    // notes, which the keys leave out, so whoever queues, holds or records it reads them here.
    std::optional<ProgramKeys> keys;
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
        out.keys = program_keys(*proposal);
        const std::string& identity = out.keys->program;
        out.outcome = seen.count(identity) || (queued && queued->count(identity)) ? CheckedOutcome::seen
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
        const ProgramKeys keys = checked.keys ? *checked.keys : program_keys(*program);
        event.candidate = keys.program;
        event.sibling = keys.sibling;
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


// Links the child, whose keys are `keys`, to its decision: its sibling key and its decision fields (set only when
// absent).
void link(const NodeSearch& search, const Program& parent, bool meaningful, Program& child, const ProgramKeys& keys,
          bool complete) {
    const SearchNotes& from = parent.notes;
    SearchNotes& notes = child.notes;
    notes.sibling = keys.sibling;
    // A parent note not yet set counts as none.
    if (!notes.decision_depth) notes.decision_depth = from.decision_depth.value_or(0) + (meaningful ? 1 : 0);
    if (!notes.last_solved_depth) notes.last_solved_depth = from.last_solved_depth.value_or(0);
    if (!notes.decision_parent) notes.decision_parent = present(meaningful ? from.decision_node : from.decision_parent);
    if (!notes.decision_node)
        notes.decision_node = meaningful
                                  ? std::optional<std::string>{node_identity(keys.program, search.frame.policy_context)}
                                  : present(from.decision_node);
    if (meaningful && !complete) notes.needs_node_solve = true;
}

}  // namespace

std::vector<ProposalRecord> expand_type(const NodeSearch& search, const Program& parent_program, MovementType kind,
                                        const std::array<double, 4>& initial_bounds, bool ordinary,
                                        const std::set<std::string>& seen, const std::function<void()>& budget) {
    const NodeFrame& f = search.frame;
    // This batch's own children, checked beside `seen`: that set grows with the whole search, so it is never copied.
    std::set<std::string> added;
    auto parent = std::make_shared<const Program>(parent_program);
    const GenerationContext context = expansion_context(search, parent, *parent, !ordinary, budget);
    const std::vector<MovementChoice> choices = choices_of(search, kind, context);
    const std::vector<std::string> supports{f.goal_face};
    auto complete = [&](const Program& p) {
        return p.profile.grounded.back() && supported_by(p, supports) && p.profile.duration > 0;
    };
    const std::optional<EntryKey> own_face = landing_face(search, *parent);
    const std::optional<HeldHops>& hops = parent->notes.held_hops;
    const std::optional<Launch> stands = search.anchors->takeoff_launch(*parent);
    const std::int64_t held_hops = hops && stands && hops->face == stands->face ? hops->count : 0;
    // The run ticks the parent ends in, since its decision. Without the cap a turnaround whose jump never works out
    // would run on for ever.
    std::int64_t runs = 0;
    const Profile& before = parent->profile;
    for (std::int64_t t = before.duration - 1;
         t >= parent->notes.decision_point_tick.value_or(0) && before.grounded[t] && !before.jump[t]; --t)
        ++runs;
    const bool no_more_runs = !ordinary && runs >= max_takeoff_run_ticks();
    std::vector<ProposalRecord> records;
    for (std::size_t ordinal = 0; ordinal < choices.size(); ++ordinal) {
        budget();
        ProposalRecord record;
        record.ordinal = static_cast<std::int64_t>(ordinal);
        std::optional<Program> proposal = compose(search, *parent, choices[ordinal]);
        if (no_more_runs && proposal && plain_run(*parent, choices[ordinal], *proposal)) continue;
        const std::optional<BackwardVerdict>& backward = choices[ordinal].backward_verdict;
        Checked checked = check(search, proposal, initial_bounds, seen, &added, record.effects, backward.has_value());
        record.exclusions = checked.exclusions;
        record.screened = checked.screened;
        record.policy_rejections = checked.policy_rejections;
        record.outcome = proposal_outcome(checked.outcome);
        if (checked.outcome == CheckedOutcome::accepted && backward) {
            // A backward variant is held unscreened, restored after the decision's other moves and reserves and
            // screened when taken (search/frontier.cpp): it has no landings, sets no face's N and makes nothing ready.
            Program child = std::move(*proposal);
            record.meaningful = forms_node(*parent, choices[ordinal], child);
            record.identity = checked.keys.value().program;
            link(search, *parent, record.meaningful, child, *checked.keys, complete(child));
            child.notes.held_backward = backward;
            added.insert(record.identity);
            record.outcome = ProposalOutcome::held_backward;
            record.child = std::move(child);
        } else if (checked.outcome == CheckedOutcome::accepted) {
            Program child = std::move(*proposal);
            // Found before any frontier state changes (a hop's natural fit).
            std::optional<HopFit> fit;
            if (ordinary) {
                const std::int64_t start = parent->profile.duration;
                // A jump landing back on its launch face waits unless it naturally fits there (O11).
                if (const std::optional<std::string> face = hop_face(search, child, *parent)) {
                    // It is measured as the prepared fit measures a jump (measure_jump), its choice from this
                    // expansion's context: its fit is its landing's on the face (and its ceiling's), its total every
                    // input of the move. Null without the next anchor's guide set.
                    const std::int64_t total = child.profile.duration - start;
                    const auto program = std::make_shared<const Program>(child);
                    if (const std::optional<std::vector<NumBox>> anchor_set = anchor_guide_set(search, *parent)) {
                        const TransferFit measured = measure_jump(search, *parent, *anchor_set, *context.program,
                                                                  program, choices[ordinal]);
                        const FitMeasure* at = hop_landing(child, measured);
                        // A ceiling hit binding at the decision itself is neutral: no travel yet, so it fits.
                        if (!at || !at->fit ||
                            (measured.ceiling && !measured.ceiling->neutral && !measured.ceiling->fit))
                            fail("A hop's natural fit is unmeasured: " + program_key(*program));
                        fit = HopFit{*at->fit, *face, total,
                                     measured.ceiling ? measured.ceiling->fit : std::nullopt};
                    }
                }
            }
            if (fit && !hop_fits(*fit) && held_hops >= kMostHeldHops) {
                ExclusionProof proof;
                proof.reason = ExclusionReason::held_hop_limit;
                ProgramProof refused;  // as check() records a policy refusal
                refused.reason = ProofReason::search_policy;
                checked.exclusions.push_back(exclusion(child, std::move(refused), std::nullopt));
                record.exclusions = checked.exclusions;
                checked.policy_rejections = 1;
                checked.outcome = CheckedOutcome::rejected;
                checked.proof = std::move(proof);
                record.policy_rejections = checked.policy_rejections;
                record.outcome = ProposalOutcome::rejected;
                proposal = std::move(child);  // the refused proposal its record names
            } else {
                record.meaningful = forms_node(*parent, choices[ordinal], child);
                record.side_variant = choices[ordinal].side_variant;
                record.identity = checked.keys.value().program;
                link(search, *parent, record.meaningful, child, *checked.keys, complete(child));
                added.insert(record.identity);
                const bool held = fit && !hop_fits(*fit);
                if (held) child.notes.held_hops = HeldHops{fit->face, held_hops + 1};
                record.outcome = proposal_outcome(checked.outcome, held);
                if (ordinary) {
                    ProposalRecord::Ordinary found{{}, std::move(fit)};
                    // The expansion's landings on other faces than the decision's, by landing face (a pretend face
                    // its own), each face's N for the take-off search.
                    if (const std::optional<EntryKey> face = landing_face(search, child); face && face != own_face)
                        found.landings.push_back(
                            {child.profile.duration - parent->profile.duration, *face, std::nullopt});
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
    }
    return records;
}

HeldScreen screen_held(const NodeSearch& search, Program& program) {
    HeldScreen out;
    out.proof = search.screen(program, out.effects);
    if (out.proof) out.exclusions.push_back(exclusion(program, *out.proof, ExclusionScope::owned_proposal));
    program.notes.held_backward.reset();
    return out;
}

GuideDistance guide_distance(const NodeSearch& search, const Program& program) {
    const GuidePlan& guides = search.frame.guide_plan;
    const std::vector<double>& point = program.notes.decision_point.value();
    const std::vector<double>& velocity = program.notes.decision_velocity.value();
    const std::optional<std::int64_t> i =
        decision_index(guides, reached_anchor(search, program), GuidePoint{point.at(0), 0., point.at(1)});
    if (!i) fail("A solved sibling has no guide left: only a program on the frame's goal has none");
    const auto index = static_cast<std::size_t>(*i);
    const GuidePoint free{point.at(0) + velocity.at(0), 0., point.at(1) + velocity.at(1)};
    const GuidePoint target = nearest(guides.sets.at(index), free);
    return {*i, guides.anchors.at(index), std::hypot(target[0] - free[0], target[2] - free[2])};
}

bool solved(const Program& program) { return program.notes.decision_point_tick == program.profile.duration; }

namespace {

// Two solved siblings end alike when their X, Z and both speeds are this close, in blocks (and per tick): overlapping
// rectangles solved to one point. Solved duplicates differ by the solver's precision, under 1e-3; the closest pair of
// different ends measured (Real11) by 8.6e-3 in position or 2.8e-3 in speed.
constexpr double kSameEnd = 1e-3;

}  // namespace

bool ends_alike(const Program& a, const Program& b) {
    if (!solved(a) || !solved(b)) return false;
    const SearchNotes &p = a.notes, &q = b.notes;
    for (const std::size_t axis : {0, 1})
        if (std::abs(p.decision_point->at(axis) - q.decision_point->at(axis)) > kSameEnd ||
            std::abs(p.decision_velocity->at(axis) - q.decision_velocity->at(axis)) > kSameEnd)
            return false;
    return true;
}

std::optional<SolvedLanding> solved_landing(const NodeSearch& search, const Program& program) {
    if (!solved(program) || program.profile.duration == 0 || program.notes.takeoff_search ||
        !program.profile.grounded.back() || program.notes.aims_past_turn.value_or(false))
        return std::nullopt;
    const std::optional<EntryKey> face = landing_face(search, program);
    if (!face) return std::nullopt;
    // Over the whole route: reached_anchor stops at the frame's group, which an arrival has passed.
    const std::int64_t reached = search.anchors->audit(program, search.frame.anchors).reached;
    if (reached + 1 >= static_cast<std::int64_t>(search.frame.guide_plan.points.size())) return std::nullopt;
    return SolvedLanding{search.frame.frame_id, present(program.notes.decision_node).value_or(kFrameStart), *face, reached,
                         std::make_shared<Program>(program)};
}

namespace {

// How close to the slower landing's point the faster path is made to land, in blocks: the solver's precision.
constexpr double kPin = 1e-3;
// The speed the faster one may lack: the pin moves its position, and so position plus speed, by that much.
constexpr double kSpeedSlack = kPin;
// The same for the sideways speed, whose range carries the pin and the speed's slack at both ends.
constexpr double kSidewaysSlack = 3 * kPin;

// Whether `faster` can land where `slower` does with at least its speed along (ux, uz) and its speed sideways: its
// relaxed path solved again, its end held at the slower one's point.
bool lands_as_fast(const NodeSearch& search, const std::shared_ptr<const Program>& faster, const Program& slower,
                   double ux, double uz) {
    const std::vector<double>&at = slower.notes.decision_point.value(), &speed = slower.notes.decision_velocity.value();
    const std::int64_t end = faster->profile.duration;
    const Region pin{at.at(0) - kPin, at.at(1) - kPin, at.at(0) + kPin, at.at(1) + kPin};
    // Position plus speed along a direction, which each solve maximizes.
    const auto aimed = [&](double x, double z) {
        return DiskObjective{end, Axis::x, ObjectiveSense::maximize, degrees(std::atan2(-x, z)),
                             NumericalObjectiveKind::coast, 1.};
    };
    const auto along = [&](const std::vector<double>& v, double x, double z) { return x * v[0] + z * v[1]; };
    for (DiskSpec& spec : search.gate->pinned(faster, finite_rows(1, pin, end))) {
        search.gate->count("pinnedSolves");
        spec.objective = aimed(ux, uz);
        const DiskDecision best = disk_solve(spec, {}, std::nullopt);
        const double wanted = along(at, ux, uz) + along(speed, ux, uz) - kSpeedSlack;
        if (best.outcome != DiskOutcome::feasible || best.objective.value() < wanted) continue;
        const DiskLevel at_least{*spec.objective, wanted};
        bool within = true;
        for (const double side : {1., -1.}) {
            const double x = -side * uz, z = side * ux;
            search.gate->count("pinnedSolves");
            spec.objective = aimed(x, z);
            const DiskDecision most = disk_solve(spec, {}, at_least);
            within = within && most.outcome == DiskOutcome::feasible &&
                     along(speed, x, z) <= most.objective.value() - along(at, x, z) + kSidewaysSlack;
        }
        if (within) return true;
    }
    return false;
}

}  // namespace

const SolvedLanding* beaten_by(const NodeSearch& search, const SolvedLanding& slower) {
    if (!search.landings) return nullptr;
    // Toward the next anchor's guide, whatever turn the landing is near.
    const std::vector<double>& at = slower.program->notes.decision_point.value();
    const GuidePoint from{at.at(0), 0., at.at(1)};
    const GuidePoint to = nearest(search.frame.guide_plan.sets.at(static_cast<std::size_t>(slower.reached + 1)), from);
    const double dx = to[0] - from[0], dz = to[2] - from[2], length = std::hypot(dx, dz);
    if (length <= 1e-12) return nullptr;
    for (const SolvedLanding& faster : *search.landings) {
        if (faster.program->profile.duration >= slower.program->profile.duration || !(faster.face == slower.face) ||
            faster.reached != slower.reached)
            continue;
        if (search.lands_fn ? search.lands_fn(*faster.program, *slower.program)
                            : lands_as_fast(search, faster.program, *slower.program, dx / length, dz / length))
            return &faster;
    }
    return nullptr;
}

namespace {

// The moves after one grounded base, in type and choice order, each passed to `move` (duplicates included), and each
// plain run's program to `run` when it is set. Every choice from the ground ends grounded, so each child but a plain
// run is a move.
void moves_from(const NodeSearch& search, const std::shared_ptr<const Program>& base, const Program& decision,
                const std::function<void()>& budget,
                const std::function<void(Program&& run)>& run, const std::function<void(CompletedMove&& move)>& move) {
    const GenerationContext context = expansion_context(search, base, decision, true, budget);
    for_each_forward_choice(search, context, [&](MovementChoice& first) {
        budget();
        std::optional<Program> child = append_choice(*base, first);
        if (!child) return;
        if (plain_run(*base, first, *child)) {
            if (run) run(std::move(*child));
            return;
        }
        std::string visited = search.anchors->launch(*child).value().second;
        move({std::move(visited), std::move(*child), first, std::nullopt});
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
                                          const std::function<void()>& budget) {
    std::vector<CompletedMove> out;
    std::set<std::string> keys;
    moves_from(search, std::make_shared<const Program>(base), decision, budget, nullptr,
               [&](CompletedMove&& move) {
                   if (keys.insert(program_key(move.program)).second) out.push_back(std::move(move));
               });
    return out;
}

std::vector<PreparedMoves> moves_after_runs(const NodeSearch& search, const Program& decision,
                                            const std::function<void()>& budget) {
    std::optional<PreparationLimits> limits;  // set by the decision's own moves, the first level
    std::optional<std::int64_t> shortest;     // the decision's shortest return to L
    std::vector<PreparedMoves> out;
    std::set<std::string> keys;  // the call's moves
    std::vector<std::shared_ptr<const Program>> level{std::make_shared<const Program>(decision)};
    for (std::int64_t runs = 0; !level.empty(); ++runs) {
        std::vector<std::shared_ptr<const Program>> next;  // the bases one plain run on, each history once
        std::set<std::string> next_keys;
        for (const std::shared_ptr<const Program>& base : level) {
            const auto grow = [&](Program&& child) {
                // A return lasts at least two inputs, so the first level's run is within the limit on a named face.
                const bool within = limits ? runs < limits->runs : decision.terminal_support.has_value();
                if (within && next_keys.insert(program_key(child)).second)
                    next.push_back(std::make_shared<const Program>(std::move(child)));
            };
            PreparedMoves found{base, {}, std::nullopt};
            moves_from(search, base, decision, budget, grow, [&](CompletedMove&& move) {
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
    for (PreparedMoves& group : groups) {
        const Program& base = *group.base;
        const std::int64_t start = base.profile.duration;
        if (start > decision.profile.duration) {
            // The last plain run's support contact on L: the only region its input's rows bind.
            budget();
            const std::shared_ptr<const GatePrepared> prepared = search.gate->prepared(group.base);
            const Route& route = prepared->result.route;
            const std::vector<RegionCheck> run = region_checks(base, start - 1, base.terminal_support, route, nullptr);
            if (!run.empty())
                group.run_fit = fit_measure(decision, *search.gate->coefficients(route, prepared->result.plan), *target,
                                            run.back());
        }
        // A jump, unless it reaches the next anchor: that is the jump the preparation is for.
        const auto measured = [&](const CompletedMove& move) {
            if (!move.first.profile.jump.at(0)) return false;
            const std::vector<Visit> visits = search.anchors->visits(move.program);
            return std::none_of(visits.begin(), visits.end(),
                                [&](const Visit& v) { return v.first > start && v.second == next; });
        };
        for (CompletedMove& move : group.moves) {
            if (!measured(move)) continue;
            budget();
            move.fit = measure_jump(search, decision, *target, base, std::make_shared<const Program>(move.program),
                                    move.first);
        }
    }
    return groups;
}

EntryKey face_key(const Launch& launch) {
    if (launch.supported) return EntryKey{EntryKind::face, launch.face, std::nullopt};
    return EntryKey{EntryKind::pretend_face, launch.face, launch.feet};
}

std::pair<std::int64_t, std::int64_t> takeoff_runs(StartClass start, bool pretend) {
    using Runs = std::pair<std::int64_t, std::int64_t>;
    const std::int64_t cap = max_takeoff_run_ticks();
    if (pretend) return start == StartClass::jumping ? Runs{1, 0} : Runs{0, 0};
    switch (start) {
    case StartClass::jumping: return {1, cap};
    case StartClass::walk_off: return {0, cap - 1};
    case StartClass::step: return {0, 1};
    }
    return {1, 0};
}

std::vector<TakeoffEntry> faster_takeoff_entries(InteractionGate& gate, const std::optional<Launch>& launch,
                                                 const std::vector<MovementType>& types) {
    const bool pretend = launch && !launch->supported;
    const std::optional<EntryKey> own = launch ? std::optional<EntryKey>{face_key(*launch)} : std::nullopt;
    auto enabled = [&](MovementType type) { return std::find(types.begin(), types.end(), type) != types.end(); };
    std::set<std::tuple<EntryKey, StartClass, std::int64_t>> found;  // sorted by face, start class and airtime
    auto add = [&](const Launch& target, StartClass start, std::int64_t airtime) {
        const EntryKey key = face_key(target);
        const auto [first, last] = takeoff_runs(start, pretend);
        if (key != own && first <= last) found.insert({key, start, airtime});
    };
    const TransferTable& table = gate.transfers(launch);
    for (const AirborneStart& start : table.starts) {
        const StartClass leaves = start_class(start.kind);
        // A blip family ending is stepping's after a jump, corner jump cancel or walk-off, ceiling's after a ceiling
        // hit or grind (as generation calls ground_flight_cases).
        const bool under = start.kind == StartKind::ceiling || start.kind == StartKind::grind;
        const MovementType blips = under ? MovementType::ceiling : MovementType::stepping;
        for (const FlightEnding& ending : start.endings)
            if (enabled(ending.kind == EndingKind::land ? start_generator(start.kind) : blips))
                add(ending.target, leaves, ending.airtime);
    }
    // Slab boosts jump; step-ups walk (a walking step onto a step neighbour: its step input is its airtime 1).
    if (enabled(MovementType::stepping))
        for (const GroundMove& move : table.ground)
            add(move.target, start_class(move.kind), move.airtime);
    std::vector<TakeoffEntry> out;
    for (const auto& [key, start, airtime] : found) {
        const auto [first, last] = takeoff_runs(start, pretend);
        out.push_back({key, start, airtime, first, last});
    }
    return out;
}

FasterTakeoffs faster_takeoffs(const NodeSearch& search, const Program& program,
                               const std::optional<std::vector<ExpansionLanding>>& expansion_landings,
                               const std::array<double, 4>& initial_bounds, const std::set<std::string>& seen,
                               const std::function<void()>& budget) {
    // The fewest-total transfer per landing face (owner, 2026-12-24: "per-landing face (with pretend faces treated
    // similarly: as distinct) minimum total-tick transfer ... should be our overarching principle"): for every face M
    // other than the decision's own L, the run ticks plus a departure with the fewest total ticks, below M's own N
    // (its fastest queued jump-now landing; without one, within the run cap), every transfer tied at that total kept.
    const NodeFrame& f = search.frame;
    // A pretend face holds no runs: every take-off leaves on the next input (k = 0), a jump-now being the expansion's.
    const std::optional<Launch> launch = search.anchors->takeoff_launch(program);
    const bool pretend = launch && !launch->supported;
    const std::optional<EntryKey> own = launch ? std::optional<EntryKey>{face_key(*launch)} : std::nullopt;
    const std::vector<std::string> supports{f.goal_face};
    auto complete = [&](const Program& p) {
        return p.profile.grounded.back() && supported_by(p, supports) && p.profile.duration > 0;
    };
    FasterTakeoffs out;
    const std::optional<TakeoffSearch>& held = program.notes.takeoff_search;
    const std::optional<std::string> node = held ? held->node : present(program.notes.decision_node);
    const std::string upcoming = search.anchors->next_anchor(program, f.anchors, f.task_face);
    std::set<std::string> queued_ids;

    // A move the search made after a run-tick base, with its check once checked.
    struct Item {
        std::shared_ptr<const Program> base;
        MovementChoice choice;
        std::optional<Program> proposal;
        bool checked = false, has_child = false;
        CheckedOutcome outcome = CheckedOutcome::accepted;  // once checked
        std::string identity;  // the proposal's program key, once it has a child
    };
    // Each search starts from the decision alone and makes only the moves it tries (owner, 2026-12-25: "we basically
    // just want to generate the 14s, and then if they all fail, generate the 15s"), so nothing is kept between a
    // decision's searches.
    std::vector<std::vector<std::shared_ptr<const Program>>> bases{{std::make_shared<const Program>(program)}};
    std::deque<Item> items;  // every move made, at a fixed address
    std::map<const Item*, std::size_t> candidate_of;  // a checked move's event in out.candidates
    // Links and events name this call's decision: every base's link fields equal its decision's.
    const std::optional<std::string> decision = program.notes.decision_node.value_or(std::optional<std::string>{});

    // `role` and `k` (the run ticks before the item's choice) describe the check for the search records: `base` for a
    // run-tick base, `move` for a transfer (`entry` its landing face).
    auto check_item = [&](Item& item, TakeoffRole role, std::size_t k, const EntryKey* entry = nullptr) -> Item& {
        if (!item.checked) {
            const Checked c = check(search, item.proposal, initial_bounds, seen, &queued_ids, out.effects);
            out.exclusions.push_back({c.exclusions, c.screened, c.policy_rejections});
            if (c.outcome == CheckedOutcome::accepted || c.outcome == CheckedOutcome::seen) {
                item.has_child = true;
                item.identity = c.keys.value().program;
                link(search, program, forms_node(*item.base, item.choice, *item.proposal), *item.proposal, *c.keys,
                     complete(*item.proposal));
            }
            item.outcome = c.outcome;
            item.checked = true;
            if (search.records) {
                // An accepted move's fate is set where it is queued (enqueue); a base stays a base.
                const SearchEventKind fate = c.outcome != CheckedOutcome::accepted ? checked_fate(c)
                    : role == TakeoffRole::base ? SearchEventKind::run_base : SearchEventKind::accepted;
                TakeoffRule rule{role, static_cast<std::int64_t>(k), std::nullopt};
                if (entry) rule.entry = *entry;
                candidate_of[&item] = out.candidates.size();
                out.candidates.push_back(candidate_event(search, *item.base, item.choice,
                                                         item.proposal ? &*item.proposal : nullptr, c,
                                                         std::move(rule), fate));
                out.candidates.back().parent_node = decision.value_or(kFrameStart);
            }
        }
        return item;
    };
    // A queued move's final fate at generation in its candidate event.
    auto settle = [&](const Item& item, SearchEventKind fate) {
        const auto found = candidate_of.find(&item);
        if (found == candidate_of.end()) return;
        CandidateEvent& event = out.candidates[found->second];
        if (event.fate == SearchEventKind::accepted) event.fate = fate;
    };
    // The rectangle of the launch face the context's program last held the player in (movement/generation); a base
    // always stands there.
    auto held_on_launch = [&](const GenerationContext& context) {
        const std::optional<Region> held =
            last_held_rectangle(context, context_geometry(context).face(launch.value().face));
        if (!held)
            fail("A run-tick base holds the player in no rectangle of its face: " + program_key(*context.program));
        return *held;
    };
    // Each base's generation context, built once: rebuilding it for every total took a third of the search.
    std::map<const Program*, GenerationContext> contexts;
    auto context_of = [&](const std::shared_ptr<const Program>& base) -> GenerationContext& {
        auto at = contexts.find(base.get());
        if (at == contexts.end()) {
            GenerationContext context = expansion_context(search, base, program, true, budget);
            at = contexts.emplace(base.get(), std::move(context)).first;
        }
        return at->second;
    };
    std::map<const Program*, Region> parents_held;  // by base
    // Whether a plain run's tick holds the player in another rectangle than its base last held them in: only then can the
    // screen tell something a later transfer's own screen would not (owner, 2026-12-25: "screening run ticks on the
    // same rectangle is pretty retarded. it only really matters for switching rectangles").
    auto switched = [&](const Item& item) {
        auto parent = parents_held.find(item.base.get());
        if (parent == parents_held.end())
            parent = parents_held.emplace(item.base.get(), held_on_launch(context_of(item.base))).first;
        // Not owned: the context reading it lives only in this call.
        const std::shared_ptr<const Program> child(std::shared_ptr<const Program>{}, &*item.proposal);
        return held_on_launch(expansion_context(search, child, program, true, budget)) != parent->second;
    };
    // The moves after `base` its context's `wanted` asks for, with its run tick when `run_tick`, in type and
    // generation order. The context is shared, so `wanted` must not make moves itself.
    using Wanted = std::function<bool(StartClass leaves, const Launch& target, std::int64_t airtime)>;
    auto make = [&](const std::shared_ptr<const Program>& base, Wanted wanted, bool run_tick) {
        GenerationContext& context = context_of(base);
        context.wanted_fn = std::move(wanted);
        context.run_tick_wanted = run_tick;
        std::vector<Item*> made;
        for_each_forward_choice(search, context, [&](MovementChoice& choice) {
            std::optional<Program> c = compose(search, *base, choice);
            if (!c) return;
            Item& item = items.emplace_back();
            item.base = base;
            item.choice = std::move(choice);
            item.proposal = std::move(c);
            made.push_back(&item);
        });
        return made;
    };
    // The bases after `k` run ticks: the plain runs of the bases before, each history once.
    auto bases_at = [&](std::size_t k) -> const std::vector<std::shared_ptr<const Program>>& {
        while (bases.size() <= k) {
            std::set<std::string> ids;
            std::vector<std::shared_ptr<const Program>> found;
            const auto none = [](StartClass, const Launch&, std::int64_t) { return false; };
            for (const std::shared_ptr<const Program>& base : bases.back())
                for (Item* at : make(base, none, true)) {
                    Item& item = *at;
                    if (forms_node(*item.base, item.choice, *item.proposal) ||
                        item.proposal->terminal_support == upcoming)
                        continue;
                    if (switched(item)) {
                        check_item(item, TakeoffRole::base, bases.size() - 1);
                    } else {
                        // Unchecked: each transfer built after it is checked whole, its run ticks included.
                        const ProgramKeys keys = program_keys(*item.proposal);
                        item.identity = keys.program;
                        link(search, program, false, *item.proposal, keys, complete(*item.proposal));
                        item.has_child = true;
                    }
                    if (item.has_child && ids.insert(item.identity).second)
                        found.push_back(std::make_shared<const Program>(*item.proposal));
                }
            bases.push_back(std::move(found));
        }
        return bases[k];
    };
    auto decision_node = [](const Item& item) { return present(item.proposal->notes.decision_node); };
    // How a choice leaves the face it starts on: a jump at its first input, a walking step-up's normal_step case
    // there, anything else a walk-off.
    auto leaves_by = [](const MovementChoice& choice) {
        if (choice.profile.jump.at(0)) return StartClass::jumping;
        for (const CaseEvent& e : choice.profile.case_events)
            if (e.input == 0 && e.movement_case == MovementCase::normal_step) return StartClass::step;
        return StartClass::walk_off;
    };
    auto enqueue = [&](Item& item) {
        if (item.outcome != CheckedOutcome::accepted) return;
        if (queued_ids.insert(item.identity).second) {
            out.queued.push_back({*item.proposal, forms_node(*item.base, item.choice, *item.proposal), item.identity,
                                  item.base, item.choice.side_variant});
            settle(item, held_side(item.choice) ? SearchEventKind::held_side : SearchEventKind::queued);
        } else {
            settle(item, SearchEventKind::duplicate);
        }
    };
    auto record = [&](const EntryKey& key, std::optional<std::int64_t> airtime, std::optional<std::int64_t> k,
                      std::optional<std::int64_t> total, std::optional<std::int64_t> limit, std::int64_t round,
                      TakeoffOutcome outcome, std::vector<std::optional<std::string>> nodes = {}) {
        out.log.push_back({node, key, k, total, airtime, limit, round, outcome, std::move(nodes), {}, {}});
    };
    // Walk-offs are built only onto faces a jump-now proposal lands on, before its screens (owner, 2026-12-24:
    // "walk-offs onto faces no jump-now reaches should not be built simply due to reachability").
    // A move made for a transfer onto `face` (with `total` ticks, when given) must be one: otherwise the transfer table
    // and generation disagree and a transfer would be skipped unseen.
    auto require_onto = [&](const Item& item, const EntryKey& face, std::optional<std::int64_t> total) {
        const Program& child = *item.proposal;
        if (!forms_node(*item.base, item.choice, child) || landing_face(search, child) != face ||
            (total && child.profile.duration - program.profile.duration != *total))
            fail("A take-off move does not land where its transfer does: " + program_key(child));
    };
    std::map<EntryKey, bool> jumped;
    auto jumped_onto = [&](const EntryKey& face) {
        const auto [at, asked] = jumped.try_emplace(face, false);
        if (asked)
            for (Item* item : make(
                     bases[0][0],
                     [&](StartClass leaves, const Launch& target, std::int64_t) {
                         return leaves == StartClass::jumping && face_key(target) == face;
                     },
                     false)) {
                require_onto(*item, face, std::nullopt);
                if (leaves_by(item->choice) != StartClass::jumping)
                    fail("A take-off jump does not jump: " + program_key(*item->proposal));
                at->second = true;
            }
        return at->second;
    };
    // A landing face's part of the round: the total it resumes from, its N and the jump-now landings that set it,
    // its round, and once a transfer onto it is kept, that total and the nodes it queued.
    struct FaceRun {
        std::int64_t start = 0;
        std::optional<std::int64_t> N;
        std::vector<ExpansionLanding> landings;
        std::int64_t round = 0;
        std::optional<std::int64_t> kept;
        std::vector<std::optional<std::string>> nodes;
    };
    std::map<EntryKey, FaceRun> faces;
    if (held) {  // a face's next-fewest total, restored once the nodes it watched died
        FaceRun& r = faces[held->key.value()];
        r.start = held->start.value();
        r.N = held->landing_limit;
        r.landings = held->landings.value();
        r.round = held->round;
    } else {
        for (const ExpansionLanding& l : expansion_landings.value()) {
            FaceRun& r = faces[l.face];
            if (!r.N || l.ticks < *r.N) r.N = l.ticks;
            r.landings.push_back(l);
        }
    }
    // One transfer: its total ticks after the decision, its landing face and its run count.
    struct Pair {
        std::int64_t total = 0;
        EntryKey key;
        std::int64_t k = 0;
        bool operator<(const Pair& o) const { return std::tie(total, key, k) < std::tie(o.total, o.key, o.k); }
        bool operator==(const Pair& o) const { return total == o.total && key == o.key && k == o.k; }
    };
    std::vector<Pair> pairs;
    for (const TakeoffEntry& entry : faster_takeoff_entries(*search.gate, launch, f.types)) {
        if (held && entry.key != *held->key) continue;
        if (entry.start == StartClass::walk_off && !jumped_onto(entry.key)) continue;
        for (std::int64_t k = entry.first; k <= entry.last; ++k) pairs.push_back({k + entry.airtime, entry.key, k});
    }
    std::sort(pairs.begin(), pairs.end());
    pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());
    // A face is bounded by its N while it resumes from below it: a transfer onto it must be faster than jumping now.
    auto bounded = [](const FaceRun& r, std::int64_t total) { return !r.N || r.start >= *r.N || total < *r.N; };
    for (const Pair& pair : pairs) {
        FaceRun& r = faces[pair.key];
        if (pair.total < r.start || !bounded(r, pair.total) || (r.kept && pair.total != *r.kept)) continue;
        // The transfers at this run count onto the face with this total, of any kind its run count allows: only these
        // are made.
        const auto jumps = jumped.find(pair.key);  // asked above for each face a walk-off reaches
        const bool walk_offs = jumps != jumped.end() && jumps->second;
        const auto asked = [&](StartClass leaves, const Launch& target, std::int64_t airtime) {
            const auto [first, last] = takeoff_runs(leaves, pretend);
            return airtime == pair.total - pair.k && pair.k >= first && pair.k <= last &&
                   face_key(target) == pair.key && (leaves != StartClass::walk_off || walk_offs);
        };
        std::vector<Item*> found;
        for (const std::shared_ptr<const Program>& base : bases_at(static_cast<std::size_t>(pair.k)))
            for (Item* item : make(base, asked, false)) {
                require_onto(*item, pair.key, pair.total);
                const StartClass leaves = leaves_by(item->choice);
                const auto [first, last] = takeoff_runs(leaves, pretend);
                if (pair.k < first || pair.k > last || (leaves == StartClass::walk_off && !walk_offs))
                    fail("A take-off move leaves its face unlike its transfer: " + program_key(*item->proposal));
                if (check_item(*item, TakeoffRole::move, static_cast<std::size_t>(pair.k), &pair.key).has_child)
                    found.push_back(item);
            }
        if (found.empty()) continue;
        r.kept = pair.total;  // every other transfer onto the face at this total is kept too
        std::vector<std::optional<std::string>> nodes;
        for (Item* item : found) {
            nodes.push_back(decision_node(*item));
            enqueue(*item);
        }
        record(pair.key, pair.total - pair.k, pair.k, pair.total, r.N, r.round, TakeoffOutcome::kept, nodes);
        r.nodes.insert(r.nodes.end(), nodes.begin(), nodes.end());
    }
    // Each face's next-fewest total within the cap comes back once the kept transfer died, and a total at or past N
    // only once the face's jump-now landings that take no longer than it died too: a slower one is no reason to wait.
    auto reserve = [&](const EntryKey& key, const FaceRun& r, std::int64_t start) {
        std::vector<std::optional<std::string>> watch = r.nodes;
        for (const ExpansionLanding& l : r.landings)
            if (l.ticks <= start) watch.push_back(l.node);
        TakeoffSearch next;
        next.node = node;
        next.kind = TakeoffSearchKind::next;
        next.key = key;
        next.landings = r.landings;
        next.start = start;
        next.landing_limit = r.N;
        next.round = r.round + 1;
        out.reserves.push_back({std::move(next), std::move(watch)});
    };
    for (const auto& [key, r] : faces) {
        auto first_from = [&, &key = key](std::int64_t total) -> std::optional<std::int64_t> {
            for (const Pair& p : pairs)
                if (p.key == key && p.total >= total) return p.total;
            return std::nullopt;
        };
        if (!first_from(r.start)) continue;  // no transfer onto it
        if (r.kept) {
            if (const std::optional<std::int64_t> next = first_from(*r.kept + 1)) reserve(key, r, *next);
            continue;
        }
        record(key, std::nullopt, std::nullopt, std::nullopt, r.N, r.round, TakeoffOutcome::unreached);
        if (r.N && r.start < *r.N)
            if (const std::optional<std::int64_t> past = first_from(*r.N)) reserve(key, r, *past);
    }
    return out;
}

}  // namespace pkc
