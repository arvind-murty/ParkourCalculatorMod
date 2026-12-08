#include "pkc/search/dfs_search.hpp"

#include <algorithm>
#include <stdexcept>
#include <tuple>

#include "../schema.hpp"
#include "anchors/adapter_records.hpp"
#include "anchors/guide_records.hpp"
#include "comparison_records.hpp"
#include "dfs_state_records.hpp"
#include "exclusion_records.hpp"
#include "result_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/observability/turns.hpp"
#include "pkc/search/bounds/remaining.hpp"
#include "pkc/work.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/dfs.hpp"
#include "pkc/search/engine.hpp"
#include "pkc/search/feasibility.hpp"
#include "pkc/search/frontier.hpp"
#include "pkc/search/goals.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/search/repair.hpp"

namespace pkc {
namespace {

// FRAME_END_SECONDS: frame-end re-solves have no deadline (user, 2026-11-23); this only bounds a hung solve, and a
// work-only run lifts it.
const double kFrameEndSeconds = 600.;

// The scene with `face` as its goal face.
Scene with_goal(Scene scene, const std::string& face) {
    scene.goal_face = face;
    return scene;
}

// The program without its repair state.
Program without_repair(Program program) {
    program.repair_state.reset();
    return program;
}

// Whether the program ends supported by the goal's face.
bool lands_in(const Program& program, const FaceGoal& goal) { return program.terminal_support == goal.face; }

// The program's decision node, null when it has none.
std::optional<std::string> node_of(const Program& program) {
    return program.notes.decision_node.value_or(std::optional<std::string>{});
}


double sum_values(const OrderedMap<double>& timings) {
    double sum = 0.;
    for (const auto& [_, n] : timings.items) sum += n;
    return sum;
}

// A finish's witness rank (ticks, then objective), then its priority key.
using FinishKey = std::pair<CandidateRank, PriorityKey>;

bool finish_before(const FinishKey& a, const FinishKey& b) {
    if (rank_less(a.first, b.first)) return true;
    return !rank_less(b.first, a.first) && a.second < b.second;
}

}  // namespace

DfsSearch::DfsSearch(DfsState state, DfsOptions options, DfsHooks hooks, std::shared_ptr<InteractionGate> gate,
                     std::shared_ptr<AnchorScene> anchors, std::shared_ptr<AnchorAdapter> adapter)
    : state_(std::move(state)),
      options_(std::move(options)),
      hooks_(std::move(hooks)),
      gate_(std::move(gate)),
      anchors_(std::move(anchors)),
      adapter_(std::move(adapter)) {
    anchor_names_ = options_.anchor_policy.anchors;
    for (const auto& r : state_.minimum_run_exclusions) excluded_runs_.insert({r.frame, r.candidate});
}


Frame& DfsSearch::current() {
    if (scoring_) return *scoring_;
    if (state_.stack.empty()) fail("no frame is active");
    return *state_.stack.back();
}

// ---- progress

Snapshot DfsSearch::snapshot(RepairTargets repair) const {
    return encode_search_snapshot(state_, std::move(repair));
}

// Every path at which a frame sits: the state holds one frame in several lists.
std::vector<CheckpointPath> DfsSearch::frame_paths(const Frame& f) const {
    std::vector<CheckpointPath> out;
    const std::pair<const char*, const std::vector<FramePtr>*> groups[] = {
        {"stack", &state_.stack}, {"suspended", &state_.suspended}, {"frames", &state_.frames},
        {"goalQueue", &state_.goal_queue}};
    for (const auto& [group, frames] : groups)
        for (std::size_t i = 0; i < frames->size(); ++i)
            if ((*frames)[i].get() == &f) out.push_back({std::string(group), static_cast<std::int64_t>(i)});
    return out;
}

// Every path at which a program sits, as SearchCheckpoint's identity search finds it.
std::vector<CheckpointPath> DfsSearch::program_paths(const SharedProgram& program) const {
    std::vector<CheckpointPath> out;
    const auto at_path = [&](CheckpointPath base, std::initializer_list<CheckpointPathStep> rest) {
        base.insert(base.end(), rest.begin(), rest.end());
        out.push_back(std::move(base));
    };
    const auto record = [&](const CheckpointPath& base, const Record& r) {
        if (r.program == program) at_path(base, {"program"});
        if (r.child && *r.child == program) at_path(base, {"child"});
    };
    const auto frame = [&](const CheckpointPath& base, const Frame& f) {
        if (f.in_flight && f.in_flight->program == program) at_path(base, {"inFlight", "program"});
        for (std::size_t k = 0; k < f.ready.size(); ++k)
            if (f.ready[k] == program) at_path(base, {"ready", static_cast<std::int64_t>(k)});
        for (std::size_t j = 0; j < f.records.size(); ++j) {
            CheckpointPath path = base;
            path.emplace_back("records");
            path.emplace_back(static_cast<std::int64_t>(j));
            record(path, *f.records[j]);
        }
    };
    const std::pair<const char*, const std::vector<FramePtr>*> groups[] = {
        {"stack", &state_.stack}, {"suspended", &state_.suspended}, {"frames", &state_.frames},
        {"goalQueue", &state_.goal_queue}};
    for (const auto& [group, frames] : groups)
        for (std::size_t i = 0; i < frames->size(); ++i)
            frame({std::string(group), static_cast<std::int64_t>(i)}, *(*frames)[i]);
    for (std::size_t j = 0; j < state_.final_attempts.size(); ++j)
        record({"finalAttempts", static_cast<std::int64_t>(j)}, *state_.final_attempts[j]);
    if (state_.best && state_.best->movement_program == program)
        out.push_back({"best", "movementProgram"});
    return out;
}

// A full save's targets without a repair: the stack top's in-flight program, as the saver's default.
RepairTargets DfsSearch::active_targets() {
    RepairTargets targets;
    targets.token = repair_.token + 1;
    repair_program_ = nullptr;
    repair_node_ = false;
    if (!state_.stack.empty() && state_.stack.back()->in_flight) {
        repair_program_ = state_.stack.back()->in_flight->program;
        targets.program = program_paths(repair_program_);
    }
    repair_ = targets;
    return targets;
}

void DfsSearch::publish() {
    state_.cumulative_calls = options_.prior_calls + hooks_.solver_calls();
    if (!hooks_.progress) return;
    const Snapshot state = snapshot(active_targets());
    if (hooks_.saver)
        hooks_.saver->save(*state);
    else
        hooks_.publish(state);
}

// `program` is the anchor-leg program the targets follow, or null for a decision check's node program.
void DfsSearch::begin_repair(RepairTargets targets, const SharedProgram& program) {
    state_.cumulative_calls = options_.prior_calls + hooks_.solver_calls();
    if (!hooks_.progress) return;
    targets.token = repair_.token + 1;
    repair_ = targets;
    repair_program_ = program;
    repair_node_ = !program;
    const Snapshot state = snapshot(std::move(targets));
    if (hooks_.saver)
        hooks_.saver->save(*state);
    else
        hooks_.begin_repair(state);
}

void DfsSearch::report_repair(const Snapshot& state) {
    if (hooks_.saver)
        hooks_.saver->progress(*state);
    else
        hooks_.repair_progress(state);
}

void DfsSearch::repair_progress() {
    state_.cumulative_calls = options_.prior_calls + hooks_.solver_calls();
    if (!hooks_.progress) return;
    // The saver patches its last full save only while that save followed a program the active anchor-leg solve (if
    // any) still runs; otherwise it saves in full, as a defensive fallback.
    const InFlight* active = state_.stack.empty() || !state_.stack.back()->in_flight
                                 ? nullptr
                                 : &*state_.stack.back()->in_flight;
    const bool following = repair_program_ || repair_node_;
    if (following && !(active && (repair_node_ || active->program != repair_program_))) {
        RepairTargets targets = repair_;
        targets.patch = true;
        report_repair(snapshot(std::move(targets)));
    } else {
        report_repair(snapshot(active_targets()));
    }
}

void DfsSearch::record(const Frame& f, const std::string& candidate, SearchEventKind fate, FateEvent event) {
    if (!options_.records) return;
    // A scored record's id is its score key: the event names its program's candidate id and keeps the record id.
    std::string id = candidate;
    for (const RecordPtr& r : f.records)
        if (r->id == candidate && !r->candidate_key.empty()) {
            id = r->candidate_key;
            event.record = candidate;
            break;
        }
    event.frame = f.id;
    event.candidate = id;
    event.fate = fate;
    options_.records->write(std::move(event));
}

DebugSink DfsSearch::debug_sink(const Frame& f, const Program& program, const std::optional<std::string>& node) const {
    if (!options_.records || !options_.debug) return {};
    return [records = options_.records, frame = f.id, candidate = candidate_key(program), node](const char* kind,
                                                                                               Object fields) {
        Object event{{"event", text("debug")},
                     {"kind", text(kind)},
                     {"frame", integer_value(frame)},
                     {"node", node ? text(*node) : kNull},
                     {"candidate", text(candidate)},
                     {"solve", text(node ? "node" : "leg")}};
        for (auto& field : fields) event.push_back(std::move(field));
        records->write(object(std::move(event)));
    };
}

void DfsSearch::transition(SearchEventKind kind, const Frame& f, Transition event, TransitionRecordExtras recorded) {
    event.kind = kind;
    event.frame = f.id;
    event.depth = f.index;
    event.session = state_.session;
    event.elapsed_seconds = hooks_.monotonic() - options_.started;
    if (options_.records && event.candidate) {
        FateEvent extra;
        static_cast<TransitionDetails&>(extra) = event;
        extra.proof = recorded.proof ? recorded.proof : event.proof;
        extra.source = recorded.source;
        std::string id = *event.candidate;
        if (recorded.candidate) {  // a record not yet in the frame's records
            extra.record = event.candidate;
            id = *recorded.candidate;
        }
        record(f, id, kind, std::move(extra));
    }
    state_.transitions.push_back(std::move(event));
    // A typed arrival's tried flag and child execution owner are one checkpoint transaction. The child's
    // open/backtrack publishes both.
    if (kind != SearchEventKind::choose && kind != SearchEventKind::frame_end_confirmed) publish();
}

// ---- frames and discovery

DfsSearch::FramePtr DfsSearch::frame(std::int64_t index, const std::vector<Program>& parents,
                                     const std::optional<FrameParent>& parent,
                                     const std::optional<AnchorCursor>& cursor_in) {
    const AnchorCursor cursor = cursor_in ? *cursor_in : adapter_->initial_cursor(parents);
    Array keys;
    for (const Program& p : parents) keys.push_back(text(candidate_key(p)));
    const std::string owner = digest(object({{"parents", array(std::move(keys))},
                                             {"cursor", codec::encode(cursor)},
                                             {"physics", codec::encode(options_.motion)},
                                             {"faces", text(options_.faces_id)}}));
    if (state_.goal_owners.contains(owner)) return nullptr;
    state_.discovery[owner] = Discovery{owner, index, parents, parent, cursor, false};
    state_.goal_owners[owner] = {};
    if (parent) state_.pending_goal_owner = owner;
    expand_discovery(*state_.discovery.find(owner));
    const auto ready = std::find_if(state_.goal_queue.begin(), state_.goal_queue.end(),
                                    [&](const FramePtr& f) { return f->owner == owner; });
    if (ready != state_.goal_queue.end()) {
        FramePtr f = *ready;
        state_.goal_queue.erase(ready);
        state_.stack.push_back(f);
        if (state_.pending_goal_owner == owner) state_.pending_goal_owner.reset();
        Transition opened;
        opened.goal = f->goal;
        transition(SearchEventKind::open, *f, std::move(opened));
        return f;
    }
    publish();
    return nullptr;
}

DfsSearch::FramePtr DfsSearch::make_frame(std::int64_t index, const std::vector<Program>& parents,
                                          const std::optional<FrameParent>& parent, const FaceGoal& goal,
                                          const GoalRequest& goal_request, const AnchorCursor& semantic_cursor,
                                          const std::string& owner) {
    auto f = std::make_shared<Frame>();
    f->id = state_.next_frame;
    f->index = index;
    f->parents = parents;
    f->parent = parent;
    f->goal = goal;
    f->phase = FramePhase::generate;
    f->generation = {};
    f->in_flight = {};
    f->goal_request = goal_request;
    f->semantic_cursor = semantic_cursor;
    f->owner = owner;
    ++state_.next_frame;
    for (const Program& p : parents) record(*f, candidate_key(p), SearchEventKind::frame_root);
    return f;
}

void DfsSearch::expand_discovery(Discovery& discovery) {
    DiscoveryWork& used = *state_.discovery_work;
    const GoalBatch batch =
        adapter_->next_goals(discovery.cursor, discovery.parents, discovery.exhausted, hooks_.check);
    used.expansions += batch.expansions;
    used.materializations += batch.materializations;
    discovery.exhausted = batch.exhausted;
    for (const GoalRequest& request : batch.requests) {
        FramePtr f = make_frame(discovery.index, discovery.parents, discovery.parent, request.goal, request,
                                discovery.cursor, discovery.owner);
        state_.goal_owners[discovery.owner].push_back(f->id);
        state_.goal_queue.push_back(f);
    }
}

// ---- stage views and spans

const DfsSearch::Stage& DfsSearch::stage(Frame& f) {
    auto found = stages_.find(f.id);
    if (found == stages_.end()) {
        found = stages_.emplace(f.id, adapter_->stage(f.goal_request, f.semantic_cursor)).first;
        f.guide = found->second.guide;
        f.score_context_key = found->second.score_context;
    }
    return found->second;
}

bool DfsSearch::final_frame(const Frame& f) const { return f.goal_request.terminal; }

std::optional<Objective> DfsSearch::guide_objective(Frame& f) {
    // The stage's progress objective; a final frame keeps the scene objective.
    if (final_frame(f)) return std::nullopt;
    return stage(f).objective;
}

std::pair<std::int64_t, std::int64_t> DfsSearch::span_info(Frame& f) {
    stage(f);
    return {f.semantic_cursor.anchor_index, f.semantic_cursor.span_start};
}

// A frame searches one encounter group (pairs first..last); per-pair rules use the program's own pair, capped at
// the group's last pair.
std::tuple<std::int64_t, std::int64_t, std::int64_t> DfsSearch::group_span(Frame& f) {
    stage(f);
    const AnchorCursor& cursor = f.semantic_cursor;
    return {cursor.anchor_index, cursor.group_end, cursor.span_start};
}

PriorityKey DfsSearch::priority(const Program& program, Frame& f, const std::string& identity) {
    const bool turnaround = program.notes.priority_turnaround.value_or(false);
    return priority_key(comparison_label(program, span_info(f).second, std::nullopt, identity,
                                         turnaround ? ComparisonMode::turnaround : ComparisonMode::ordinary));
}

PriorityKey DfsSearch::record_priority(const Record& r, Frame& f) {
    return priority(r.child ? **r.child : *r.program, f, r.id);
}

std::string DfsSearch::pair_key(std::int64_t k) const {
    const std::vector<std::string>& names = options_.guide_plan.anchors;
    return names.at(static_cast<std::size_t>(k)) + "→" + names.at(static_cast<std::size_t>(k + 1));
}

Audit DfsSearch::visited(const Program& program) const { return anchors_->audit(program, anchor_names_); }

std::int64_t DfsSearch::pair_of(const Program& program, Frame& f) {
    return std::min(visited(program).reached, std::get<1>(group_span(f)));
}

bool DfsSearch::group_latched(Frame& f) {
    const auto [first, last, start] = group_span(f);
    for (std::int64_t k = first; k <= last; ++k)
        if (!state_.hard_latches.contains(pair_key(k))) return false;
    return true;
}

TransferStructure DfsSearch::pair_transfer(const Program& program, Frame& f, std::int64_t k, const Audit& arrivals,
                                           bool complete) {
    const auto [first, last, start] = group_span(f);
    const std::vector<std::string>& names = options_.guide_plan.anchors;
    return anchors_->transfer_structure(program, k == first ? start : arrivals.ticks.at(k - 1),
                                        names.at(static_cast<std::size_t>(k)),
                                        names.at(static_cast<std::size_t>(k + 1)), complete, k < last);
}

// The frame and state a native screen reads; `context_id` gets the frame's comparisonContextId, or the one
// tick_label would set.
NodeSearch DfsSearch::node_search(Frame& f, std::string* context_id,
                                  const std::optional<DecisionPolicy>& policy_context) {
    const Stage& view = stage(f);
    const auto [span, start] = span_info(f);
    NodeSearch search;
    search.gate = gate_.get();
    search.anchors = anchors_.get();
    NodeFrame& n = search.frame;
    n.scene = with_goal(options_.scene, f.goal.face);
    n.frame_id = f.id;
    n.goal_face = f.goal.face;
    n.anchor_index = f.semantic_cursor.anchor_index;
    n.group_end = f.semantic_cursor.group_end;
    n.span_start = f.semantic_cursor.span_start;
    if (f.comparison_context_id) {
        n.comparison_context_id = *f.comparison_context_id;
    } else {
        Array roots;
        for (const Program& p : f.parents) roots.push_back(text(candidate_key(p)));
        n.comparison_context_id = digest(object({{"roots", array(std::move(roots))}, {"span", integer_value(span)},
                                                 {"start", integer_value(start)}, {"goal", codec::encode(f.goal)},
                                                 {"score", text(view.score_context)}}));
    }
    n.comparison_context_set = f.comparison_context_id.has_value();
    n.tick_peers = f.tick_peers.value_or(TickPeers{});
    n.tick_peer_revision = f.tick_peer_revision.value_or(0);
    if (state_.best) n.incumbent = state_.best->witness.plan.ticks;
    for (const auto& [key, _] : state_.hard_latches.items) n.hard_latches.insert(key);
    n.transfers = state_.transfer_time_bounds.value_or(TransferBounds{});
    n.latch_revision = state_.latch_revision;
    n.minimum_run_pruning = options_.minimum_run_pruning;
    n.frame_best = best_arrival(f);
    if (const Continuation* continuation = f.generation.continuation(); continuation && continuation->expansion)
        n.expanding_node = node_of(continuation->expansion->program);
    n.guide_plan = options_.guide_plan;
    n.motion = options_.motion;
    n.turnaround_margin = options_.anchor_policy.turnaround.spatial_margin;
    n.anchors = anchor_names_;
    n.task_face = options_.task_face;
    n.caps = options_.caps;
    n.max_inputs = options_.cfg.domain.max_inputs;
    n.types = options_.cfg.domain.types;
    n.policy_context = policy_context;
    search.records = options_.records != nullptr;
    for (const auto& [frame_id, candidate] : excluded_runs_)
        if (frame_id == f.id) n.excluded_runs.insert(candidate);
    if (context_id) *context_id = n.comparison_context_id;
    return search;
}

// The DFS state changes of native screens and eligibility, in call order.
void DfsSearch::apply(const NodeEffects& effects, Frame& f, const std::string& context_id) {
    for (const TimeBoundExclusion& e : effects.time_bound_exclusions) state_.time_bound_exclusions.push_back(e);
    if (effects.comparison_context_used) {
        if (!f.comparison_context_id) f.comparison_context_id = context_id;
        if (!state_.comparison_work) state_.comparison_work.emplace();
        state_.comparison_work->assessments += effects.assessments;
        state_.comparison_work->cache_hits += effects.cache_hits;
        state_.comparison_work->peer_checks += effects.peer_checks;
    }
    for (const auto& [key, decision] : effects.comparison_decisions) {
        if (!state_.comparison_decisions) state_.comparison_decisions.emplace();
        (*state_.comparison_decisions)[key] = decision;
    }
    for (const MinimumRunExclusion& exclusion : effects.minimum_run_exclusions) {
        excluded_runs_.insert({f.id, exclusion.candidate});
        state_.minimum_run_exclusions.push_back(exclusion);
        // A frame with a validated finish never reopens reserved work (commit_finish).
        if (f.validated_finish.value_or(false)) retire_reserve(f, state_.minimum_run_exclusions.back());
    }
    viability_checked_ += effects.viability_checked;
    viability_excluded_ += effects.viability_excluded;
}

// ---- bounds and eligibility

std::optional<ExclusionProof> DfsSearch::hard_bound(const Program& program, Frame& f) {
    return node_search(f, nullptr).hard_bound(program);
}

std::string DfsSearch::score_key(const Program& program, Frame& f) {
    return digest(array({text(candidate_key(program)), text(stage(f).score_context)}));
}

std::optional<ExclusionProof> DfsSearch::time_bound(const Program& program, Frame& f) {
    if (!state_.best) return std::nullopt;
    ComparisonLabel elapsed;
    elapsed.T = program.profile.duration;
    const ComparisonDecision decision =
        compare_candidates(elapsed, nullptr, ComparisonContext{}, state_.best->witness.plan.ticks);
    if (decision.action != ComparisonAction::exclude_bound) {
        // The remaining-finish bound reads the transfer bounds, filled on first use.
        state_.transfer_time_bounds = hooks_.transfer_bounds(state_.transfer_time_bounds.value_or(TransferBounds{}));
    }
    return node_search(f, nullptr).time_bound(program);
}

ComparisonLabel DfsSearch::tick_label(const Program& program, Frame& f, const std::string& identity, bool validated) {
    const auto [span, start] = span_info(f);
    if (!f.comparison_context_id) {
        Array roots;
        for (const Program& p : f.parents) roots.push_back(text(candidate_key(p)));
        f.comparison_context_id = digest(object({{"roots", array(std::move(roots))}, {"span", integer_value(span)},
                                                 {"start", integer_value(start)}, {"goal", codec::encode(f.goal)},
                                                 {"score", text(stage(f).score_context)}}));
    }
    const bool complete = lands_in(program, f.goal) && program.profile.grounded.back();
    ComparisonLabel label = comparison_label(
        program, start, std::nullopt, identity.empty() ? candidate_key(program) : identity,
        program.notes.priority_turnaround.value_or(false) ? ComparisonMode::turnaround : ComparisonMode::ordinary);
    label.comparison_context = *f.comparison_context_id;
    label.basis = complete ? ComparisonBasis::anchor_arrival : ComparisonBasis::open_prefix;
    label.milestone = f.goal.face;
    label.landing_phase = program.profile.landing_phase;
    label.validated = validated;
    return label;
}

std::optional<ExclusionProof> DfsSearch::run_bound(const SharedProgram& program, Frame& f) {
    if (!options_.minimum_run_pruning) return std::nullopt;
    std::string context_id;
    NodeSearch search = node_search(f, &context_id);
    NodeEffects effects;
    // run_bound keeps its comparison cache token and decision on the program.
    std::optional<ExclusionProof> proof = search.run_bound(*program, effects);
    apply(effects, f, context_id);
    return proof;
}

// best_arrival: the final frame's earliest arrival among its scored finishes not excluded and not failed at their
// frame-end re-solve; anchor frames have none.
std::optional<std::int64_t> DfsSearch::best_arrival(const Frame& f) const {
    std::optional<std::int64_t> best;
    if (!final_frame(f)) return best;
    for (const auto& r : f.records) {
        if (!r->witness || !r->arrival || r->preparation_deferral || r->time_bound_exclusion) continue;
        if (r->frame_end && r->frame_end->status == FrameEndStatus::failed) continue;
        best = best ? std::min(*best, *r->arrival) : *r->arrival;
    }
    return best;
}

std::optional<ExclusionProof> DfsSearch::reserve_slower(const SharedProgram& program, Frame& f) {
    std::string context_id;
    NodeSearch search = node_search(f, &context_id);
    NodeEffects effects;
    std::optional<ExclusionProof> proof = search.reserve_slower(*program, effects);
    apply(effects, f, context_id);
    return proof;
}

std::optional<ExclusionProof> DfsSearch::reject_time(const Program& program, Frame& f) {
    std::optional<ExclusionProof> proof = time_bound(program, f);
    if (proof) state_.time_bound_exclusions.push_back(TimeBoundExclusion{candidate_key(program), *proof});
    return proof;
}

std::optional<ExclusionProof> DfsSearch::ineligibility(const SharedProgram& program, Frame& f) {
    if (std::optional<ExclusionProof> proof = reject_time(*program, f)) return proof;
    if (std::optional<ExclusionProof> latch = hard_bound(*program, f)) return latch;
    if (std::optional<ExclusionProof> slower = reserve_slower(program, f)) return slower;
    if (std::optional<ExclusionProof> run = run_bound(program, f)) return run;
    return node_search(f, nullptr).refusal(*program);
}

bool DfsSearch::numerical_pending(const Record& r) const {
    if (!r.program->repair_state) return false;
    const RepairState& repair = *r.program->repair_state;
    if (!repair.pending.empty() || repair.in_flight || repair.node || repair.expansion_due) return true;
    const std::shared_ptr<const ConstraintVariants::State>& generation = repair.constraint_generation;
    return generation && !generation->exhausted;
}

// ---- generation

void DfsSearch::generate(Frame& f) {
    const Scene target_scene = with_goal(options_.scene, f.goal.face);
    const auto expanded_of = [&f] {
        const Continuation* continuation = f.generation.continuation();
        return continuation ? continuation->expanded : 0;
    };
    const std::int64_t before = expanded_of();
    MovementSettings settings = options_.cfg;
    settings.max_prefixes =
        std::max<std::int64_t>(0, settings.max_prefixes - (state_.expanded - options_.initial_expanded));
    const std::int64_t span = span_info(f).first;
    const SceneInitial& initial = options_.scene.initial;
    for (Program& root : f.parents) {
        SearchNotes& notes = root.notes;
        // Contract: docs/design/ANCHOR_POLICY_DECISIONS.md#decision-point-and-velocity
        if (!notes.decision_point) notes.decision_point = std::vector<double>{initial.position[0], initial.position[2]};
        if (!notes.decision_velocity)
            notes.decision_velocity = std::vector<double>{initial.velocity[0], initial.velocity[2]};
        const std::int64_t n = root.profile.duration;
        if (!notes.decision_point_tick) notes.decision_point_tick = n;
        if (!notes.decision_point_source) notes.decision_point_source = n ? "validated_anchor" : "original_initial";
        notes.decision_turnaround =
            classify(options_.guide_plan, span, *notes.decision_point).is_turnaround;
    }
    const std::optional<DecisionPolicy> policy_context =
        DecisionPolicy{options_.anchor_policy, span, options_.guide_plan.id, stage(f).score_context};
    FrontierOptions frontier_options;
    frontier_options.scene = target_scene;
    frontier_options.settings = settings;
    frontier_options.initial_programs = f.parents;
    frontier_options.policy_context = policy_context;
    frontier_options.comparison_policy = options_.comparison_policy;
    FrontierHooks h;
    h.budget = [this] {
        if (hooks_.cancelled()) throw Timeout(Termination::cancelled);
        hooks_.check();
        if (hooks_.monotonic() >= options_.deadline) throw Timeout(Termination::deadline);
    };
    h.priority = [this, &f](const Program& p, const std::string& identity) { return priority(p, f, identity); };
    h.ineligibility = [this, &f](Program& p) {
        auto shared = std::make_shared<Program>(p);
        std::optional<ExclusionProof> proof = ineligibility(shared, f);
        p = *shared;  // run_bound's notes on the frontier's program
        return proof;
    };
    h.live_programs = [this, &f] { return live_programs(f); };
    h.evaluate_node = [this, &f](Program& p, OrderedMap<NodeEntry>& nodes) { return evaluate_node(p, nodes, f); };
    h.node_search = [this, &f, &policy_context](std::string& context_id) {
        if (state_.best)
            state_.transfer_time_bounds =
                hooks_.transfer_bounds(state_.transfer_time_bounds.value_or(TransferBounds{}));
        return node_search(f, &context_id, policy_context);
    };
    h.apply = [this, &f](const NodeEffects& effects, const std::string& context_id) {
        apply(effects, f, context_id);
    };
    h.ordinary = [](const Program& p) {
        return boundary_state(p).on_ground && !p.notes.decision_turnaround.value_or(false);
    };
    h.termination = [this] { return hooks_.termination(); };
    if (options_.records)
        h.record = [this, &f](SearchEvent event) {
            std::visit([&](auto& e) { e.frame = f.id; }, event);
            options_.records->write(event);
        };
    std::set<std::string> seen;
    for (const RecordPtr& r : f.records) seen.insert(r->candidate_key.empty() ? r->id : r->candidate_key);
    for (const SharedProgram& p : f.ready) seen.insert(candidate_key(*p));
    std::optional<Frontier> frontier;
    DfsHooks::ProgramSource next;
    if (hooks_.frame_source) {
        next = hooks_.frame_source(target_scene, f.parents, f.generation, h.evaluate_node);
    } else {
        frontier.emplace(f.generation, std::move(frontier_options), std::move(h));
        next = [&frontier] { return frontier->next(); };
    }
    const auto close = [&frontier] {
        if (frontier) frontier->close();
    };
    try {
        while (static_cast<std::int64_t>(f.ready.size()) < options_.batch_size) {
            const std::optional<Program> p = next();
            if (!p) {
                const Continuation* continuation = f.generation.continuation();
                f.source_exhausted = continuation && continuation->exhausted;
                break;
            }
            const std::string identity = candidate_key(*p);
            if (!seen.count(identity)) {
                f.ready.push_back(std::make_shared<Program>(*p));
                seen.insert(identity);
                // Score the iterator's first ready arrival immediately. Remaining proposals stay owned by its saved
                // cursor.
                break;
            }
            record(f, identity, SearchEventKind::arrival_seen);
        }
    } catch (...) {
        close();
        state_.expanded += expanded_of() - before;
        throw;
    }
    close();
    state_.expanded += expanded_of() - before;
    std::vector<std::pair<PriorityKey, SharedProgram>> keyed;
    for (const SharedProgram& p : f.ready) keyed.emplace_back(priority(*p, f), p);
    std::stable_sort(keyed.begin(), keyed.end(),
                     [](const auto& a, const auto& b) { return a.first < b.first; });
    for (std::size_t i = 0; i < keyed.size(); ++i) f.ready[i] = keyed[i].second;
    ++f.batches;
    if (f.ready.empty() && !f.source_exhausted) {
        if (!f.generation.report) throw Timeout(Termination::generation_suspended);
        throw Timeout(f.generation.report->termination, f.generation.report->message);
    }
    f.phase = FramePhase::score;
    Transition batch;
    batch.count = static_cast<std::int64_t>(f.ready.size());
    batch.exhausted = f.source_exhausted;
    transition(SearchEventKind::generated_batch, f, std::move(batch));
}

// ---- scoring

LegArgs DfsSearch::evaluation_args(Frame& f) {
    const Stage& view = stage(f);  // the solve's adapter
    const bool final = final_frame(f);
    LegArgs args;
    args.landing = f.goal.face;
    args.policy = SolvePolicy{1, final ? PolicyPurpose::terminal : PolicyPurpose::anchor, false, true, true,
                              options_.numerical_backend};
    args.guide_objective = guide_objective(f);
    if (!final) args.guide_point = view.guide.target;
    args.next_anchors = next_anchors(options_.guide_plan, f.semantic_cursor.group_end + 1);  // view.guide.target's
    return args;
}

QueryService DfsSearch::node_service(const Program& program, std::int64_t span, Frame& f) {
    const bool latched = group_latched(f);
    const bool turnaround = program.notes.priority_turnaround.value_or(false);
    return {state_.latch_revision, state_.hard_latches.contains(pair_key(span)),
            options_.minimum_run_pruning && !turnaround && latched, options_.minimum_run_pruning && latched,
            options_.comparison_policy};
}

SolveResult DfsSearch::evaluate_leg(Frame& f, const Program& program, const LegArgs& args) {
    const double started = hooks_.monotonic();
    const std::shared_ptr<const Preparation> prepared = hooks_.prepare_leg(program, args.landing);
    if (!prepared) {
        SolveResult unscheduled;
        unscheduled.status = NumericalStatus::unknown;
        unscheduled.termination = Termination::vertical_schedule;
        unscheduled.attempts.emplace();
        unscheduled.contact_attempts.emplace();
        unscheduled.work.emplace().counts["solverCalls"] = 0;
        return unscheduled;
    }
    Route route = prepared->route;
    if (hooks_.solve_override) return hooks_.solve_override(f.id, program, &args, false);
    const double prepared_at = hooks_.monotonic();
    if (args.guide_objective) {
        route.objective = {Axis::x, ObjectiveSense::maximize, std::nullopt};
        route.guide_objective = args.guide_objective;
    }
    if (args.guide_point) route.guide_point = args.guide_point;
    if (args.next_anchors) route.next_anchors = args.next_anchors;
    NodeSolve solve = hooks_.begin_leg(program, args.policy.numerical, args.seconds, args.own_work);
    solve.adapter_identity = stage(f).corridor;
    EvaluateHooks evaluate = solve.hooks;
    evaluate.candidate = adapter_->candidate(program, f.goal_request, f.semantic_cursor, false);
    evaluate.debug = debug_sink(f, program, std::nullopt);
    if (args.progress)
        evaluate.on_progress = [this](const NodeHooks::Repair& repair) { score_progress(repair); };
    EvaluateOptions eo;
    eo.seconds = args.seconds;
    eo.candidate_seconds = args.candidate_seconds.value_or(options_.candidate_seconds);
    eo.required_landing = gate_->geometry().face(args.landing).plane;
    eo.final_route = args.final_route;
    eo.policy = args.policy;
    eo.adapter_identity = solve.adapter_identity;
    eo.climb_families = true;
    eo.timings["programCompilation"] = prepared_at - started;
    return evaluate_prepared(with_goal(options_.scene, args.landing), program, route, prepared->profile,
                             prepared->vertical, evaluate, eo);
}

void DfsSearch::score_progress(const NodeHooks::Repair& repair) {
    Frame& f = current();
    f.in_flight->program->repair_state = repair;
    repair_progress();
}

DfsSearch::RecordPtr DfsSearch::score(Frame& f, const SharedProgram& program, const RecordPtr& old) {
    const Program source_program = *program;
    const std::string identity =
        old ? old->id : f.in_flight ? f.in_flight->id : score_key(*program, f);
    hooks_.count(final_frame(f) ? "terminalEvaluations" : "spatialGoalEvaluations", 1);
    f.in_flight = InFlight{identity, program};
    Transition dispatched;
    dispatched.candidate = identity;
    dispatched.goal = f.goal;
    dispatched.inputs = program->profile.duration;
    TransitionRecordExtras recorded;
    if (options_.records) recorded.candidate = candidate_key(*program);
    transition(SearchEventKind::dispatch, f, std::move(dispatched), std::move(recorded));
    const Stage& active = stage(f);
    begin_repair(RepairTargets{0, false, program_paths(f.in_flight->program), {}}, f.in_flight->program);
    LegArgs args = evaluation_args(f);
    args.seconds = std::max(.001, std::min(options_.score_seconds, options_.deadline - hooks_.monotonic()));
    args.progress = static_cast<bool>(hooks_.progress);
    scoring_ = &f;
    SolveResult result;
    try {
        result = evaluate_leg(f, *program, args);
    } catch (...) {
        scoring_ = nullptr;
        throw;
    }
    scoring_ = nullptr;
    const NodeHooks::Repair repair_result = result.repair_state;
    if (!hooks_.progress && repair_result) f.in_flight->program->repair_state = repair_result;
    const std::int64_t span = pair_of(*program, f), start = span_info(f).second;
    const std::optional<std::string> solve_identity{result.solve_identity};
    const std::string model = result.solve_identity.value_or(identity);
    // A solve that never reached the node solve (an unscheduled route) is judged by its own status.
    const NodeFeasibility feasibility =
        result.node_feasibility
            ? *result.node_feasibility
            : NodeFeasibility{{}, node_status(result.status), model, {}, {}, {}};
    const std::optional<WorkSummary> work{result.work};
    pkc::observe(state_.observations, options_.guide_plan, *program, span, start, model, feasibility.status,
            result.timings ? sum_values(*result.timings) : 0., ObservationKind::anchor, result.work,
            node_service(*program, span, f));
    const std::optional<RouteBest>& best = result.best;
    if (best) replay_ancestors(*program, best->candidate.positions, model);
    const SearchNotes& notes = program->notes;
    const std::optional<std::string> decision_node = node_of(*program);
    const std::string node_id = decision_node && !decision_node->empty() ? *decision_node : identity;
    {
        NodeResult node;
        node.verdict = feasibility;
        node.parent = notes.decision_parent.value_or(std::optional<std::string>{});
        node.depth = notes.decision_depth.value_or(0);
        node.kind = final_frame(f) ? PolicyPurpose::terminal : PolicyPurpose::anchor;
        state_.node_results[node_id] = std::move(node);
    }
    auto record = std::make_shared<Record>();
    Program p = *program;
    if (repair_result) p.repair_state = repair_result;
    record->id = identity;
    record->program = std::make_shared<Program>(std::move(p));
    record->status = result.status;
    record->termination = result.termination;
    record->node_feasibility = result.node_feasibility;
    record->objective_mode = ObjectiveMode::configured;
    if (best) record->arrival = program->profile.duration;
    if (best) record->value = best->candidate.objective;
    record->work = work;
    record->goal = f.goal;
    record->goal_key = goal_key(options_.scene, f.goal, active.corridor);
    if (old) record->evaluations = old->evaluations;
    record->evaluations.push_back(Evaluation{state_.session, work});
    record->tried = old ? old->tried : false;
    record->solve_identity = solve_identity;
    {
        if (const RepairState* repair = result.repair_state.get()) {
            record->numerical_attempts = repair->attempt_log;
            record->contact_attempts = repair->contact_log;
        } else {
            if (result.attempts) record->numerical_attempts = *result.attempts;
            if (result.contact_attempts) record->contact_attempts = *result.contact_attempts;
        }
    }
    record->candidate_key = candidate_key(*program);
    if (notes.restored_run && notes.restored_run->frame == f.id &&
        record->node_feasibility && record->node_feasibility->status == NodeStatus::oracle_rejected)
        f.recovery_failure = Recovery{RecoveryReason::restored_preparation_oracle_rejected, identity, {}, {}, {}};
    record->score_context_key = active.score_context;
    record->guide_id = active.guide.id;
    record->ticks = program->profile.duration;
    record->complete = final_frame(f);
    if (best) {
        record->witness = *best;
        succeed(f, *program);
        Program child = commit_arrival(*program, *best, &source_program, false);
        child.notes.search_parent = identity;
        const Candidate& candidate = best->candidate;
        // Contract: docs/design/ANCHOR_POLICY_DECISIONS.md#decision-point-and-velocity
        child.notes.decision_point = std::vector<double>{candidate.positions.back()[0], candidate.positions.back()[1]};
        child.notes.decision_velocity = std::vector<double>{candidate.velocity.back()[0], candidate.velocity.back()[1]};
        child.notes.decision_point_tick = program->profile.duration;
        child.notes.decision_point_source = "validated_anchor";
        child.notes.last_solved_depth = notes.decision_depth.value_or(0);
        record->child = std::make_shared<Program>(std::move(child));
    } else if (old && old->witness) {
        record->witness = old->witness;
        record->child = old->child;
        record->arrival = old->arrival;
        record->value = old->value;
    }
    if (old && old->child && record->child && candidate_key(**old->child) != candidate_key(**record->child))
        record->tried = false;
    if (old) {
        record->refinement_session = old->refinement_session;
        std::replace(f.records.begin(), f.records.end(), old, record);
    } else {
        f.records.push_back(record);
    }
    // Anchor legs keep only their optimized best; close losers wait in repairState as fallbacks.
    if (record->witness) {
        const auto [first, last, group_start] = group_span(f);
        const Audit arrivals = visited(*program);
        OrderedMap<TransferStructure> transfers;
        for (std::int64_t k = first; k <= last; ++k) transfers[pair_key(k)] = pair_transfer(*program, f, k, arrivals, true);
        record->transfer_structure = *transfers.find(pair_key(last));
        if (last > first) {
            OrderedMap<TransferStructure>& earlier = record->earlier_transfers.emplace();
            for (const auto& [k, v] : transfers.items)
                if (k != pair_key(last)) earlier.items.emplace_back(k, v);
        }
        for (const auto& [key, transfer] : transfers.items) {
            if (transfer.valid && !state_.hard_latches.contains(key)) {
                ++state_.latch_revision;
                state_.hard_latches[key] = HardLatch{transfer.version, state_.latch_revision, identity, f.id,
                                                     solve_identity, program->profile.duration, transfer};
                Transition latched;
                latched.span = key;
                latched.revision = state_.latch_revision;
                transition(SearchEventKind::hard_jump_latched, f, std::move(latched));
            }
        }
    }
    if (options_.minimum_run_pruning && record->witness) {
        bool valid = record->transfer_structure && record->transfer_structure->valid;
        if (record->earlier_transfers)
            for (const auto& [_, t] : record->earlier_transfers->items) valid = valid && t.valid;
        if (valid) {
            if (!f.tick_peers) f.tick_peers.emplace();
            if (remember_peer(*f.tick_peers, tick_label(**record->child, f, identity, true)))
                f.tick_peer_revision = f.tick_peer_revision.value_or(0) + 1;
        }
    }
    if (record->witness && final_frame(f)) {
        const auto existing = std::find_if(state_.final_attempts.begin(), state_.final_attempts.end(),
                                           [&](const RecordPtr& r) { return r->id == identity; });
        if (existing != state_.final_attempts.end()) {
            *existing = record;
        } else {
            state_.final_attempts.push_back(record);
        }
    }
    f.in_flight.reset();
    Transition scored;
    scored.candidate = identity;
    scored.status = node_status(record->status);
    scored.arrival = record->arrival;
    transition(SearchEventKind::scored, f, std::move(scored));
    if (result.status == NumericalStatus::error || result.status == NumericalStatus::cancelled)
        throw Timeout(result.status == NumericalStatus::cancelled ? Termination::cancelled : Termination::error);
    return record;
}

void DfsSearch::refine(Frame& f, const RecordPtr& pending) {
    pending->refinement_session = std::optional<std::int64_t>{state_.session};
    if (std::optional<ExclusionProof> preparation = run_bound(pending->program, f)) {
        FateEvent event;
        event.proof = preparation;
        event.refinement = true;
        record(f, pending->id, SearchEventKind::preparation_deferral, std::move(event));
        pending->preparation_deferral = std::move(preparation);
        return;
    }
    if (const std::optional<ExclusionProof> proof = reject_time(*pending->program, f)) {
        pending->refinement_time_exclusion = proof;
        Transition excluded;
        excluded.candidate = pending->id;
        excluded.proof = proof;
        excluded.refinement = true;
        transition(SearchEventKind::candidate_exclusion, f, std::move(excluded));
        return;
    }
    score(f, pending->program, pending);
}

DfsSearch::RecordPtr DfsSearch::variant_record(Frame& f, const Record& record, const AcceptedVariant& variant) {
    const Program source_program = without_repair(*record.program);
    const RouteBest& best = variant.best;
    const std::int64_t at_tick = source_program.profile.duration;
    Program child = commit_arrival(source_program, best, &source_program, false);
    const Candidate& candidate = best.candidate;
    const auto tick = static_cast<std::size_t>(at_tick);
    // Contract: docs/design/ANCHOR_POLICY_DECISIONS.md#decision-point-and-velocity
    child.notes.decision_point = std::vector<double>{candidate.positions.at(tick)[0], candidate.positions.at(tick)[1]};
    child.notes.decision_velocity = std::vector<double>{candidate.velocity.at(tick)[0], candidate.velocity.at(tick)[1]};
    child.notes.decision_point_tick = at_tick;
    child.notes.decision_point_source = "validated_anchor";
    child.notes.last_solved_depth = source_program.notes.decision_depth.value_or(0);
    const std::string key = candidate_key(child);
    for (const RecordPtr& r : f.records)
        if (r->child && candidate_key(**r->child) == key) return nullptr;
    auto alternate = std::make_shared<Record>(record);
    alternate->id = digest(array({text(record.id), text(key)}));
    alternate->program = std::make_shared<Program>(child);
    alternate->child = std::make_shared<Program>(child);
    alternate->witness = best;
    alternate->tried = false;
    alternate->variant_of = record.id;
    alternate->arrival = at_tick;
    alternate->value = candidate.objective;
    alternate->restored_fallbacks.reset();
    alternate->frame_end.reset();
    return alternate;
}

void DfsSearch::retire_reserve(Frame& f, MinimumRunExclusion& reserve) {
    reserve.retired = true;
    record(f, reserve.candidate, SearchEventKind::reserve_retired);
}

// restore_first: restore the first of the reserves in priority order that the incumbent and hard bounds still allow,
// retiring the ones they exclude, and point the frame at the work it restored; false when none came back.
bool DfsSearch::restore_first(Frame& f, const std::vector<std::size_t>& reserves,
                              const std::optional<Recovery>& recovery) {
    // `recovery` is the failure that released the reserves, none when the frame's own options ran out.
    std::vector<std::pair<PriorityKey, std::size_t>> ordered;
    for (std::size_t i : reserves) {
        const MinimumRunExclusion& r = state_.minimum_run_exclusions[i];
        ordered.emplace_back(priority(r.program, f, r.candidate), i);
    }
    std::stable_sort(ordered.begin(), ordered.end(),
                     [](const auto& a, const auto& b) { return a.first < b.first; });
    bool cached = false;
    for (const auto& [_, i] : ordered) {
        MinimumRunExclusion& saved = state_.minimum_run_exclusions[i];
        const RestoredRun restored_run{f.id, saved.candidate};
        Program p = saved.program;
        p.notes.restored_run = restored_run;
        std::optional<ExclusionProof> excluded = time_bound(p, f);
        if (!excluded) excluded = hard_bound(p, f);
        if (excluded) {
            saved.retired = true;
            saved.restoration_exclusion = excluded;
            FateEvent event;
            event.proof = excluded;
            record(f, saved.candidate, SearchEventKind::reserve_retired, std::move(event));
            continue;
        }
        Recovery released{RecoveryReason::frame_options_failed, {}, {}, {}, {}};
        if (recovery) {
            released = *recovery;
        } else if (saved.proof.reason == ExclusionReason::frame_best_reached) {
            released = Recovery{RecoveryReason::frame_best_failed, {}, {}, {},
                                std::optional<std::int64_t>{best_arrival(f)}};
        }
        saved.restored = true;
        saved.recovery = released;
        RecordPtr prior;
        for (const RecordPtr& r : f.records)
            if (r->witness && candidate_key(r->child ? **r->child : *r->program) == saved.candidate) {
                prior = r;
                break;
            }
        if (prior) {
            prior->program->notes.restored_run = restored_run;
            (*prior->child)->notes.restored_run = restored_run;
            prior->preparation_deferral.reset();
            prior->tried = false;
            cached = true;
        } else if (lands_in(p, f.goal)) {
            f.ready.push_back(std::make_shared<Program>(p));
        } else {
            if (Continuation* continuation = f.generation.continuation()) {
                Program linked = p;
                if (!p.notes.decision_node) {
                    // Screened before it was linked: its subtree keeps the node that reserved it from being exhausted.
                    const std::string node =
                        digest(array({text("restoredRun"), integer_value(f.id), text(saved.candidate)}));
                    const std::optional<std::string> parent{saved.decision};
                    linked.notes.decision_node = std::optional<std::string>{node};
                    linked.notes.decision_parent = parent;
                    (*continuation->decision_parents)[node] = parent;
                }
                continuation->pending.push_back(std::move(linked));
                continuation->exhausted = false;
                f.source_exhausted = false;
            }
        }
        Transition restored;
        restored.candidate = saved.candidate;
        restored.recovery = released;
        restored.cached_witness = cached;
        transition(SearchEventKind::restore_run, f, std::move(restored));
        break;
    }
    if (cached || !f.ready.empty() || !f.source_exhausted) {
        f.phase = cached ? FramePhase::select : !f.ready.empty() ? FramePhase::score : FramePhase::generate;
        return true;
    }
    return false;
}

namespace {

std::vector<AcceptedVariant> fallbacks_of(const Record& record) {
    const RepairState* repair = record.program->repair_state.get();
    return repair && repair->fallback_variants ? *repair->fallback_variants : std::vector<AcceptedVariant>{};
}

// Whether the record's solve reserved hit points that no failure released yet.
bool unreleased_reserves(const Record& record) {
    const RepairState* repair = record.program->repair_state.get();
    return repair && holds_reserves(*repair) && !repair->expansion_due && !repair->reserves_released.value_or(false);
}

}  // namespace

std::vector<DfsSearch::RecordPtr> DfsSearch::fallback_sources(Frame& f) {
    // The original record of each failed candidate (in failure order) with fallback variants not yet restored.
    std::vector<RecordPtr> out;
    if (!f.failed_candidates) return out;
    const auto by_id = [&](const std::string& id) -> RecordPtr {
        for (const RecordPtr& r : f.records)
            if (r->id == id) return r;
        return nullptr;
    };
    for (const std::string& candidate : *f.failed_candidates) {
        RecordPtr original = by_id(candidate);
        while (original && original->variant_of && !original->variant_of->empty()) original = by_id(*original->variant_of);
        if (original &&
            (original->restored_fallbacks.value_or(0) < static_cast<std::int64_t>(fallbacks_of(*original).size()) ||
             unreleased_reserves(*original)))
            out.push_back(original);
    }
    return out;
}

void DfsSearch::mark_failed(Frame& f, const std::string& candidate) {
    if (!f.failed_candidates) f.failed_candidates.emplace();
    auto& failed = *f.failed_candidates;
    if (std::find(failed.begin(), failed.end(), candidate) == failed.end()) failed.push_back(candidate);
}

bool DfsSearch::restore_fallback(Frame& f, const Recovery& recovery) {
    for (const RecordPtr& original : fallback_sources(f)) {
        const std::vector<AcceptedVariant> fallbacks = fallbacks_of(*original);
        while (original->restored_fallbacks.value_or(0) < static_cast<std::int64_t>(fallbacks.size())) {
            const AcceptedVariant& variant = fallbacks.at(original->restored_fallbacks.value_or(0));
            original->restored_fallbacks = original->restored_fallbacks.value_or(0) + 1;
            RecordPtr alternate = variant_record(f, *original, variant);
            if (alternate) {
                f.records.push_back(alternate);
                Transition restored;
                restored.candidate = alternate->id;
                restored.recovery = recovery;
                TransitionRecordExtras recorded;
                recorded.source = original->id;
                transition(SearchEventKind::restore_alternative, f, std::move(restored), std::move(recorded));
                return true;
            }
        }
        // Its fallbacks died too: its solve's reserved hit points come back as a record of their own (a new child
        // frame, as a fallback's), whose solve resumes the repair on the refine path.
        if (unreleased_reserves(*original)) {
            const RepairState& repair = *original->program->repair_state;
            auto reserve = std::make_shared<Record>();
            reserve->id = digest(array({text(original->id), text("repairReserve")}));
            Program released = *original->program;
            released.repair_state = std::make_shared<const RepairState>(released_reserves(repair));
            reserve->program = std::make_shared<Program>(std::move(released));
            reserve->status = NumericalStatus::unknown;
            reserve->objective_mode = original->objective_mode;
            reserve->goal = original->goal;
            reserve->goal_key = original->goal_key;
            reserve->candidate_key = original->candidate_key;
            reserve->score_context_key = original->score_context_key;
            reserve->guide_id = original->guide_id;
            reserve->ticks = original->ticks;
            reserve->complete = original->complete;
            RepairState marked = repair;
            marked.reserves_released = true;
            original->program->repair_state = std::make_shared<const RepairState>(std::move(marked));
            f.records.push_back(reserve);
            Transition restored;
            restored.candidate = reserve->id;
            restored.recovery = recovery;
            TransitionRecordExtras recorded;
            recorded.source = original->id;
            transition(SearchEventKind::restore_reserve, f, std::move(restored), std::move(recorded));
            return true;
        }
    }
    return false;
}

void DfsSearch::close_frame(const FramePtr& f) {
    state_.stack.pop_back();
    const auto old = std::find_if(state_.frames.begin(), state_.frames.end(),
                                  [&](const FramePtr& v) { return v->id == f->id; });
    if (old != state_.frames.end()) state_.frames.erase(old);
    state_.frames.push_back(f);
    if (!f->validated_finish.value_or(false)) {
        // A frame that closes without a validated finish failed, whatever the reason (user, 2026-11-24).
        FramePtr parent;
        if (f->parent)
            for (const FramePtr& v : state_.stack)
                if (v->id == f->parent->frame) {
                    parent = v;
                    break;
                }
        if (parent) {
            parent->recovery_failure = Recovery{RecoveryReason::descendant_failed, {}, {}, f->id, {}};
            mark_failed(*parent, f->parent->candidate);
            FateEvent event;
            event.child = f->id;
            record(*parent, f->parent->candidate, SearchEventKind::descendant_failed, std::move(event));
        }
    }
    if (std::any_of(f->records.begin(), f->records.end(), [&](const RecordPtr& r) { return numerical_pending(*r); }))
        state_.suspended.push_back(f);
    Transition backtracked;
    backtracked.parent = f->parent;
    transition(SearchEventKind::backtrack, *f, std::move(backtracked));
}

std::vector<Program> DfsSearch::live_programs(Frame& f) {
    // Frame programs outside the frontier that can still produce a group-end arrival, and the reserves and fallbacks
    // not yet released, at their nodes: a node is exhausted only once nothing below it is pending (user, 2026-11-24).
    // A reserve or fallback stands in as an empty program at its node.
    const auto at_node = [](const std::optional<std::string>& node) {
        Program marker;
        marker.notes.decision_node = node;
        return marker;
    };
    std::vector<Program> out;
    for (const SharedProgram& p : f.ready) out.push_back(*p);
    if (f.in_flight) out.push_back(*f.in_flight->program);
    for (const RecordPtr& r : f.records)
        if (!r->witness && numerical_pending(*r)) out.push_back(*r->program);
    for (const MinimumRunExclusion& r : state_.minimum_run_exclusions)
        if (r.frame == f.id && !r.restored.value_or(false) && !r.retired.value_or(false))
            out.push_back(at_node(std::optional<std::string>{r.decision}));
    for (const RecordPtr& r : fallback_sources(f)) out.push_back(at_node(node_of(r->child ? **r->child : *r->program)));
    return out;
}

void DfsSearch::succeed(Frame& f, const Program& program) {
    // A validated group-end arrival: its decision node and every ancestor keep their held alternatives.
    Continuation* continuation = f.generation.continuation();
    if (!continuation || !continuation->succeeded_nodes) return;
    std::vector<std::string>& nodes = *continuation->succeeded_nodes;
    std::set<std::string> done(nodes.begin(), nodes.end());
    std::optional<std::string> node = node_of(program);
    while (node && !node->empty() && !done.count(*node)) {
        nodes.push_back(*node);
        done.insert(*node);
        const std::optional<std::string>* parent = continuation->decision_parents->find(*node);
        node = parent ? *parent : std::nullopt;
    }
    if (!done.count(kFrameStart)) nodes.push_back(kFrameStart);
}

bool DfsSearch::restore_alternatives(Frame& f) {
    Continuation* continuation = f.generation.continuation();
    const auto by_priority = [this, &f](const Program& p, const std::string& identity) { return priority(p, f, identity); };
    if (!continuation || !continuation->alternatives) return false;
    const std::size_t before = continuation->pending.size();
    if (!pkc::restore_alternatives(*continuation, live_programs(f), by_priority)) return false;
    for (std::size_t i = before; i < continuation->pending.size(); ++i) {
        FateEvent event;
        event.node = node_of(continuation->pending[i]);
        record(f, candidate_key(continuation->pending[i]), SearchEventKind::released, std::move(event));
    }
    continuation->exhausted = false;
    f.source_exhausted = false;
    return true;
}

// ---- decision checks

NodeEvaluation DfsSearch::evaluate_node(Program& program, OrderedMap<NodeEntry>& nodes, Frame& f) {
    // The decision check (search/dfs.hpp), recording into the frame's continuation and this search's state.
    stage(f);  // the check's adapter
    const std::int64_t span = pair_of(program, f), start = span_info(f).second;
    const std::string identity = node_of(program).value();
    NodeEntry entry;
    NodeHooks h;
    h.prepare = [&](const Program&) { return hooks_.prepare(program); };
    h.begin = [&] {
        const std::optional<std::string> parent = program.notes.decision_parent.value_or(std::optional<std::string>{});
        entry = NodeEntry{};
        entry.status = NodeStatus::suspended;
        entry.parent = parent;
        entry.repair_state = program.repair_state;
        nodes[identity] = entry;
        RepairTargets targets;
        std::vector<CheckpointPath> entries;
        for (const CheckpointPath& path : frame_paths(f)) {
            CheckpointPath continuation = path;
            for (const char* key : {"generation", "continuation"}) continuation.emplace_back(key);
            CheckpointPath in_flight = continuation, node = continuation;
            in_flight.emplace_back("nodeInFlight");
            node.emplace_back("nodes");
            node.emplace_back(identity);
            targets.program.push_back(std::move(in_flight));
            entries.push_back(std::move(node));
        }
        targets.targets.push_back(std::move(entries));
        begin_repair(std::move(targets), nullptr);
    };
    h.begin_solve = [&] {
        // The frame's node view: for_node(program)'s decision objective and candidate check.
        NodeSolve solve = hooks_.begin_solve(program);
        solve.objective = anchors_->program_objective(program, options_.guide_plan, anchor_names_);
        if (const std::optional<std::int64_t> target =
                anchors_->program_target(program, options_.guide_plan, anchor_names_)) {
            solve.guide_point = options_.guide_plan.points.at(static_cast<std::size_t>(*target));
            solve.next_anchors = next_anchors(options_.guide_plan, *target);
        }
        solve.adapter_identity = stage(f).corridor;
        solve.hooks.candidate = adapter_->candidate(program, f.goal_request, f.semantic_cursor, true);
        solve.hooks.debug = debug_sink(f, program, identity);
        return solve;
    };
    h.assign = [&](const NodeHooks::Repair& repair) { program.repair_state = repair; };
    if (hooks_.progress)
        h.progress = [&](const NodeHooks::Repair& repair) {
            program.repair_state = repair;
            entry.repair_state = repair;
            nodes[identity] = entry;
            repair_progress();
        };
    h.settle = [&](const NodeHooks::Repair& repair) {
        program.repair_state = repair;
        entry.repair_state = repair;
        nodes[identity] = entry;
    };
    h.observe = [&](const std::string& model, NodeStatus status, double elapsed,
                    const std::optional<WorkSummary>& metrics) {
        pkc::observe(state_.observations, options_.guide_plan, program, span, start, model, status, elapsed,
                     ObservationKind::node, metrics, node_service(program, span, f));
    };
    h.replay = [&](const std::vector<std::array<double, 2>>& positions, const std::string& model) {
        replay_ancestors(program, positions, model);
    };
    h.store = [&](const std::string& key, const NodeEntry& record, const NodeResult& node,
                  const std::optional<Recovery>& recovery) {
        if (recovery) f.recovery_failure = recovery;
        nodes[key] = record;
        state_.node_results[key] = node;
        publish();
    };
    if (hooks_.solve_override)
        h.solve_override = [&](const Program& p) { return hooks_.solve_override(f.id, p, nullptr, true); };
    NodeOptions o;
    if (const NodeEntry* saved = nodes.find(identity)) o.saved = *saved;
    o.guide_plan = options_.guide_plan;
    o.span = span;
    o.solve_interval = options_.anchor_policy.solve_every_decision_levels;
    o.numerical = options_.numerical_backend;
    o.frame = f.id;
    o.candidate_seconds = options_.candidate_seconds;
    NodeEvaluation evaluated = pkc::evaluate_node(options_.scene, program, h, o);
    if (evaluated.input_program) evaluated.program = program;  // the frontier's program, every assign applied
    return evaluated;
}

void DfsSearch::replay_ancestors(const Program& program, const std::vector<std::array<double, 2>>& positions,
                                 const std::string& model) {
    std::optional<std::string> ancestor = program.notes.decision_parent.value_or(std::optional<std::string>{});
    while (ancestor && !ancestor->empty()) {
        const ObservationDecision* event = state_.observations.decisions.find(*ancestor);
        if (!event) break;
        const std::int64_t span = event->span;
        const std::array<double, 2>& at_tick = positions.at(static_cast<std::size_t>(event->point_tick));
        const std::vector<double> point{at_tick[0], at_tick[1]};
        const std::optional<std::string> parent = event->parent;
        pkc::replay(state_.observations, options_.guide_plan, *ancestor, span, point, model);
        ancestor = parent;
    }
}

// ---- frame ends and the main loop

bool DfsSearch::frame_end(Frame& f, Record& chosen) {
    // Re-solve a chosen relaxed witness at full strength before the search commits to it (user, 2026-11-23): true with
    // the record holding the answer, false on failure, when the frame takes its next option. Outside the run's deadline
    // and call budget: the solve runs on its own work, bounded only against a hung solve.
    const Program program = without_repair(*chosen.program);
    LegArgs args = evaluation_args(f);
    args.policy.rank_equal_cost = false;
    args.policy.numerical = NumericalBackend::full_strength;
    args.seconds = work_only() ? INFINITY : kFrameEndSeconds;
    args.candidate_seconds = args.seconds;
    args.own_work = true;
    args.final_route = chosen.witness->route.value();
    const double began = hooks_.monotonic();
    const SolveResult result = evaluate_leg(f, program, args);
    if (result.status == NumericalStatus::cancelled || hooks_.cancelled()) {
        chosen.tried = false;  // untried again, so a resume repeats this solve
        throw Timeout(Termination::cancelled);
    }
    FrameEndCheck check;
    check.termination = result.termination;
    if (result.attempts)
        for (const RouteAttempt& a : *result.attempts)
            if (a.diagnostics)
                for (const NumericalDiagnostic& d : *a.diagnostics)
                    if (d.frame_end) check.attempts.push_back(*d.frame_end);
    const std::int64_t* launches = result.work.value().counts.find("workerLaunches");
    check.ipopt_calls = launches ? *launches : 0;
    hooks_.count("frameEnds", 1);
    hooks_.count("frameEndIpoptCalls", check.ipopt_calls);
    check.seconds = hooks_.monotonic() - began;
    const std::optional<RouteBest>& best = result.best;
    if (!best) {
        check.status = FrameEndStatus::failed;
        chosen.frame_end = std::move(check);
        hooks_.count("frameEndRejections", 1);
        Transition rejected;
        rejected.candidate = chosen.id;
        rejected.termination = result.termination;
        transition(SearchEventKind::frame_end_rejected, f, std::move(rejected));
        return false;
    }
    Program child = commit_arrival(program, *best, &program, false);
    // The search fields score and variant_record set on the relaxed witness's child, where it has them.
    const Program& relaxed = **chosen.child;
    const auto keep = [](auto& field, const auto& relaxed_field) {
        if (relaxed_field) field = relaxed_field;
    };
    keep(child.notes.search_parent, relaxed.notes.search_parent);
    keep(child.notes.decision_node, relaxed.notes.decision_node);
    keep(child.notes.decision_parent, relaxed.notes.decision_parent);
    keep(child.notes.decision_depth, relaxed.notes.decision_depth);
    keep(child.notes.restored_run, relaxed.notes.restored_run);
    keep(child.notes.decision_point_tick, relaxed.notes.decision_point_tick);
    keep(child.notes.decision_point_source, relaxed.notes.decision_point_source);
    keep(child.notes.last_solved_depth, relaxed.notes.last_solved_depth);
    const std::int64_t tick = child.notes.decision_point_tick.value();
    const Candidate& candidate = best->candidate;
    const auto at_tick = static_cast<std::size_t>(tick);
    const std::array<double, 2>&point = candidate.positions.at(at_tick), &velocity = candidate.velocity.at(at_tick);
    // Contract: docs/design/ANCHOR_POLICY_DECISIONS.md#decision-point-and-velocity
    child.notes.decision_point = std::vector<double>{point[0], point[1]};
    child.notes.decision_velocity = std::vector<double>{velocity[0], velocity[1]};
    chosen.witness = *best;
    chosen.child = std::make_shared<Program>(std::move(child));
    chosen.value = candidate.objective;
    check.status = FrameEndStatus::confirmed;
    chosen.frame_end = std::move(check);
    Transition confirmed;
    confirmed.candidate = chosen.id;
    confirmed.objective = candidate.objective;
    transition(SearchEventKind::frame_end_confirmed, f, std::move(confirmed));
    return true;
}

CandidateRank DfsSearch::witness_rank(const Record& record) const {
    // Ticks, then the objective the frame's witnesses optimize: a guide objective at an anchor.
    const Route& route = record.witness->route.value();
    return candidate_rank(*record.witness, route.guide_objective.value_or(route.objective).sense);
}

bool DfsSearch::improves(const Record& record) const {
    // A finish ranked no better than the incumbent cannot become it: its relaxed value bounds its answer.
    const ObjectiveSense sense = options_.scene.objective.sense;
    return !state_.best ||
           rank_less(candidate_rank(*record.witness, sense), candidate_rank(state_.best->witness, sense));
}

void DfsSearch::commit_finish(Frame& f, Record& chosen) {
    if (const std::optional<std::string> node = node_of(*chosen.program))
        if (ObservationDecision* event = state_.observations.decisions.find(*node))
            event->selected = event->selected.value_or(0) + 1;
    Transition chose;
    chose.candidate = chosen.id;
    chose.arrival = chosen.arrival;
    chose.key = record_priority(chosen, f);
    transition(SearchEventKind::choose, f, std::move(chose));
    // A validated finish never reopens reserved work, so its frames drop their reserves: a reserve whose parent is
    // feasible would only count as pending and keep held work at its node from being released (user, 2026-12-07).
    for (const FramePtr& ancestor : state_.stack) {
        ancestor->validated_finish = true;
        for (MinimumRunExclusion& r : state_.minimum_run_exclusions)
            if (r.frame == ancestor->id && !r.restored.value_or(false) && !r.retired.value_or(false))
                retire_reserve(*ancestor, r);
    }
    const Incumbent candidate{*chosen.child,
                              {gate_->geometry().start_face(options_.scene).name,
                               gate_->geometry().goal_face(options_.scene).name},
                              *chosen.witness};
    const ObjectiveSense sense = options_.scene.objective.sense;
    if (!state_.best ||
        rank_less(candidate_rank(candidate.witness, sense), candidate_rank(state_.best->witness, sense))) {
        state_.best = candidate;
        if (!state_.first_full_solution_seconds)
            state_.first_full_solution_seconds = hooks_.monotonic() - options_.started;
        hooks_.accepted();
        Transition improved;
        improved.candidate = chosen.id;
        improved.objective = chosen.witness->candidate.objective;
        transition(SearchEventKind::incumbent, f, std::move(improved));
    }
}

void DfsSearch::confirm_at_budget_end() {
    // The run budget ended inside a final frame: confirm its best scored finish that can beat the incumbent, falling
    // back to the next (user, 2026-11-23). The rest of its queue waits for a resume.
    if (state_.stack.empty() || options_.numerical_backend == NumericalBackend::ipopt) return;
    const FramePtr f = state_.stack.back();
    if (!final_frame(*f)) return;
    std::vector<std::pair<FinishKey, RecordPtr>> options;
    for (const RecordPtr& r : f->records)
        if (r->witness && !r->tried && !r->preparation_deferral && improves(*r))
            options.emplace_back(FinishKey{witness_rank(*r), record_priority(*r, *f)}, r);
    std::stable_sort(options.begin(), options.end(),
                     [](const auto& a, const auto& b) { return finish_before(a.first, b.first); });
    for (const auto& [_, chosen] : options) {
        chosen->tried = true;
        const bool confirmed = chosen->frame_end && chosen->frame_end->status == FrameEndStatus::confirmed;
        if (confirmed || frame_end(*f, *chosen)) {
            commit_finish(*f, *chosen);
            return;
        }
    }
}

Ending DfsSearch::run() {
    Ending ending{Termination::exhausted, std::nullopt};
    state_.discovery_work = DiscoveryWork{};
    if (state_.stack.empty() && state_.next_frame == 0 && state_.goal_owners.items.empty())
        frame(0, options_.roots, {}, std::nullopt);
    for (std::size_t i = 0; i < state_.discovery.items.size(); ++i)
        if (!state_.discovery.items[i].second.exhausted) expand_discovery(state_.discovery.items[i].second);
    if (state_.pending_goal_owner) {
        const auto ready = std::find_if(state_.goal_queue.begin(), state_.goal_queue.end(),
                                        [&](const FramePtr& f) { return f->owner == *state_.pending_goal_owner; });
        if (ready != state_.goal_queue.end()) {
            state_.stack.push_back(*ready);
            state_.goal_queue.erase(ready);
            state_.pending_goal_owner.reset();
        }
    }
    const auto resumable_frame = [&](const Frame& f) {
        return std::any_of(f.records.begin(), f.records.end(), [&](const RecordPtr& r) { return numerical_pending(*r); });
    };
    FramePtr resumable;
    for (auto it = state_.suspended.rbegin(); it != state_.suspended.rend(); ++it)
        if (resumable_frame(**it)) {
            resumable = *it;
            break;
        }
    if (state_.stack.empty() && resumable) {
        FramePtr f = resumable;
        state_.suspended.erase(std::find(state_.suspended.begin(), state_.suspended.end(), f));
        f->phase = FramePhase::score;
        state_.stack.push_back(f);
    }
    std::set<std::int64_t> resumable_ids;
    for (const FramePtr& f : state_.suspended)
        if (resumable_frame(*f)) resumable_ids.insert(f->id);
    const auto first_record = [](const Frame& f, const auto& pred) -> RecordPtr {
        for (const RecordPtr& r : f.records)
            if (pred(*r)) return r;
        return nullptr;
    };
    const auto refinement_session_differs = [&](const Record& r) {
        return r.refinement_session != state_.session;
    };
    try {
        while (!state_.stack.empty() || !resumable_ids.empty() || !state_.goal_queue.empty()) {
            hooks_.check();
            if (state_.stack.empty()) {
                if (!state_.goal_queue.empty()) {
                    state_.stack.push_back(state_.goal_queue.front());
                    state_.goal_queue.erase(state_.goal_queue.begin());
                    continue;
                }
                FramePtr f = *std::find_if(state_.suspended.begin(), state_.suspended.end(),
                                           [&](const FramePtr& v) { return resumable_ids.count(v->id); });
                resumable_ids.erase(f->id);
                state_.suspended.erase(std::find(state_.suspended.begin(), state_.suspended.end(), f));
                f->phase = !f->ready.empty() ? FramePhase::score
                           : !f->source_exhausted ? FramePhase::generate
                                                  : FramePhase::select;
                state_.stack.push_back(f);
            }
            if (hooks_.cancelled()) throw Timeout(Termination::cancelled);
            const FramePtr f = state_.stack.back();
            // An uninterrupted run would have finished a solve the cancellation cut off; resume it before any other
            // work so a continued search repeats that run exactly.
            if (RecordPtr interrupted = first_record(*f, [&](const Record& r) {
                    return r.termination == Termination::cancelled && numerical_pending(r) &&
                           refinement_session_differs(r);
                })) {
                refine(*f, interrupted);
                continue;
            }
            if (f->phase == FramePhase::generate) generate(*f);
            if (f->phase == FramePhase::score) {
                while (!f->ready.empty() || f->in_flight) {
                    SharedProgram program;
                    RecordPtr previous;
                    if (f->in_flight) {
                        hooks_.check();
                        const InFlight item = *f->in_flight;
                        program = item.program;
                        previous = first_record(*f, [&](const Record& r) { return r.id == item.id; });
                    } else {
                        // Every queued arrival is scored, in priority order.
                        program = f->ready.front();
                        hooks_.check();
                        f->ready.erase(std::find(f->ready.begin(), f->ready.end(), program));
                        const std::string key = candidate_key(*program);
                        previous = first_record(*f, [&](const Record& r) {
                            return (r.candidate_key.empty() ? r.id : r.candidate_key) == key;
                        });
                    }
                    if (const std::optional<ExclusionProof> proof = ineligibility(program, *f)) {
                        f->in_flight.reset();
                        Transition excluded;
                        excluded.candidate = candidate_key(*program);
                        TransitionRecordExtras recorded;
                        recorded.proof = proof;
                        transition(SearchEventKind::candidate_exclusion, *f, std::move(excluded), std::move(recorded));
                        continue;
                    }
                    score(*f, program, previous);
                }
                f->phase = FramePhase::select;
            }
            // A frame chooses only once its whole queue is examined: every arrival scored, every interrupted solve
            // refined and its generator exhausted. Reserved work (deferred slower runs, held alternatives) waits for a
            // failure below (user, 2026-11-23).
            if (!f->ready.empty()) {
                f->phase = FramePhase::score;
                continue;
            }
            if (RecordPtr pending = first_record(*f, [&](const Record& r) {
                    return !r.refinement_time_exclusion &&
                           !r.preparation_deferral && numerical_pending(r) &&
                           refinement_session_differs(r);
                })) {
                refine(*f, pending);
                continue;
            }
            if (!f->source_exhausted) {
                f->phase = FramePhase::generate;
                continue;
            }
            std::vector<RecordPtr> options;
            for (const RecordPtr& r : f->records)
                if (r->witness && !r->tried && !r->preparation_deferral)
                    options.push_back(r);
            if (!options.empty()) {
                // Fewest ticks, then objective, at every frame (user, 2026-11-23).
                RecordPtr chosen = options.front();
                FinishKey chosen_key{witness_rank(*chosen), record_priority(*chosen, *f)};
                for (std::size_t i = 1; i < options.size(); ++i) {
                    FinishKey key{witness_rank(*options[i]), record_priority(*options[i], *f)};
                    if (finish_before(key, chosen_key)) {
                        chosen = options[i];
                        chosen_key = std::move(key);
                    }
                }
                chosen->tried = true;
                const std::optional<ExclusionProof> preparation = run_bound(*chosen->child, *f);
                const std::optional<ExclusionProof> structural = hard_bound(**chosen->child, *f);
                if (preparation || structural) {
                    const ExclusionProof& proof = preparation ? *preparation : *structural;
                    chosen->preparation_deferral = proof;
                    Transition excluded;
                    excluded.candidate = chosen->id;
                    excluded.proof = proof;
                    transition(SearchEventKind::candidate_exclusion, *f, std::move(excluded));
                    continue;
                }
                if (const std::optional<ExclusionProof> proof = reject_time(**chosen->child, *f)) {
                    chosen->time_bound_exclusion = proof;
                    Transition excluded;
                    excluded.candidate = chosen->id;
                    excluded.proof = proof;
                    transition(SearchEventKind::candidate_exclusion, *f, std::move(excluded));
                    continue;
                }
                // A finish that cannot beat the incumbent needs no answer.
                if (options_.numerical_backend != NumericalBackend::ipopt && (!final_frame(*f) || improves(*chosen)) &&
                    !(chosen->frame_end && chosen->frame_end->status == FrameEndStatus::confirmed) &&
                    !frame_end(*f, *chosen)) {
                    mark_failed(*f, chosen->id);
                    continue;
                }
                if (final_frame(*f)) {
                    // The frame stays open: its next finish may still beat this one's answer.
                    commit_finish(*f, *chosen);
                    continue;
                }
                if (const std::optional<std::string> node = node_of(*chosen->program))
                    if (ObservationDecision* event = state_.observations.decisions.find(*node))
                        event->selected = event->selected.value_or(0) + 1;
                Transition chose;
                chose.candidate = chosen->id;
                chose.arrival = chosen->arrival;
                chose.key = record_priority(*chosen, *f);
                transition(SearchEventKind::choose, *f, std::move(chose));
                Window window;
                window.checkpoint.tick = *chosen->arrival;
                window.goal = f->goal;
                window.frame = f->id;
                for (const RecordPtr& r : f->records) {
                    Record copy = *r;
                    copy.program = std::make_shared<Program>(*r->program);
                    if (r->child) copy.child = std::make_shared<Program>(**r->child);
                    window.candidates.push_back(std::move(copy));
                }
                for (const RecordPtr& r : options) window.retained.push_back(r->id);
                for (const SharedProgram& p : f->ready) window.deferred.push_back(candidate_key(*p));
                window.scored = static_cast<std::int64_t>(options.size());
                for (const RecordPtr& r : f->records) window.unknown += !r->witness;
                window.heuristic_drops = 0;
                window.generation = f->generation;
                window.retention.policy = "saved_dfs_siblings_no_cap_eviction";
                state_.windows.push_back(std::move(window));
                const AnchorCursor cursor = adapter_->advance(f->semantic_cursor, **chosen->child);
                frame(f->index + 1, {**chosen->child}, std::optional<FrameParent>{FrameParent{f->id, chosen->id}},
                      cursor);
                continue;
            }
            if (restore_alternatives(*f)) {
                transition(SearchEventKind::restore_node_alternative, *f);
                f->phase = FramePhase::generate;
                continue;
            }
            if (!f->validated_finish.value_or(false)) {
                // Everything the frame chose failed, at its frame-end re-solve or below (user, 2026-11-24): fallbacks
                // of the failed candidates first, then the reserves; final-frame reserves once they can beat the
                // frame's best live finish.
                const std::optional<Recovery> recovery = f->recovery_failure;
                f->recovery_failure.reset();
                if (restore_fallback(*f, recovery ? *recovery
                                                  : Recovery{RecoveryReason::frame_options_failed, {}, {}, {}, {}})) {
                    f->phase = FramePhase::select;
                    continue;
                }
                const std::optional<std::int64_t> tick = best_arrival(*f);
                std::vector<std::size_t> deferred;
                for (std::size_t i = 0; i < state_.minimum_run_exclusions.size(); ++i) {
                    const MinimumRunExclusion& r = state_.minimum_run_exclusions[i];
                    if (r.frame != f->id || r.restored.value_or(false) || r.retired.value_or(false)) continue;
                    const bool frame_best = r.proof.reason == ExclusionReason::frame_best_reached;
                    if (!frame_best || !tick || r.program.profile.duration < *tick) deferred.push_back(i);
                }
                if (!deferred.empty() && restore_first(*f, deferred, recovery)) continue;
            }
            close_frame(f);
        }
        if (state_.stack.empty() && !state_.suspended.empty()) ending.termination = Termination::numerical_unknown;
    } catch (const Timeout& error) {
        // The work budget's own termination names the budget; another budget's Timeout names itself.
        const std::optional<Termination> work_termination = hooks_.termination();
        ending = work_termination ? Ending{*work_termination, std::nullopt} : Ending{error.termination, error.message};
        if (ending.termination != Termination::cancelled && ending.termination != Termination::error) {
            try {
                confirm_at_budget_end();
            } catch (const Timeout&) {
                ending = {Termination::cancelled, std::nullopt};
            }
        }
    }
    publish();
    if (ending.termination == Termination::exhausted)
        for (const auto& [_, d] : state_.discovery.items)
            if (!d.exhausted) {
                ending.termination = Termination::discovery_work_limit;
                break;
            }
    return ending;
}

}  // namespace pkc
