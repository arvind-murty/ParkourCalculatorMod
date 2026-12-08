#include "pkc/search/frontier.hpp"

#include <algorithm>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>

#include "../movement/settings_records.hpp"
#include "../program_records.hpp"
#include "../schema.hpp"
#include "dfs_state_records.hpp"
#include "exclusion_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/dfs.hpp"

namespace pkc {
namespace {

// The program's decision node, null when it has none.
std::optional<std::string> node_id(const Program& program) {
    return program.notes.decision_node.value_or(std::optional<std::string>{});
}

Value node_value(const std::optional<std::string>& node) {  // a node id as JSON, for keys
    return node ? text(*node) : Value{nullptr};
}

std::optional<std::string> parent_of(const Program& program) {
    return program.notes.decision_parent.value_or(std::optional<std::string>{});
}

bool minimum_run_search(const Program& program) { return program.notes.minimum_run_search.has_value(); }

}  // namespace

bool restore_alternatives(Continuation& state, const std::vector<Program>& extra_live,
                          const PriorityHook& priority) {
    if (!state.alternatives) return false;
    std::set<std::string> succeeded;
    if (state.succeeded_nodes) succeeded.insert(state.succeeded_nodes->begin(), state.succeeded_nodes->end());
    std::vector<std::size_t> waiting;
    for (std::size_t i = 0; i < state.alternatives->items.size(); ++i) {
        const auto& [node, held] = state.alternatives->items[i];
        if (held.next < static_cast<std::int64_t>(held.programs.size()) && !succeeded.count(node)) waiting.push_back(i);
    }
    if (waiting.empty()) return false;
    if (priority) {
        std::vector<PriorityKey> keys;
        for (std::size_t i : waiting) {
            const HeldAlternative& held = state.alternatives->items[i].second;
            keys.push_back(priority(held.programs.at(static_cast<std::size_t>(held.next)), ""));
        }
        std::vector<std::size_t> order(waiting.size());
        for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
        std::stable_sort(order.begin(), order.end(),
                         [&](std::size_t a, std::size_t b) { return keys[a] < keys[b]; });
        std::vector<std::size_t> sorted;
        for (std::size_t i : order) sorted.push_back(waiting[i]);
        waiting = std::move(sorted);
    }
    const OrderedMap<std::optional<std::string>>& parents = *state.decision_parents;
    std::set<std::string> alive;
    const auto live = [&](const Program& program) {
        std::optional<std::string> node = node_id(program);
        while (node && !node->empty() && !alive.count(*node)) {
            alive.insert(*node);
            const std::optional<std::string>* parent = parents.find(*node);
            node = parent ? *parent : std::nullopt;
        }
        alive.insert(kFrameStart);
    };
    for (const Program& program : state.pending) live(program);
    for (const Program& program : state.ready) live(program);
    if (state.node_in_flight) live(*state.node_in_flight);
    if (state.expansion) live(state.expansion->program);
    for (const Program& program : extra_live) live(program);
    // A side variant still held (a reserve, or a side entry not yet restored) is live, so what watches it or its
    // decision waits until the side variants are exhausted.
    if (state.side_reserves)
        for (const SideReserve& reserve : *state.side_reserves)
            for (const Program& program : reserve.programs) live(program);
    for (const auto& [_, held] : state.alternatives->items)
        if (held.side && held.next == 0) live(held.programs.at(0));
    bool restored = false;
    for (std::size_t i : waiting) {
        auto& [node, held] = state.alternatives->items[i];
        bool keep = false;
        if (held.watch) {
            for (const std::optional<std::string>& n : *held.watch)
                keep = keep || (n && (alive.count(*n) || succeeded.count(*n)));
        } else {
            keep = alive.count(node) || succeeded.count(node);
        }
        for (const std::string& r : held.restored) keep = keep || alive.count(r);
        if (keep) continue;
        const Program program = held.programs.at(static_cast<std::size_t>(held.next));
        ++held.next;
        held.restored.push_back(node_id(program).value());
        state.pending.push_back(program);
        // Entries after this one see it alive: a held launch-face jump waits for a run-tick reserve restored now.
        live(program);
        restored = true;
    }
    return restored;
}

Frontier::Frontier(Generation& generation, FrontierOptions options, FrontierHooks hooks)
    : options_(std::move(options)), hooks_(std::move(hooks)) {
    const MovementSettings& settings = options_.settings;
    Array roots;
    for (const Program& p : options_.initial_programs) roots.push_back(text(program_search_key(p)));
    Object context_value{{"version", integer_value(3)},
                         {"comparisonPolicy", integer_value(options_.comparison_policy)},
                         {"proposalPolicy", integer_value(1)},
                         {"scene", scene_without_search(options_.scene)},
                         {"settings", codec::encode(settings.domain)},  // a resume may change the budget
                         {"roots", array(std::move(roots))},
                         {"threshold", real(options_.threshold)}};
    put(context_value, "version", integer_value(4));
    put(context_value, "decisionPolicy", decision_policy_key(options_.policy_context));
    const std::string context = digest(object(std::move(context_value)));
    if (generation.report && generation.report->continuation.context != context)
        throw std::invalid_argument("Incompatible movement generation checkpoint");
    if (!generation.report) {
        Continuation& state = generation.report.emplace().continuation;
        state.version = 4;
        state.context = context;
        state.pending = options_.initial_programs;
    }
    report_ = &*generation.report;
    state_ = &report_->continuation;
    // The DFS always evaluates decision nodes.
    if (!state_->nodes) state_->nodes.emplace();
    if (!state_->decision_parents) state_->decision_parents.emplace();
    if (!state_->alternatives) state_->alternatives.emplace();
    if (!state_->succeeded_nodes) state_->succeeded_nodes.emplace();
    if (!state_->side_reserves) state_->side_reserves.emplace();
    seen_.insert(state_->seen.begin(), state_->seen.end());
    const double x = options_.scene.initial.position[0], z = options_.scene.initial.position[2];
    initial_bounds_ = {x, x, z, z};
    types_ = settings.domain.types;
    goal_face_ = scene_geometry(options_.scene).goal_face(options_.scene).name;
    max_prefixes_ = settings.max_prefixes;
    max_queued_prefixes_ = settings.max_queued_prefixes;
    max_choices_per_type_ = settings.max_choices_per_type;
    max_inputs_ = settings.domain.max_inputs;
    max_interactions_ = settings.domain.max_interactions;
}

bool Frontier::complete(const Program& p) const {
    if (!p.profile.grounded.back()) return false;
    if (p.terminal_support != goal_face_) return false;
    return p.profile.duration > 0;
}

// take_first: pop the item with the smallest key, list order breaking ties.
Program Frontier::take(std::vector<Program>& programs) const {
    std::size_t best = 0;
    PriorityKey best_key = hooks_.priority(programs[0], "");
    for (std::size_t i = 1; i < programs.size(); ++i) {
        PriorityKey key = hooks_.priority(programs[i], "");
        if (key < best_key) {
            best = i;
            best_key = std::move(key);
        }
    }
    Program out = std::move(programs[best]);
    programs.erase(programs.begin() + static_cast<std::ptrdiff_t>(best));
    return out;
}

bool Frontier::restore() {
    const std::size_t before = state_->pending.size();
    const bool restored = restore_alternatives(*state_, hooks_.live_programs(), hooks_.priority);
    for (std::size_t i = before; i < state_->pending.size(); ++i) record(state_->pending[i], SearchEventKind::released);
    return restored;
}

void Frontier::record(const Program& program, SearchEventKind fate, FateEvent event) const {
    if (!hooks_.record) return;
    event.candidate = candidate_key(program);
    event.node = node_id(program);
    event.fate = fate;
    hooks_.record(std::move(event));
}

// Each exclusion names the decision node whose expansion generated it, for the solve report.
void Frontier::commit(const std::vector<FrontierExclusion>& exclusions, std::int64_t screened,
                      std::int64_t policy_rejections, const std::optional<std::string>& node) {
    for (FrontierExclusion exclusion : exclusions) {
        exclusion.node = node;
        state_->exclusions.push_back(std::move(exclusion));
    }
    state_->screened += screened;
    state_->policy_rejections += policy_rejections;
}

void Frontier::hold_minimum_runs(ExpansionState& e, const std::optional<std::string>& node,
                                 const std::vector<MinimumRunLog>& log, const std::vector<HeldMinimumRun>& reserves) {
    // Log a minimum-run search's candidates and hold each reserved run count as an alternative of the decision.
    if (!state_->minimum_run_candidates) state_->minimum_run_candidates.emplace();
    state_->minimum_run_candidates->insert(state_->minimum_run_candidates->end(), log.begin(), log.end());
    for (const HeldMinimumRun& reserve : reserves) {
        const std::string key =
            digest(array({node_value(node), text("minimumRunTicks"), codec::encode(reserve.search)}));
        if (state_->alternatives->contains(key)) continue;
        Program held = e.program;
        held.notes.needs_node_solve.reset();
        held.notes.minimum_run_search = reserve.search;
        held.notes.decision_node = std::optional<std::string>{key};
        held.notes.decision_parent = node;
        HeldAlternative alternative;
        alternative.programs.push_back(std::move(held));
        // A copy of the solved decision, whose candidate id the node solve changed: named here for its later events.
        FateEvent event;
        event.decision = node;
        event.reserve = reserve.search;
        record(alternative.programs.back(), SearchEventKind::runs_reserved, std::move(event));
        alternative.watch = reserve.watch;
        (*state_->alternatives)[key] = std::move(alternative);
        (*state_->decision_parents)[key] = node;
    }
}

void Frontier::minimum_runs(ExpansionState& e) {
    // The expansion's minimum runs through the node search (search/node.hpp), applied in order.
    const std::optional<std::string> node =
        minimum_run_search(e.program) ? e.program.notes.minimum_run_search->node : node_id(e.program);
    std::string context_id;
    const NodeSearch native = hooks_.node_search(context_id);
    const MinimumRuns result =
        pkc::minimum_runs(native, e.program, e.reached, e.landings, initial_bounds_, max_inputs_, seen_, hooks_.budget);
    hooks_.apply(result.effects, context_id);
    if (hooks_.record)
        for (const CandidateEvent& event : result.candidates) hooks_.record(event);
    for (const ScreenBatch& found : result.exclusions)
        commit(found.exclusions, found.screened, found.policy_rejections, node);
    for (const MinimumRuns::Queued& queued : result.queued) {
        const Program& child = queued.child;
        if (queued.meaningful) (*state_->decision_parents)[node_id(child).value()] = *child.notes.decision_parent;
        seen_.insert(queued.identity);
        state_->seen.push_back(queued.identity);
        queue_child(e, *queued.parent, queued.side_variant, child);
    }
    hold_minimum_runs(e, node, result.log, result.reserves);
}

void Frontier::hold_same_face(ExpansionState& e) {
    // Hold each jump back onto the launch face of an ordinary decision P that does not fit it (O11) until P is
    // exhausted: nothing below P's node pending, the search's reserves included (restore_alternatives).
    const std::optional<std::string> node = node_id(e.program);
    const std::vector<HeldSameFace> held = e.held.value_or(std::vector<HeldSameFace>{});
    e.held.reset();
    for (const HeldSameFace& h : held) {
        const SameFaceFit& fit = h.fit;
        const Program& child = h.program;
        HeldAlternative alternative;
        alternative.programs.push_back(child);
        alternative.watch = std::vector<std::optional<std::string>>{
            std::optional<std::string>{node && !node->empty() ? *node : std::string(kFrameStart)}};
        (*state_->alternatives)[digest(array({node_value(node), text("sameFace"), node_value(node_id(child))}))] =
            std::move(alternative);
        if (!state_->minimum_run_candidates) state_->minimum_run_candidates.emplace();
        MinimumRunLog log{node, EntryKey{EntryKind::same_face, fit.face.value()},
                          {0}, {fit.total.value()}, {}, {}, 0, 0, MinimumRunOutcome::held, {node_id(child)},
                          fit.room, fit.jump};
        state_->minimum_run_candidates->push_back(std::move(log));
    }
}

void Frontier::queue_child(ExpansionState& e, const Program& parent, const std::optional<SideVariant>& tag,
                           Program child) {
    // A tagged side of a step or slab boost waits for the expansion's end (hold_sides): its forward ones may come later.
    bool forward = true;
    if (tag) {
        SideVariant placed = *tag;
        *placed.row.t1 += parent.profile.duration;
        child.notes.side_variant = std::move(placed);
        if (!e.sides) e.sides.emplace();
        const std::string parent_key = program_search_key(parent);
        auto found = std::find_if(e.sides->begin(), e.sides->end(),
                                  [&](const SideMove& m) { return m.parent == parent_key && m.move == tag->key; });
        if (found == e.sides->end()) {
            found = e.sides->insert(e.sides->end(), SideMove{});
            found->parent = parent_key;
            found->move = tag->key;
        }
        SideMove& move = *found;
        forward = tag->forward;
        if (!forward) {
            move.held.push_back(child);
        } else if (complete(child)) {
            move.complete = true;
        } else {
            move.forwards.push_back({node_id(child), tag->side});
        }
    }
    if (forward) (complete(child) ? state_->ready : state_->pending).push_back(child);
}

void Frontier::hold_sides(ExpansionState& e) {
    // Reserve each move's held sides behind its forward nodes until those are solved (settle_sides). Without a forward
    // queued here (screened, already seen) or with a complete one (no node solve), queue them now.
    if (!e.sides) return;
    const std::vector<SideMove> sides = std::move(*e.sides);
    e.sides.reset();
    for (const SideMove& move : sides) {
        if (!move.forwards.empty() && !move.complete) {
            if (!move.held.empty()) {
                state_->side_reserves->push_back(SideReserve{move.held, move.forwards, {}});
                if (!state_->side_variants) state_->side_variants.emplace();
                for (const Program& p : move.held) {
                    const SideVariant& tag = p.notes.side_variant.value();
                    state_->side_variants->push_back({node_id(e.program),
                                                      node_id(p),
                                                      tag.movement_case, tag.face, tag.side, move.forwards,
                                                      std::nullopt, std::nullopt});
                }
            }
            continue;
        }
        for (const Program& child : move.held) {
            FateEvent event;
            event.outcome = SideSettlement::queued;
            record(child, SearchEventKind::side_settled, std::move(event));
            (complete(child) ? state_->ready : state_->pending).push_back(child);
        }
    }
}

void Frontier::settle_sides(const std::optional<std::string>& node, const NodeEvaluation* result) {
    // Record a forward node's outcome: 'failed' without a result, else its sideOutcome. Once a reserve's forwards all
    // have one, queue its sides when none is slack; otherwise hold each behind the slack forwards and their node
    // alternatives until those branches die, like a node's alternatives (restore_alternatives).
    std::vector<SideReserve>& reserves = *state_->side_reserves;
    auto matches = [&](const SideReserve& r) {
        return std::any_of(r.forwards.begin(), r.forwards.end(),
                           [&](const SideForward& f) { return std::get<0>(f) == node; });
    };
    std::vector<std::size_t> settling;
    for (std::size_t i = 0; i < reserves.size(); ++i)
        if (matches(reserves[i])) settling.push_back(i);
    std::vector<std::size_t> removed;
    for (std::size_t i : settling) {
        SideReserve& reserve = reserves[i];
        reserve.outcomes[node.value()] = result ? result->side_outcome.value() : SideOutcome::failed;
        if (reserve.outcomes.items.size() < reserve.forwards.size()) continue;
        removed.push_back(i);
        std::set<std::string> children;
        for (const Program& p : reserve.programs) children.insert(node_id(p).value());
        for (SideVariantRecord& record : *state_->side_variants)
            if (children.count(record.child.value())) record.outcomes = reserve.outcomes;
        std::vector<std::string> slack;
        for (const SideForward& f : reserve.forwards) {
            const std::string& n = std::get<0>(f).value();
            if (*reserve.outcomes.find(n) == SideOutcome::slack) slack.push_back(n);
        }
        if (slack.empty()) {
            for (const Program& child : reserve.programs) {
                FateEvent event;
                event.outcome = SideSettlement::queued;
                record(child, SearchEventKind::side_settled, std::move(event));
                (complete(child) ? state_->ready : state_->pending).push_back(child);
            }
            continue;
        }
        // A forward's node siblings and held alternatives sit beside it, not below it, so they are watched too. Entries
        // restore in insertion order, so these come after the forward's own alternatives.
        std::vector<std::optional<std::string>> watch;
        for (const std::string& n : slack) watch.push_back(std::optional<std::string>{n});
        for (const std::string& n : slack)
            if (const HeldAlternative* held = state_->alternatives->find(n))
                for (const Program& p : held->programs) watch.push_back(node_id(p));
        for (const Program& child : reserve.programs) {
            FateEvent event;
            event.outcome = SideSettlement::held;
            record(child, SearchEventKind::side_settled, std::move(event));
            const std::string key = digest(array({node_value(node_id(child)), text("sideVariant")}));
            HeldAlternative alternative;
            alternative.programs = {child};
            alternative.watch = watch;
            alternative.side = slack;
            (*state_->alternatives)[key] = std::move(alternative);
            for (SideVariantRecord& record : *state_->side_variants)
                if (record.child == node_id(child))
                    record.alternative = key;
        }
    }
    for (auto it = removed.rbegin(); it != removed.rend(); ++it) reserves.erase(reserves.begin() + static_cast<std::ptrdiff_t>(*it));
}

void Frontier::expand(ExpansionState& e) {
    // One batch per movement type (search/node.hpp): it commits nothing when the budget stops it. It stops where a
    // ready program is emitted (the cursor check in run()).
    std::string context_id;
    const NodeSearch search = hooks_.node_search(context_id);
    const Expansion batch =
        expand_type(search, e.program, types_.at(static_cast<std::size_t>(e.kind)), e.cursor, initial_bounds_,
                    max_inputs_, max_choices_per_type_, !state_->ready.empty(), e.reached.has_value(), seen_, hooks_.budget);
    for (const ProposalRecord& record : batch.records) hooks_.apply(record.effects, context_id);
    const std::optional<std::string> node = node_id(e.program);
    for (const ProposalRecord& record : batch.records) {
        if (hooks_.record) hooks_.record(record.candidate.value());
        ++state_->generated;
        e.cursor = record.ordinal + 1;
        commit(record.exclusions, record.screened, record.policy_rejections, node);
        Program child;
        if (record.outcome == ProposalOutcome::queued || record.outcome == ProposalOutcome::held) {
            child = *record.child;
            if (record.meaningful)
                (*state_->decision_parents)[node_id(child).value()] = *child.notes.decision_parent;
            const std::string identity = program_search_key(*record.child);
            seen_.insert(identity);
            state_->seen.push_back(identity);
        }
        if (record.outcome == ProposalOutcome::held) {
            // Held, not live: it sets no N and beats no run-tick candidate.
            if (!e.held) e.held.emplace();
            e.held->push_back({record.ordinary->fit.value(), child});
        } else if (record.outcome == ProposalOutcome::queued) {
            queue_child(e, e.program, record.side_variant, child);
            if (e.reached) {
                const ProposalRecord::Ordinary& found = record.ordinary.value();
                for (const EntryKey& target : found.targets)
                    (*e.reached)[target].push_back({node_id(child), found.landed});
                for (ExpansionLanding landing : found.landings) {
                    landing.node = node_id(child);
                    e.landings->push_back(std::move(landing));
                }
            }
        }
    }
    if (batch.finished) {
        ++e.kind;
        e.cursor = 0;
    }
}

void Frontier::update(Termination termination, std::optional<std::string> message) {
    GenerationReport& r = *report_;
    const Continuation& s = *state_;
    r.termination = termination;
    r.message = std::move(message);
    r.expanded_prefixes = expanded_;
    r.total_expanded_prefixes = s.expanded;
    r.generated = s.generated;
    r.emitted_programs = s.emitted;
    r.screened_prefixes = s.screened;
    r.remaining_prefixes = static_cast<std::int64_t>(s.pending.size() + s.ready.size()) +
                           s.expansion.has_value() + s.node_in_flight.has_value();
    r.queued_complete_programs = static_cast<std::int64_t>(s.ready.size());
    r.queue_drops = r.partial_queue_drops = r.complete_queue_drops = 0;
    r.policy_rejections = s.policy_rejections;
    r.queue_policy = "persistent";
    r.types = types_;
    r.explicit_program_priority = false;
    r.deferred_prefixes = std::max<std::int64_t>(0, static_cast<std::int64_t>(s.pending.size()) - max_queued_prefixes_);
    r.minimum_ticks_proven = false;
}

std::optional<Program> Frontier::next() {
    if (finished_) return std::nullopt;
    try {
        std::optional<Program> program = run();
        if (!program) finished_ = true;
        return program;
    } catch (...) {
        // The generator's finally.
        finished_ = true;
        if (!state_->exhausted && report_->termination == Termination::running) update(Termination::consumer_closed);
        throw;
    }
}

void Frontier::close() {
    if (finished_) return;
    finished_ = true;
    if (!state_->exhausted && report_->termination == Termination::running) update(Termination::consumer_closed);
}

// The loop up to its next yield; nullopt where the generator returns.
std::optional<Program> Frontier::run() {
    Continuation& s = *state_;
    try {
        while (!s.pending.empty() || !s.ready.empty() || s.expansion || s.node_in_flight || restore()) {
            hooks_.budget();
            if (!s.ready.empty() && (!s.expansion || s.expansion->cursor % max_choices_per_type_ == 0)) {
                Program program = take(s.ready);
                if (const std::optional<ExclusionProof> proof = hooks_.ineligibility(program)) {
                    FateEvent event;
                    event.proof = proof;
                    record(program, SearchEventKind::policy_rejected_at_take, std::move(event));
                    ++s.policy_rejections;
                    continue;
                }
                record(program, SearchEventKind::emitted);
                ++s.emitted;
                program.terminal = ProgramTerminal::landed;
                update();
                return program;
            }
            if (!s.expansion) {
                if (expanded_ >= max_prefixes_) {
                    update(Termination::prefix_limit);
                    return std::nullopt;
                }
                if (!s.node_in_flight) restore();
                const bool in_flight = s.node_in_flight.has_value();
                Program program = in_flight ? *s.node_in_flight : take(s.pending);
                const std::optional<ExclusionProof> refused = hooks_.ineligibility(program);
                if (in_flight) *s.node_in_flight = program;  // the in-flight copy follows the program
                const Program taken = program;  // its candidate id before the node solve changes it
                if (refused) {
                    FateEvent event;
                    event.proof = refused;
                    record(taken, SearchEventKind::policy_rejected_at_take, std::move(event));
                    ++s.policy_rejections;
                    s.node_in_flight.reset();
                    settle_sides(node_id(program));
                    continue;
                }
                if (complete(program)) {
                    s.ready.push_back(program);
                    continue;
                }
                if (program.profile.duration >= max_inputs_ || program.interactions >= max_interactions_) {
                    FateEvent event;
                    event.limit = program.profile.duration >= max_inputs_ ? RecordLimit::inputs
                                                                         : RecordLimit::interactions;
                    record(taken, SearchEventKind::limit_drop, std::move(event));
                    s.node_in_flight.reset();
                    settle_sides(node_id(program));
                    continue;
                }
                if (program.notes.needs_node_solve.value_or(false)) {
                    // Query a decision when it is selected for descent. Merely constructing an unselected sibling
                    // must not spend NLPs.
                    s.node_in_flight = program;
                    update();
                    const NodeEvaluation result = hooks_.evaluate_node(*s.node_in_flight, *s.nodes);
                    program = result.program;
                    s.node_in_flight = program;
                    const NodeStatus status = result.status;
                    if (hooks_.record) {
                        FateEvent event;
                        event.status = status;
                        event.alternatives.emplace();
                        for (const std::vector<Program>* others : {&result.siblings, &result.alternatives})
                            for (const Program& h : *others)
                                event.alternatives->push_back({candidate_key(h), node_id(h)});
                        // The node table's query keeps the solve's own verdict (an unknown is not an infeasible).
                        event.query.emplace();
                        const std::optional<std::string> solved = node_id(program);
                        const NodeEntry* stored = solved && !solved->empty() ? s.nodes->find(*solved) : nullptr;
                        if (stored && stored->query) *event.query = *stored->query;
                        if (result.solved) {
                            event.solved_objective = result.solved->objective;
                            event.objective = result.solved->value;
                        }
                        record(taken, SearchEventKind::node_solved, std::move(event));
                    }
                    if (status == NodeStatus::suspended || status == NodeStatus::error) {
                        update(status == NodeStatus::suspended ? Termination::suspended : Termination::error);
                        return std::nullopt;
                    }
                    s.node_in_flight.reset();
                    if (status == NodeStatus::oracle_rejected || status == NodeStatus::exhausted) {
                        settle_sides(node_id(program));
                        update();
                        continue;
                    }
                    // The node's siblings are queued now, as already restored: its held alternatives wait until this
                    // branch and the siblings died (restore_alternatives).
                    const std::string node = node_id(program).value();
                    if ((!result.siblings.empty() || !result.alternatives.empty()) && !s.alternatives->contains(node)) {
                        HeldAlternative alternative;
                        alternative.programs = result.siblings;
                        alternative.programs.insert(alternative.programs.end(), result.alternatives.begin(),
                                                    result.alternatives.end());
                        alternative.next = static_cast<std::int64_t>(result.siblings.size());
                        for (const Program& h : result.siblings) {
                            alternative.restored.push_back(node_id(h).value());
                            s.pending.push_back(h);
                        }
                        for (const Program& h : alternative.programs)
                            (*s.decision_parents)[node_id(h).value()] = parent_of(h);
                        (*s.alternatives)[node] = std::move(alternative);
                    }
                    settle_sides(node_id(program), &result);
                    program.notes.needs_node_solve.reset();
                }
                ExpansionState e;
                e.program = program;
                e.kind = minimum_run_search(program) ? static_cast<std::int64_t>(types_.size()) : 0;
                if (!minimum_run_search(program) && hooks_.ordinary(program)) {
                    // Ordinary decision: the types yield jump-now children; minimum_runs adds run ticks.
                    e.reached.emplace();
                    e.landings.emplace();
                }
                record(taken, SearchEventKind::expanded);
                s.expansion = std::move(e);
                ++expanded_;
                ++s.expanded;
            }
            ExpansionState& e = *s.expansion;
            if (e.kind == static_cast<std::int64_t>(types_.size())) {
                if (e.reached || minimum_run_search(e.program)) minimum_runs(e);
                hold_same_face(e);
                hold_sides(e);
                s.expansion.reset();
                continue;
            }
            expand(e);
            update();
        }
        s.exhausted = true;
        update(Termination::exhausted);
    } catch (const Timeout& error) {
        // The work budget's own termination names the budget; another budget's Timeout names itself.
        if (const std::optional<Termination> termination = hooks_.termination())
            update(*termination);
        else
            update(error.termination, error.message);
    }
    return std::nullopt;
}

}  // namespace pkc
