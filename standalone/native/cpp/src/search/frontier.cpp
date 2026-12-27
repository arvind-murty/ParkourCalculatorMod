#include "pkc/search/frontier.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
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

bool takeoff_search(const Program& program) { return program.notes.takeoff_search.has_value(); }

}  // namespace

Frontier::Frontier(Generation& generation, FrontierOptions options, FrontierHooks hooks)
    : options_(std::move(options)), hooks_(std::move(hooks)) {
    const MovementSettings& settings = options_.settings;
    Array roots;
    for (const Program& p : options_.initial_programs) roots.push_back(text(program_key(p)));
    Object context_value{{"version", integer_value(3)},
                         {"comparisonPolicy", integer_value(options_.comparison_policy)},
                         {"proposalPolicy", integer_value(1)},
                         {"scene", scene_without_search(options_.scene)},
                         {"settings", codec::encode(settings)},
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
        for (const Program& p : options_.initial_programs) state.pending.emplace(hooks_.priority(p), p);
    }
    report_ = &*generation.report;
    state_ = &report_->continuation;
    // The DFS always evaluates decision nodes.
    if (!state_->nodes) state_->nodes.emplace();
    if (!state_->decision_parents) state_->decision_parents.emplace();
    if (!state_->alternatives) state_->alternatives.emplace();
    if (!state_->succeeded_nodes) state_->succeeded_nodes.emplace();
    if (!state_->dropped_nodes) state_->dropped_nodes.emplace();
    if (!state_->side_reserves) state_->side_reserves.emplace();
    seen_.insert(state_->seen.begin(), state_->seen.end());
    const double x = options_.scene.initial.position[0], z = options_.scene.initial.position[2];
    initial_bounds_ = {x, x, z, z};
    types_ = settings.types;
    goal_face_ = scene_geometry(options_.scene).goal_face(options_.scene).name;
}

bool Frontier::complete(const Program& p) const {
    if (!p.profile.grounded.back()) return false;
    if (p.terminal_support != goal_face_) return false;
    return p.profile.duration > 0;
}

bool Frontier::restore() {
    const std::vector<const Program*> restored = reserves_->restore(hooks_.frame_work(), hooks_.priority);
    for (const Program* program : restored) record(*program, SearchEventKind::released);
    return !restored.empty();
}

void Frontier::enqueue(const Program& program) {
    reserves_->add(node_id(program));
    (complete(program) ? state_->ready : state_->pending).emplace(hooks_.priority(program), program);
}

Program Frontier::take_ready() {
    Program program = std::move(state_->ready.begin()->second);
    state_->ready.erase(state_->ready.begin());
    reserves_->finish_at_restore(node_id(program));
    return program;
}

void Frontier::take_group() {
    // Siblings share their ticks and jumps, so only the queue's entries with those are looked at. Their third key part
    // can differ: one in a turnaround counts air ticks there, the others run ticks. A held take-off search is a copy of
    // its solved decision, sibling key included, so it is always taken alone. Each program keeps the live count it had
    // in the queue.
    ProgramQueue& queue = state_->pending;
    const std::int64_t ticks = std::get<0>(queue.begin()->first), jumps = std::get<1>(queue.begin()->first);
    SiblingGroup& group = state_->group.emplace();
    group.members.push_back(std::move(queue.begin()->second));
    auto entry = queue.erase(queue.begin());
    if (takeoff_search(group.members.front())) return;
    group.sibling = group.members.front().notes.sibling;
    if (!group.sibling) return;
    while (entry != queue.end() && std::get<0>(entry->first) == ticks && std::get<1>(entry->first) == jumps) {
        if (entry->second.notes.sibling != group.sibling || takeoff_search(entry->second)) {
            ++entry;
            continue;
        }
        group.members.push_back(std::move(entry->second));
        entry = queue.erase(entry);
    }
}

void Frontier::record(const Program& program, SearchEventKind fate, FateEvent event) const {
    if (hooks_.record) record(program_key(program), node_id(program), fate, std::move(event));
}

void Frontier::record(const std::string& candidate, const NodeId& node, SearchEventKind fate, FateEvent event) const {
    if (!hooks_.record) return;
    event.candidate = candidate;
    event.node = node;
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

void Frontier::hold_takeoffs(ExpansionState& e, const std::optional<std::string>& node,
                                 const std::vector<TakeoffLog>& log, const std::vector<HeldTakeoff>& reserves) {
    // Log a take-off search's candidates and hold each reserved run count as an alternative of the decision.
    if (!state_->takeoff_candidates) state_->takeoff_candidates.emplace();
    state_->takeoff_candidates->insert(state_->takeoff_candidates->end(), log.begin(), log.end());
    for (const HeldTakeoff& reserve : reserves) {
        const std::string key =
            digest(array({node_value(node), text("takeoffTicks"), codec::encode(reserve.search)}));
        if (state_->alternatives->contains(key)) continue;
        Program held = e.program;
        held.notes.needs_node_solve.reset();
        held.notes.takeoff_search = reserve.search;
        held.notes.decision_node = std::optional<std::string>{key};
        held.notes.decision_parent = node;
        HeldAlternative alternative;
        alternative.programs.push_back(std::move(held));
        // A copy of the solved decision, whose candidate id the node solve changed: named here for its later events.
        FateEvent event;
        event.decision = node;
        event.reserve = reserve.search;
        record(alternative.programs.back(), SearchEventKind::runs_reserved, std::move(event));
        for (const NodeId& watched : reserve.watch)
            if (reserves_->dropped(watched)) {  // it can never return
                FateEvent gone;
                gone.waited_on = watched;
                record(alternative.programs.back(), SearchEventKind::dropped, std::move(gone));
                break;
            }
        alternative.watch = reserve.watch;
        alternative.depth = e.program.notes.decision_depth.value_or(0);
        reserves_->link(key, node);
        reserves_->hold(key, std::move(alternative));
    }
}

void Frontier::faster_takeoffs(ExpansionState& e) {
    // The expansion's faster take-offs through the node search (search/node.hpp), applied in order.
    const std::optional<std::string> node =
        takeoff_search(e.program) ? e.program.notes.takeoff_search->node : node_id(e.program);
    const NodeSearch native = hooks_.node_search();
    const FasterTakeoffs result =
        pkc::faster_takeoffs(native, e.program, e.landings, initial_bounds_, seen_, hooks_.budget);
    hooks_.apply(result.effects);
    if (hooks_.record)
        for (const CandidateEvent& event : result.candidates) hooks_.record(event);
    for (const ScreenBatch& found : result.exclusions)
        commit(found.exclusions, found.screened, found.policy_rejections, node);
    for (const FasterTakeoffs::Queued& queued : result.queued) {
        const Program& child = queued.child;
        if (queued.meaningful) reserves_->link(node_id(child).value(), *child.notes.decision_parent);
        seen_.insert(queued.identity);
        state_->seen.push_back(queued.identity);
        queue_child(e, *queued.parent, queued.side_variant, child);
    }
    hold_takeoffs(e, node, result.log, result.reserves);
}

void Frontier::hold_same_face(ExpansionState& e) {
    // Reserve each jump back onto the launch face of an ordinary decision P that does not naturally fit it (O11)
    // until P is exhausted: nothing below P's node pending, the search's reserves included
    // (Reserves::restore). The move onto the anchor is given up only after it was tried.
    const std::optional<std::string> node = node_id(e.program);
    const std::vector<HeldSameFace> held = e.held.value_or(std::vector<HeldSameFace>{});
    e.held.reset();
    for (const HeldSameFace& h : held) {
        const HopFit& fit = h.fit;
        const Program& child = h.program;
        HeldAlternative alternative;
        alternative.programs.push_back(child);
        alternative.watch = std::vector<std::optional<std::string>>{
            std::optional<std::string>{node && !node->empty() ? *node : std::string(kFrameStart)}};
        alternative.depth = e.program.notes.decision_depth.value_or(0);
        reserves_->hold(digest(array({node_value(node), text("sameFace"), node_value(node_id(child))})),
                        std::move(alternative));
        if (!state_->takeoff_candidates) state_->takeoff_candidates.emplace();
        // The part that does not fit, a ceiling hit's ceiling first.
        const NaturalFit& missed = fit.ceiling && !fit.ceiling->fits ? *fit.ceiling : fit.fit;
        TakeoffLog log{node, EntryKey{EntryKind::same_face, fit.face, std::nullopt},
                       {0}, {fit.total}, {}, {}, 0, TakeoffOutcome::held, {node_id(child)},
                       missed.room, missed.travel};
        state_->takeoff_candidates->push_back(std::move(log));
    }
}

void Frontier::hold_backward(ExpansionState& e, const Program& child) {
    // Hold a backward variant (O10, the landing rules) until its decision is exhausted; Reserves::restore brings it
    // back after the decision's other reserves, one sibling at a time, and the take screens it.
    const std::optional<std::string> node = node_id(e.program);
    HeldAlternative alternative;
    alternative.programs.push_back(child);
    alternative.watch = std::vector<std::optional<std::string>>{
        std::optional<std::string>{node && !node->empty() ? *node : std::string(kFrameStart)}};
    alternative.depth = e.program.notes.decision_depth.value_or(0);
    alternative.backward = true;
    reserves_->hold(digest(array({node_value(node), text("backward"), text(program_key(child))})),
                    std::move(alternative));
}

void Frontier::queue_child(ExpansionState& e, const Program& parent, const std::optional<SideVariant>& tag,
                           Program child) {
    // A tagged side of a move waits for the expansion's end (hold_sides): its forward ones may come later.
    bool forward = true;
    if (tag) {
        SideVariant placed = *tag;
        for (SideCrossing& crossing : placed.crossings) *crossing.row.t1 += parent.profile.duration;
        child.notes.side_variant = std::move(placed);
        if (!e.sides) e.sides.emplace();
        const std::string parent_key = program_key(parent);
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
            std::vector<AxisSide> crossed;
            for (const SideCrossing& crossing : tag->crossings) crossed.push_back(crossing.side);
            move.forwards.push_back({node_id(child), std::move(crossed)});
        }
    }
    if (forward) enqueue(child);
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
                for (const Program& p : move.held) reserves_->add(node_id(p));
                if (!state_->side_variants) state_->side_variants.emplace();
                for (const Program& p : move.held) {
                    const SideVariant& tag = p.notes.side_variant.value();
                    state_->side_variants->push_back(
                        {node_id(e.program), node_id(p), tag.crossings, move.forwards, std::nullopt, std::nullopt});
                }
            }
            continue;
        }
        for (const Program& child : move.held) {
            FateEvent event;
            event.outcome = SideSettlement::queued;
            record(child, SearchEventKind::side_settled, std::move(event));
            enqueue(child);
        }
    }
}

void Frontier::settle_sides(const std::optional<std::string>& node, const NodeEvaluation* result) {
    // Record a forward node's outcome: 'failed' without a result, else its sideOutcome. Once a reserve's forwards all
    // have one, its sides join the open group (their forwards') when none is slack; otherwise hold each behind the slack
    // forwards and their node siblings until those branches die (Reserves::restore).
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
                if (child.notes.sibling != state_->group.value().sibling)
                    throw std::logic_error("A held side is no sibling of its forward");
                state_->group->members.push_back(child);  // with the live count it had in side_reserves
            }
            continue;
        }
        // A forward's node siblings sit beside it, not below it, so they are watched too. Entries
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
            alternative.behind = slack;
            alternative.depth = child.notes.decision_depth.value_or(1) - 1;  // a step is a meaningful child
            reserves_->hold(key, std::move(alternative));
            reserves_->finish(node_id(child));  // it left side_reserves
            for (SideVariantRecord& record : *state_->side_variants)
                if (record.child == node_id(child))
                    record.alternative = key;
        }
    }
    for (auto it = removed.rbegin(); it != removed.rend(); ++it) reserves.erase(reserves.begin() + static_cast<std::ptrdiff_t>(*it));
}

void Frontier::expand(ExpansionState& e) {
    // One batch per movement type (search/node.hpp): it commits nothing when the budget stops it.
    const NodeSearch search = hooks_.node_search();
    const std::vector<ProposalRecord> records =
        expand_type(search, e.program, types_.at(static_cast<std::size_t>(e.kind)), initial_bounds_,
                    e.landings.has_value(), seen_, hooks_.budget);
    for (const ProposalRecord& record : records) hooks_.apply(record.effects);
    const std::optional<std::string> node = node_id(e.program);
    for (const ProposalRecord& record : records) {
        if (hooks_.record) hooks_.record(record.candidate.value());
        ++state_->generated;
        commit(record.exclusions, record.screened, record.policy_rejections, node);
        Program child;
        if (record.outcome == ProposalOutcome::queued || record.outcome == ProposalOutcome::held ||
            record.outcome == ProposalOutcome::held_backward) {
            child = *record.child;
            if (record.meaningful)
                reserves_->link(node_id(child).value(), *child.notes.decision_parent);
            seen_.insert(record.identity);
            state_->seen.push_back(record.identity);
        }
        if (record.outcome == ProposalOutcome::held) {
            // Held, not live: it sets no face's N.
            if (!e.held) e.held.emplace();
            e.held->push_back({record.ordinary->fit.value(), child});
        } else if (record.outcome == ProposalOutcome::held_backward) {
            hold_backward(e, child);
        } else if (record.outcome == ProposalOutcome::queued) {
            queue_child(e, e.program, record.side_variant, child);
            if (e.landings) {
                const ProposalRecord::Ordinary& found = record.ordinary.value();
                for (ExpansionLanding landing : found.landings) {
                    landing.node = node_id(child);
                    e.landings->push_back(std::move(landing));
                }
            }
        }
    }
    ++e.kind;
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
    const std::size_t grouped =
        s.group ? s.group->members.size() + s.group->solutions.size() + s.group->kept.size() : 0;
    r.remaining_prefixes = static_cast<std::int64_t>(s.pending.size() + s.ready.size() + grouped) +
                           s.expansion.has_value() + s.node_in_flight.has_value();
    r.queued_complete_programs = static_cast<std::int64_t>(s.ready.size());
    r.queue_drops = r.partial_queue_drops = r.complete_queue_drops = 0;
    r.policy_rejections = s.policy_rejections;
    r.queue_policy = "persistent";
    r.types = types_;
    r.explicit_program_priority = false;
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

bool Frontier::check_member() {
    Continuation& s = *state_;
    std::vector<Program>& members = s.group->members;
    bool in_flight = s.node_in_flight.has_value();
    Program program = in_flight ? *s.node_in_flight : members.front();
    // It stays where it is until its check decides, so a budget that stops the check loses nothing.
    const auto leave = [&] {
        if (in_flight)
            s.node_in_flight.reset();
        else
            members.erase(members.begin());
    };
    const auto die = [&] {
        leave();
        settle_sides(node_id(program));
        reserves_->finish_at_restore(node_id(program));
    };
    const std::string taken = program_key(program);  // its candidate id before the node solve changes it
    if (const std::optional<ExclusionProof> refused = hooks_.ineligibility(program)) {
        FateEvent event;
        event.proof = refused;
        record(taken, node_id(program), SearchEventKind::policy_rejected_at_take, std::move(event));
        ++s.policy_rejections;
        die();
        return true;
    }
    if (program.notes.held_backward) {
        // A restored backward variant was held unscreened (expand_type): its creation screen runs now. A
        // failure is its death, so its decision's next reserve comes back at the next take.
        HeldScreen screen = screen_held(hooks_.node_search(), program);
        hooks_.apply(screen.effects);
        const std::optional<std::string> decision =
            program.notes.needs_node_solve.value_or(false) ? parent_of(program) : node_id(program);
        commit(screen.exclusions, screen.proof ? 1 : 0, 0, decision);
        if (screen.proof) {
            record(taken, node_id(program), SearchEventKind::screened);
            die();
            return true;
        }
    }
    if (complete(program)) {
        enqueue(program);
        leave();
        reserves_->finish_at_restore(node_id(program));  // it left the group
        return true;
    }
    if (!program.notes.needs_node_solve.value_or(false)) {  // a run tick, or a solved program that came back
        leave();
        s.group->solutions.push_back({std::move(program), taken});
        return true;
    }
    // Query a decision when it is selected for descent. Merely constructing an unselected sibling
    // must not spend NLPs.
    leave();
    s.node_in_flight = program;
    in_flight = true;
    update();
    const NodeEvaluation result = hooks_.evaluate_node(*s.node_in_flight, *s.nodes);
    program = result.program;
    s.node_in_flight = program;
    const NodeStatus status = result.status;
    if (hooks_.record) {
        FateEvent event;
        event.status = status;
        event.alternatives.emplace();
        for (const Program& h : result.siblings) event.alternatives->push_back({program_key(h), node_id(h)});
        // The node table's query keeps the solve's own verdict (an unknown is not an infeasible).
        event.query.emplace();
        const std::optional<std::string> solved = node_id(program);
        const NodeEntry* stored = solved && !solved->empty() ? s.nodes->find(*solved) : nullptr;
        if (stored && stored->query) *event.query = *stored->query;
        if (result.solved) {
            event.solved_objective = result.solved->objective;
            event.objective = result.solved->value;
        }
        record(taken, node_id(program), SearchEventKind::node_solved, std::move(event));
    }
    if (status == NodeStatus::suspended || status == NodeStatus::error) {
        update(status == NodeStatus::suspended ? Termination::suspended : Termination::error);
        return false;
    }
    if (status == NodeStatus::oracle_rejected || status == NodeStatus::exhausted) {
        die();
        update();
        return true;
    }
    // Solved: no solution is solved again, also after it was held and came back.
    const auto keep = [&](Program solution, std::string id) {
        solution.notes.needs_node_solve.reset();
        s.group->solutions.push_back({std::move(solution), std::move(id)});
    };
    leave();
    keep(program, taken);
    // The solve's other top points are solutions beside its best. Their entry, already restored, names them to the sides
    // held behind this node (settle_sides).
    const std::string node = node_id(program).value();
    if (!result.siblings.empty() && !s.alternatives->contains(node)) {
        HeldAlternative alternative;
        alternative.programs = result.siblings;
        alternative.next = static_cast<std::int64_t>(result.siblings.size());
        for (const Program& h : result.siblings) {
            alternative.restored.push_back(node_id(h).value());
            reserves_->link(node_id(h).value(), parent_of(h));
            reserves_->add(node_id(h));
            keep(h, program_key(h));
        }
        reserves_->hold(node, std::move(alternative));
    }
    settle_sides(node_id(program), &result);
    return true;
}

void Frontier::rank_group() {
    // Contract: docs/design/ANCHOR_POLICY_DECISIONS.md#o13--only-competitive-siblings-are-expanded and
    // #o14--a-landing-a-faster-one-beats-is-dropped
    Continuation& s = *state_;
    SiblingGroup& group = *s.group;
    std::vector<SolvedSibling> ranked;
    for (SolvedSibling& solution : std::exchange(group.solutions, {}))  // one never solved is always expanded
        (solved(solution.program) ? ranked : group.kept).push_back(std::move(solution));
    if (ranked.empty()) return;
    const NodeSearch search = hooks_.node_search();
    const auto beaten = [&](const Program& program) -> std::optional<BeatenBy> {
        // The arrival a frame starts from was compared when the frame before tried it.
        if (program.notes.decision_point_source == std::optional<std::string>("validated_anchor")) return std::nullopt;
        const std::optional<SolvedLanding> landing = solved_landing(search, program);
        const SolvedLanding* const by = landing ? beaten_by(search, *landing) : nullptr;
        return by ? std::optional<BeatenBy>{{by->frame, by->node}} : std::nullopt;
    };
    if (ranked.size() < 2) {
        FateEvent event;
        event.beaten_by = beaten(ranked[0].program);
        if (event.beaten_by)
            drop(ranked[0], std::move(event));
        else
            group.kept.push_back(std::move(ranked[0]));
        return;
    }
    std::vector<GuideDistance> distances;
    std::vector<CandidateRank> ranks;
    for (const SolvedSibling& solution : ranked) {
        distances.push_back(guide_distance(search, solution.program));
        ranks.emplace_back(solution.program.profile.duration, distances.back().blocks);
    }
    // Distances to different guides do not compare: only the solutions with the furthest one along the route are ranked.
    std::int64_t furthest = distances[0].index;
    for (const GuideDistance& d : distances) furthest = std::max(furthest, d.index);
    if (std::any_of(distances.begin(), distances.end(), [&](const GuideDistance& d) { return d.index != furthest; })) {
        if (!s.mixed_guides) s.mixed_guides.emplace();
        MixedGuides& mixed = s.mixed_guides->emplace_back(MixedGuides{group.sibling.value(), {}});
        for (std::size_t i = 0; i < ranked.size(); ++i)
            mixed.guides.emplace_back(node_id(ranked[i].program).value(), distances[i].face);
    }
    std::vector<std::size_t> order;  // the ranked ones, best first
    for (std::size_t i = 0; i < ranked.size(); ++i)
        if (distances[i].index == furthest) order.push_back(i);
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return rank_less(ranks[a], ranks[b]); });
    std::vector<std::size_t> picked;  // the competitive ones that end differently, best first
    std::map<std::size_t, std::string> same_end;  // a competitive one held as a duplicate, and the picked node it equals
    for (const std::size_t i : order) {
        if (!competitive(ranks[i], ranks[order[0]])) break;
        const auto duplicate = std::find_if(picked.begin(), picked.end(), [&](std::size_t k) {
            return ends_alike(ranked[k].program, ranked[i].program);
        });
        if (duplicate == picked.end())
            picked.push_back(i);
        else
            same_end[i] = node_id(ranked[*duplicate].program).value();
    }
    // A held one comes back after the kept ones' own reserves, so it reserves for the shallowest of their decisions and
    // its own: siblings can have made different numbers of moves (one run tick is another's step onto the next face).
    std::int64_t shallowest = std::numeric_limits<std::int64_t>::max();
    std::vector<bool> kept(ranked.size());
    std::vector<std::string> kept_nodes;
    std::map<std::size_t, BeatenBy> beats;  // the picked ones a faster landing beats
    for (const std::size_t i : picked) {
        if (const std::optional<BeatenBy> by = beaten(ranked[i].program)) {
            beats[i] = *by;
            continue;
        }
        kept[i] = true;
        kept_nodes.push_back(node_id(ranked[i].program).value());
        shallowest = std::min(shallowest, ranked[i].program.notes.decision_depth.value_or(1));
        group.kept.push_back(ranked[i]);
    }
    for (std::size_t i = 0; i < ranked.size(); ++i) {
        const Program& program = ranked[i].program;
        FateEvent event;
        event.source = ranked[i].taken;
        event.guide = distances[i].face;
        event.guide_distance = distances[i].blocks;
        event.kept = kept[i];
        if (const auto same = same_end.find(i); same != same_end.end()) event.same_end = same->second;
        record(program, SearchEventKind::sibling_ranked, std::move(event));
        if (kept[i]) continue;
        if (!beats.empty()) {  // the others would wait on every picked one, so they go with a beaten one
            FateEvent gone;
            if (const auto by = beats.find(i); by != beats.end())
                gone.beaten_by = by->second;
            else
                gone.waited_on = node_id(ranked[beats.begin()->first].program).value();
            drop(ranked[i], std::move(gone));
            continue;
        }
        HeldAlternative alternative;
        alternative.programs = {program};
        alternative.watch.emplace(kept_nodes.begin(), kept_nodes.end());
        alternative.behind = kept_nodes;
        alternative.depth = std::min(shallowest, program.notes.decision_depth.value_or(1)) - 1;
        reserves_->hold(digest(array({node_value(node_id(program)), text("sibling")})), std::move(alternative));
        reserves_->finish(node_id(program));  // it left the group
    }
}

void Frontier::drop(const SolvedSibling& landing, FateEvent event) {
    const Program& program = landing.program;
    event.source = landing.taken;
    record(program, SearchEventKind::dropped, std::move(event));
    for (const Reserves::Gone& reserve : reserves_->drop(node_id(program).value_or(kFrameStart))) {
        FateEvent gone;
        gone.waited_on = reserve.waited_on;
        record(*reserve.program, SearchEventKind::dropped, std::move(gone));
    }
}

bool Frontier::start_expansion() {
    Continuation& s = *state_;
    SiblingGroup& group = *s.group;
    if (group.kept.empty()) rank_group();
    if (group.kept.empty()) return false;  // a faster landing beat them all
    SolvedSibling next = group.kept.front();
    Program& program = next.program;
    // The group's arrivals so far may have latched a hard transfer this one breaks.
    const std::optional<ExclusionProof> refused = hooks_.ineligibility(program);
    group.kept.erase(group.kept.begin());
    reserves_->finish_at_restore(node_id(program));  // it dies, or its children are queued by then
    if (refused) {
        FateEvent event;
        event.proof = refused;
        record(next.taken, node_id(program), SearchEventKind::policy_rejected_at_take, std::move(event));
        ++s.policy_rejections;
        return false;
    }
    record(next.taken, node_id(program), SearchEventKind::expanded);
    if (hooks_.landed) {
        if (std::optional<SolvedLanding> landing = solved_landing(hooks_.node_search(), program))
            hooks_.landed(std::move(*landing));
    }
    ExpansionState e;
    e.kind = takeoff_search(program) ? static_cast<std::int64_t>(types_.size()) : 0;
    // Ordinary decision: the types yield jump-now children; faster_takeoffs adds run ticks.
    if (!takeoff_search(program) && hooks_.ordinary(program)) e.landings.emplace();
    e.program = std::move(program);
    s.expansion = std::move(e);
    ++expanded_;
    ++s.expanded;
    return true;
}

// The loop up to its next yield; nullopt where the generator returns.
std::optional<Program> Frontier::run() {
    Continuation& s = *state_;
    if (!reserves_) {
        reserves_.emplace(s);
        // Resumed in the middle of an expansion: it ends at the next restore, like one started in this run.
        if (s.expansion) reserves_->finish_at_restore(node_id(s.expansion->program));
    }
    try {
        while (!s.pending.empty() || !s.ready.empty() || s.expansion || s.group || restore()) {
            hooks_.budget();
            if (!s.ready.empty()) {
                Program program = take_ready();
                if (const std::optional<ExclusionProof> proof = hooks_.ineligibility(program)) {
                    FateEvent event;
                    event.proof = proof;
                    record(program, SearchEventKind::policy_rejected_at_take, std::move(event));
                    ++s.policy_rejections;
                    continue;
                }
                record(program, SearchEventKind::emitted);
                ++s.emitted;
                update();
                return program;
            }
            if (!s.expansion) {
                if (!s.group) {
                    restore();
                    take_group();
                }
                const SiblingGroup& group = *s.group;
                const bool checking = s.node_in_flight || !group.members.empty();
                if (checking && !check_member()) return std::nullopt;
                const bool started = !checking && start_expansion();
                if (!s.node_in_flight && group.members.empty() && group.solutions.empty() && group.kept.empty())
                    s.group.reset();
                if (!started) continue;
            }
            ExpansionState& e = *s.expansion;
            if (e.kind == static_cast<std::int64_t>(types_.size())) {
                if (e.landings || takeoff_search(e.program)) faster_takeoffs(e);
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
