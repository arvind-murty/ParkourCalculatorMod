#include "pkc/search/frontier.hpp"

#include <algorithm>
#include <limits>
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

// A decision's key in the ladders (and ledger): its node, kFrameStart at the frame start.
std::string ladder_key(const std::optional<std::string>& node) {
    return node && !node->empty() ? *node : std::string(kFrameStart);
}

// Whether `program` is a faster take-off search of `node` (not a ladder's strat).
bool takeoff_of(const Program& program, const std::optional<std::string>& node) {
    const std::optional<TakeoffSearch>& search = program.notes.takeoff_search;
    return search && search->kind != TakeoffSearchKind::ladder && search->node == node;
}

// Whether the decision `node` still has faster take-off work: a reserve not restored yet, or a take-off search queued,
// ready, in flight or expanding.
bool takeoff_work(const Continuation& state, const std::optional<std::string>& node) {
    const auto of = [&](const Program& p) { return takeoff_of(p, node); };
    if (std::any_of(state.pending.begin(), state.pending.end(), of) ||
        std::any_of(state.ready.begin(), state.ready.end(), of) ||
        (state.node_in_flight && of(*state.node_in_flight)) || (state.expansion && of(state.expansion->program)))
        return true;
    for (const auto& [_, held] : state.alternatives->items)
        for (auto i = static_cast<std::size_t>(held.next); i < held.programs.size(); ++i)
            if (of(held.programs[i])) return true;
    return false;
}

// A pending copy of a ladder's decision or of a strat's prefix `node` that builds as a take-off search (O13): the
// ladder's start without `strat`, else that strat's next move. Returns the copy's node.
std::string push_ladder_copy(Continuation& state, const Program& program, const std::optional<std::string>& node,
                             const std::optional<std::int64_t>& strat) {
    TakeoffSearch search;
    search.node = node;
    search.kind = TakeoffSearchKind::ladder;
    search.strat = strat;
    Program copy = program;
    copy.notes.needs_node_solve.reset();
    copy.notes.takeoff_search = search;
    const std::string key = digest(array({node_value(node), text("takeoffTicks"), codec::encode(search)}));
    copy.notes.decision_node = std::optional<std::string>{key};
    copy.notes.decision_parent = node;
    (*state.decision_parents)[key] = node;
    state.pending.push_back(std::move(copy));
    return key;
}

// The entries of a running ladder's next strat once its last one died: the first fitting strat queued, in solve
// order; with none left, the end strat, the first of the unfit jumps that make one jump more than any fitting strat;
// then none.
std::vector<QueuedStrat> next_strat(Ladder& ladder) {
    const bool end = ladder.queue.empty();
    std::vector<QueuedStrat>& from = end ? ladder.unfit : ladder.queue;
    std::size_t most = 0;
    for (const Strat& s : ladder.strats)
        if (s.fits) most = std::max(most, s.jumps.size());
    std::optional<std::int64_t> best;
    for (const QueuedStrat& entry : from) {
        const Strat& strat = ladder.strats.at(static_cast<std::size_t>(entry.strat));
        if (end && strat.jumps.size() != most + 1) continue;
        if (!best || solved_before(strat, ladder.strats.at(static_cast<std::size_t>(*best)))) best = entry.strat;
    }
    std::vector<QueuedStrat> out, rest;
    for (QueuedStrat& entry : from) (best && entry.strat == *best ? out : rest).push_back(std::move(entry));
    if (end) {
        ladder.unfit.clear();
        if (best) ladder.strats.at(static_cast<std::size_t>(*best)).end = true;
    } else {
        ladder.queue = std::move(rest);
    }
    return out;
}

// Queue the strats one move longer than the prefix `node` (O13), each under its index in the ladder's strats; a strat
// fits when it fits from any prefix.
void queue_strats(Ladder& ladder, const std::optional<std::string>& node, const StratExtensions& found) {
    const auto index = [&](const Strat& strat) {
        for (std::size_t i = 0; i < ladder.strats.size(); ++i)
            if (!solved_before(strat, ladder.strats[i]) && !solved_before(ladder.strats[i], strat)) {
                ladder.strats[i].fits = ladder.strats[i].fits || strat.fits;
                return static_cast<std::int64_t>(i);
            }
        ladder.strats.push_back(strat);
        return static_cast<std::int64_t>(ladder.strats.size() - 1);
    };
    for (const Strat& strat : found.fitting) ladder.queue.push_back({index(strat), node});
    for (const Strat& strat : found.unfit) ladder.unfit.push_back({index(strat), node});
}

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
    const bool ladders = state.ladders && std::any_of(state.ladders->items.begin(), state.ladders->items.end(), [](const auto& l) {
        return l.second.state == LadderState::waiting || l.second.state == LadderState::running;
    });
    if (waiting.empty() && !ladders) return false;
    {
        // Deepest decision first, so a decision's reserves come back before its ancestors' when both died; then
        // backward variants after the decision's other reserves; then priority.
        std::vector<std::tuple<std::int64_t, bool, std::optional<PriorityKey>>> keys;
        for (std::size_t i : waiting) {
            const HeldAlternative& held = state.alternatives->items[i].second;
            keys.emplace_back(-held.depth.value_or(0), held.backward.value_or(false),
                              priority ? std::optional(priority(held.programs.at(static_cast<std::size_t>(held.next)), ""))
                                       : std::nullopt);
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
    const auto in = [&](const std::vector<std::optional<std::string>>& watched, const std::set<std::string>& nodes) {
        return std::any_of(watched.begin(), watched.end(),
                           [&](const std::optional<std::string>& n) { return n && nodes.count(*n); });
    };
    // A waiting ladder (O13) closes once a watched move was validated, and starts once every watched move died with no
    // faster take-off work of its decision left. Its start is live at once, so the reserves waiting on the decision
    // (its held backward moves and hops) stay behind the ladder.
    if (ladders)
        for (auto& [_, ladder] : state.ladders->items) {
            if (ladder.state != LadderState::waiting) continue;
            if (in(ladder.watch, succeeded)) {
                ladder.state = LadderState::closed;
                continue;
            }
            if (in(ladder.watch, alive) || takeoff_work(state, ladder.node)) continue;
            ladder.state = LadderState::running;
            ladder.current = {push_ladder_copy(state, ladder.program, ladder.node, std::nullopt)};
            live(state.pending.back());
            restored = true;
        }
    // A running ladder builds its next strat once every node of the last one died, unless its decision was validated,
    // in the reserves' order: after the reserves of deeper decisions (the last strat's own come back first), before
    // those of its decision and shallower ones, which stay behind it.
    const auto run_ladders = [&](std::int64_t depth) {
        if (!ladders) return;
        for (auto& [_, ladder] : state.ladders->items) {
            if (ladder.state != LadderState::running || ladder.program.notes.decision_depth.value_or(0) < depth ||
                in(ladder.current, alive) || succeeded.count(ladder_key(ladder.node)))
                continue;
            ladder.current.clear();
            for (const QueuedStrat& entry : next_strat(ladder)) {
                const Program& prefix = entry.node == ladder.node ? ladder.program : *ladder.prefixes.find(*entry.node);
                ladder.current.push_back(push_ladder_copy(state, prefix, entry.node, entry.strat));
                live(state.pending.back());
                restored = true;
            }
            if (ladder.current.empty()) ladder.state = LadderState::over;
        }
    };
    for (std::size_t i : waiting) {
        auto& [node, held] = state.alternatives->items[i];
        run_ladders(held.depth.value_or(0));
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
        // A move that opens no decision of its own (a held backward run-off at the frame start) has no node.
        held.restored.push_back(node_id(program).value_or(std::string(kFrameStart)));
        state.pending.push_back(program);
        // Entries after this one see it alive: a held launch-face jump or backward variant waits for a faster take-off
        // reserve restored now, so siblings come back one at a time.
        live(program);
        restored = true;
    }
    run_ladders(std::numeric_limits<std::int64_t>::min());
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
        alternative.watch = reserve.watch;
        alternative.depth = e.program.notes.decision_depth.value_or(0);
        (*state_->alternatives)[key] = std::move(alternative);
        (*state_->decision_parents)[key] = node;
    }
}

void Frontier::add_to_ledger(const std::optional<std::string>& node, const std::vector<LedgerMove>& moves) {
    // A queued child's moves go to its arrival's ledger, the frame start's under kFrameStart.
    if (moves.empty()) return;
    if (!state_->ledger) state_->ledger.emplace();
    std::vector<LedgerMove>& ledger = (*state_->ledger)[node && !node->empty() ? *node : std::string(kFrameStart)];
    ledger.insert(ledger.end(), moves.begin(), moves.end());
}

std::vector<std::optional<std::string>> Frontier::faster_takeoffs(ExpansionState& e) {
    // The expansion's faster take-offs through the node search (search/node.hpp), applied in order; or a ladder's strat
    // moves (O13), from a copy of its decision or of a strat's prefix, or from a grounded strat program. Returns the
    // meaningful children's nodes.
    const Program& program = e.program;
    const std::optional<TakeoffSearch>& search = program.notes.takeoff_search;
    const std::optional<std::string> node = search ? search->node : node_id(program);
    const bool strat_copy = search && search->kind == TakeoffSearchKind::ladder;
    const std::optional<LadderNote>& note = program.notes.ladder;
    if (note && !strat_copy && program.terminal_support != note->face) return {};  // it landed off its strat
    Ladder* ladder = nullptr;
    std::string ladder_name;
    std::int64_t index = 0;
    std::optional<LadderBuild> build;
    if (strat_copy || note) {
        ladder_name = note ? note->ladder : ladder_key(node);
        ladder = &(*state_->ladders)[ladder_name];
        build.emplace();
        build->anchor = ladder->anchor;
        build->horizon = max_inputs_ - ladder->program.profile.duration;
        if (ladder->held) build->held = &*ladder->held;
        if (note) {
            index = note->strat;
            build->runs = note->runs;
            build->steps = note->steps;
            build->jumps = note->jumps;
        }
        if (strat_copy && search->strat) index = *search->strat;
        if (!strat_copy || search->strat) build->strat = &ladder->strats.at(static_cast<std::size_t>(index));
        // A strat program its last jump landed as adds the strats one jump longer; the end strat's adds none.
        build->extend = !strat_copy && note->jumps > 0 &&
                        note->jumps == static_cast<std::int64_t>(build->strat->jumps.size()) && !build->strat->end;
    }
    std::string context_id;
    const NodeSearch native = hooks_.node_search(context_id);
    FasterTakeoffs result = pkc::faster_takeoffs(native, program, e.reached, e.landings, initial_bounds_, max_inputs_,
                                                 seen_, hooks_.budget, build ? &*build : nullptr);
    hooks_.apply(result.effects, context_id);
    if (result.held) ladder->held = std::move(*result.held);
    if (result.extensions) {
        // The start's prefix is the ladder's decision; a strat program is kept as the prefix of its extensions.
        const std::optional<std::string> prefix = strat_copy ? ladder->node : node_id(program);
        if (!strat_copy && (!result.extensions->fitting.empty() || !result.extensions->unfit.empty()))
            ladder->prefixes[prefix.value()] = program;
        queue_strats(*ladder, prefix, *result.extensions);
    }
    if (hooks_.record)
        for (const CandidateEvent& event : result.candidates) hooks_.record(event);
    for (const ScreenBatch& found : result.exclusions)
        commit(found.exclusions, found.screened, found.policy_rejections, node);
    std::vector<std::optional<std::string>> meaningful;
    for (const FasterTakeoffs::Queued& queued : result.queued) {
        Program child = queued.child;
        if (queued.step) {
            LadderNote step = *queued.step;
            step.ladder = ladder_name;
            step.strat = index;
            child.notes.ladder = std::move(step);
        }
        if (queued.meaningful) {
            (*state_->decision_parents)[node_id(child).value()] = *child.notes.decision_parent;
            meaningful.push_back(node_id(child));
        }
        if (seen_.insert(queued.identity).second) state_->seen.push_back(queued.identity);
        queue_child(e, *queued.parent, queued.side_variant, child);
        if (!build) add_to_ledger(node, queued.ledger);
    }
    hold_takeoffs(e, node, result.log, result.reserves);
    if (strat_copy) {
        // The copy's moves join its strat: the next one waits for them.
        ladder->current.insert(ladder->current.end(), result.strat_nodes.begin(), result.strat_nodes.end());
    } else if (search && state_->ladders) {
        // A restored take-off search of a decision whose ladder waits: its moves are watched too.
        Ladder* waiting = state_->ladders->find(ladder_key(node));
        if (waiting && waiting->state == LadderState::waiting)
            waiting->watch.insert(waiting->watch.end(), meaningful.begin(), meaningful.end());
    }
    return meaningful;
}

void Frontier::open_ladder(const ExpansionState& e, const std::vector<std::optional<std::string>>& takeoffs) {
    // The ladder of an ordinary decision P with a move onto its next anchor that has its own node (O13), waiting on those
    // moves and P's faster take-offs. A plain walk onto the anchor (P's own node) needs no held ticks, and a decision
    // standing on no named face (a blip-up's or corner blip's contact) has no face to hold.
    const std::optional<std::string> node = node_id(e.program);
    const std::string key = ladder_key(node);
    if (!e.program.terminal_support || (state_->ladders && state_->ladders->contains(key))) return;
    std::string context_id;
    Ladder ladder;
    ladder.node = node;
    ladder.program = e.program;
    ladder.anchor = next_anchor(hooks_.node_search(context_id), e.program);
    for (const ExpansionLanding& landing : e.landings.value())
        if (landing.owner == ladder.anchor && landing.node && landing.node != node) ladder.watch.push_back(landing.node);
    if (ladder.watch.empty()) return;
    ladder.watch.insert(ladder.watch.end(), takeoffs.begin(), takeoffs.end());
    if (!state_->ladders) state_->ladders.emplace();
    (*state_->ladders)[key] = std::move(ladder);
}

void Frontier::close_ladders(const std::optional<std::string>& node) {
    // A watched move solved feasible: its decision's ladder never starts.
    if (!state_->ladders || !node) return;
    for (auto& [_, ladder] : state_->ladders->items)
        if (ladder.state == LadderState::waiting &&
            std::find(ladder.watch.begin(), ladder.watch.end(), node) != ladder.watch.end())
            ladder.state = LadderState::closed;
}

void Frontier::watch_siblings(const std::optional<std::string>& node, const std::vector<Program>& siblings) {
    // A strat's node siblings sit beside its moves, not below them: the next strat waits for them too.
    if (!state_->ladders || !node || siblings.empty()) return;
    for (auto& [_, ladder] : state_->ladders->items)
        if (ladder.state == LadderState::running &&
            std::find(ladder.current.begin(), ladder.current.end(), node) != ladder.current.end())
            for (const Program& p : siblings) ladder.current.push_back(node_id(p));
}

void Frontier::hold_same_face(ExpansionState& e) {
    // Reserve each jump back onto the launch face of an ordinary decision P that does not naturally fit it (O11), the
    // one-more-jump strat, until P is exhausted: nothing below P's node pending, the search's reserves included
    // (restore_alternatives). The move onto the anchor is given up only after it was tried.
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
        (*state_->alternatives)[digest(array({node_value(node), text("sameFace"), node_value(node_id(child))}))] =
            std::move(alternative);
        if (!state_->takeoff_candidates) state_->takeoff_candidates.emplace();
        TakeoffLog log{node, EntryKey{EntryKind::same_face, fit.face},
                          {0}, {fit.total}, {}, {}, 0, 0, TakeoffOutcome::held, {node_id(child)},
                          fit.fit.room, fit.fit.travel};
        state_->takeoff_candidates->push_back(std::move(log));
    }
}

void Frontier::hold_backward(ExpansionState& e, const Program& child) {
    // Hold a backward variant (O10, the landing rules) until its decision is exhausted; restore_alternatives brings it
    // back after the decision's other reserves, one sibling at a time, and the take screens it.
    const std::optional<std::string> node = node_id(e.program);
    HeldAlternative alternative;
    alternative.programs.push_back(child);
    alternative.watch = std::vector<std::optional<std::string>>{
        std::optional<std::string>{node && !node->empty() ? *node : std::string(kFrameStart)}};
    alternative.depth = e.program.notes.decision_depth.value_or(0);
    alternative.backward = true;
    (*state_->alternatives)[digest(array({node_value(node), text("backward"), text(program_search_key(child))}))] =
        std::move(alternative);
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
    // siblings until those branches die (restore_alternatives).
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
            alternative.side = slack;
            alternative.depth = child.notes.decision_depth.value_or(1) - 1;  // a step is a meaningful child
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
    hooks_.apply(batch.effects, context_id);
    for (const ProposalRecord& record : batch.records) hooks_.apply(record.effects, context_id);
    const std::optional<std::string> node = node_id(e.program);
    for (const ProposalRecord& record : batch.records) {
        if (hooks_.record) hooks_.record(record.candidate.value());
        ++state_->generated;
        e.cursor = record.ordinal + 1;
        commit(record.exclusions, record.screened, record.policy_rejections, node);
        Program child;
        if (record.outcome == ProposalOutcome::queued || record.outcome == ProposalOutcome::held ||
            record.outcome == ProposalOutcome::held_backward) {
            child = *record.child;
            if (record.meaningful)
                (*state_->decision_parents)[node_id(child).value()] = *child.notes.decision_parent;
            const std::string identity = program_search_key(*record.child);
            seen_.insert(identity);
            state_->seen.push_back(identity);
        }
        if (record.outcome == ProposalOutcome::held) {
            // Held, not live: it sets no N and beats no faster take-off.
            if (!e.held) e.held.emplace();
            e.held->push_back({record.ordinary->fit.value(), child});
        } else if (record.outcome == ProposalOutcome::held_backward) {
            hold_backward(e, child);
        } else if (record.outcome == ProposalOutcome::queued) {
            queue_child(e, e.program, record.side_variant, child);
            if (e.reached) {
                const ProposalRecord::Ordinary& found = record.ordinary.value();
                add_to_ledger(node, found.ledger);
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
                if (program.notes.held_backward) {
                    // A restored backward variant was held unscreened (expand_type): its creation screen runs now. A
                    // failure is its death, so its decision's next reserve comes back at the next take.
                    std::string context_id;
                    HeldScreen screen = screen_held(hooks_.node_search(context_id), program);
                    hooks_.apply(screen.effects, context_id);
                    const std::optional<std::string> decision =
                        program.notes.needs_node_solve.value_or(false) ? parent_of(program) : node_id(program);
                    commit(screen.exclusions, screen.proof ? 1 : 0, 0, decision);
                    if (screen.proof) {
                        record(taken, SearchEventKind::screened);
                        s.node_in_flight.reset();
                        settle_sides(node_id(program));
                        continue;
                    }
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
                    // A saved node's program may be another strat's or an ordinary move's: this one keeps its own strat.
                    program.notes.ladder = taken.notes.ladder;
                    s.node_in_flight = program;
                    const NodeStatus status = result.status;
                    if (hooks_.record) {
                        FateEvent event;
                        event.status = status;
                        event.alternatives.emplace();
                        for (const Program& h : result.siblings)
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
                    // The node's siblings are queued now, as already restored (restore_alternatives tracks them).
                    const std::string node = node_id(program).value();
                    if (!result.siblings.empty() && !s.alternatives->contains(node)) {
                        HeldAlternative alternative;
                        alternative.programs = result.siblings;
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
                    if (status == NodeStatus::feasible) close_ladders(node_id(program));
                    watch_siblings(node_id(program), result.siblings);
                    program.notes.needs_node_solve.reset();
                }
                // A strat program standing on its ladder's anchor ends its strat (O13): the search goes on as from any
                // arrival. Another grounded strat program builds only its strat's next moves.
                if (program.notes.ladder && program.profile.grounded.back() &&
                    program.terminal_support == s.ladders->find(program.notes.ladder->ladder)->anchor)
                    program.notes.ladder.reset();
                const bool strat_moves = program.notes.ladder && program.profile.grounded.back();
                ExpansionState e;
                e.program = program;
                e.kind = takeoff_search(program) || strat_moves ? static_cast<std::int64_t>(types_.size()) : 0;
                if (!takeoff_search(program) && !program.notes.ladder && hooks_.ordinary(program)) {
                    // Ordinary decision: the types yield jump-now children; faster_takeoffs adds run ticks.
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
                if (e.reached || takeoff_search(e.program) ||
                    (e.program.notes.ladder && e.program.profile.grounded.back())) {
                    const std::vector<std::optional<std::string>> takeoffs = faster_takeoffs(e);
                    if (e.reached) open_ladder(e, takeoffs);
                }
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
