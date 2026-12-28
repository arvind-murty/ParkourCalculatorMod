// The frontier's held alternatives and persistent continuation, and side-variant expansion. The continuation holds only
// the fields restore_alternatives reads. The frontier runs with the real gate; where the gate drops the move a test
// needs, the test moves a block or the start state so the move exists.
#include "pkc/search/frontier.hpp"

#include <algorithm>
#include <chrono>
#include <functional>
#include <initializer_list>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "search/dfs_state_records.hpp"

#include "pkc/canonical.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/search/dfs_state.hpp"
#include "schema.hpp"
#include "search/application_internal.hpp"
#include "search/exclusion_records.hpp"
#include "support/movement.hpp"
#include "support/search.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;
using test::queue_of;
using test::waiting;

// A marker program: only its decision node (null: a null node) is set.
Program node(const Value& name) {
    Program p;
    p.notes.decision_node =
        std::optional<std::string>{is_null(name) ? std::nullopt : std::optional<std::string>(as_text(name))};
    return p;
}
Program node(const char* name) { return node(text(name)); }

// The decision nodes of the programs, the part of a marker the restore tests compare.
Value programs(const std::vector<Program>& items) {
    Array out;
    for (const Program& p : items)
        out.push_back(p.notes.decision_node && *p.notes.decision_node ? text(**p.notes.decision_node)
                                                                            : Value{nullptr});
    return array(out);
}

using Watch = std::vector<std::optional<std::string>>;

HeldAlternative held(std::vector<Program> programs, std::optional<Watch> watch = std::nullopt) {
    HeldAlternative h;
    h.programs = std::move(programs);
    h.watch = std::move(watch);
    return h;
}

std::optional<std::string> named(const char* name) { return std::optional<std::string>{std::string(name)}; }

OrderedMap<std::optional<std::string>> parents(std::initializer_list<std::pair<const char*, const char*>> rows) {
    OrderedMap<std::optional<std::string>> out;
    for (const auto& [child, parent] : rows) out[child] = parent ? named(parent) : std::optional<std::string>{};
    return out;
}

// A continuation with nothing pending, ready or in flight, holding `decision_parents` and `alternatives`.
Continuation state(OrderedMap<std::optional<std::string>> decision_parents, OrderedMap<HeldAlternative> alternatives) {
    Continuation s;
    s.succeeded_nodes.emplace();
    s.decision_parents = std::move(decision_parents);
    s.alternatives = std::move(alternatives);
    return s;
}

bool restore(Continuation& s, const std::vector<NodeId>& frame_work = {}) {  // every program under one key
    return !restore_alternatives(s, frame_work, [](const Program&) { return PriorityKey{}; }).empty();
}

Value value_of(const HeldAlternative& h) {
    Array restored;
    for (const std::string& r : h.restored) restored.push_back(text(r));
    Object out{{"programs", programs(h.programs)}, {"restored", array(restored)}, {"next", integer_value(h.next)}};
    if (h.watch) {
        Array watch;
        for (const auto& w : *h.watch) watch.push_back(w ? text(*w) : kNull);
        out.emplace_back("watch", array(watch));
    }
    if (h.behind) {
        Array behind;
        for (const std::string& s : *h.behind) behind.push_back(text(s));
        out.emplace_back("behind", array(behind));
    }
    return object(out);
}

using test::saved_and_resumed;

// The first `limit` programs a frontier over `initial` takes: its filter refuses each one, so nothing else runs.
std::vector<Program> taken(Generation& generation, const std::vector<Program>& initial, PriorityHook priority,
                           std::size_t limit) {
    FrontierOptions options;
    options.scene = test::flat_scene();
    options.settings = movement_settings(options.scene);
    options.initial_programs = initial;
    std::vector<Program> out;
    FrontierHooks hooks;
    hooks.budget = [&] {
        if (out.size() == limit) throw Timeout(Termination::deadline);
    };
    hooks.priority = std::move(priority);
    hooks.ineligibility = [&](Program& p) {
        out.push_back(p);
        ExclusionProof proof;
        proof.reason = ExclusionReason::stage_policy;
        return std::optional<ExclusionProof>{proof};
    };
    hooks.frame_work = [] { return std::vector<NodeId>{}; };
    hooks.termination = [] { return std::optional<Termination>{}; };
    Frontier frontier(generation, std::move(options), std::move(hooks));
    EXPECT_FALSE(frontier.next().has_value());
    return out;
}

Program item(std::int64_t T, std::int64_t J, const char* id) {  // T and J in the decision depths, its id as its node
    Program p = empty_program(test::flat_scene().initial, kVerticalThreshold);
    p.notes = node(id).notes;
    p.notes.decision_depth = T;
    p.notes.last_solved_depth = J;
    return p;
}

TEST(FrontierTests, TheSmallestKeyIsTakenFirstAndEqualKeysInTheOrderTheyWereAdded) {
    const std::vector<Program> initial{item(3, 1, "a"), item(2, 1, "z"), item(2, 2, "y"), item(2, 2, "b")};
    const PriorityHook priority = [](const Program& p) {
        return PriorityKey{*p.notes.decision_depth, -*p.notes.last_solved_depth, 0, ""};
    };
    Generation whole;
    EXPECT_TRUE(json_eq(json(R"(["y", "b", "z", "a"])"), programs(taken(whole, initial, priority, 5))));
    EXPECT_TRUE(whole.continuation()->pending.empty());
    // Stopped between two equal keys, saved and resumed: the rest come in the same order, under their saved keys.
    Generation stopped;
    EXPECT_TRUE(json_eq(json(R"(["y"])"), programs(taken(stopped, initial, priority, 1))));
    Generation resumed;
    resumed.report.emplace().continuation = saved_and_resumed(*stopped.continuation());
    const PriorityHook unused = [](const Program&) {
        ADD_FAILURE() << "a waiting program was keyed again";
        return PriorityKey{};
    };
    EXPECT_TRUE(json_eq(json(R"(["b", "z", "a"])"), programs(taken(resumed, initial, unused, 4))));
}

TEST(FrontierTests, HeldAlternativesRestoreOneAtATimeWhenTheirBranchDies) {
    const auto fresh = [] {
        OrderedMap<HeldAlternative> alternatives;
        alternatives["N"] = held({node("a0"), node("a1")});
        return state(parents({{"N", "P"}, {"c", "N"}, {"g", "c"}, {"a0", "P"}, {"a1", "P"}, {"x", "a0"}}),
                     std::move(alternatives));
    };
    Continuation s = fresh();
    s.pending = queue_of({node("g")});
    EXPECT_FALSE(restore(s));
    Continuation other = fresh();
    EXPECT_FALSE(restore(other, {named("c")}));
    other = fresh();
    other.succeeded_nodes = std::vector<std::string>{"N"};
    EXPECT_FALSE(restore(other));
    s.pending.clear();
    EXPECT_TRUE(restore(s));
    EXPECT_TRUE(json_eq(programs({node("a0")}), programs(waiting(s.pending))));
    // The restored alternative's own subtree keeps the next one held, also across a saved resume.
    s = saved_and_resumed(s);
    s.pending = queue_of({node("x")});
    EXPECT_FALSE(restore(s));
    s.pending.clear();
    EXPECT_TRUE(restore(s));
    EXPECT_TRUE(json_eq(programs({node("a1")}), programs(waiting(s.pending))));
    s.pending.clear();
    EXPECT_FALSE(restore(s));
    const HeldAlternative* n = s.alternatives->find("N");
    ASSERT_NE(nullptr, n);
    EXPECT_TRUE(json_eq(object({{"programs", programs({node("a0"), node("a1")})}, {"restored", json(R"(["a0", "a1"])")},
                              {"next", integer_value(2)}}),
                      value_of(*n)));
}

TEST(FrontierTests, WatchedAlternativesWaitForEveryWatchedBranch) {
    const auto fresh = [] {
        OrderedMap<HeldAlternative> alternatives;
        alternatives["R"] = held({node("R")}, std::vector<std::optional<std::string>>{named("o1"), named("o2")});
        return state(parents({{"R", "P"}, {"o1", "P"}, {"o2", "P"}, {"c", "o2"}}), std::move(alternatives));
    };
    Continuation s = fresh();
    s.pending = queue_of({node("o1")});
    EXPECT_FALSE(restore(s));
    s = fresh();
    s.ready = queue_of({node("c")});
    EXPECT_FALSE(restore(s));
    s = fresh();
    s.succeeded_nodes = std::vector<std::string>{"o2", "P"};
    EXPECT_FALSE(restore(s));
    // The parent P staying alive through other children does not hold the reserve back.
    s = fresh();
    s.pending = queue_of({node("P")});
    EXPECT_TRUE(restore(s));
    EXPECT_TRUE(json_eq(programs({node("P"), node("R")}), programs(waiting(s.pending))));
}

TEST(FrontierTests, AnUnreleasedReserveKeepsItsNodeFromBeingExhausted) {
    // The search passes the node that reserved each slower run as its own live work (user, 2026-11-24).
    const auto fresh = [] {
        OrderedMap<HeldAlternative> alternatives;
        alternatives["hop"] = held({node("hop")}, std::vector<std::optional<std::string>>{named("N")});
        return state(parents({{"N", "P"}, {"c", "N"}}), std::move(alternatives));
    };
    Continuation s = fresh();
    EXPECT_FALSE(restore(s, {named("N")}));
    s = fresh();
    EXPECT_FALSE(restore(s, {named("c")}));
    s = fresh();
    EXPECT_TRUE(restore(s, {named("P")}));
    EXPECT_TRUE(json_eq(programs({node("hop")}), programs(waiting(s.pending))));
}

TEST(FrontierTests, AlternativesHeldOnOneNodeComeBackInQueuePriorityOrder) {
    const auto timed = [](const char* name, std::int64_t T) {
        Program p = node(name);
        p.notes.decision_depth = T;  // the priority's T
        return p;
    };
    OrderedMap<HeldAlternative> alternatives;
    alternatives["long"] = held({timed("long", 12)}, std::vector<std::optional<std::string>>{named("P")});
    alternatives["short"] = held({timed("short", 2)}, std::vector<std::optional<std::string>>{named("P")});
    Continuation s = state(parents({{"long", "P"}, {"short", "P"}}), std::move(alternatives));
    const PriorityHook priority = [](const Program& p) { return PriorityKey{*p.notes.decision_depth, 0, 0, ""}; };
    EXPECT_FALSE(restore_alternatives(s, {}, priority).empty());
    EXPECT_TRUE(json_eq(programs({timed("short", 2)}), programs(waiting(s.pending))));
}

TEST(FrontierTests, ReservesComeBackDeepestDecisionFirstAndBackwardVariantsLastOneAtATime) {
    // Decision P (depth 2) and its parent Q (depth 1) both died. P's faster take-off reserve comes back first, then
    // P's backward variants in priority order, then Q's reserve though its priority is the best; each waits until the
    // one restored before it dies.
    const auto reserve = [](const char* name, const char* decision, std::int64_t depth, bool backward, std::int64_t T) {
        Program p = node(name);
        p.notes.last_solved_depth = T;  // the priority's T
        HeldAlternative h = held({p}, Watch{named(decision)});
        h.depth = depth;
        if (backward) h.backward = true;
        return h;
    };
    OrderedMap<HeldAlternative> alternatives;
    alternatives["qr"] = reserve("qr", "Q", 1, false, 0);
    alternatives["pb"] = reserve("pb", "P", 2, true, 5);
    alternatives["pr"] = reserve("pr", "P", 2, false, 9);
    alternatives["pb2"] = reserve("pb2", "P", 2, true, 3);
    Continuation s =
        state(parents({{"P", "Q"}, {"qr", "Q"}, {"pr", "P"}, {"pb", "P"}, {"pb2", "P"}}), std::move(alternatives));
    const PriorityHook priority = [](const Program& p) { return PriorityKey{*p.notes.last_solved_depth, 0, 0, ""}; };
    for (const char* next : {"pr", "pb2", "pb", "qr"}) {
        SCOPED_TRACE(next);
        EXPECT_FALSE(restore_alternatives(s, {}, priority).empty());
        EXPECT_TRUE(json_eq(programs({node(next)}), programs(waiting(s.pending))));
        s.pending.clear();  // it died
    }
    EXPECT_TRUE(restore_alternatives(s, {}, priority).empty());
}

TEST(FrontierTests, AnAlternativeHeldAtTheFrameStartWaitsForTheWholeFrame) {
    const auto fresh = [] {
        OrderedMap<HeldAlternative> alternatives;
        alternatives["hop"] = held({node("hop")}, std::vector<std::optional<std::string>>{named(kFrameStart)});
        return state(parents({{"c", nullptr}}), std::move(alternatives));
    };
    Continuation s = fresh();
    s.pending = queue_of({node("c")});
    EXPECT_FALSE(restore(s));
    s = fresh();
    s.pending = queue_of({node(kNull)});
    EXPECT_FALSE(restore(s));
    s = fresh();
    EXPECT_FALSE(restore(s, {named(kFrameStart)}));
    s = fresh();
    s.succeeded_nodes = std::vector<std::string>{kFrameStart};
    EXPECT_FALSE(restore(s));
    s = fresh();
    EXPECT_TRUE(restore(s));
    EXPECT_TRUE(json_eq(programs({node("hop")}), programs(waiting(s.pending))));
}


using test::flat_scene;

using test::FrontierRun;

using test::local_counts;
using test::number;

// The frontier's default seed: the empty program at the scene's initial state on the start block.
Program root(const Scene& scene) {
    Object r = fields(to_value(empty_program(scene.initial, kVerticalThreshold)));
    put(r, "terminalSupport", text(scene.start_block));
    return program_from_value(object(r));
}

// flat_scene stopped after `limit` expansions, policy context {version 1, span 0} and a 3 s deadline. The
// program filter (a first jump by tick 2, then the start→goal transfer check once latched) is the frame's initial jump
// inputs and hard latch, which NodeSearch::eligible applies when a child is proposed and, wired as the DFS wires it,
// when it is taken. The real gate runs.
struct AnchorFrontier {
    FrontierRun run;
    Generation generation;
    std::optional<Frontier> source;

    AnchorFrontier(std::function<NodeEvaluation(Program&, OrderedMap<NodeEntry>&)> evaluate,
                   const std::optional<Continuation>& continuation = std::nullopt, std::int64_t limit = 15,
                   bool latched = false, std::function<void(const Value& event)> record = {})
        : run(flat_scene()) {
        run.evaluate = std::move(evaluate);
        run.record = std::move(record);
        run.caps.initial_jump_inputs = {0, 1, 2};
        run.latched = latched;
        run.eligible = [this](Program& p) { return run.node_eligible(p); };
        run.expansions = limit;
        run.policy_context = DecisionPolicy{};
        run.seconds = 3;
        if (continuation) generation.report.emplace().continuation = *continuation;
        source.emplace(run.frontier(generation, movement_settings(run.scene), {root(run.scene)}));
    }

    std::vector<Program> list() {  // every program, closing the frontier also when it throws
        std::vector<Program> out;
        while (std::optional<Program> p = source->next()) out.push_back(*p);
        source->close();
        return out;
    }

    const Continuation& state() const { return generation.report.value().continuation; }
};

NodeEvaluation evaluation(NodeStatus status, const Program& p) {
    return NodeEvaluation{status, p, std::nullopt, true, std::nullopt};
}

NodeEvaluation feasible(Program& p) { return evaluation(NodeStatus::feasible, p); }

Value parent_of(const Program& p) {
    const auto& parent = p.notes.decision_parent;
    return parent && *parent ? text(**parent) : Value{nullptr};
}

TEST(FrontierTests, ANodesSiblingsAreQueuedAtOnce) {
    // The first node solve keeps its winner and queues a sibling, restored the moment the node is solved.
    std::vector<Value> calls;
    std::optional<std::vector<std::string>> restored_at_second;
    AnchorFrontier* running = nullptr;
    const auto other = [](const Program& p, const char* name, double rhs) {
        Program out = p;
        out.notes.needs_node_solve.reset();
        // An alternative differs from the winner in its retained rows.
        out.profile.position_constraints.push_back(
            ConstraintRow{Comparison::greater_equal, ConstraintMode::x, name, rhs, 1});
        if (out.profile.constraint_owners) out.profile.constraint_owners->push_back(0);
        out.notes.decision_node = std::optional<std::string>{std::string(name) + ":0"};
        out.notes.alternative_of = **p.notes.decision_node;
        return out;
    };
    AnchorFrontier source(
        [&](Program& p, OrderedMap<NodeEntry>&) {
            calls.push_back(parent_of(p));
            if (calls.size() == 2) restored_at_second = running->state().alternatives->items.front().second.restored;
            if (calls.size() > 1) return evaluation(NodeStatus::oracle_rejected, p);
            NodeEvaluation out = evaluation(NodeStatus::feasible, p);
            out.siblings = {other(p, "sibling", -2e6)};
            return out;
        },
        std::nullopt, 30);
    running = &source;
    source.list();
    ASSERT_TRUE(restored_at_second);
    EXPECT_EQ((std::vector<std::string>{"sibling:0"}), *restored_at_second);
    const auto solved = std::find_if(calls.begin(), calls.end(), [&](const Value& c) { return test::is(c, "sibling:0"); });
    EXPECT_NE(calls.end(), solved);
}

TEST(FrontierTests, MultipleSameBlockJumpsGeneratedAndNoSolveForRunTicks) {
    std::vector<Program> calls;
    AnchorFrontier source(
        [&calls](Program& p, OrderedMap<NodeEntry>&) {
            calls.push_back(p);
            return feasible(p);
        },
        std::nullopt, 120);
    const std::vector<Program> programs = source.list();
    ASSERT_FALSE(calls.empty());
    bool hop = false;
    for (const Program& p : calls) hop = hop || local_counts(p).J >= 2;
    EXPECT_TRUE(hop);
    EXPECT_FALSE(programs.empty());
    // Run ticks can construct longer preparations but never dispatch by themselves.
    for (const Program& p : calls) EXPECT_GE(local_counts(p).J, 1);
    for (const Program& p : calls) EXPECT_GE(p.notes.decision_depth.value(), 1);
}

TEST(FrontierTests, ANodeSolvedRecordCarriesWhatTheSolveOptimizedAndTheKeptValue) {
    const Objective objective{Axis::z, ObjectiveSense::minimize, 0.5, std::nullopt};
    const double value = -2.25;
    std::int64_t solved = 0;
    AnchorFrontier source(
        [&](Program& p, OrderedMap<NodeEntry>&) {
            return NodeEvaluation{NodeStatus::feasible, p, std::nullopt, true, NodeSolveObjective{objective, value}};
        },
        std::nullopt, 15, false,
        [&](const Value& event) {
            if (as_text(key(event, "fate")) != "node_solved") return;
            ++solved;
            EXPECT_TRUE(json_eq(codec::encode(objective), key(event, "solvedObjective")));
            EXPECT_EQ(value, number(key(event, "objective")));
        });
    source.list();
    EXPECT_GT(solved, 0);
}

TEST(FrontierTests, EveryPrunedChildNamesTheNodeWhoseExpansionGeneratedIt) {
    std::set<std::string> expanded{dumps(kNull, false, true)};
    AnchorFrontier source(
        [&expanded](Program& p, OrderedMap<NodeEntry>&) {
            expanded.insert(dumps(items(programs({p})).at(0), false, true));
            return feasible(p);
        },
        std::nullopt, 30);
    source.list();
    const Continuation& state = source.state();
    std::vector<Value> rejected;
    for (const FrontierExclusion& x : state.exclusions) {
        const auto* proof = std::get_if<ProgramProof>(&x.proof);
        if (proof && proof->reason == ProofReason::search_policy) rejected.push_back(codec::encode(x));
    }
    // A fixed filter (a first jump by tick 2) rejects children only as they are generated; the root has no decision node.
    EXPECT_EQ(static_cast<std::int64_t>(rejected.size()), state.policy_rejections);
    EXPECT_FALSE(rejected.empty());
    for (const FrontierExclusion& x : state.exclusions) {
        const Value encoded = codec::encode(x);
        EXPECT_TRUE(expanded.count(dumps(get_or_null(fields(encoded), "node"), false, true)))
            << dumps(encoded, false, true);
    }
}

TEST(FrontierTests, RejectedChildPreservesParentAndOtherChildren) {
    std::vector<Value> queried;
    AnchorFrontier source(
        [&queried](Program& p, OrderedMap<NodeEntry>&) {
            queried.push_back(array({items(programs({p})).at(0), parent_of(p)}));
            return evaluation(NodeStatus::oracle_rejected, p);
        },
        std::nullopt, 4);
    const std::vector<Program> emitted = source.list();
    EXPECT_GT(queried.size(), 1u);
    EXPECT_FALSE(emitted.empty()) << "Rejected local-hop child swallowed the direct goal sibling";
}

TEST(FrontierTests, LearnedLatchAndResumeKeepSourceSetupHopsInTheActualSource) {
    std::vector<Program> calls;
    const auto evaluate = [&calls](Program& p, OrderedMap<NodeEntry>&) {
        calls.push_back(p);
        return feasible(p);
    };
    Continuation saved;
    {
        AnchorFrontier source(evaluate);
        const std::optional<Program> first = source.source->next();
        source.source->close();
        ASSERT_TRUE(first.has_value());
        EXPECT_EQ(1, local_counts(*first).J);
        saved = test::saved_and_resumed(source.state());
    }
    AnchorFrontier resumed(evaluate, saved, 120, true);
    // The resumed run's frame holds the latch, which allows setup hops on the source.
    ASSERT_EQ(1u, resumed.run.node_search().frame.hard_latches.count("start→goal"));
    const std::vector<Program> emitted = resumed.list();
    bool hop = false;
    for (const Program& p : emitted) hop = hop || local_counts(p).J >= 2;
    EXPECT_TRUE(hop);
    bool start_hop = false;
    for (const Program& p : calls) start_hop = start_hop || (p.terminal_support == "start" && local_counts(p).J >= 1);
    EXPECT_TRUE(start_hop);
}

TEST(FrontierTests, SuspendedExactChildResumesSameChoiceBeforeSiblings) {
    std::vector<Value> calls;
    AnchorFrontier source([&calls](Program& p, OrderedMap<NodeEntry>&) {
        calls.push_back(items(programs({p})).at(0));
        auto marked = std::make_shared<RepairState>();
        marked->context.emplace();
        marked->context->route.faces.emplace_back().id = "unfinished";
        p.repair_state = marked;
        return evaluation(NodeStatus::suspended, p);
    });
    source.list();
    const Continuation saved = test::saved_and_resumed(source.state());
    ASSERT_TRUE(saved.node_in_flight.has_value());
    EXPECT_EQ("unfinished", saved.node_in_flight->repair_state->context.value().route.faces.at(0).id);
    ASSERT_FALSE(calls.empty());
    std::size_t resumed_calls = 0;
    AnchorFrontier resumed(
        [&calls, &resumed_calls](Program& p, OrderedMap<NodeEntry>&) {
            ++resumed_calls;
            EXPECT_TRUE(json_eq(calls[0], items(programs({p})).at(0)));
            EXPECT_EQ("unfinished", p.repair_state->context.value().route.faces.at(0).id);
            return evaluation(NodeStatus::suspended, p);
        },
        saved);
    resumed.list();
    EXPECT_GE(resumed_calls, 1u);  // the resumed run evaluates the node in flight first
}

// A blip-up names no support of its own; onto the frame's goal it arrives naming the goal, as the program its move
// appended (it keeps the ticks it was appended at).
TEST(FrontierTests, ABlipUpOntoTheGoalArrivesAsTheProgramItsMoveAppended) {
    const Scene s = prepare_scene(test::with_field(key(test::stepping_fixture("blip_up"), "request"), "goalBlock",
                                                   text("higher")));
    const std::string goal = scene_geometry(s).goal_face(s).name;
    Program root = empty_program(s.initial, kVerticalThreshold);
    GenerationContext context;
    context.program = std::make_shared<const Program>(root);
    context.state = boundary_state(root);
    context.cases = std::set<MovementCase>{MovementCase::blip_up};
    context.scene = std::make_shared<const GenerationScene>(s);
    context.any_start = true;
    context.launch = AnchorScene(s).launch_of(root);
    std::optional<MovementChoice> blip_up;
    for (const MovementChoice& c : generate_choices(MovementType::stepping, context))
        if (!c.profile.case_events.empty() && c.profile.case_events.back().movement_case == MovementCase::blip_up &&
            c.profile.case_events.back().face == goal) {
            blip_up = c;
            break;
        }
    ASSERT_TRUE(blip_up.has_value());
    ASSERT_FALSE(blip_up->terminal_support.has_value());
    root.terminal_support = scene_geometry(s).start_face(s).name;
    FrontierRun run(s);
    bool generated = false;  // the generator yields the blip-up once across every call
    run.choices = [&](MovementType, const GenerationContext&) {
        if (generated) return std::vector<MovementChoice>{};
        generated = true;
        return std::vector<MovementChoice>{*blip_up};
    };
    run.evaluate = [](Program&, OrderedMap<NodeEntry>&) -> NodeEvaluation {
        ADD_FAILURE() << "Arrival should use mandatory anchor solve";
        throw std::runtime_error("Arrival should use mandatory anchor solve");
    };
    Generation generation;
    Frontier source = run.frontier(generation, movement_settings(s), {root});
    const std::optional<Program> p = source.next();
    source.close();
    ASSERT_TRUE(p.has_value());
    EXPECT_EQ(blip_up->profile.duration, p->profile.duration);
    EXPECT_EQ(std::optional<std::string>(goal), p->terminal_support);
    EXPECT_EQ(std::optional<std::int64_t>(0), p->parent_ticks);
}

using Names = std::vector<std::string>;

// Marker programs on the flat scene's start, each its own variant row and expanding into nothing, so that only what the
// frontier does with sibling groups runs: which programs it solves and expands, in order.
struct GroupRun {
    FrontierRun run;
    Generation generation;
    Names log;  // "solve a", "expand a"
    std::set<std::string> infeasible;
    std::map<std::string, Names> runner_ups;  // a solve's other top points, by its node
    struct End { double x = 0, z = 0, vx = 0, vz = 0; };
    std::map<std::string, End> ends;  // where a solve ends, by node; without one it is not ranked
    std::map<std::string, Value> ranked;  // the last sibling_ranked event, by node
    std::map<std::string, Value> drops;   // the dropped event, by node
    std::set<std::pair<std::string, std::string>> beats;  // (faster, slower): it can land there at least as fast
    std::map<std::string, std::string> parents;  // decisions' parents, set when the frontier starts
    std::map<std::string, HeldAlternative> reserves;  // held from the start, by key
    int calls = 0, stop_at = 0;  // the program filter's calls, and the one the budget runs out in (0: none)
    std::vector<Program> initial;

    explicit GroupRun(const Scene& scene = test::flat_scene()) : run(scene) {
        run.choices = [](MovementType, const GenerationContext&) { return std::vector<MovementChoice>{}; };
        run.eligible = [this](Program&) {
            if (++calls == stop_at) throw Timeout(Termination::deadline);
            return true;
        };
        run.evaluate = [this](Program& p, OrderedMap<NodeEntry>&) {
            const std::string name = p.notes.decision_node->value();
            log.push_back("solve " + name);
            if (infeasible.count(name)) return evaluation(NodeStatus::oracle_rejected, p);
            NodeEvaluation out = feasible(p);
            out.program = ended(with_row(p, RowPart::repair));  // a solve keeps its repair's rows
            out.input_program = false;
            for (const std::string& other : runner_ups[name]) {
                Program h = with_row(p, RowPart::repair);
                h.notes.decision_node = std::optional<std::string>{other};
                h.notes.alternative_of = name;
                out.siblings.push_back(ended(std::move(h)));
            }
            return out;
        };
        run.record = [this](const Value& event) {
            const Value fate = get_or_null(fields(event), "fate"), node = get_or_null(fields(event), "node");
            if (test::is(fate, "expanded")) log.push_back("expand " + as_text(node));
            if (test::is(fate, "released")) log.push_back("release " + as_text(node));
            if (test::is(fate, "sibling_ranked")) ranked[as_text(node)] = event;
            if (test::is(fate, "dropped")) {
                log.push_back("drop " + as_text(node));
                drops[as_text(node)] = event;
            }
        };
        run.lands = [this](const Program& faster, const Program& slower) {
            return beats.count({faster.notes.decision_node->value(), slower.notes.decision_node->value()}) > 0;
        };
    }

    Program ended(Program p) const {
        const auto end = ends.find(p.notes.decision_node->value());
        if (end == ends.end()) return p;
        p.notes.decision_point = std::vector<double>{end->second.x, end->second.z};
        p.notes.decision_velocity = std::vector<double>{end->second.vx, end->second.vz};
        p.notes.decision_point_tick = p.profile.duration;
        return p;
    }

    Program with_row(Program p, RowPart part) {  // each call's row is its own
        ConstraintRow row{Comparison::greater_equal, ConstraintMode::x, "marker", -1000. - ++rows, 0};
        row.part = part;
        p.profile.position_constraints.push_back(row);
        if (!p.profile.constraint_owners) p.profile.constraint_owners.emplace();
        p.profile.constraint_owners->push_back(0);
        return p;
    }

    // `ticks` run ticks on start; one without any is the start itself, which is not compared with faster landings.
    Program& add(const char* name, const char* sibling, bool solve = true, std::size_t ticks = 0) {
        const std::vector<test::GeneratedMove> runs(ticks, {false, "start"});
        Program p = with_row(ticks ? test::generated(run.scene, runs) : root(run.scene), RowPart::variant);
        p.notes.decision_node = std::optional<std::string>{name};
        p.notes.sibling = sibling;
        p.notes.decision_depth = 1;
        p.notes.decision_point = std::vector<double>{.5, .5};  // its parent's, as a child not solved yet has
        p.notes.decision_velocity = std::vector<double>{0., 0.};
        if (solve) p.notes.needs_node_solve = true;
        return initial.emplace_back(std::move(p));
    }

    // A marker held from the start until the watched nodes died, as a decision's own fallback at `depth` is.
    void reserve(const char* name, const char* watched, std::int64_t depth) {
        add(name, name, false);
        HeldAlternative& fallback = reserves["reserve " + std::string(name)];
        fallback = held({initial.back()}, Watch{named(watched)});
        fallback.depth = depth;
        initial.pop_back();
    }

    // Runs from the saved state when there is one, until an arrival (true) or the frontier's end.
    bool next() {
        const bool resumed = generation.report.has_value();
        if (resumed) {
            const Continuation saved = saved_and_resumed(*generation.continuation());
            generation.report->continuation = saved;
        }
        Frontier frontier = run.frontier(generation, movement_settings(run.scene), initial);
        if (!resumed) {
            Continuation& started = *generation.continuation();
            for (const auto& [node, parent] : parents) (*started.decision_parents)[node] = std::optional<std::string>{parent};
            for (const auto& [key, fallback] : reserves) (*started.alternatives)[key] = fallback;
        }
        const bool arrived = frontier.next().has_value();
        frontier.close();
        if (arrived) log.push_back("arrive");
        return arrived;
    }

    // To the frontier's end, which is built again after every arrival, as a frame's is.
    Termination go() {
        while (next()) {}
        return generation.report->termination;
    }

    Continuation& state() { return *generation.continuation(); }

private:
    int rows = 0;
};

Names node_names(const std::vector<Program>& programs) {
    Names out;
    for (const Program& p : programs) out.push_back(p.notes.decision_node->value());
    return out;
}

// Two siblings a and b around a program of another key, a feasible one with a runner-up, and one that fails.
void two_groups(GroupRun& g) {
    g.add("a", "A");
    g.add("other", "B");
    g.add("b", "A");
    g.add("failed", "A");
    g.runner_ups["a"] = {"a2"};
    g.infeasible = {"failed"};
}

TEST(SiblingGroupTests, SiblingsAreAllSolvedBeforeAnyIsExpanded) {
    // A solve's runner-up is expanded with the group, with no solve of its own.
    GroupRun g;
    two_groups(g);
    EXPECT_EQ(Termination::exhausted, g.go());
    EXPECT_EQ((Names{"solve a", "solve b", "solve failed", "expand a", "expand a2", "expand b", "solve other",
                     "expand other"}),
              g.log);
    EXPECT_FALSE(g.state().group);
}

TEST(SiblingGroupTests, AGroupStoppedAnywhereContinuesAsIfItHadNotBeen) {
    // Ranked: b's runner-up a2 leads, a competes and b is held until both died.
    const auto ranked_groups = [](GroupRun& g) {
        two_groups(g);
        g.run.guide_points = {GuidePoint{0., 1., 0.}, GuidePoint{10., 1., 0.}};
        g.ends = {{"a", {5.}}, {"a2", {5.2}}, {"b", {4.}}};
    };
    GroupRun whole;
    ranked_groups(whole);
    whole.go();
    EXPECT_EQ((Names{"solve a", "solve b", "solve failed", "expand a2", "expand a", "release b", "solve other",
                     "expand other", "expand b"}),
              whole.log);
    ASSERT_GT(whole.calls, 6);
    for (int stop = 1; stop <= whole.calls; ++stop) {
        SCOPED_TRACE(stop);
        GroupRun g;
        ranked_groups(g);
        g.stop_at = stop;
        EXPECT_EQ(Termination::deadline, g.go());
        EXPECT_GT(g.generation.report->remaining_prefixes, 0);
        EXPECT_EQ(Termination::exhausted, g.go());
        EXPECT_EQ(whole.log, g.log);
    }
}

TEST(SiblingGroupTests, AGroupIsEveryWaitingSiblingWhateverItsOrderingButNoTakeoffSearch) {
    // A sibling in a turnaround counts another tick kind in its queue key. A held take-off search is a copy of its
    // decision, sibling key included.
    GroupRun g;
    g.run.priority = [](const Program& p) {
        return PriorityKey{p.profile.duration, 0, p.notes.priority_turnaround.value_or(false) ? 5 : 1, ""};
    };
    g.add("a", "A");
    g.add("turn", "A").notes.priority_turnaround = true;
    g.add("search", "A", false).notes.takeoff_search.emplace();
    g.add("other", "B");
    g.add("b", "A");
    g.stop_at = 1;
    EXPECT_EQ(Termination::deadline, g.go());
    ASSERT_TRUE(g.state().group);
    EXPECT_EQ((Names{"a", "b", "turn"}), node_names(g.state().group->members));
    EXPECT_EQ((Names{"search", "other"}), node_names(waiting(g.state().pending)));
}

TEST(SiblingGroupTests, AnArrivalBetweenTwoExpansionsLeavesTheRestOfTheGroupOpen) {
    // From start's far edge, where a jump at once reaches the goal.
    GroupRun g(prepare_scene(test::replaced(object(test::flat_request()), {"initial", "position", "0"}, real(2.9))));
    // Each sibling jumps onto the goal. A child of a program without ticks holds only its choice's rows, so each choice
    // gets a row of its own, else the second jump would be the first's program again.
    double row = -2000.;
    g.run.choices = [&row](MovementType kind, const GenerationContext& context) {
        std::vector<MovementChoice> kept;
        for (MovementChoice& c : generate_choices(kind, context)) {
            if (c.terminal_support != std::optional<std::string>("goal")) continue;
            c.profile.position_constraints.push_back(
                ConstraintRow{Comparison::greater_equal, ConstraintMode::x, "marker", --row, 1});
            c.profile.constraint_owners.value().push_back(c.profile.duration);
            kept.push_back(std::move(c));
        }
        return kept;
    };
    g.add("a", "A");
    g.add("b", "A");
    ASSERT_TRUE(g.next());
    EXPECT_EQ((Names{"solve a", "solve b", "expand a", "arrive"}), g.log);
    ASSERT_TRUE(g.state().group);
    ASSERT_EQ(1u, g.state().group->kept.size());
    EXPECT_EQ("b", g.state().group->kept[0].program.notes.decision_node->value());
    EXPECT_EQ(Termination::exhausted, g.go());
    EXPECT_EQ((Names{"solve a", "solve b", "expand a", "arrive", "expand b", "arrive"}), g.log);
}

// A guide from start's side to a point far along x: a solve ending at x is 10 - x - vx from it (z and its speed 0).
const std::vector<GuidePoint> kGuideAlongX{GuidePoint{0., 1., 0.}, GuidePoint{10., 1., 0.}};

TEST(SiblingGroupTests, EverySiblingWithinTheGapIsExpandedBestFirstAndTheOthersAreHeldBehindThem) {
    GroupRun g;
    g.run.guide_points = kGuideAlongX;
    g.ends = {{"a", {5.72}}, {"far", {5.69}}, {"b", {6.}}, {"c", {5.9}}, {"d", {5.8}}};
    for (const char* name : {"a", "far", "b", "c", "d"}) g.add(name, "A");
    EXPECT_EQ(Termination::exhausted, g.go());
    // Four within 0.3 of b, no limit on their number. The one 0.31 behind returns once they all died, solved already.
    EXPECT_EQ((Names{"solve a", "solve far", "solve b", "solve c", "solve d", "expand b", "expand c", "expand d",
                     "expand a", "release far", "expand far"}),
              g.log);
    ASSERT_EQ(5u, g.ranked.size());
    for (const auto& [name, event] : g.ranked) {
        EXPECT_NEAR(10. - g.ends.at(name).x, test::number(key(event, "guideDistance")), 1e-12) << name;
        EXPECT_TRUE(test::is(key(event, "guide"), "goal"));
        EXPECT_EQ(name != "far", is_truthy(key(event, "kept"))) << name;
        // Named by its solved program, with the id it was taken under: a later release has only the solved id.
        EXPECT_FALSE(json_eq(key(event, "candidate"), key(event, "source"))) << name;
    }
    // It waits for every one of them, the last in rank too.
    GroupRun live;
    live.run.guide_points = kGuideAlongX;
    live.ends = g.ends;
    for (const char* name : {"a", "far", "b"}) live.add(name, "A");
    live.run.live = [&] { return std::vector<Program>{live.initial.at(0)}; };
    live.go();
    EXPECT_EQ((Names{"solve a", "solve far", "solve b", "expand b", "expand a"}), live.log);
}

TEST(SiblingGroupTests, SiblingsRankByWhereOneFreeTickTakesThem) {
    // Both held at one edge, as walking steps are: the faster one is ahead.
    GroupRun g;
    g.run.guide_points = kGuideAlongX;
    g.ends = {{"slow", {5., 0., .1}}, {"fast", {5., 0., .5}}};
    g.add("slow", "A");
    g.add("fast", "A");
    g.go();
    EXPECT_EQ((Names{"solve slow", "solve fast", "expand fast", "release slow", "expand slow"}), g.log);
}

TEST(SiblingGroupTests, OfSiblingsThatEndAlikeTheFirstIsExpandedAndTheOthersAreHeld) {
    // Two overlapping rectangles solved to one point, a runner-up included, within the solver's precision.
    GroupRun g;
    g.run.guide_points = kGuideAlongX;
    g.ends = {{"a", {5., 0., .1, .1}}, {"b", {5. - 9e-4, 9e-4, .1 - 9e-4, .1 + 9e-4}}, {"b2", {5., 0., .1, .1}}};
    g.runner_ups["b"] = {"b2"};
    g.add("a", "A");
    g.add("b", "A");
    g.go();
    // The held ones can still allow a path a's rows do not, so they come back once a died, and one of them stands for
    // both again.
    EXPECT_EQ((Names{"solve a", "solve b", "expand a", "release b", "release b2", "expand b2", "release b",
                     "expand b"}),
              g.log);
    // The same score at different points, or one point at different speeds, is no duplicate.
    for (const GroupRun::End& other : {GroupRun::End{5., .1, .1, -.1}, GroupRun::End{5. - 2e-3, 0., .1 + 2e-3, 0.},
                                       GroupRun::End{5., 0., .1 - 2e-3, 0.}, GroupRun::End{5., 0., .1, 2e-3}}) {
        GroupRun apart;
        apart.run.guide_points = kGuideAlongX;
        apart.ends = {{"a", {5., 0., .1, 0.}}, {"b", other}};
        apart.add("a", "A");
        apart.add("b", "A");
        apart.go();
        ASSERT_EQ(4u, apart.log.size());  // no release
        EXPECT_EQ((std::set<std::string>{"expand a", "expand b"}),
                  (std::set<std::string>{apart.log[2], apart.log[3]}));  // in either order: the scores tie
        EXPECT_TRUE(is_null(get_or_null(fields(apart.ranked.at("b")), "sameEnd")));
    }
}

TEST(SiblingGroupTests, AHeldSiblingReturnsAfterTheExpandedOnesFallbacksAndBeforeItsDecisions) {
    // k is expanded and h held, both under P. P's fallback waits for h; k's own comes back before h, though its queue
    // key is later.
    const auto fallbacks = [](GroupRun& g) {
        g.run.guide_points = kGuideAlongX;
        g.run.priority = [](const Program& p) {
            return PriorityKey{p.profile.duration, 0, p.notes.priority_turnaround.value_or(false) ? 5 : 1, ""};
        };
        g.ends = {{"k", {6.}}, {"h", {5.}}};
        g.parents = {{"k", "P"}, {"h", "P"}, {"of k", "k"}, {"of P", "P"}};
        g.add("k", "A");
        g.add("h", "A");
        g.reserve("of k", "k", 1);
        g.reserves.at("reserve of k").programs[0].notes.priority_turnaround = true;
        g.reserve("of P", "P", 0);
    };
    GroupRun g;
    fallbacks(g);
    g.go();
    EXPECT_EQ((Names{"solve k", "solve h", "expand k", "release of k", "expand of k", "release h", "expand h",
                     "release of P", "expand of P"}),
              g.log);
    // Nothing returns while the frame still works on something below k.
    GroupRun live;
    fallbacks(live);
    live.run.live = [&] { return std::vector<Program>{live.initial.at(0)}; };
    live.go();
    EXPECT_EQ((Names{"solve k", "solve h", "expand k"}), live.log);
    // An arrival below k was validated: h never returns, and neither do the fallbacks of k and P.
    live.run.live = nullptr;
    for (const char* node : {"k", "P", kFrameStart}) live.state().succeeded_nodes->push_back(node);
    live.state().exhausted = false;
    live.go();
    EXPECT_EQ((Names{"solve k", "solve h", "expand k"}), live.log);
}

TEST(SiblingGroupTests, AHeldSiblingWithMoreMovesStillReturnsAfterTheExpandedOnesFallbacks) {
    // h's decision Q is one move deeper than k's P: its run-up crossed onto the next face where k's ran on. k's own
    // fallback, with a later queue key, still comes back before h, and h before the fallbacks of both decisions.
    GroupRun g;
    g.run.guide_points = kGuideAlongX;
    g.run.priority = [](const Program& p) {
        return PriorityKey{p.profile.duration, 0, p.notes.priority_turnaround.value_or(false) ? 5 : 1, ""};
    };
    g.ends = {{"k", {6.}}, {"h", {5.}}};
    g.parents = {{"k", "P"}, {"h", "Q"}, {"of k", "k"}, {"of Q", "Q"}};
    g.add("k", "A");
    g.add("h", "A").notes.decision_depth = 2;
    g.reserve("of k", "k", 1);
    g.reserves.at("reserve of k").programs[0].notes.priority_turnaround = true;
    g.reserve("of Q", "Q", 1);
    g.go();
    EXPECT_EQ((Names{"solve k", "solve h", "expand k", "release of k", "expand of k", "release h", "expand h",
                     "release of Q", "expand of Q"}),
              g.log);
}

TEST(SiblingGroupTests, ADecisionWhoseSiblingIsHeldBehindAnothersDoesNotWaitForItAfterAnArrival) {
    GroupRun g;
    g.run.guide_points = kGuideAlongX;
    g.ends = {{"k", {6.}}, {"h", {5.}}};
    g.parents = {{"k", "A"}, {"h", "B"}, {"of B", "B"}};
    g.add("k", "group");
    g.add("h", "group");
    g.reserve("of B", "B", 0);
    g.run.live = [&] { return std::vector<Program>{g.initial.at(0)}; };  // the frame still scores an arrival below k
    g.go();
    EXPECT_EQ((Names{"solve k", "solve h", "expand k"}), g.log);
    g.run.live = nullptr;
    for (const char* node : {"k", "A", kFrameStart}) g.state().succeeded_nodes->push_back(node);
    g.go();
    EXPECT_EQ((Names{"solve k", "solve h", "expand k", "release of B", "expand of B"}), g.log);
}

// A guide plan start, turn, goal whose anchor `turn` (an edge x 4 to 6 at z 0) turns players back: from x 3 on they are
// inside its turn and head for the goal behind them.
GuidePlan turning_guides() {
    GuidePlan out;
    out.anchors = {"start", "turn", "goal"};
    out.points = {GuidePoint{0., 1., 0.}, GuidePoint{4., 1., 0.}, GuidePoint{-5., 1., 0.}};
    out.sets = {{{0., 1., 0., 0., 1., 0.}}, {{4., 1., 0., 6., 1., 0.}}, {{-5., 1., 0., -5., 1., 0.}}};
    GuideTurn turn;
    turn.index = 1;
    turn.anchor = "turn";
    turn.id = "turn";
    turn.normal = {1., 0.};
    turn.offset = 3.3;
    turn.margin = .3;
    turn.spans = {0, 1};
    out.turns = {turn};
    return out;
}

TEST(SiblingGroupTests, SiblingsAreRankedOnlyWithThoseThatHaveTheirGuide) {
    // b, c and c2 are inside the turn, their guide the goal, and a and a2 are not there yet. Each of the two is ranked
    // apart: a is expanded beside b and c, and a2, 0.9 behind a, and c2, 0.8 behind c, are held.
    const auto group = [](GroupRun& g) {
        g.run.guides = turning_guides();
        g.ends = {{"a", {2.9}}, {"b", {3.2}}, {"c", {3.1}}, {"a2", {2.}}, {"c2", {3.9}}};
        for (const char* name : {"a", "b", "c", "a2", "c2"}) g.add(name, "A");
    };
    GroupRun g;
    group(g);
    g.go();
    EXPECT_EQ((Names{"solve a", "solve b", "solve c", "solve a2", "solve c2", "expand c", "expand b", "expand a",
                     "release c2", "release a2", "expand c2", "expand a2"}),
              g.log);
    for (const auto& [name, guide] : {std::pair{"a", "turn"}, {"a2", "turn"}, {"b", "goal"}, {"c", "goal"}, {"c2", "goal"}})
        EXPECT_TRUE(test::is(key(g.ranked.at(name), "guide"), guide)) << name;
    // Each waits for the expanded ones with its own guide alone: a2 comes back while c still has work, c2 does not.
    GroupRun live;
    group(live);
    live.run.live = [&] { return std::vector<Program>{live.initial.at(2)}; };
    live.go();
    EXPECT_EQ((Names{"solve a", "solve b", "solve c", "solve a2", "solve c2", "expand c", "expand b", "expand a",
                     "release a2", "expand a2"}),
              live.log);
}

TEST(SiblingGroupTests, TheGuideDistanceIsToTheNearestPartOfTheSet) {
    FrontierRun run(test::flat_scene());
    run.guides = turning_guides();
    const auto at = [&](double x, double z, double vx, double vz) {
        Program p = root(run.scene);
        p.notes.decision_point = std::vector<double>{x, z};
        p.notes.decision_velocity = std::vector<double>{vx, vz};
        const GuideDistance d = guide_distance(run.node_search(), p);
        return std::tuple(d.index, d.face, d.blocks);
    };
    const auto turn = [](double blocks) { return std::tuple(std::int64_t{1}, std::string("turn"), blocks); };
    EXPECT_EQ(turn(std::hypot(1.5, 3.)), at(2., 4., .5, -1.));  // to the edge's end
    // Which guide it is, is judged at the solved position (x 2.9, outside the turn), not at the free tick (x 5, inside
    // it), which faces the middle of the edge.
    EXPECT_EQ(turn(4.), at(2.9, 4., 2.1, 0.));
    EXPECT_EQ(std::tuple(std::int64_t{2}, std::string("goal"), 8.), at(3.1, 0., -.1, 0.));
    run.guides->points.resize(1);  // no guide left
    EXPECT_THROW(at(2., 4., 0., 0.), std::invalid_argument);
}

TEST(BeatenLandingTests, ALandingAFasterOneBeatsIsDropped) {
    GroupRun g;
    g.run.guide_points = kGuideAlongX;
    g.ends = {{"fast", {5.}}, {"tied", {5.}}, {"slow", {5.}}, {"free", {6.}}};
    g.beats = {{"fast", "tied"}, {"fast", "slow"}, {"slow", "free"}};
    g.add("fast", "A", true, 1);
    g.add("tied", "B", true, 1);  // as many ticks: not compared
    g.add("slow", "C", true, 3);
    g.add("free", "D", true, 4);  // only a dropped one could beat it
    g.reserve("of slow", "slow", 1);
    EXPECT_EQ(Termination::exhausted, g.go());
    EXPECT_EQ((Names{"solve fast", "expand fast", "solve tied", "expand tied", "solve slow", "drop slow",
                     "drop of slow", "solve free", "expand free"}),
              g.log);
    EXPECT_EQ(3u, g.run.landings.size());
    EXPECT_TRUE(json_eq(json(R"({"frame": 0, "node": "fast"})"), key(g.drops.at("slow"), "beatenBy")));
    EXPECT_TRUE(test::is(key(g.drops.at("of slow"), "waitedOn"), "slow"));
    EXPECT_TRUE(g.ranked.empty());
}

TEST(BeatenLandingTests, WhatWouldBeHeldGoesWithABeatenSibling) {
    // Of the group, a and b compete, twin ends like a and far is behind: both would be held behind a and b.
    const auto group = [](GroupRun& g) {
        g.run.guide_points = kGuideAlongX;
        g.ends = {{"fast", {5.}}, {"a", {6.}}, {"b", {5.9}}, {"twin", {6.}}, {"far", {5.}}, {"later", {5.}}};
        g.parents = {{"a", "P"}, {"b", "P"}, {"twin", "P"}, {"far", "P"}, {"of P", "P"}};
        g.add("fast", "F", true, 1);
        for (const char* name : {"a", "b", "twin", "far"}) g.add(name, "A", true, 2);
        g.add("later", "L", true, 3);
        g.reserve("of P", "P", 0);
    };
    GroupRun none;
    group(none);
    none.go();
    EXPECT_EQ((Names{"solve fast", "expand fast", "solve a", "solve b", "solve twin", "solve far", "expand a", "expand b",
                     "release twin", "release far", "expand twin", "release far", "expand far", "release of P",
                     "expand of P", "solve later", "expand later"}),
              none.log);
    GroupRun one;
    group(one);
    one.beats = {{"fast", "a"}};
    one.go();
    EXPECT_EQ((Names{"solve fast", "expand fast", "solve a", "solve b", "solve twin", "solve far", "drop a", "drop twin",
                     "drop far", "expand b", "release of P", "expand of P", "solve later", "expand later"}),
              one.log);
    EXPECT_FALSE(is_truthy(key(one.ranked.at("a"), "kept")));
    EXPECT_TRUE(is_truthy(key(one.ranked.at("b"), "kept")));
    EXPECT_TRUE(test::is(key(one.drops.at("far"), "waitedOn"), "a"));
    // With every competitive one beaten the group closes and the search goes on. The decision before was not dropped, so
    // what waits on it comes back.
    GroupRun both;
    group(both);
    both.beats = {{"fast", "a"}, {"fast", "b"}};
    both.go();
    EXPECT_EQ((Names{"solve fast", "expand fast", "solve a", "solve b", "solve twin", "solve far", "drop a", "drop b",
                     "drop twin", "drop far", "release of P", "expand of P", "solve later", "expand later"}),
              both.log);
}

TEST(BeatenLandingTests, ABeatenSiblingTakesNoneWithAnotherGuide) {
    // a is not in the turn yet, and is beaten: a2 waited behind it. c2 waits behind c, inside the turn.
    GroupRun g;
    g.run.guides = turning_guides();
    g.ends = {{"fast", {2.9}}, {"a", {2.9}}, {"a2", {2.}}, {"c", {3.1}}, {"c2", {3.9}}};
    g.beats = {{"fast", "a"}};
    g.add("fast", "F", true, 1);
    for (const char* name : {"a", "a2", "c", "c2"}) g.add(name, "A", true, 2);
    g.go();
    EXPECT_EQ((Names{"solve fast", "expand fast", "solve a", "solve a2", "solve c", "solve c2", "drop a", "drop a2",
                     "expand c", "release c2", "expand c2"}),
              g.log);
}

TEST(BeatenLandingTests, ALandingIsComparedWithThoseOfEveryFrame) {
    GroupRun g;
    g.run.guide_points = kGuideAlongX;
    g.ends = {{"slow", {5.}}};
    g.beats = {{"other frame's", "slow"}, {"other frame's", "arrival"}};
    Program faster = g.add("other frame's", "A", true, 1);
    g.initial.clear();
    faster.notes.decision_point_tick = 1;
    SolvedLanding landing = solved_landing(g.run.node_search(), faster).value();
    landing.frame = 7;
    g.run.landings = {landing};
    // The arrival a frame starts from was compared in the frame before, but later ones are compared with it.
    Program& arrival = g.add("arrival", "S", false, 2);
    arrival.notes.decision_point_tick = 2;
    arrival.notes.decision_point_source = "validated_anchor";
    g.add("slow", "B", true, 3);
    g.go();
    EXPECT_EQ((Names{"expand arrival", "solve slow", "drop slow"}), g.log);
    EXPECT_TRUE(json_eq(json(R"({"frame": 7, "node": "other frame's"})"), key(g.drops.at("slow"), "beatenBy")));
    ASSERT_EQ(2u, g.run.landings.size());
    EXPECT_EQ("arrival", g.run.landings[1].node);
}

TEST(BeatenLandingTests, AStoppedSearchDropsTheSameLandings) {
    const auto group = [](GroupRun& g) {
        g.run.guide_points = kGuideAlongX;
        g.ends = {{"fast", {5.}}, {"a", {6.}}, {"b", {5.9}}, {"far", {5.}}};
        g.beats = {{"fast", "a"}};
        g.add("fast", "F", true, 1);
        for (const char* name : {"a", "b", "far"}) g.add(name, "A", true, 2);
    };
    GroupRun whole;
    group(whole);
    whole.go();
    ASSERT_GT(whole.calls, 4);
    for (int stop = 1; stop <= whole.calls; ++stop) {
        SCOPED_TRACE(stop);
        GroupRun g;
        group(g);
        g.stop_at = stop;
        EXPECT_EQ(Termination::deadline, g.go());
        EXPECT_EQ(Termination::exhausted, g.go());
        EXPECT_EQ(whole.log, g.log);
    }
}

TEST(SiblingGroupTests, AProgramWithoutANodeSolveIsExpandedUnsolved) {  // a run tick at a turnaround
    GroupRun g;
    g.add("run", "A", false);
    g.add("run2", "A", false);
    g.go();
    EXPECT_EQ((Names{"expand run", "expand run2"}), g.log);
}

// The side a step or slab boost enters by, from its last keep-outside row (nullopt: none).
std::optional<std::string> side(const Program& p) {
    const ConstraintRow* last = nullptr;
    for (const ConstraintRow& r : p.profile.position_constraints)
        if (r.name == std::string("case:outside")) last = &r;
    if (!last) return std::nullopt;
    return std::string(codec::enum_name(last->mode)) + (last->cmp == Comparison::less_equal ? "-" : "+");
}

// SideVariantFrontierTests.held: the sides of the held side alternatives not yet restored, sorted.
Value held_sides(const Continuation& state) {
    std::vector<std::string> out;
    for (const auto& [node, h] : state.alternatives.value().items)
        if (h.behind && !h.next)
            out.emplace_back(codec::enum_name(h.programs.at(0).notes.side_variant.value().crossings.at(0).side));
    std::sort(out.begin(), out.end());
    Array list;
    for (const std::string& s : out) list.push_back(text(s));
    return array(list);
}

Value sorted_texts(const Array& values) {  // string values, sorted
    std::vector<std::string> out;
    for (const Value& v : values) out.push_back(as_text(v));
    std::sort(out.begin(), out.end());
    Array list;
    for (const std::string& s : out) list.push_back(text(s));
    return array(list);
}

Value slice(const Array& values, std::size_t from, std::size_t to) {  // values[from:to]
    from = std::min(from, values.size());
    to = std::min(to, values.size());
    return array(Array(values.begin() + static_cast<std::ptrdiff_t>(from), values.begin() + static_cast<std::ptrdiff_t>(std::max(from, to))));
}

enum class Live { none, forwards, alternatives };  // which held programs stay live

struct SideOptions {  // side_frontier's arguments
    std::string name;
    std::map<std::string, std::string> outcomes;
    MovementCase movement_case = MovementCase::slab_boost;
    Live live = Live::none;
    std::function<Value(const Program&)> screen;
    std::optional<std::string> drop;
    std::optional<Continuation> continuation;
    bool alternative = false;
    std::int64_t expansions = 100;  // the run stops after this many
};

struct SideRun {
    Array log;
    Continuation state;
    std::vector<Program> emitted;
    int expanded_alternatives = 0;
    std::optional<std::size_t> solved_before_expansion;  // the solves before the first solved program was expanded
    Termination termination = Termination::running;
};

// The fixture's request with the decision start state moved: from the fixture's own start the real gate drops the
// one-tick children, so no side is generated there.
Value moved_request(const std::string& name, const Value& request) {
    if (name == "corridor-long") return test::replaced(request, {"initial", "position", "2"}, real(3.2));
    if (name == "two-forward-plus-side")
        return test::replaced(test::replaced(request, {"initial", "position", "0"}, real(.5)), {"initial", "position", "2"},
                              real(3.3));
    if (name == "forward-goal") return test::replaced(request, {"initial", "position", "2"}, real(3.4));
    return request;
}

// The root decision is the null-gate one-tick non-jump child on the start block with the start as its decision point,
// and only its step (one tick) or slab boost (two ticks, landing on its top) children are kept. expansion_context's forward comes from a guide leg along
// the fixture's leg (its moves, margin .3); `keep` is the NodeSearch screen when a child is proposed and `eligible` when
// taken.
SideRun side_frontier(const SideOptions& o) {
    const Value raw = test::fixture("movement/side-variants/" + o.name + ".json");
    const Scene s = prepare_scene(moved_request(o.name, key(raw, "request")));
    const std::string start_block = s.start_block;
    Object start_value = fields(to_value(empty_program(s.initial, kVerticalThreshold)));
    put(start_value, "terminalSupport", text(start_block));
    const Program start = program_from_value(object(start_value));
    GenerationContext context;
    context.program = std::make_shared<const Program>(start);
    context.state = boundary_state(start);
    context.scene = std::make_shared<const GenerationScene>(s);
    context.any_start = true;
    context.launch = AnchorScene(s).launch_of(start);
    std::optional<Program> root;
    // The run tick that stays in a rectangle holding the start point (a run may also cross into one meeting it).
    const auto stays = [&](const Program& child) {
        const Region r = contact_rectangle(child.profile.position_constraints, child.profile.case_events,
                                           child.profile.contact_events.back())
                             .value();
        const double x = s.initial.position[0], z = s.initial.position[2];
        return r[0] <= x && x <= r[2] && r[1] <= z && z <= r[3];
    };
    for (const MovementChoice& choice : generate_choices(MovementType::normal, context)) {
        if (choice.profile.duration != 1 || std::find(choice.profile.jump.begin(), choice.profile.jump.end(), true) != choice.profile.jump.end())
            continue;
        std::optional<Program> child = append_choice(start, choice);
        if (child && child->terminal_support == start_block && stays(*child)) {
            root = std::move(child);
            break;
        }
    }
    if (!root) throw std::runtime_error("no one-tick root child");
    const Array position = items(key(to_value(s.initial), "position"));
    Object root_value = fields(to_value(*root));
    put(root_value, "decisionPoint", array({position.at(0), position.at(2)}));
    std::map<std::string, int> taken;
    const auto keep = [&o, &taken](const Program& p) {
        std::vector<MovementCase> cases;
        for (const CaseEvent& e : p.profile.case_events) cases.push_back(e.movement_case);
        const std::int64_t ticks = o.movement_case == MovementCase::slab_boost ? 2 : 1;
        const bool ok = (p.profile.duration == 1 && cases.empty()) ||
                        (p.profile.duration == 1 + ticks && cases == std::vector<MovementCase>{o.movement_case});
        if (ok && o.drop && side(p) == o.drop) {
            // Accepted when generated, dropped when taken from the queue.
            return ++taken[*o.drop] == 1;
        }
        return ok;
    };
    SideRun out;
    std::vector<Program> forwards, alternatives;
    FrontierRun run(s);
    // The fixtures' held sides lie out of the take-off's reach (one tick from the start), which generation's row check
    // drops; these tests are about how the frontier holds and promotes sides, so the step's own reach query (labelled
    // by its case) is allowed and every other query is the real gate's.
    run.gate.answer_query = [&o](const GateLabel& label, bool) -> std::optional<ReachVerdict> {
        if (label.role == codec::enum_name(o.movement_case)) return ReachVerdict{};
        return std::nullopt;
    };
    run.screen = [&o, &keep](Program& p) -> Value {
        if (o.screen) {
            Value proof = o.screen(p);
            if (!is_null(proof)) return proof;
        }
        return keep(p) ? Value{nullptr} : object({{"reason", text("search_policy")}});
    };
    run.eligible = [&keep](Program& p) { return keep(p); };
    run.evaluate = [&](Program& p, OrderedMap<NodeEntry>&) {
        EXPECT_FALSE(p.notes.alternative_of);  // a solve's runner-ups are solved already
        const Value tag_side =
            p.notes.side_variant ? codec::encode(p.notes.side_variant->crossings.at(0).side) : kNull;
        // An untagged side is a backward variant (O10), restored after the decision's sides.
        const Value logged = !is_null(tag_side) || !side(p) ? tag_side : text("backward " + *side(p));
        out.log.push_back(logged);
        // The evaluated program comes back without its tag, as branch_program returns it.
        Program program = p;
        program.notes.side_variant.reset();
        std::string status = "slack";
        if (!is_null(tag_side))
            if (auto found = o.outcomes.find(as_text(tag_side)); found != o.outcomes.end()) status = found->second;
        const std::optional<SideVariant>& tag = p.notes.side_variant;
        const bool forward = tag && tag->forward;
        if (forward) {
            // The tag carries the forward's own keep-outside row, shifted onto the child's take-off.
            const ConstraintRow& row = tag->crossings.at(0).row;
            bool found = false;
            for (const ConstraintRow& r : p.profile.position_constraints)
                found = found || (r.t1 == 1 && json_eq(to_value(row), to_value(r)));
            EXPECT_TRUE(found) << dumps(to_value(row), false, true);
            forwards.push_back(program);
        }
        auto side_of = [](const std::string& s) { return s == "tight" ? SideOutcome::tight : SideOutcome::slack; };
        auto node_of = [](const std::string& s) {
            return s == "oracle_rejected" ? NodeStatus::oracle_rejected : NodeStatus::exhausted;
        };
        if (status != "slack" && status != "tight")
            return NodeEvaluation{node_of(status), program, std::nullopt, false, std::nullopt};
        NodeEvaluation result{NodeStatus::feasible, program, std::nullopt, false, std::nullopt};
        if (o.alternative && forward) {
            const std::string node = **p.notes.decision_node;
            Program h = program;
            h.notes.decision_node =
                std::optional<std::string>{digest(array({text(node), text("alternative"), integer_value(0)}))};
            h.notes.alternative_of = node;
            h.notes.needs_node_solve = true;
            alternatives.push_back(h);
            result.siblings.push_back(std::move(h));
        }
        if (forward) result.side_outcome = side_of(status);
        return result;
    };
    run.live = [&o, &forwards, &alternatives] {
        if (o.live == Live::alternatives) return alternatives;
        if (o.live == Live::forwards) return forwards;
        return std::vector<Program>{};
    };
    const Array& leg = items(key(key(raw, "sideVariant"), "leg"));
    const double x = number(position.at(0)), y = number(position.at(1)), z = number(position.at(2));
    run.guide_points = {GuidePoint{x, y, z},
                        GuidePoint{x + number(leg.at(0)), y, z + number(leg.at(1))}};
    run.policy_context = DecisionPolicy{};
    run.seconds = 20;
    run.record = [&](const Value& event) {
        if (!test::is(get_or_null(fields(event), "fate"), "expanded")) return;
        const Value node = get_or_null(fields(event), "node");
        for (const Program& h : alternatives)
            if (test::is(node, h.notes.decision_node->value().c_str())) ++out.expanded_alternatives;
        if (!is_null(node) && !out.solved_before_expansion) out.solved_before_expansion = out.log.size();
    };
    run.expansions = o.expansions;
    const MovementSettings cfg = movement_settings(s);
    Generation generation;
    if (o.continuation) generation.report.emplace().continuation = *o.continuation;
    Frontier source = run.frontier(generation, cfg, {program_from_value(object(root_value))});
    while (std::optional<Program> p = source.next()) out.emitted.push_back(*p);
    source.close();
    out.state = generation.report.value().continuation;
    out.termination = generation.report.value().termination;
    return out;
}

SideOptions corridor_long() {
    SideOptions o;
    o.name = "corridor-long";
    return o;
}

TEST(SideVariantFrontierTests, ASlackForwardHoldsItsSidesUntilItsBranchDies) {
    // corridor-long: the decision point faces the target's Z- side; X- and X+ only gain distance.
    SideOptions o = corridor_long();
    o.live = Live::forwards;
    SideRun r = side_frontier(o);
    EXPECT_TRUE(json_eq(json(R"([["Z-"], ["X+", "X-"]])"), array({array(r.log), held_sides(r.state)})));
    ASSERT_TRUE(r.state.side_variants.has_value());
    std::map<std::string, Value> record;
    for (const SideVariantRecord& v : *r.state.side_variants)
        record[std::string(codec::enum_name(v.crossings.at(0).side))] = codec::encode(v);
    Array names;
    for (const auto& [name, v] : record) names.push_back(text(name));
    EXPECT_TRUE(json_eq(json(R"(["X+", "X-"])"), array(names)));
    ASSERT_TRUE(record.count("X-"));
    const Value minus = record.at("X-");
    const Value forwards = key(minus, "forwards");
    ASSERT_EQ(1u, items(forwards).size());  // (forward, its crossings' sides), = ...
    const Value pair = items(forwards).at(0);
    ASSERT_EQ(2u, items(pair).size());
    const Value forward = items(pair).at(0), forward_sides = items(pair).at(1);
    const Value crossing = items(key(minus, "crossings")).at(0);
    EXPECT_TRUE(json_eq(array({json(R"(["Z-"])"), object({{as_text(forward), text("slack")}}), text("slab_boost"),
                               text("target")}),
                        array({forward_sides, key(minus, "outcomes"), key(crossing, "case"), key(crossing, "face")})));
    // Once the forward's branch died, both are restored, then the decision's backward Z+ side (O10).
    r = side_frontier(corridor_long());
    ASSERT_FALSE(r.log.empty());
    EXPECT_TRUE(json_eq(json(R"(["Z-", ["X+", "X-"], "backward Z+", []])"),
                      array({r.log.at(0), sorted_texts(items(slice(r.log, 1, r.log.size() - 1))), r.log.back(),
                             held_sides(r.state)})));
    ASSERT_TRUE(r.state.side_reserves.has_value());
    EXPECT_TRUE(r.state.side_reserves->empty());
}

TEST(SideVariantFrontierTests, ATightFailedOrDroppedForwardPromotesItsSides) {
    for (const char* outcome : {"tight", "oracle_rejected", "exhausted"}) {
        SCOPED_TRACE(outcome);
        SideOptions o = corridor_long();
        o.outcomes = {{"Z-", outcome}};
        o.live = Live::forwards;
        const SideRun r = side_frontier(o);
        ASSERT_FALSE(r.log.empty());
        EXPECT_TRUE(json_eq(json(R"(["Z-", ["X+", "X-"], []])"),
                          array({r.log.at(0), sorted_texts(items(slice(r.log, 1, r.log.size()))), held_sides(r.state)})));
        EXPECT_EQ(std::optional<std::size_t>(3), r.solved_before_expansion);  // the sides join the forward's group
        // The live forward keeps the decision alive, so its backward Z+ side (O12) stays held. (No blip enters across
        // Z+: it would land on the corridor beyond the target's Z+ side, past the corridor's end.)
        std::size_t held_backward = 0;
        for (const auto& [_, h] : r.state.alternatives.value().items)
            held_backward += h.backward.value_or(false) && h.next == 0;
        EXPECT_EQ(1u, held_backward);
        std::set<SideOutcome> outcomes;
        for (const SideVariantRecord& v : r.state.side_variants.value())
            for (const auto& [node, o2] : v.outcomes.value().items) outcomes.insert(o2);
        EXPECT_EQ((std::set<SideOutcome>{std::string(outcome) == "tight" ? SideOutcome::tight : SideOutcome::failed}),
                  outcomes);
    }
    // Dropped by the search policy when taken from the queue: never solved, it failed.
    SideOptions o = corridor_long();
    o.drop = "Z-";
    o.live = Live::forwards;
    EXPECT_TRUE(json_eq(json(R"(["X+", "X-", "backward Z+"])"), sorted_texts(side_frontier(o).log)));
}

TEST(SideVariantFrontierTests, AHeldSideWaitsForTheForwardNodeAlternatives) {
    // The forward's node sibling sits beside it under the decision, not below it. It is expanded with the forward's
    // group, with no check of its own.
    SideOptions o = corridor_long();
    o.alternative = true;
    o.live = Live::alternatives;
    SideRun r = side_frontier(o);
    EXPECT_TRUE(json_eq(json(R"([["Z-"], ["X+", "X-"]])"), array({array(r.log), held_sides(r.state)})));
    EXPECT_EQ(1, r.expanded_alternatives);
    o.live = Live::none;
    r = side_frontier(o);
    EXPECT_TRUE(json_eq(json(R"(["Z-", ["X+", "X-"], "backward Z+"])"),
                      array({r.log.at(0), sorted_texts(items(slice(r.log, 1, r.log.size() - 1))), r.log.back()})));
}

TEST(SideVariantFrontierTests, ABackwardSideIsScreenedOnlyWhenTakenAndDiesIfItFails) {
    // corridor-long: the Z+ slab boost is backward (O12, opposite the faced Z- side). It is held unscreened, comes back
    // once the decision's other moves died, and is screened once, when taken; failing that screen, it never reaches a
    // node solve.
    SideOptions o = corridor_long();
    int screens = 0;
    o.screen = [&screens](const Program& p) -> Value {
        if (side(p) != std::optional<std::string>("Z+") || p.profile.duration != 3) return Value{nullptr};
        ++screens;
        return json(R"({"reason": "no_program"})");
    };
    const SideRun r = side_frontier(o);
    EXPECT_EQ(1, screens);
    EXPECT_TRUE(json_eq(json(R"(["Z-", ["X+", "X-"]])"),
                        array({r.log.at(0), sorted_texts(items(slice(r.log, 1, r.log.size())))})));
    std::size_t restored = 0;
    for (const auto& [_, h] : r.state.alternatives.value().items)
        restored += h.backward.value_or(false) && h.next == 1;
    EXPECT_EQ(1u, restored);
}

TEST(SideVariantFrontierTests, TwoForwardsMakeTheOtherSidesBackward) {
    // two-forward-plus-side: the decision point is outside the target's X- and Z- sides, so X+ and Z+ are backward
    // (O12): no forward outcome releases them; they come back only once the decision is exhausted.
    SideOptions o;
    o.name = "two-forward-plus-side";
    o.outcomes = {{"Z-", "tight"}};
    o.live = Live::forwards;
    SideRun r = side_frontier(o);
    EXPECT_TRUE(json_eq(json(R"([["X-", "Z-"], []])"), array({sorted_texts(r.log), held_sides(r.state)})));
    o.outcomes = {{"X-", "tight"}, {"Z-", "exhausted"}};
    o.live = Live::none;
    r = side_frontier(o);
    EXPECT_TRUE(json_eq(json(R"(["X-", "Z-", "backward X+", "backward Z+"])"), sorted_texts(r.log)));
}

TEST(SideVariantFrontierTests, AHeldSideSurvivesAResumeAndNeverRestoresBelowASuccess) {
    SideOptions o = corridor_long();
    o.live = Live::forwards;
    const SideRun first = side_frontier(o);
    Continuation saved = test::saved_and_resumed(first.state);
    SideOptions again = corridor_long();
    again.continuation = saved;
    EXPECT_TRUE(json_eq(json(R"(["X+", "X-", "backward Z+"])"), sorted_texts(side_frontier(again).log)));
    std::set<std::string> nodes;
    for (const SideVariantRecord& v : saved.side_variants.value())
        for (const SideForward& f : v.forwards) nodes.insert(std::get<0>(f).value());
    ASSERT_EQ(1u, nodes.size());  // forward, = {...}
    ASSERT_TRUE(saved.succeeded_nodes.has_value());
    // As the search records an arrival: its node and every ancestor, here the frame's start.
    saved.succeeded_nodes->push_back(*nodes.begin());
    saved.succeeded_nodes->push_back(kFrameStart);
    again.continuation = saved;
    const SideRun r = side_frontier(again);
    EXPECT_TRUE(json_eq(json(R"([[], ["X+", "X-"]])"), array({array(r.log), held_sides(r.state)})));
}

TEST(SideVariantFrontierTests, ASideHeldMidExpansionSurvivesAResume) {
    bool stopped = false;
    const auto interrupt = [&stopped](const Program& p) -> Value {
        // The X sides of the slab boost are generated before its Z- forward: stop the expansion there once.
        if (side(p) == std::optional<std::string>("Z-")) {
            if (p.profile.case_events.empty()) throw std::out_of_range("empty list");
            if (p.profile.case_events.back().movement_case == MovementCase::slab_boost && !stopped) {
                stopped = true;
                throw Timeout(Termination::deadline);
            }
        }
        return Value{nullptr};
    };
    SideOptions o = corridor_long();
    o.screen = interrupt;
    o.live = Live::forwards;
    SideRun r = side_frontier(o);
    ASSERT_TRUE(stopped);  // the screen interrupted the expansion
    EXPECT_EQ(Termination::deadline, r.termination);
    EXPECT_TRUE(json_eq(json("[]"), array(r.log)));
    // The stepping batch commits nothing when its screen throws, so the expansion stays at the stepping type with no sides.
    ASSERT_TRUE(r.state.expansion.has_value());
    EXPECT_EQ(1, r.state.expansion->kind);
    EXPECT_FALSE(r.state.expansion->sides.has_value());
    o.continuation = test::saved_and_resumed(r.state);
    r = side_frontier(o);
    EXPECT_TRUE(json_eq(json(R"([["Z-"], ["X+", "X-"]])"), array({array(r.log), held_sides(r.state)})));
}

Value sides(const std::vector<Program>& programs) {  // the programs' sides, sorted, skipping programs without one
    Array out;
    for (const Program& p : programs)
        if (std::optional<std::string> s = side(p)) out.push_back(text(*s));
    return sorted_texts(out);
}

TEST(SideVariantFrontierTests, SidesAreQueuedAtOnceWithoutAForwardToWaitFor) {
    // With them, the root's expansion reserves its sides behind the queued forward.
    SideOptions o = corridor_long();
    o.expansions = 1;
    SideRun r = side_frontier(o);
    ASSERT_TRUE(r.state.side_reserves.has_value());
    ASSERT_EQ(1u, r.state.side_reserves->size());
    const SideReserve& reserve = r.state.side_reserves->at(0);
    Object outcomes;
    for (const auto& [node, v] : reserve.outcomes.items) outcomes.emplace_back(node, codec::encode(v));
    EXPECT_TRUE(json_eq(json(R"([["Z-"], ["X+", "X-"], {}])"), array({sides(waiting(r.state.pending)), sides(reserve.programs), object(outcomes)})));
    // A screened forward leaves its sides queued.
    o = corridor_long();
    o.live = Live::forwards;
    o.screen = [](const Program& p) {
        return side(p) == std::optional<std::string>("Z-") ? json(R"({"reason": "no_program"})") : Value{nullptr};
    };
    EXPECT_TRUE(json_eq(json(R"(["X+", "X-", "backward Z+"])"), sorted_texts(side_frontier(o).log)));
    // forward-goal: a normal step onto the goal is complete, has no node solve, and is emitted with its sides.
    o = SideOptions();
    o.name = "forward-goal";
    o.movement_case = MovementCase::normal_step;
    o.live = Live::forwards;
    r = side_frontier(o);
    ASSERT_TRUE(r.state.side_reserves.has_value());
    // No log, sides X+, X- and Z- emitted, then the backward Z+ side once the decision is exhausted; no reserves left.
    EXPECT_TRUE(json_eq(json(R"([[], ["X+", "X-", "Z+", "Z-"]])"), array({array(r.log), sides(r.emitted)})));
    EXPECT_TRUE(r.state.side_reserves->empty());
}

Program decision(const char* node, const char* parent) {
    Program p = pkc::node(node);
    p.notes.decision_parent = std::optional<std::string>{std::string(parent)};
    return p;
}

// Decision P kept a forward and its side after k run ticks and reserved run count k + 1 ('run'); the side was then
// held behind the slack forward ('held').
Continuation side_state() {
    OrderedMap<HeldAlternative> alternatives;
    alternatives["run"] = held({decision("run", "P")}, Watch{named("forward"), named("side")});
    HeldAlternative side_held = held({decision("side", "P")}, Watch{named("forward")});
    side_held.behind = std::vector<std::string>{"forward"};
    alternatives["held"] = std::move(side_held);
    Continuation s = state(parents({{"forward", "P"}, {"side", "P"}, {"run", "P"}, {"child", "forward"}}), std::move(alternatives));
    s.side_reserves.emplace();
    return s;
}

Value decision_nodes(const std::vector<Program>& items) { return programs(items); }

TEST(SideVariantFrontierTests, AHeldSideKeepsARunTickReserveWatchingItWaiting) {
    Continuation s = side_state();
    s.pending = queue_of({decision("child", "forward")});
    EXPECT_FALSE(restore(s));
    // The forward's branch died: the side is restored and the reserve waits for it, then for its branch.
    s = side_state();
    EXPECT_TRUE(restore(s));
    EXPECT_TRUE(json_eq(json(R"(["side"])"), decision_nodes(waiting(s.pending))));
    EXPECT_FALSE(restore(s));
    s.pending.clear();
    EXPECT_TRUE(restore(s));
    EXPECT_TRUE(json_eq(json(R"(["run"])"), decision_nodes(waiting(s.pending))));
    // A side still waiting for its forward's outcome is held too.
    s = side_state();
    SideReserve reserve;
    reserve.programs = {decision("side", "P")};
    reserve.forwards = {SideForward{std::optional<std::string>{"forward"}, {AxisSide::z_minus}}};
    s.side_reserves = std::vector<SideReserve>{reserve};
    std::vector<std::pair<std::string, HeldAlternative>>& entries = s.alternatives->items;
    entries.erase(std::remove_if(entries.begin(), entries.end(), [](const auto& e) { return e.first == "held"; }), entries.end());
    EXPECT_FALSE(restore(s));
}
}  // namespace
}  // namespace pkc
