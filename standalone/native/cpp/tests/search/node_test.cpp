// The faster take-offs of an ordinary decision (faster_takeoffs, expand_type) through the Frontier with the real
// gate. Where the gate drops the move a test needs, the test moves a block or the start state until the move exists.
#include "pkc/search/node.hpp"

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <functional>
#include <iterator>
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

#include "pkc/canonical.hpp"
#include "pkc/io/search_records.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/frontier.hpp"
#include "search/application_internal.hpp"
#include "search/comparison_records.hpp"
#include "search/dfs_state_records.hpp"
#include "search/exclusion_records.hpp"
#include "search/result_records.hpp"
#include "support/movement.hpp"
#include "support/process.hpp"
#include "support/search.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::FrontierRun;
using test::json;
using test::key;
using test::local_counts;
using test::json_eq;

Value box(std::initializer_list<double> values) {
    Array out;
    for (double v : values) out.push_back(real(v));
    return array(out);
}

Value block(const char* id, const Value& b) { return object({{"id", text(id)}, {"boxes", array({b})}}); }

Value request(const char* bounds, const char* initial, const Array& blocks, const char* search) {
    return object({{"version", integer_value(1)}, {"sceneModel", text("collision_boxes")}, {"geometryBounds", json(bounds)},
                   {"initial", json(initial)}, {"startBlock", text("start")}, {"goalBlock", text("goal")},
                   {"maxWallHits", integer_value(0)}, {"maxContactCombinations", integer_value(0)},
                   {"blocks", array(blocks)}, {"movementSearch", json(search)}});
}

const char* const kRunning = R"({"position": [0.5, 1, 0.5], "velocity": [0.25, -0.0784000015258789, 0], "yaw": -90})";

// The goal is one block higher than the start: only a jump reaches it.
Value step_request() {
    return request("[-10, -5, -10, 20, 12, 10]", kRunning,
                   {block("start", box({-2, 0, -2, 3, 1, 2})), block("goal", box({5, 1, -1, 6, 2, 1}))},
                   R"({"types": ["normal"], "maxInputs": 40})");
}

Value with_block(const Value& raw, const char* id, const Value& b) {  // the request with block `id`'s boxes [b]
    Array blocks = items(key(raw, "blocks"));
    for (Value& entry : blocks)
        if (test::is(key(entry, "id"), id)) entry = block(id, b);
    return object(with(fields(raw), "blocks", array(blocks)));
}

// step_scene() with the goal at x 3.5: with the real gate the jump-now from rest lands on the goal (at x 5 it needs
// six run ticks).
Scene step35() { return prepare_scene(with_block(step_request(), "goal", box({3.5, 1, -1, 4.5, 2, 1}))); }

// From start (top 2) low is a run-off whose roof underside is 2 above it (a grind
// from low); goal is a jump.
Value ceiling_request(double low, std::optional<double> lid = std::nullopt, std::optional<double> ledge = std::nullopt) {
    Array blocks{block("start", box({0, 1, 0, 2, 2, 2})), block("low", box({2, low - 1, 0, 3, low, 4})),
                 block("roof", box({2, low + 2, 2, 3, low + 3, 4})), block("goal", box({6, 2, 0, 7, 3, 2}))};
    if (lid) blocks.push_back(block("lid", box({0, *lid, 0, 1, *lid + 1, 1})));
    if (ledge) blocks.push_back(block("ledge", box({2, 1, 0, 3, *ledge, 2})));
    return request("[-10, -8, -10, 20, 12, 10]", R"({"position": [1, 2, 1], "velocity": [0, -0.0784000015258789, 0], "yaw": -90})",
                   blocks, R"({"types": ["normal", "ceiling"], "maxInputs": 40})");
}

// ceiling_scene(-2., lid, ledge) with the goal at x 3.5 and the start moving at .25: with the real gate the jump-now
// reaches the goal.
Scene ceil35(std::optional<double> lid = std::nullopt, std::optional<double> ledge = std::nullopt) {
    const Value raw = with_block(ceiling_request(-2., lid, ledge), "goal", box({3.5, 2, 0, 4.5, 3, 2}));
    return prepare_scene(test::replaced(raw, {"initial", "velocity", "0"}, real(.25)));
}

// Lid covers all of start (top 2), so start's jumps hit it; low is flush with start and half a
// block lower.
Value covered_request(double lid) {
    return request("[-10, -8, -10, 20, 12, 10]", R"({"position": [1, 2, 1], "velocity": [0, -0.0784000015258789, 0], "yaw": -90})",
                   {block("start", box({0, 1, 0, 1.5, 2, 2})), block("lid", box({0, lid, 0, 1.5, lid + 1, 2})),
                    block("low", box({1.5, .5, -1, 4, 1.5, 3})), block("goal", box({9, 2, 0, 10, 3, 2}))},
                   R"({"types": ["normal", "ceiling"], "maxInputs": 40})");
}

// Slab is half a block above start and flush with it: a walking step-up, or a slab boost.
// Moved two blocks toward the start (start ends at x 1, slab 1..2, goal at x 4): with the real gate the first-tick
// step onto the slab only exists there.
Scene stepup2(double goal = 2) {
    return prepare_scene(request("[-10, -5, -10, 20, 12, 10]", kRunning,
                                 {block("start", box({-2, 0, -2, 1, 1, 2})), block("slab", box({1, 0, -2, 2, 1.5, 2})),
                                  block("goal", box({4, goal - 1, -1, 5, goal, 1}))},
                                 R"({"types": ["normal", "stepping"], "maxInputs": 40})"));
}

using Screen = std::function<Value(const Program&)>;

enum class Policy { ground, none, turnaround };  // ordinary decisions, no run policy, turnaround roots (see :547)

struct Options {  // FasterTakeoffTests.frontier's keyword arguments
    Screen screen;
    Policy policy = Policy::ground;
    std::optional<Continuation> continuation;
    std::vector<Program> live;
    bool keep_emitted = false;
    std::optional<std::vector<Program>> initial;
    std::vector<GuidePoint> guide;  // the guide points, which give the backward-move rule and the same-face fit
    std::function<std::vector<MovementChoice>(MovementType, const GenerationContext&)> choices;  // unset: generated
    std::function<std::optional<ReachVerdict>(const GateLabel& label, bool jumping)> answer_query;
    std::function<void(const Value& event)> record;  // the search records' sink
    std::int64_t max_prefixes = 1;
    std::function<NodeStatus(Program&)> evaluate;  // each node solve's status, may set its solved point (unset: feasible)
};

struct Outcome {
    std::vector<Program> emitted;
    std::vector<Program> taken;  // the programs node-solved or emitted, in order
    Continuation state;
    Termination termination = Termination::running;
};

// The DFS's root annotations (dfs_search.cpp generate): native ordinary decisions read the decision's point.
Program annotated(Program program, const Scene& scene, bool turnaround) {
    SearchNotes& notes = program.notes;
    const std::int64_t n = program.profile.duration;
    const auto& initial = scene.initial;
    if (!notes.decision_point) notes.decision_point = std::vector<double>{initial.position[0], initial.position[2]};
    if (!notes.decision_velocity)
        notes.decision_velocity = std::vector<double>{initial.velocity[0], initial.velocity[2]};
    if (!notes.decision_point_tick) notes.decision_point_tick = n;
    if (!notes.decision_point_source) notes.decision_point_source = n ? "validated_anchor" : "original_initial";
    if (turnaround) notes.decision_turnaround = true;
    return program;
}

// FasterTakeoffTests.frontier: maxPrefixes 1, a 20 s deadline, policy context {version 1, span 0}, every node
// feasible, no program filter; the run policy's ordinary decision is a program on the ground.
Outcome frontier(const Scene& scene, const Options& o = {}) {
    FrontierRun run(scene);
    Outcome out;
    if (o.screen) run.screen = [&o](Program& p) { return o.screen(p); };
    run.evaluate = [&o, &out](Program& p, OrderedMap<NodeEntry>&) {
        out.taken.push_back(p);
        // A forward side solved is tight: its held sides are queued.
        const std::optional<SideOutcome> side =
            p.notes.side_variant ? std::optional<SideOutcome>(SideOutcome::tight) : std::nullopt;
        return NodeEvaluation{o.evaluate ? o.evaluate(p) : NodeStatus::feasible, p, side, true, std::nullopt};
    };
    run.policy_context = DecisionPolicy{};
    run.seconds = 20;
    run.guide_points = o.guide;
    run.choices = o.choices;
    run.gate.answer_query = o.answer_query;
    run.record = o.record;
    if (o.policy == Policy::ground)
        run.ordinary = [](const Program& p) { return boundary_state(p).on_ground; };
    if (o.policy == Policy::turnaround)  // the DFS's hook
        run.ordinary = [](const Program& p) {
            return boundary_state(p).on_ground && !p.notes.decision_turnaround.value_or(false);
        };
    run.live = [&o, &out] {
        std::vector<Program> live = o.live;
        if (o.keep_emitted) live.insert(live.end(), out.emitted.begin(), out.emitted.end());
        return live;
    };
    std::vector<Program> initial;
    if (o.initial) {
        initial = *o.initial;
    } else {
        Object root = fields(to_value(empty_program(scene.initial, 0.)));
        put(root, "terminalSupport", text(scene.start_block));
        initial = {program_from_value(object(root))};
    }
    for (Program& p : initial) p = annotated(p, scene, o.policy == Policy::turnaround);
    MovementSettings cfg = movement_settings(scene);
    cfg.max_prefixes = o.max_prefixes;
    Generation generation;
    if (o.continuation) generation.report.emplace().continuation = *o.continuation;
    Frontier source = run.frontier(generation, cfg, initial);
    while (std::optional<Program> p = source.next()) {
        out.emitted.push_back(*p);
        out.taken.push_back(*p);
    }
    source.close();
    out.state = generation.report.value().continuation;
    out.termination = generation.report.value().termination;
    return out;
}

Options screened(Screen screen) {
    Options o;
    o.screen = std::move(screen);
    return o;
}

std::string support(const Program& p) { return p.terminal_support.value_or(""); }
bool grounded_end(const Program& p) {
    if (p.profile.grounded.empty()) throw std::out_of_range("empty list");
    return p.profile.grounded.back();
}
std::int64_t duration(const Program& p) { return p.profile.duration; }
bool any_jump(const Program& p) { return std::find(p.profile.jump.begin(), p.profile.jump.end(), true) != p.profile.jump.end(); }

Value ints(std::vector<std::int64_t> values) {
    std::sort(values.begin(), values.end());
    Array out;
    for (std::int64_t v : values) out.push_back(integer_value(v));
    return array(out);
}

Value runs(const std::vector<Program>& programs) {  // the programs' R counts, sorted
    std::vector<std::int64_t> out;
    for (const Program& p : programs) out.push_back(local_counts(p).R);
    return ints(out);
}

std::string sort_text(const Value& v) {  // a reserve member's sort text
    if (is_null(v)) return "null";
    if (std::holds_alternative<std::string>(v.data)) return "'" + as_text(v) + "'";
    return dumps(v, false, true);
}

// A continuation's take-off log, as the solve report writes it.
std::vector<Value> logs(const Continuation& state) {
    std::vector<Value> out;
    for (const TakeoffLog& r : state.takeoff_candidates.value()) out.push_back(codec::encode(r));
    return out;
}

// A program's held take-off search, as its checkpoint writes it; null without one.
Value search_of(const Program& p) {
    return p.notes.takeoff_search ? codec::encode(*p.notes.takeoff_search) : kNull;
}

// Waiting reserves registered for the root decision (its node is null): (kind, entry key or scan target, start).
Value reserves(const Continuation& state, const Value& node = kNull) {
    std::vector<std::pair<std::string, Value>> found;
    for (const auto& [name, h] : state.alternatives.value().items) {
        const Value search = search_of(h.programs.at(0));
        if (!is_truthy(search) || !json_eq(node, key(search, "node")) || h.next >= static_cast<std::int64_t>(h.programs.size()))
            continue;
        Array held;
        if (get(fields(search), "entry")) {
            held.push_back(search);
        } else if (const Value* entries = get(fields(search), "entries")) {
            held = items(*entries);
        } else {
            held.push_back(object({{"entry", object({{"key", get_or_null(fields(search), "target")}})},
                                   {"start", get_or_null(fields(search), "start")}}));
        }
        for (const Value& e : held) {
            const Value row = array({key(search, "kind"), key(key(e, "entry"), "key"), key(e, "start")});
            found.emplace_back("(" + sort_text(items(row)[0]) + ", " + sort_text(items(row)[1]) + ", " + sort_text(items(row)[2]) + ")", row);
        }
    }
    std::stable_sort(found.begin(), found.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    Array out;
    for (const auto& [text_key, row] : found) out.push_back(row);
    return array(out);
}

bool contains(const Value& list, const Value& item) {  // item in list
    for (const Value& v : items(list))
        if (json_eq(item, v)) return true;
    return false;
}

Value candidates(const Continuation& state, const Value& outcome = kNull, const Value& search_key = kNull) {
    Array out;
    for (const Value& r : logs(state))
        if (is_null(key(r, "node")) && (is_null(outcome) || json_eq(outcome, key(r, "outcome"))) &&
            (is_null(search_key) || json_eq(search_key, key(r, "key"))))
            out.push_back(array({key(r, "key"), key(r, "k"), key(r, "outcome")}));
    return array(out);
}

Value with_key(const Continuation& state, const char* search_key) {  // [r for r in takeoffCandidates if key == ...]
    Array out;
    for (const Value& r : logs(state))
        if (test::is(key(r, "key"), search_key)) out.push_back(r);
    return array(out);
}

// The saved state with every pending program that `dead` selects removed: their branches died.
Continuation without(const Continuation& state, const std::function<bool(const Program&)>& dead) {
    Continuation saved = test::saved_and_resumed(state);
    std::vector<Program> pending;
    for (const Program& p : saved.pending)
        if (!dead(p)) pending.push_back(p);
    saved.pending = pending;
    return saved;
}

// A screen that rules out goal arrivals with fewer than `minimum` run ticks.
Screen late(std::int64_t minimum) {
    return [minimum](const Program& p) {
        return support(p) == "goal" && local_counts(p).R < minimum ? json(R"({"reason": "no_program"})")
                                                                   : Value{nullptr};
    };
}

// {block: duration} of the earliest landing on each block among the generators' choices after program that pass
// screen, with no gate: the scene's own geometry.
std::map<std::string, std::int64_t> landings(const Scene& s, const Program& program, const Screen& screen = {}) {
    const MovementDomain domain = movement_settings(s).domain;
    const std::int64_t max_inputs = domain.max_inputs;
    GenerationContext context;
    context.program = std::make_shared<const Program>(program);
    context.state = boundary_state(program);
    context.threshold = 0.;
    context.max_inputs = max_inputs - program.profile.duration;
    context.scene = std::make_shared<const GenerationScene>(s);
    std::map<std::string, std::int64_t> found;
    for (MovementType kind : domain.types)
        for (const MovementChoice& choice : generate_choices(kind, context)) {
            const std::optional<Program> child = append_choice(program, choice, max_inputs);
            if (child && grounded_end(*child) && !support(*child).empty() && (!screen || is_null(screen(*child)))) {
                auto [it, fresh] = found.emplace(support(*child), child->profile.duration);
                if (!fresh) it->second = std::min(it->second, child->profile.duration);
            }
        }
    return found;
}

bool hits(const Program& p) {
    for (const ContactEvent& e : p.profile.contact_events)
        if (e.role == ContactRole::ceiling) return true;
    return false;
}

std::int64_t min_of(const std::vector<std::int64_t>& values) {  // fails on an empty list
    if (values.empty()) throw std::invalid_argument("no values");
    return *std::min_element(values.begin(), values.end());
}

std::vector<std::int64_t> durations(const std::vector<Program>& programs, const std::function<bool(const Program&)>& keep) {
    std::vector<std::int64_t> out;
    for (const Program& p : programs)
        if (keep(p)) out.push_back(duration(p));
    return out;
}

const Value& only(const Value& list) {  // (x,) = list
    if (items(list).size() != 1) throw std::invalid_argument("expected exactly one, got " + std::to_string(items(list).size()));
    return items(list).at(0);
}

// The program's decision node (null: none) and its take-off search (null: none).
Value node_value(const Program& p) {
    return p.notes.decision_node && *p.notes.decision_node ? text(**p.notes.decision_node) : kNull;
}

Array to_values(const std::vector<Program>& programs) {
    Array out;
    for (const Program& p : programs) out.push_back(to_value(p));
    return out;
}

// The one program whose decisionNode is `node`.
Program only_node(const std::vector<Program>& programs, const Value& node) {
    std::vector<Program> found;
    for (const Program& p : programs)
        if (json_eq(node, node_value(p))) found.push_back(p);
    if (found.size() != 1) throw std::invalid_argument("expected exactly one, got " + std::to_string(found.size()));
    return found[0];
}

TEST(FasterTakeoffTests, AJumpNowLandingOnTheLaunchFaceSetsNoN) {
    // pad and rest make one face. Landings on start and goal are screened out, so the only jump-now landings are on
    // the launch face and there is no N: run counts are scanned instead.
    const Scene s = prepare_scene(request(
        "[-10, -5, -10, 20, 12, 10]", R"({"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": -90})",
        {block("start", box({0, 0, 0, 1, 1, 1})), block("pad", box({2, 0, 0, 3, 1, 1})), block("rest", box({3, 0, 0, 4, 1, 1})),
         block("goal", box({12, 0, 0, 13, 1, 1}))},
        R"({"types": ["normal"], "maxInputs": 40})"));
    Object root_value = fields(to_value(empty_program(s.initial, 0.)));
    put(root_value, "terminalSupport", text("start"));
    const Program root = program_from_value(object(root_value));
    GenerationContext context;
    context.program = std::make_shared<const Program>(root);
    context.state = boundary_state(root);
    context.threshold = 0.;
    context.max_inputs = 40;
    context.scene = std::make_shared<const GenerationScene>(s);
    std::optional<Program> decision;
    for (const MovementChoice& c : generate_choices(MovementType::normal, context)) {
        const std::optional<Program> child = append_choice(root, c, 40);
        if (child && grounded_end(*child) && support(*child) == "pad+rest") {
            decision = *child;
            break;
        }
    }
    ASSERT_TRUE(decision.has_value());
    EXPECT_TRUE(landings(s, *decision).count("pad+rest"));
    Options o = screened([](const Program& p) {
        return support(p) == "start" || support(p) == "goal" ? json(R"({"reason": "no_program"})") : Value{nullptr};
    });
    o.initial = std::vector<Program>{*decision};
    const Outcome r = frontier(s, o);
    std::set<std::string> kinds;
    const Value found = candidates(r.state);
    for (const Value& c : items(found)) {
        const Value parsed = loads(as_text(items(c).at(0)));
        kinds.insert(as_text(items(parsed).at(0)));
    }
    EXPECT_EQ(std::set<std::string>{"scan"}, kinds);
}

// A candidate's landing-rule measures are written only when it has them, and a held backward variant's verdict with
// its fate.
TEST(SearchRecordsTests, CandidateWritesBackwardRulesOnlyWithMeasuresAndAHeldBackwardVerdict) {
    const auto written = [](const CandidateEvent& event) {
        test::TemporaryDirectory directory;
        const std::string path = (directory.path() / "event.jsonl").string();
        {
            SearchRecords writer(path, false);
            writer.write(SearchEvent{event});
        }
        std::ifstream input(path);
        return loads(std::string(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()));
    };
    CandidateEvent event;
    EXPECT_FALSE(get(fields(written(event)), "backwardRules"));
    event.backward_rules = std::vector<BackwardMeasures>{{.25, std::nullopt}, {}};
    EXPECT_TRUE(json_eq(json(R"([{"closer": 0.25}, {}])"), key(written(event), "backwardRules")));
    EXPECT_FALSE(get(fields(written(event)), "backward"));
    event.fate = SearchEventKind::held_backward;
    event.backward = BackwardVerdict{BackwardReason::closer, std::nullopt, .25, .01, BackwardMeasures{.25, std::nullopt}};
    const Value held = written(event);
    EXPECT_TRUE(json_eq(json(R"(["held_backward", {"reason": "closer", "need": 0.25, "margin": 0.01,
                                 "measures": {"closer": 0.25}}])"),
                      array({key(held, "fate"), key(held, "backward")})));
}

// The frontier's search records leave the search unchanged and reconcile with its counters.
TEST(SearchRecordsTests, EventsLeaveTheSearchUnchangedAndReconcileWithTheCounters) {
    const Scene s = step35();
    Options o = screened(late(3));  // screens the early run counts, so the take-off search scans past them
    const Outcome off = frontier(s, o);
    std::vector<Value> events;
    o.record = [&events](const Value& event) { events.push_back(event); };
    const Outcome on = frontier(s, o);
    EXPECT_TRUE(test::identical(codec::encode(off.emitted), codec::encode(on.emitted)));
    EXPECT_TRUE(test::identical(codec::encode(off.state.pending), codec::encode(on.state.pending)));
    EXPECT_TRUE(test::identical(codec::encode(off.state.exclusions), codec::encode(on.state.exclusions)));
    EXPECT_EQ(off.state.seen, on.state.seen);
    std::map<std::string, std::int64_t> fates, sources;
    for (const Value& event : events) {
        ++fates[as_text(key(event, "fate"))];
        if (as_text(key(event, "event")) == "candidate") ++sources[as_text(key(event, "source"))];
    }
    EXPECT_EQ(on.state.generated, sources["expansion"]);
    EXPECT_EQ(on.state.screened, fates["screened"]);
    EXPECT_EQ(on.state.policy_rejections, fates["policy_rejected"] + fates["policy_rejected_at_take"]);
    EXPECT_EQ(on.state.expanded, fates["expanded"]);
    EXPECT_EQ(on.state.emitted, fates["emitted"]);
    EXPECT_GT(fates["screened"], 0);
    EXPECT_GT(fates["queued"], 0);
    EXPECT_GT(sources["faster_takeoffs"], 0);
    EXPECT_EQ(0, fates["accepted"]);  // an accepted move's fate is settled where it is queued
    // A queued program's label is its queue priority's (the frame's span starts at tick 0).
    std::map<std::string, Value> labels;
    for (const Value& event : events)
        if (as_text(key(event, "event")) == "candidate" && !is_null(key(event, "candidate")))
            labels[as_text(key(event, "candidate"))] = key(event, "label");
    EXPECT_FALSE(on.state.pending.empty());
    for (const Program& p : on.state.pending) {
        const std::string id = candidate_key(p);
        const ComparisonLabel l = comparison_label(p, 0, std::nullopt, id,
                                                   p.notes.priority_turnaround.value_or(false)
                                                       ? ComparisonMode::turnaround : ComparisonMode::ordinary);
        const Value expected = object({{"T", codec::encode(l.T)}, {"start", codec::encode(l.start)},
                                       {"J", codec::encode(l.J)}, {"R", codec::encode(l.R)},
                                       {"A", codec::encode(l.A)}, {"tickCost", codec::encode(l.tick_cost)},
                                       {"mode", codec::encode(l.mode)}});
        ASSERT_EQ(1u, labels.count(id)) << id;
        EXPECT_TRUE(json_eq(expected, labels[id])) << id;
    }
}

TEST(FasterTakeoffTests, JumpNowReachingTheNextAnchorQueuesNoRunTicks) {
    const Scene s = step35();
    Outcome r = frontier(s);
    EXPECT_TRUE(json_eq(json("[[0], [0]]"), array({runs(r.emitted), runs(r.state.pending)})));
    // The test's arrival exists: a jump-now onto the goal (one jump, no run tick).
    bool arrival = false;
    for (const Program& p : r.emitted) arrival = arrival || (support(p) == "goal" && local_counts(p).J == 1 && local_counts(p).R == 0);
    EXPECT_TRUE(arrival);
    // N is the jump-now arrival; a run-up jump cannot beat it and the next anchor is never widened past.
    EXPECT_TRUE(json_eq(json("[[], []]"), array({reserves(r.state), candidates(r.state)})));
    Options o;
    o.policy = Policy::none;
    r = frontier(s, o);
    EXPECT_TRUE(contains(runs(r.state.pending), integer_value(1)));
}

TEST(FasterTakeoffTests, TheBackwardMoveRuleHeadsFromTheDecisionPointToItsGuidePoint) {
    // The guide points run +X, but the decision stands past the goal's point: its heading is -X, so -X moves are
    // forward and +X ones backward.
    const Scene s = step35();
    const double x = s.initial.position[0], z = s.initial.position[2];
    Options o;
    o.guide = {GuidePoint{x - 10., 1., z}, GuidePoint{x - 1., 2., z}};
    std::optional<Forward> forward;
    o.choices = [&](MovementType, const GenerationContext& context) {
        if (!forward) forward = context.forward;
        return std::vector<MovementChoice>{};
    };
    frontier(s, o);
    ASSERT_TRUE(forward.has_value());
    EXPECT_EQ(leg_class(-1., 0.).allowed, forward->allowed);
    EXPECT_NE(leg_class(1., 0.).allowed, forward->allowed);
    // The landing rules' target is the guide set the heading aims at.
    EXPECT_EQ((std::vector<NumBox>{point_box(o.guide[1])}), forward->target);
    // No guide point left past the decision's: no rule.
    o.guide = {GuidePoint{x, 1., z}};
    forward.reset();
    bool called = false;
    o.choices = [&](MovementType, const GenerationContext& context) {
        called = true;
        forward = context.forward;
        return std::vector<MovementChoice>{};
    };
    frontier(s, o);
    EXPECT_TRUE(called);
    EXPECT_FALSE(forward.has_value());
}

TEST(FasterTakeoffTests, AnExpansionAndItsChildrenKeepTheDecisionsDeferredSide) {
    const Scene s = step35();
    Object root = fields(to_value(empty_program(s.initial, 0.)));
    put(root, "terminalSupport", text(s.start_block));
    Program decision = program_from_value(object(root));
    decision.notes.deferred_side = "goal X-";
    Options o;
    o.initial = std::vector<Program>{decision};
    std::vector<std::optional<std::string>> seen;
    o.choices = [&](MovementType kind, const GenerationContext& context) {
        seen.push_back(context.deferred_side);
        return generate_choices(kind, context);
    };
    const Outcome out = frontier(s, o);
    ASSERT_FALSE(seen.empty());
    for (const std::optional<std::string>& side : seen) EXPECT_EQ(std::optional<std::string>("goal X-"), side);
    ASSERT_FALSE(out.emitted.empty());
    for (const Program& p : out.emitted) EXPECT_EQ(std::optional<std::string>("goal X-"), p.notes.deferred_side);
}

TEST(FasterTakeoffTests, AJumpBackOntoItsFaceThatDoesNotFitWaitsForEveryOtherBranchOfItsDecision) {
    const Scene s = step35();
    // A guide leg toward the goal gives the real fit.
    const std::vector<GuidePoint> guide{GuidePoint{.5, 1., .5},
                                        GuidePoint{4., 2., 0.}};
    const char* search_key = R"(["same_face", "start"])";
    const auto hops = [](const std::vector<Program>& programs) {
        Array out;
        for (const Program& p : programs)
            if (support(p) == "start" && local_counts(p).J) out.push_back(node_value(p));
        return array(out);
    };
    EXPECT_FALSE(items(hops(frontier(s).state.pending)).empty());
    // While the arrival on goal is alive the hop back onto start is held, not queued.
    Options o;
    o.guide = guide;
    o.keep_emitted = true;
    Outcome r = frontier(s, o);
    EXPECT_TRUE(json_eq(json("[[0], []]"), array({runs(r.emitted), hops(r.state.pending)})));
    const Value entry = only(with_key(r.state, search_key));
    EXPECT_TRUE(json_eq(json(R"(["held", 0])"), array({key(entry, "outcome"), key(entry, "k")})));
    EXPECT_LE(test::number(key(entry, "room")), kNaturalFitFactor * test::number(key(entry, "travel")));
    // Once it died, the move onto the anchor failed: the ladder (O13) starts first, and the hop waits behind it.
    o.keep_emitted = false;
    r = frontier(s, o);
    EXPECT_TRUE(items(hops(r.state.pending)).empty());
    Array started;
    for (const Program& p : r.state.pending) started.push_back(key(search_of(p), "kind"));
    EXPECT_TRUE(json_eq(json(R"(["ladder"])"), array(started)));
    // A faster take-off reserve restored in the same pass keeps it waiting.
    o.screen = late(3);
    r = frontier(s, o);
    EXPECT_TRUE(json_eq(json("[3]"), runs(r.emitted)));
    Array scans;
    for (const Program& p : r.state.pending)
        scans.push_back(array({key(search_of(p), "kind"), key(search_of(p), "start")}));
    EXPECT_TRUE(json_eq(json(R"([["scan", 4]])"), array(scans)));
    // With nothing else below its decision it is held all the same and comes back at the next restore.
    o.screen = [](const Program& p) {
        return support(p) == "start" ? Value{nullptr} : json(R"({"reason": "no_program"})");
    };
    r = frontier(s, o);
    EXPECT_TRUE(json_eq(array({json("[]"), key(entry, "nodes")}), array({array(to_values(r.emitted)), hops(r.state.pending)})));
    Array outcomes;
    const Value entries = with_key(r.state, search_key);
    for (const Value& e : items(entries)) outcomes.push_back(key(e, "outcome"));
    EXPECT_TRUE(json_eq(json(R"(["held"])"), array(outcomes)));
    // On a long start face the hop has room to spare toward a far goal: it naturally fits and is built at once.
    const Scene far = prepare_scene(request("[-10, -5, -10, 30, 12, 10]", kRunning,
                                            {block("start", box({-2, 0, -2, 12, 1, 2})),
                                             block("goal", box({14, 1, -1, 15, 2, 1}))},
                                            R"({"types": ["normal"], "maxInputs": 40})"));
    Options fits;
    fits.guide = {GuidePoint{.5, 1., .5}, GuidePoint{14.5, 2., 0.}};
    const Outcome built_hop = frontier(far, fits);
    EXPECT_FALSE(items(hops(built_hop.state.pending)).empty());
    EXPECT_TRUE(items(with_key(built_hop.state, search_key)).empty());
}

TEST(FasterTakeoffTests, WithoutNTheFirstScreenedRunCountIsQueuedAndTheNextRestoredWhenItDies) {
    const Scene s = step35();
    const Outcome r = frontier(s, screened(late(3)));
    EXPECT_TRUE(json_eq(json("[3]"), runs(r.emitted)));
    EXPECT_TRUE(json_eq(json("[0]"), runs(r.state.pending)));
    EXPECT_TRUE(json_eq(json(R"([["scan", "next", 4]])"), reserves(r.state)));
    ASSERT_FALSE(r.emitted.empty());
    Array scan;
    const Value scans = with_key(r.state, R"(["scan", "next"])");
    for (const Value& e : items(scans)) scan.push_back(array({key(e, "k"), key(e, "N")}));
    EXPECT_TRUE(json_eq(array({array({integer_value(3), integer_value(duration(r.emitted[0]))})}), array(scan)));
    const Continuation saved = test::saved_and_resumed(r.state);
    // While the 3-tick arrival is alive the reserve waits and the queued hop is expanded instead.
    Options o = screened(late(3));
    o.continuation = saved;
    o.live = r.emitted;
    const Outcome alive = frontier(s, o);
    EXPECT_TRUE(json_eq(json(R"([["scan", "next", 4]])"), reserves(alive.state)));
    EXPECT_FALSE(alive.emitted.empty());
    for (const Program& p : alive.emitted) EXPECT_EQ(2, local_counts(p).J);
    o.live.clear();
    const Outcome again = frontier(s, o);
    EXPECT_TRUE(json_eq(json("[4]"), runs(again.emitted)));
    EXPECT_TRUE(json_eq(json(R"([["scan", "next", 5]])"), reserves(again.state)));
}

TEST(FasterTakeoffTests, ScanCountsAWalkOffInputAsARunTick) {
    // goal is flush with start and one lower; with every jump screened out there is no N and the scan keeps a run-off.
    const Scene s = prepare_scene(request("[-10, -6, -10, 20, 12, 10]", kRunning,
                                          {block("start", box({-2, 0, -2, 1, 1, 2})), block("goal", box({1, -1, -2, 4, 0, 2}))},
                                          R"({"types": ["normal"], "maxInputs": 30})"));
    const Outcome r = frontier(s, screened([](const Program& p) {
                                   return any_jump(p) ? json(R"({"reason": "no_program"})") : Value{nullptr};
                               }));
    const Value scan = only(with_key(r.state, R"(["scan", "next"])"));
    std::vector<Program> all = r.emitted;
    all.insert(all.end(), r.state.pending.begin(), r.state.pending.end());
    const Program child = only_node(all, items(key(scan, "nodes")).at(0));
    const test::Counts c = local_counts(child);
    EXPECT_EQ(0, c.J);
    EXPECT_TRUE(json_eq(array({integer_value(c.R), integer_value(c.A), integer_value(duration(child))}),
                      array({key(scan, "k"), key(scan, "A"), key(scan, "N")})));
}

TEST(FasterTakeoffTests, NoRunOptionOrReservePastTheCap) {
    const Scene s = prepare_scene(step_request());
    const std::int64_t cap = max_takeoff_run_ticks();
    Outcome r = frontier(s, screened(late(cap + 1)));
    EXPECT_TRUE(json_eq(json("[[], [0], []]"), array({array(to_values(r.emitted)), runs(r.state.pending), reserves(r.state)})));
    r = frontier(s, screened(late(cap)));
    EXPECT_TRUE(json_eq(array({array({integer_value(cap)}), json("[]")}), array({runs(r.emitted), reserves(r.state)})));
}

Value search_keys(const std::vector<Program>& programs) {  // the programs' search keys, sorted
    std::vector<std::string> keys;
    for (const Program& p : programs) keys.push_back(program_search_key(p));
    std::sort(keys.begin(), keys.end());
    Array out;
    for (const std::string& k : keys) out.push_back(text(k));
    return array(out);
}

TEST(FasterTakeoffTests, TurnaroundDecisionGeneratesRunTicksAsBefore) {
    const Scene s = step35();
    // The run policy stays but no decision is ordinary: the DFS's hook on a root annotated as a turnaround decision.
    Options turnaround;
    turnaround.policy = Policy::turnaround;
    const Outcome turned = frontier(s, turnaround);
    Options plain_options;
    plain_options.policy = Policy::none;
    const Outcome plain = frontier(s, plain_options);
    // Not trivially equal: an ordinary root queues no run tick where the policy-free run does.
    EXPECT_TRUE(json_eq(json("[0]"), runs(frontier(s).state.pending)));
    EXPECT_TRUE(json_eq(json("[0, 1]"), runs(plain.state.pending)));
    EXPECT_TRUE(json_eq(array({search_keys(plain.emitted), search_keys(plain.state.pending)}),
                      array({search_keys(turned.emitted), search_keys(turned.state.pending)})));
    ASSERT_TRUE(turned.state.alternatives.has_value());
    EXPECT_TRUE(turned.state.alternatives->items.empty());
}

TEST(FasterTakeoffTests, RunoffOntoTheBlockNLandsOnIsQueuedWhenItLandsFirst) {
    // middle is flush with start and one lower; jumping now lands on it (N) slower than running off it,
    // although the run-off plus the jump to goal takes longer than N.
    const Scene s = prepare_scene(request("[-10, -6, -10, 20, 12, 10]", kRunning,
                                          {block("start", box({-2, 0, -2, 1, 1, 2})), block("middle", box({1, -1, -2, 4, 0, 2})),
                                           block("goal", box({6, -1, -1, 7, 0, 1}))},
                                          R"({"types": ["normal"], "maxInputs": 30})"));
    const Outcome r = frontier(s);
    const std::int64_t jumped =
        min_of(durations(r.state.pending, [](const Program& p) { return support(p) == "middle" && local_counts(p).J; }));
    const std::vector<std::int64_t> runoffs =
        durations(r.state.pending, [](const Program& p) { return support(p) == "middle" && !local_counts(p).J; });
    EXPECT_FALSE(runoffs.empty());
    ASSERT_FALSE(runoffs.empty());
    EXPECT_LT(*std::max_element(runoffs.begin(), runoffs.end()), jumped);
    // Without a reachability gate in this test a run-off onto goal is built too; middle is the point.
    Array kept;
    for (const Value& rec : logs(r.state))
        if (test::is(key(rec, "outcome"), "kept")) kept.push_back(array({key(rec, "key"), key(rec, "N")}));
    EXPECT_TRUE(contains(array(kept), array({text(R"(["landing", "middle"])"), integer_value(jumped)})));
}

TEST(FasterTakeoffTests, RunoffCompetesWithTheJumpOntoTheSameBlockNotN) {
    const Scene s = ceil35();
    const Value search_key = text(R"(["landing", "low"])");
    const auto lands = [](const Continuation& state, bool jump) {
        std::vector<std::pair<std::int64_t, std::int64_t>> found;
        for (const Program& p : state.pending)
            if (support(p) == "low" && bool(local_counts(p).J) == jump) found.emplace_back(local_counts(p).R, duration(p));
        std::sort(found.begin(), found.end());
        Array out;
        for (const auto& [run, ticks] : found) out.push_back(array({integer_value(run), integer_value(ticks)}));
        return array(out);
    };
    Outcome r = frontier(s);
    const std::int64_t N = min_of(durations(r.emitted, [](const Program&) { return true; }));
    const std::int64_t jumped = as_int(items(only(lands(r.state, true))).at(1));
    // Falling onto deep low takes longer than N but less than jumping onto it. With the real gate the walk-off from this
    // start takes the record's k run ticks.
    const std::int64_t fell = as_int(items(only(lands(r.state, false))).at(1));
    const Value record = only(with_key(r.state, R"(["landing", "low"])"));
    const Value k = key(record, "k");
    EXPECT_TRUE(json_eq(array({array({k, integer_value(fell)})}), lands(r.state, false)));
    EXPECT_LT(N, fell);
    Array low;
    const Value low_records = with_key(r.state, R"(["landing", "low"])");
    for (const Value& rec : items(low_records)) low.push_back(array({key(rec, "k"), key(rec, "N")}));
    EXPECT_TRUE(json_eq(array({array({k, integer_value(jumped)})}), array(low)));
    EXPECT_TRUE(json_eq(json("[]"), reserves(r.state)));
    // When no run-off lands on low before a jump would, none is queued and nothing is held.
    r = frontier(s, screened([](const Program& p) {
        return support(p) == "low" && !local_counts(p).J ? json(R"({"reason": "no_program"})") : Value{nullptr};
    }));
    EXPECT_TRUE(json_eq(array({json("[]"), array({array({search_key, kNull, text("unreached")})}), json("[]")}),
                      array({lands(r.state, false), candidates(r.state, kNull, search_key), reserves(r.state)})));
    // A block no jump-now reaches is not run off onto either. The gate's query hook rules out the jumping queries on
    // low.
    Options o;
    o.answer_query = [](const GateLabel& label, bool jumping) -> std::optional<ReachVerdict> {
        if (jumping && label.owner == "low") {
            ReachVerdict out;
            out.ruled_out = true;
            return out;
        }
        return std::nullopt;
    };
    r = frontier(s, o);
    EXPECT_TRUE(json_eq(json("[[], [], []]"), array({lands(r.state, true), lands(r.state, false), candidates(r.state, kNull, search_key)})));
}

TEST(FasterTakeoffTests, RunStepIsOneBranchOfOneOrTwoRunTicks) {
    const Scene s = stepup2();
    const Value search_key = text(R"(["step", "slab"])");
    const auto steps = [](const Continuation& state) {
        std::set<std::int64_t> found;
        for (const Program& p : state.pending)
            if (support(p) == "slab" && !local_counts(p).J) found.insert(local_counts(p).R);
        return ints(std::vector<std::int64_t>(found.begin(), found.end()));
    };
    const auto early = [](std::int64_t minimum) -> Screen {
        return [minimum](const Program& p) {
            return support(p) == "slab" && !local_counts(p).J && local_counts(p).R < minimum
                       ? json(R"({"reason": "no_program"})")
                       : Value{nullptr};
        };
    };
    // The first-tick step (R 1) is taken; the step after one run tick (R 2) only when it fails; never later.
    const std::vector<std::pair<Screen, std::vector<std::int64_t>>> cases{{Screen{}, {1}}, {early(2), {2}}, {early(3), {}}};
    for (const auto& [screen, expected] : cases) {
        SCOPED_TRACE(expected.empty() ? std::string("runs=[]") : "runs=[" + std::to_string(expected[0]) + "]");
        const Outcome r = frontier(s, screened(screen));
        EXPECT_TRUE(json_eq(ints(expected), steps(r.state)));
        const Value k = expected.empty() ? kNull : integer_value(expected[0]);
        EXPECT_TRUE(json_eq(array({array({search_key, k, text(expected.empty() ? "unreached" : "kept")})}),
                          candidates(r.state, kNull, search_key)));
        Array own;
        const Value held = reserves(r.state);
        for (const Value& row : items(held))
            if (json_eq(search_key, items(row).at(1))) own.push_back(row);
        EXPECT_TRUE(json_eq(json("[]"), array(own)));
    }
}

TEST(FasterTakeoffTests, AJumpNowCeilingBeatsItsRunUpWhichWaitsForItThenWalksToN) {
    // lid's underside is .5 above head height over start: a ceiling jump now, or after run ticks. low is
    // too deep for its run-off to beat N.
    const Scene s = ceil35(4.3);
    const auto airborne = [](const Program& p) { return !grounded_end(p); };
    Outcome r = frontier(s);
    const std::int64_t N = min_of(durations(r.emitted, [](const Program&) { return true; }));
    const Value lid = text(R"(["ceiling", "lid under"])");
    EXPECT_TRUE(json_eq(array({array({lid, integer_value(1), text("dominated")})}), candidates(r.state, kNull, lid)));
    EXPECT_TRUE(contains(reserves(r.state), array({text("dominated"), lid, integer_value(1)})));
    for (const Program& p : r.state.pending) EXPECT_FALSE(local_counts(p).R && !grounded_end(p));
    std::optional<std::int64_t> A;
    for (const Value& rec : logs(r.state))
        if (json_eq(lid, key(rec, "key"))) {
            A = as_int(key(rec, "A"));
            break;
        }
    ASSERT_TRUE(A.has_value());
    // Once the jump-now ceiling hits die, the dominated run-up is built, then each next count below N.
    for (int i = 0; i < 10; ++i) {
        Options o;
        o.continuation = without(r.state, airborne);
        r = frontier(s, o);
    }
    ASSERT_GT(N - *A, 1);  // otherwise the kept list below is empty and the equality holds trivially
    Array expected;
    for (std::int64_t k = 1; k < N - *A; ++k) expected.push_back(array({lid, integer_value(k), text("kept")}));
    EXPECT_TRUE(json_eq(array(expected), candidates(r.state, text("kept"), lid)));
    Array own;
    const Value held = reserves(r.state);
    for (const Value& row : items(held))
        if (json_eq(lid, items(row).at(1))) own.push_back(row);
    EXPECT_TRUE(json_eq(json("[]"), array(own)));
}

TEST(FasterTakeoffTests, ASlabBoostLandsLikeATwoTickJumpAndSetsN) {
    // The slab boost's choice stops at its jump tick; it lands on slab on the next input. goal is out of jump
    // reach, so that landing is N.
    const Scene s = stepup2(3);
    const Outcome r = frontier(s);
    std::optional<Program> boost;
    for (const Program& p : r.state.pending) {
        const Program& typed = p;
        bool slab_boost = false;
        for (const CaseEvent& e : typed.profile.case_events)
            slab_boost = slab_boost || e.movement_case == MovementCase::slab_boost;
        if (!grounded_end(typed) && !local_counts(typed).R && slab_boost) {
            boost = p;
            break;
        }
    }
    ASSERT_TRUE(boost.has_value());
    EXPECT_EQ(2, landings(s, *boost).at("slab"));
    Array widen;
    for (const auto& [name, h] : r.state.alternatives.value().items) {
        const Value search = search_of(h.programs.at(0));
        if (test::is(key(search, "kind"), "widen")) widen.push_back(search);
    }
    const Value w = only(array(widen));
    EXPECT_TRUE(json_eq(integer_value(2), key(w, "lower")));
    EXPECT_TRUE(contains(key(w, "landings"),
                         object({{"ticks", integer_value(2)}, {"owner", text("slab")}, {"node", node_value(*boost)}})));
    // No run-up jump fits under N = 2; only the walking step-up is built.
    Array all;
    for (const Value& rec : logs(r.state)) all.push_back(array({key(rec, "key"), key(rec, "outcome")}));
    EXPECT_TRUE(json_eq(json(R"([["[\"step\", \"slab\"]", "kept"]])"), array(all)));
}

TEST(FasterTakeoffTests, ACeilingJumpBeatsWithItsBuiltLandingNotTheTable) {
    // The table puts a lid hit's landing on ledge, the highest top start reaches; with ledge screened out the
    // built hits land back on start, later, and the jump-now hit no longer beats its run-up.
    const Scene s = ceil35(4.3, 2.4);
    const char* lid = R"(["ceiling", "lid under"])";
    Outcome r = frontier(s);
    const Value table = only(with_key(r.state, lid));
    EXPECT_TRUE(json_eq(json(R"([1, "dominated"])"), array({key(table, "k"), key(table, "outcome")})));
    const Screen unledged = [](const Program& p) {
        return grounded_end(p) && support(p) == "ledge" ? json(R"({"reason": "no_program"})") : Value{nullptr};
    };
    r = frontier(s, screened(unledged));
    const Value kept = only(with_key(r.state, lid));
    const Program child = only_node(r.state.pending, items(key(kept, "nodes")).at(0));
    std::vector<std::int64_t> ticks;
    for (const auto& [block_name, t] : landings(s, child, unledged)) ticks.push_back(t);
    const std::int64_t landed = min_of(ticks);
    EXPECT_TRUE(json_eq(array({integer_value(1), text("kept"), integer_value(landed), integer_value(landed - 1)}),
                      array({key(kept, "k"), key(kept, "outcome"), key(kept, "total"), key(kept, "A")})));
    EXPECT_GT(as_int(key(kept, "A")), as_int(key(table, "A")));
}

TEST(FasterTakeoffTests, WithoutNAScanCountsACeilingJumpByItsLanding) {
    // Every landing off start without a ceiling hit, or without a run tick, is screened out: no jump-now
    // child lands elsewhere, and only a hit after a run tick reaches low.
    const Scene s = prepare_scene(covered_request(4.3));
    const Screen screen = [](const Program& p) {
        return grounded_end(p) && support(p) != "start" && (!hits(p) || local_counts(p).R < 1)
                   ? json(R"({"reason": "no_program"})")
                   : Value{nullptr};
    };
    const Outcome r = frontier(s, screened(screen));
    const Value scan = only(with_key(r.state, R"(["scan", "block"])"));
    const Program child = only_node(r.state.pending, items(key(scan, "nodes")).at(0));
    EXPECT_TRUE(hits(child) && !grounded_end(child));
    EXPECT_TRUE(json_eq(array({integer_value(1), integer_value(landings(s, child, screen).at("low"))}),
                      array({key(scan, "k"), key(scan, "N")})));
}

TEST(FasterTakeoffTests, ARunoffCompetesWithACeilingJumpOntoItsBlock) {
    // A jump-now lid hit lands on low before the unhit jump would; a run-off must land before it.
    // Started at x 1.2 moving at .25: with the real gate a run-off from x 1 at rest lands on low too late for any run
    // count.
    const Scene s =
        prepare_scene(test::replaced(test::replaced(covered_request(4.3), {"initial", "position", "0"}, real(1.2)),
                                     {"initial", "velocity", "0"}, real(.25)));
    const char* search_key = R"(["landing", "low"])";
    const std::vector<Program> pending = frontier(s).state.pending;
    std::optional<Program> hit;
    for (const Program& p : pending)
        if (hits(p) && !local_counts(p).R) {
            hit = p;
            break;
        }
    ASSERT_TRUE(hit.has_value());
    const std::int64_t bound = landings(s, *hit).at("low");
    const std::int64_t unhit = min_of(durations(pending, [](const Program& p) { return support(p) == "low" && local_counts(p).J; }));
    EXPECT_LT(bound, unhit);
    const auto runoffs = [](std::int64_t minimum) -> Screen {
        return [minimum](const Program& p) {
            return grounded_end(p) && support(p) == "low" && !local_counts(p).J && local_counts(p).R < minimum
                       ? json(R"({"reason": "no_program"})")
                       : Value{nullptr};
        };
    };
    std::vector<bool> fits;
    for (std::int64_t minimum : {3, 4}) {
        SCOPED_TRACE("minimum=" + std::to_string(minimum));
        const Outcome r = frontier(s, screened(runoffs(minimum)));
        const Value record = only(with_key(r.state, search_key));
        fits.push_back(minimum + as_int(key(record, "A")) < bound);
        EXPECT_TRUE(json_eq(array({integer_value(bound), fits.back() ? integer_value(minimum) : kNull, text(fits.back() ? "kept" : "unreached")}),
                          array({key(record, "N"), key(record, "k"), key(record, "outcome")})));
    }
    // One run count fits under the bound and the next does not.
    EXPECT_EQ((std::vector<bool>{true, false}), fits);
}

TEST(FasterTakeoffTests, WhenNBlockDiesNWidensToTheNextLanding) {
    // a is a quick landing, b a slow one; goal needs three run ticks (screen), so it only fits under b's N.
    // The goal sits at x 3.5: with the real gate the three-run-tick jump reaches it there, not at x 5.
    const Scene s = prepare_scene(request("[-10, -5, -10, 20, 12, 10]", kRunning,
                                          {block("start", box({-2, 0, -2, 3, 1, 2})), block("goal", box({3.5, 1, -1, 4.5, 2, 1})),
                                           block("a", box({0, 0, 2, 1, 1.5, 3})), block("b", box({0, -2, -4, 1, -1, -3}))},
                                          R"({"types": ["normal"], "maxInputs": 40})"));
    // N comes from the jump-now landings only.
    const auto landing = [](const Continuation& state, const char* name) {
        return min_of(durations(state.pending, [name](const Program& p) { return support(p) == name && local_counts(p).J; }));
    };
    Outcome r = frontier(s, screened(late(3)));
    const Value goal = text(R"(["anchor", "goal"])");
    EXPECT_TRUE(json_eq(json("[[], []]"), array({array(to_values(r.emitted)), candidates(r.state, kNull, goal)})));
    EXPECT_TRUE(contains(reserves(r.state), json(R"(["widen", null, null])")));
    const std::int64_t na = landing(r.state, "a"), nb = landing(r.state, "b");
    Options o = screened(late(3));
    o.continuation = without(r.state, [](const Program& p) { return support(p) == "a"; });
    r = frontier(s, o);
    EXPECT_TRUE(json_eq(json("[3]"), runs(r.emitted)));
    Array widened;
    for (const Value& rec : logs(r.state))
        if (test::is(key(rec, "outcome"), "kept") && json_eq(goal, key(rec, "key")))
            widened.push_back(array({key(rec, "key"), key(rec, "k"), key(rec, "lower"), key(rec, "N"), key(rec, "round")}));
    EXPECT_TRUE(json_eq(array({array({goal, integer_value(3), integer_value(na), integer_value(nb), integer_value(1)})}), array(widened)));
}

TEST(FasterTakeoffTests, DeadlineInsideTheFasterTakeoffStepRedoesItOnResume) {
    const Scene s = step35();
    const Screen late3 = late(3);
    const Outcome whole = frontier(s, screened(late3));
    const Outcome interrupted = frontier(s, screened([&late3](const Program& p) {
        if (local_counts(p).R >= 2) throw Timeout(Termination::deadline);
        return late3(p);
    }));
    EXPECT_TRUE(json_eq(json(R"(["deadline", [], [0], []])"),
                      array({codec::encode(interrupted.termination), array(to_values(interrupted.emitted)),
                             runs(interrupted.state.pending), reserves(interrupted.state)})));
    ASSERT_TRUE(interrupted.state.expansion.has_value());
    // The take-off step runs after the expansion's types (kind == types.size()), from cursor 0.
    EXPECT_EQ(static_cast<std::int64_t>(movement_settings(s).domain.types.size()),
              interrupted.state.expansion->kind);
    EXPECT_EQ(0, interrupted.state.expansion->cursor);
    // The resumed call also expands one more queued program; arrivals stay alive so no reserve fires.
    Options o = screened(late3);
    o.continuation = test::saved_and_resumed(interrupted.state);
    o.keep_emitted = true;
    const Outcome rest = frontier(s, o);
    std::vector<Program> first_jumps;
    for (const Program& p : rest.emitted)
        if (local_counts(p).J == 1) first_jumps.push_back(p);
    EXPECT_TRUE(json_eq(search_keys(whole.emitted), search_keys(first_jumps)));
    EXPECT_TRUE(json_eq(reserves(whole.state), reserves(rest.state)));
    const auto root = [](const Continuation& state) {
        Array out;
        for (const Value& rec : logs(state))
            if (is_null(key(rec, "node"))) out.push_back(rec);
        return array(out);
    };
    EXPECT_TRUE(json_eq(root(whole.state), root(rest.state)));
}

// A built move as "cases|jump|support@duration" (support "air" while airborne).
std::string move_text(const Program& p) {
    std::string cases;
    for (const CaseEvent& e : p.profile.case_events) cases += (cases.empty() ? "" : "+") + as_text(codec::encode(e.movement_case));
    return cases + "|" + (any_jump(p) ? "jump" : "run") + "|" + (grounded_end(p) ? support(p) : "air") + "@" +
           std::to_string(duration(p));
}

// The moves the frame start's expansion builds, emitted, queued or held behind a forward side (move_text), sorted.
Value built(const Outcome& outcome) {
    const Continuation& state = outcome.state;
    std::vector<Program> programs = outcome.emitted;
    programs.insert(programs.end(), state.pending.begin(), state.pending.end());
    programs.insert(programs.end(), state.ready.begin(), state.ready.end());
    for (const SideReserve& reserve : state.side_reserves.value_or(std::vector<SideReserve>{}))
        programs.insert(programs.end(), reserve.programs.begin(), reserve.programs.end());
    std::vector<std::string> out;
    for (const Program& p : programs) out.push_back(move_text(p));
    std::sort(out.begin(), out.end());
    Array values;
    for (const std::string& s : out) values.push_back(text(s));
    return array(values);
}

TEST(FasterTakeoffTests, EachSteppingFixturesFrameStartBuildsTheseMoves) {
    // Ordinary moves and faster take-offs from each stepping fixture's start, as they are built today.
    const std::map<std::string, std::string> expected{
        {"blip", R"(["blip|jump|goal@12", "blip|jump|goal@12", "corner_blip|jump|@12", "corner_blip|jump|@12",
                     "slab_boost|jump|air@7", "|jump|goal@10", "|jump|start@12"])"},
        {"blip_up", R"(["blip_up|jump|@15", "blip_up|jump|@15", "blip_up|jump|@15", "blip_up|jump|@15",
                        "corner_blip_up|jump|@15", "corner_blip_up|jump|@15", "corner_blip_up|jump|@15",
                        "corner_blip_up|jump|@15", "|jump|goal@15", "|jump|higher@15", "|jump|start@12",
                        "|run|goal@10", "|run|higher@10"])"},
        {"corner_blip", R"(["blip|jump|higher@14", "blip|jump|higher@14", "blip|jump|higher@14", "blip|jump|higher@14",
                            "corner_blip|jump|@14", "corner_blip|jump|@14", "corner_blip|jump|@14",
                            "corner_blip|jump|@14", "|jump|goal@14", "|jump|higher@13", "|jump|start@12",
                            "|run|goal@8"])"},
        {"corner_blip_up", R"(["blip_up|jump|@14", "blip_up|jump|@14", "blip_up|jump|@14", "blip_up|jump|@14",
                               "corner_blip_up|jump|@14", "corner_blip_up|jump|@14", "corner_blip_up|jump|@14",
                               "corner_blip_up|jump|@14", "|jump|goal@14", "|jump|higher@14", "|jump|start@12",
                               "|run|goal@8"])"},
        {"corner_jump_cancel", R"(["blip|jump|obstacle@12", "blip|jump|obstacle@12", "blip|jump|obstacle@12",
                                   "blip|jump|obstacle@12", "blip|jump|obstacle@12", "blip|jump|obstacle@12",
                                   "blip|jump|obstacle@12", "blip|jump|obstacle@12", "corner_blip|jump|@12",
                                   "corner_blip|jump|@12", "corner_blip|jump|@12", "corner_blip|jump|@12",
                                   "corner_blip|jump|@12", "corner_blip|jump|@12", "corner_blip|jump|@12",
                                   "corner_blip|jump|@12", "corner_jump_cancel|jump|air@1", "normal_step|run|obstacle@1",
                                   "slab_boost|jump|air@1", "|jump|goal@12", "|jump|obstacle@10",
                                   "|jump|start@12"])"},
        {"grind", R"(["grind|jump|air@1", "|jump|goal@12", "|jump|start@12"])"},
        {"normal_step", R"(["blip|jump|goal@12", "blip|jump|goal@12", "blip|jump|goal@12", "corner_blip|jump|@12",
                            "corner_blip|jump|@12", "corner_blip|jump|@12", "corner_blip|jump|@12",
                            "normal_step|run|goal@1", "slab_boost|jump|air@1", "|jump|goal@10", "|jump|start@12"])"},
        {"slab_boost", R"(["blip|jump|goal@12", "blip|jump|goal@12", "blip|jump|goal@12", "corner_blip|jump|@12",
                           "corner_blip|jump|@12", "corner_blip|jump|@12", "corner_blip|jump|@12",
                           "normal_step|run|goal@1", "slab_boost|jump|air@1", "|jump|goal@10", "|jump|start@12"])"}};
    for (const auto& [name, moves] : expected) {
        SCOPED_TRACE(name);
        const Value raw = key(test::stepping_fixture(name), "request");
        const Scene scene = prepare_scene(
            object(with(fields(raw), "movementSearch", json(R"({"types": ["normal", "ceiling", "stepping"]})"))));
        const Value found = built(frontier(scene));
        EXPECT_TRUE(json_eq(json(moves), found)) << dumps(found, false, true);
    }
}

// The frame start's ledger, each move as "source from>face run/ticks jump|step case via", sorted.
Value ledger(const Continuation& state) {
    std::vector<std::string> out;
    if (state.ledger)
        for (const auto& [arrival, moves] : state.ledger->items) {
            EXPECT_EQ(std::string(kFrameStart), arrival);
            for (const LedgerMove& m : moves) {
                const Value row = codec::encode(m);
                out.push_back(as_text(key(row, "source")) + " " + m.from + ">" + m.face + " " +
                              std::to_string(m.run_ticks) + "/" + std::to_string(m.ticks) + " " +
                              (m.jump ? "jump" : "step") + " " + (m.movement_case ? as_text(key(row, "case")) : "-") +
                              " " + m.via.value_or("-"));
                EXPECT_TRUE(m.node.has_value());
            }
        }
    std::sort(out.begin(), out.end());
    Array values;
    for (const std::string& s : out) values.push_back(text(s));
    return array(values);
}

// A stepping fixture's scene with the movement types the frontier runs.
Scene stepping_scene(const std::string& name) {
    const Value raw = key(test::stepping_fixture(name), "request");
    return prepare_scene(
        object(with(fields(raw), "movementSearch", json(R"({"types": ["normal", "ceiling", "stepping"]})"))));
}

TEST(LedgerTests, EachSteppingFixturesFrameStartRecordsItsJumpsAndStepsUp) {
    // Against EachSteppingFixturesFrameStartBuildsTheseMoves: each side of a move is its own row, a move landing on
    // several faces has a row per face (corner jump cancel, slab boost, grind), and walk-offs and the moves ending at
    // their case's contact on no face (blip-ups, corner blips) have none.
    const std::map<std::string, std::string> expected{
        {"blip", R"(["faster_takeoff start>goal 6/8 jump slab_boost goal", "ordinary start>goal 0/10 jump - -",
                     "ordinary start>goal 0/12 jump blip goal", "ordinary start>goal 0/12 jump blip goal",
                     "ordinary start>start 0/12 jump - -"])"},
        {"blip_up", R"(["ordinary start>goal 0/15 jump - -", "ordinary start>higher 0/15 jump - -",
                        "ordinary start>start 0/12 jump - -"])"},
        {"corner_blip", R"(["ordinary start>goal 0/14 jump - -", "ordinary start>higher 0/13 jump - -",
                            "ordinary start>higher 0/14 jump blip higher", "ordinary start>higher 0/14 jump blip higher",
                            "ordinary start>higher 0/14 jump blip higher", "ordinary start>higher 0/14 jump blip higher",
                            "ordinary start>start 0/12 jump - -"])"},
        {"corner_blip_up", R"(["ordinary start>goal 0/14 jump - -", "ordinary start>higher 0/14 jump - -",
                               "ordinary start>start 0/12 jump - -"])"},
        {"corner_jump_cancel", R"(["faster_takeoff start>obstacle 1/1 step normal_step obstacle",
                                   "ordinary start>goal 0/12 jump - -",
                                   "ordinary start>goal 0/2 jump corner_jump_cancel obstacle",
                                   "ordinary start>goal 0/5 jump slab_boost obstacle",
                                   "ordinary start>obstacle 0/10 jump - -",
                                   "ordinary start>obstacle 0/12 jump blip obstacle",
                                   "ordinary start>obstacle 0/12 jump blip obstacle",
                                   "ordinary start>obstacle 0/12 jump blip obstacle",
                                   "ordinary start>obstacle 0/12 jump blip obstacle",
                                   "ordinary start>obstacle 0/12 jump blip obstacle",
                                   "ordinary start>obstacle 0/12 jump blip obstacle",
                                   "ordinary start>obstacle 0/12 jump blip obstacle",
                                   "ordinary start>obstacle 0/12 jump blip obstacle",
                                   "ordinary start>obstacle 0/2 jump corner_jump_cancel obstacle",
                                   "ordinary start>obstacle 0/2 jump slab_boost obstacle",
                                   "ordinary start>start 0/12 jump - -",
                                   "ordinary start>start 0/2 jump corner_jump_cancel obstacle"])"},
        {"grind", R"(["ordinary start>goal 0/12 jump - -", "ordinary start>goal 0/2 jump grind ceiling under",
                      "ordinary start>start 0/12 jump - -", "ordinary start>start 0/2 jump grind ceiling under"])"},
        {"normal_step", R"(["faster_takeoff start>goal 1/1 step normal_step goal", "ordinary start>goal 0/10 jump - -",
                            "ordinary start>goal 0/12 jump blip goal", "ordinary start>goal 0/12 jump blip goal",
                            "ordinary start>goal 0/12 jump blip goal", "ordinary start>goal 0/2 jump slab_boost goal",
                            "ordinary start>start 0/12 jump - -"])"},
        {"slab_boost", R"(["faster_takeoff start>goal 1/1 step normal_step goal", "ordinary start>goal 0/10 jump - -",
                           "ordinary start>goal 0/12 jump blip goal", "ordinary start>goal 0/12 jump blip goal",
                           "ordinary start>goal 0/12 jump blip goal", "ordinary start>goal 0/2 jump slab_boost goal",
                           "ordinary start>start 0/12 jump - -"])"}};
    for (const auto& [name, moves] : expected) {
        SCOPED_TRACE(name);
        const Value found = ledger(frontier(stepping_scene(name)).state);
        EXPECT_TRUE(json_eq(json(moves), found)) << dumps(found, false, true);
    }
}

TEST(LedgerTests, EachMoveNamesABuiltChildAndTheLedgerIsSavedWithTheState) {
    const Outcome out = frontier(stepping_scene("corner_jump_cancel"));
    std::vector<Program> built = out.emitted;
    built.insert(built.end(), out.state.pending.begin(), out.state.pending.end());
    for (const SideReserve& reserve : out.state.side_reserves.value_or(std::vector<SideReserve>{}))
        built.insert(built.end(), reserve.programs.begin(), reserve.programs.end());
    std::set<std::string> nodes;
    for (const Program& p : built)
        if (is_truthy(node_value(p))) nodes.insert(as_text(node_value(p)));
    for (const LedgerMove& m : out.state.ledger.value().items.at(0).second) EXPECT_EQ(1u, nodes.count(m.node.value()));
    const Continuation resumed = test::saved_and_resumed(out.state);
    EXPECT_TRUE(json_eq(codec::encode(out.state.ledger.value()), codec::encode(resumed.ledger.value())));
}

TEST(LedgerTests, AScreenedLandingIsNotRecorded) {
    // With every landing on the goal ruled out, the jumps onto it and the slab boost's landing on it are never built.
    Options o = screened([](const Program& p) { return support(p) == "goal" ? json(R"({"reason": "no_program"})") : kNull; });
    const Value found = ledger(frontier(stepping_scene("normal_step"), o).state);
    EXPECT_TRUE(json_eq(json(R"(["ordinary start>start 0/12 jump - -"])"), found)) << dumps(found, false, true);
}

// Guide points from the start position to the middle of the goal face, so each decision has a natural fit.
std::vector<GuidePoint> start_to_goal(const Scene& scene) {
    InteractionGate gate(scene);
    double x0 = INFINITY, z0 = INFINITY, x1 = -INFINITY, z1 = -INFINITY;
    for (const Region& r : gate.geometry().goal_face(scene).regions) {
        x0 = std::min(x0, r[0]);
        z0 = std::min(z0, r[1]);
        x1 = std::max(x1, r[2]);
        z1 = std::max(z1, r[3]);
    }
    const auto& at = scene.initial.position;
    return {GuidePoint{at[0], at[1], at[2]}, GuidePoint{(x0 + x1) / 2, at[1], (z0 + z1) / 2}};
}

// A run of a stepping fixture from its start toward its goal with every node solve failing and no arrival kept.
Outcome all_failing(const Scene& scene, std::int64_t max_prefixes = 500) {
    Options o;
    o.guide = start_to_goal(scene);
    o.max_prefixes = max_prefixes;
    o.evaluate = [](const Program&) { return NodeStatus::oracle_rejected; };
    return frontier(scene, o);
}

const Ladder& frame_start_ladder(const Continuation& state) {
    const Ladder* ladder = state.ladders.value().find(std::string(kFrameStart));
    if (!ladder) throw std::out_of_range("no ladder at the frame start");
    return *ladder;
}

TEST(LadderTests, AFeasibleMoveOntoTheAnchorOrFasterTakeoffClosesIt) {
    const Scene s = stepping_scene("normal_step");
    Options o;
    o.guide = start_to_goal(s);
    o.max_prefixes = 20;
    const Outcome r = frontier(s, o);
    EXPECT_EQ(LadderState::closed, frame_start_ladder(r.state).state);
    for (const Program& p : r.taken) EXPECT_FALSE(p.notes.ladder.has_value());
}

TEST(LadderTests, ItWaitsWhileAnArrivalOntoTheAnchorIsAliveAndAValidatedOneClosesIt) {
    const Scene s = stepping_scene("normal_step");
    Options o;
    o.guide = start_to_goal(s);
    o.max_prefixes = 500;
    o.keep_emitted = true;
    o.evaluate = [](const Program&) { return NodeStatus::oracle_rejected; };
    const Outcome alive = frontier(s, o);
    const Ladder& waiting = frame_start_ladder(alive.state);
    EXPECT_EQ(LadderState::waiting, waiting.state);
    EXPECT_FALSE(waiting.watch.empty());
    for (const Program& p : alive.taken) EXPECT_FALSE(p.notes.ladder.has_value());
    // The DFS validated an arrival onto the goal: the ladder never starts.
    Continuation saved = test::saved_and_resumed(alive.state);
    ASSERT_FALSE(alive.emitted.empty());
    ASSERT_TRUE(alive.emitted.front().notes.decision_node.has_value());
    ASSERT_TRUE(alive.emitted.front().notes.decision_node->has_value());
    if (!saved.succeeded_nodes) saved.succeeded_nodes.emplace();
    saved.succeeded_nodes->push_back(**alive.emitted.front().notes.decision_node);
    o.keep_emitted = false;
    o.continuation = saved;
    const Outcome after = frontier(s, o);
    EXPECT_EQ(LadderState::closed, frame_start_ladder(after.state).state);
    for (const Program& p : after.taken) EXPECT_FALSE(p.notes.ladder.has_value());
}

TEST(LadderTests, WhenEveryMoveFailsItsStratsComeOneAtATimeInOrder) {
    const Outcome r = all_failing(stepping_scene("normal_step"));
    const Ladder& ladder = frame_start_ladder(r.state);
    EXPECT_EQ(LadderState::over, ladder.state);
    ASSERT_FALSE(ladder.strats.empty());
    // The anchor never joins the held set.
    for (const std::string& face : ladder.held.value().faces) EXPECT_NE("goal", face);
    std::int64_t last = 0;
    std::size_t strat_moves = 0;
    for (const Program& p : r.taken)
        if (p.notes.ladder) {
            EXPECT_GE(p.notes.ladder->strat, last);
            EXPECT_LT(p.notes.ladder->strat, static_cast<std::int64_t>(ladder.strats.size()));
            last = p.notes.ladder->strat;
            ++strat_moves;
        }
    EXPECT_GT(strat_moves, 0u);
    // The ladder and the strat notes are saved with the state.
    const Outcome midway = all_failing(stepping_scene("normal_step"), 12);
    const Continuation resumed = test::saved_and_resumed(midway.state);
    EXPECT_TRUE(json_eq(codec::encode(midway.state.ladders.value()), codec::encode(resumed.ladders.value())));
    EXPECT_TRUE(json_eq(codec::encode(midway.state.pending), codec::encode(resumed.pending)));
}

TEST(LadderTests, WithoutAMoveOntoTheAnchorThereIsNoLadder) {
    Options o = screened([](const Program& p) { return support(p) == "goal" ? json(R"({"reason": "no_program"})") : kNull; });
    const Scene s = stepping_scene("normal_step");
    o.guide = start_to_goal(s);
    o.max_prefixes = 500;
    o.evaluate = [](const Program&) { return NodeStatus::oracle_rejected; };
    const Outcome r = frontier(s, o);
    EXPECT_FALSE(r.state.ladders.has_value());
}

TEST(LadderTests, AStepUpIsBuiltInEveryPlacementOfItsRunTicks) {
    // corner_jump_cancel's start steps up onto obstacle: each strat of r run ticks with that step builds its r
    // placements (the step on run tick 1 to r), each its own move.
    const Outcome r = all_failing(stepping_scene("corner_jump_cancel"));
    const Ladder& ladder = frame_start_ladder(r.state);
    std::size_t stepped = 0;
    for (std::size_t i = 0; i < ladder.strats.size(); ++i) {
        const Strat& strat = ladder.strats[i];
        if (strat.steps != std::vector<std::string>{"obstacle"}) continue;
        ++stepped;
        std::set<std::int64_t> placements;
        for (const Program& p : r.taken)
            if (p.notes.ladder && p.notes.ladder->strat == static_cast<std::int64_t>(i) && p.notes.ladder->steps == 1 &&
                support(p) == "obstacle" && !any_jump(p))
                placements.insert(duration(p));
        std::set<std::int64_t> expected;
        for (std::int64_t t = 1; t <= strat.run_ticks; ++t) expected.insert(t);
        EXPECT_EQ(expected, placements) << i;
    }
    EXPECT_GT(stepped, 0u);
}

// Every ordinary node and every move onto the goal fails; a strat's move landing anywhere else solves while the strat
// has made at most two jumps (the harness never moves a solved point, so every short hop would keep fitting up to the
// horizon).
NodeStatus held_moves_solve(const Program& p) {
    return p.notes.ladder && support(p) != "goal" && p.notes.ladder->jumps <= 2 ? NodeStatus::feasible
                                                                                : NodeStatus::oracle_rejected;
}

TEST(LadderTests, EachSteppingFixturesStratMovesWhenHeldMovesSolveAndMovesOntoTheGoalFail) {
    // With held_moves_solve: the frame start's ladder moves as "strat move_text", in the order they are solved, until
    // the search is exhausted.
    const std::map<std::string, std::string> expected{
        {"blip", R"(["0 |jump|goal@11", "0 blip|jump|goal@13", "0 blip|jump|goal@13", "0 blip|jump|goal@13"])"},
        {"blip_up", R"(["0 |jump|goal@16", "1 |jump|goal@17", "2 |jump|goal@18", "3 |run|goal@11", "3 |jump|goal@19",
                        "4 |jump|start@12", "4 |jump|goal@19", "4 |jump|goal@27"])"},
        {"corner_blip", R"(["0 |jump|goal@15", "1 |jump|goal@16", "2 |jump|goal@17", "3 |run|goal@9",
                            "3 |jump|goal@18", "4 |jump|start@12", "4 |jump|goal@17", "4 |jump|goal@26"])"},
        {"corner_blip_up", R"(["0 |jump|goal@15", "1 |jump|goal@16", "2 |jump|goal@17", "3 |run|goal@9",
                               "3 |jump|goal@18", "4 |jump|start@12", "4 |jump|goal@17", "4 |jump|goal@26"])"},
        {"corner_jump_cancel", R"(["0 |jump|goal@13", "0 slab_boost|jump|air@2", "0 slab_boost|jump|goal@6",
                                   "0 corner_jump_cancel|jump|air@2", "0 corner_jump_cancel|jump|goal@3",
                                   "1 normal_step|run|obstacle@1", "1 normal_step|jump|goal@14",
                                   "2 slab_boost|jump|air@1", "2 slab_boost|jump|obstacle@2",
                                   "2 slab_boost|jump|goal@6", "2 slab_boost|jump|goal@15",
                                   "3 corner_jump_cancel|jump|air@1", "3 corner_jump_cancel|jump|start@2",
                                   "3 corner_jump_cancel|jump|goal@14", "3 corner_jump_cancel+slab_boost|jump|air@3",
                                   "3 corner_jump_cancel+slab_boost|jump|goal@7",
                                   "3 corner_jump_cancel+corner_jump_cancel|jump|air@3",
                                   "3 corner_jump_cancel+corner_jump_cancel|jump|goal@4",
                                   "3 corner_jump_cancel+slab_boost|jump|air@3",
                                   "3 corner_jump_cancel+slab_boost|jump|goal@7", "4 slab_boost|jump|air@2",
                                   "4 slab_boost|jump|obstacle@3", "4 slab_boost|jump|goal@7",
                                   "4 slab_boost|jump|goal@16", "5 corner_jump_cancel|jump|air@2",
                                   "5 corner_jump_cancel|jump|start@3", "5 corner_jump_cancel|jump|goal@15",
                                   "5 corner_jump_cancel+slab_boost|jump|air@4",
                                   "5 corner_jump_cancel+slab_boost|jump|goal@8",
                                   "5 corner_jump_cancel+corner_jump_cancel|jump|air@4",
                                   "5 corner_jump_cancel+corner_jump_cancel|jump|goal@5",
                                   "5 corner_jump_cancel+slab_boost|jump|air@4",
                                   "5 corner_jump_cancel+slab_boost|jump|goal@8",
                                   "10 corner_jump_cancel+slab_boost|jump|air@3",
                                   "10 corner_jump_cancel+slab_boost|jump|air@3",
                                   "10 corner_jump_cancel+slab_boost|jump|obstacle@4",
                                   "10 corner_jump_cancel+slab_boost|jump|goal@8",
                                   "10 corner_jump_cancel+slab_boost|jump|goal@17",
                                   "10 corner_jump_cancel+slab_boost|jump|obstacle@4",
                                   "10 corner_jump_cancel+slab_boost|jump|goal@8",
                                   "10 corner_jump_cancel+slab_boost|jump|goal@17",
                                   "11 corner_jump_cancel+corner_jump_cancel|jump|air@3",
                                   "11 corner_jump_cancel+corner_jump_cancel|jump|start@4",
                                   "11 corner_jump_cancel+corner_jump_cancel|jump|goal@16",
                                   "11 corner_jump_cancel+corner_jump_cancel+slab_boost|jump|air@5",
                                   "11 corner_jump_cancel+corner_jump_cancel+slab_boost|jump|goal@9",
                                   "11 corner_jump_cancel+corner_jump_cancel+corner_jump_cancel|jump|air@5",
                                   "11 corner_jump_cancel+corner_jump_cancel+corner_jump_cancel|jump|goal@6",
                                   "11 corner_jump_cancel+corner_jump_cancel+slab_boost|jump|air@5",
                                   "11 corner_jump_cancel+corner_jump_cancel+slab_boost|jump|goal@9",
                                   "14 corner_jump_cancel+slab_boost|jump|air@4",
                                   "14 corner_jump_cancel+slab_boost|jump|air@4",
                                   "14 corner_jump_cancel+slab_boost|jump|obstacle@5",
                                   "14 corner_jump_cancel+slab_boost|jump|goal@9",
                                   "14 corner_jump_cancel+slab_boost|jump|goal@18",
                                   "14 corner_jump_cancel+slab_boost|jump|obstacle@5",
                                   "14 corner_jump_cancel+slab_boost|jump|goal@9",
                                   "14 corner_jump_cancel+slab_boost|jump|goal@18",
                                   "15 corner_jump_cancel+corner_jump_cancel|jump|air@4",
                                   "15 corner_jump_cancel+corner_jump_cancel|jump|start@5",
                                   "15 corner_jump_cancel+corner_jump_cancel|jump|goal@17",
                                   "15 corner_jump_cancel+corner_jump_cancel+slab_boost|jump|air@6",
                                   "15 corner_jump_cancel+corner_jump_cancel+slab_boost|jump|goal@10",
                                   "15 corner_jump_cancel+corner_jump_cancel+corner_jump_cancel|jump|air@6",
                                   "15 corner_jump_cancel+corner_jump_cancel+corner_jump_cancel|jump|goal@7",
                                   "15 corner_jump_cancel+corner_jump_cancel+slab_boost|jump|air@6",
                                   "15 corner_jump_cancel+corner_jump_cancel+slab_boost|jump|goal@10",
                                   "18 corner_jump_cancel+corner_jump_cancel+slab_boost|jump|air@5",
                                   "18 corner_jump_cancel+corner_jump_cancel+slab_boost|jump|air@5",
                                   "19 corner_jump_cancel+corner_jump_cancel+corner_jump_cancel|jump|air@5",
                                   "22 corner_jump_cancel+corner_jump_cancel+slab_boost|jump|air@6",
                                   "22 corner_jump_cancel+corner_jump_cancel+slab_boost|jump|air@6",
                                   "23 corner_jump_cancel+corner_jump_cancel+corner_jump_cancel|jump|air@6"])"},
        {"grind", R"(["0 grind|jump|air@1", "0 grind|jump|start@2", "0 grind|jump|goal@14", "0 grind|jump|air@3",
                      "0 grind|jump|goal@5", "0 grind+grind|jump|air@3", "0 grind+grind|jump|goal@4"])"},
        {"normal_step", R"(["0 normal_step|run|goal@2", "0 |jump|goal@11", "0 blip|jump|goal@13",
                            "0 blip|jump|goal@13", "0 blip|jump|goal@13", "0 slab_boost|jump|air@2",
                            "0 slab_boost|jump|goal@3", "1 normal_step|run|goal@3", "1 |jump|goal@12",
                            "1 blip|jump|goal@14", "1 blip|jump|goal@14", "1 blip|jump|goal@14",
                            "1 slab_boost|jump|air@3", "1 slab_boost|jump|goal@4", "2 |jump|start@12",
                            "2 normal_step|jump|goal@13", "2 normal_step|jump|goal@13", "2 normal_step|jump|goal@13",
                            "2 |jump|goal@22", "2 blip|jump|goal@24", "2 blip|jump|goal@24", "2 blip|jump|goal@24",
                            "2 slab_boost|jump|air@13", "2 slab_boost|jump|goal@14", "2 slab_boost|jump|air@13",
                            "2 slab_boost|jump|goal@14", "2 slab_boost|jump|air@13", "2 slab_boost|jump|goal@14"])"},
        {"slab_boost", R"(["0 normal_step|run|goal@2", "0 |jump|goal@11", "0 blip|jump|goal@13",
                           "0 blip|jump|goal@13", "0 blip|jump|goal@13", "0 slab_boost|jump|air@2",
                           "0 slab_boost|jump|goal@3", "1 normal_step|run|goal@3", "1 |jump|goal@12",
                           "1 blip|jump|goal@14", "1 blip|jump|goal@14", "1 blip|jump|goal@14",
                           "1 slab_boost|jump|air@3", "1 slab_boost|jump|goal@4", "2 |jump|start@12",
                           "2 normal_step|jump|goal@13", "2 normal_step|jump|goal@13", "2 normal_step|jump|goal@13",
                           "2 |jump|goal@22", "2 blip|jump|goal@24", "2 blip|jump|goal@24", "2 blip|jump|goal@24",
                           "2 slab_boost|jump|air@13", "2 slab_boost|jump|goal@14", "2 slab_boost|jump|air@13",
                           "2 slab_boost|jump|goal@14", "2 slab_boost|jump|air@13", "2 slab_boost|jump|goal@14"])"}};
    for (const auto& [name, moves] : expected) {
        SCOPED_TRACE(name);
        const Scene scene = stepping_scene(name);
        Options o;
        o.guide = start_to_goal(scene);
        o.max_prefixes = 500;
        o.evaluate = held_moves_solve;
        const Outcome out = frontier(scene, o);
        EXPECT_EQ(Termination::exhausted, out.termination);
        Array found;
        for (const Program& p : out.taken)
            if (p.notes.ladder) found.push_back(text(std::to_string(p.notes.ladder->strat) + " " + move_text(p)));
        EXPECT_TRUE(json_eq(json(moves), array(found))) << dumps(array(found), false, true);
    }
}

// corner_jump_cancel with held_moves_solve, except that the corner jump cancel's landing back on start goes through
// `landing` (it may set its solved state).
Outcome cancel_landing(const std::function<NodeStatus(Program&)>& landing) {
    const Scene scene = stepping_scene("corner_jump_cancel");
    Options o;
    o.guide = start_to_goal(scene);
    o.max_prefixes = 500;
    o.evaluate = [landing](Program& p) {
        if (held_moves_solve(p) != NodeStatus::feasible) return NodeStatus::oracle_rejected;
        if (p.notes.ladder->jumps == 1 && support(p) == "start") return landing(p);
        return NodeStatus::feasible;
    };
    return frontier(scene, o);
}

// The ladder's strats whose first jump is the corner jump cancel landing on start and that have a second jump.
std::vector<std::int64_t> after_the_cancel(const Ladder& ladder) {
    std::vector<std::int64_t> out;
    for (std::size_t i = 0; i < ladder.strats.size(); ++i) {
        const Strat& s = ladder.strats[i];
        if (s.jumps.size() == 2 && s.jumps[0].kind == JumpKind::corner_jump_cancel && s.jumps[0].to == "start")
            out.push_back(static_cast<std::int64_t>(i));
    }
    return out;
}

bool built_strat(const Outcome& out, std::int64_t strat) {
    return std::any_of(out.taken.begin(), out.taken.end(),
                       [&](const Program& p) { return p.notes.ladder && p.notes.ladder->strat == strat; });
}

TEST(LadderTests, ALandingsNextJumpsAreFittedFromItsOwnSolvedState) {
    // Far behind the guide, at rest, every next jump fits, the 12-tick hop included, and is built in solve order.
    const Outcome far = cancel_landing([](Program& p) {
        p.notes.decision_point = std::vector<double>{-1000., -1000.};
        p.notes.decision_velocity = std::vector<double>{0., 0.};
        return NodeStatus::feasible;
    });
    const Ladder& roomy = frame_start_ladder(far.state);
    const std::vector<std::int64_t> extended = after_the_cancel(roomy);
    ASSERT_FALSE(extended.empty());
    bool hop = false;
    for (std::int64_t i : extended) {
        const Strat& s = roomy.strats[static_cast<std::size_t>(i)];
        EXPECT_TRUE(s.fits);
        EXPECT_FALSE(s.end);
        EXPECT_TRUE(built_strat(far, i)) << i;
        hop = hop || s.jumps[1].airtime == 12;
    }
    EXPECT_TRUE(hop);
    // Moving fast toward the guide, none fits: the first of them in solve order is the end strat, the ladder's last.
    const Outcome fast = cancel_landing([](Program& p) {
        const std::vector<GuidePoint> guide = start_to_goal(stepping_scene("corner_jump_cancel"));
        const double dx = guide[1][0] - guide[0][0], dz = guide[1][2] - guide[0][2], length = std::hypot(dx, dz);
        p.notes.decision_velocity = std::vector<double>{100. * dx / length, 100. * dz / length};
        return NodeStatus::feasible;
    });
    const Ladder& tight = frame_start_ladder(fast.state);
    EXPECT_EQ(LadderState::over, tight.state);
    std::vector<std::int64_t> ends;
    for (std::int64_t i : after_the_cancel(tight)) {
        const Strat& s = tight.strats[static_cast<std::size_t>(i)];
        EXPECT_FALSE(s.fits);
        if (s.end) ends.push_back(i);
        else EXPECT_FALSE(built_strat(fast, i)) << i;
    }
    ASSERT_EQ(1u, ends.size());
    const Strat& end = tight.strats[static_cast<std::size_t>(ends[0])];
    EXPECT_EQ(JumpKind::slab_boost, end.jumps[1].kind);
    std::optional<std::int64_t> last;
    for (const Program& p : fast.taken)
        if (p.notes.ladder) last = p.notes.ladder->strat;
    EXPECT_EQ(ends[0], last);
}

TEST(LadderTests, AFailedLandingEndsEveryStratThroughIt) {
    // The corner jump cancel's landing fails: no strat with a jump after it is queued, fitting or not, so neither a
    // second jump nor the end strat goes through it; the slab boost's landing still adds its own.
    const Outcome out = cancel_landing([](Program&) { return NodeStatus::oracle_rejected; });
    const Ladder& ladder = frame_start_ladder(out.state);
    EXPECT_EQ(LadderState::over, ladder.state);
    EXPECT_TRUE(after_the_cancel(ladder).empty());
    std::size_t second = 0;
    for (const Strat& s : ladder.strats)
        if (s.jumps.size() == 2) {
            ++second;
            EXPECT_EQ(JumpKind::slab_boost, s.jumps[0].kind);
        }
    EXPECT_GT(second, 0u);
}

TEST(LadderTests, AStratsFlightsLandOnlyOnItsTargetAndNothingBackwardIsHeld) {
    // Each fixture with held moves solving: every strat move that lands stands on its note's face (a held jump's
    // target face, or the goal for a move onto it), mid-air continuations included, and no backward move of a strat
    // waits among the held alternatives.
    for (const std::string name : {"blip", "blip_up", "corner_blip", "corner_blip_up", "corner_jump_cancel", "grind",
                                   "normal_step", "slab_boost"}) {
        SCOPED_TRACE(name);
        const Scene scene = stepping_scene(name);
        Options o;
        o.guide = start_to_goal(scene);
        o.max_prefixes = 500;
        o.evaluate = held_moves_solve;
        const Outcome out = frontier(scene, o);
        for (const Program& p : out.taken)
            if (p.notes.ladder && grounded_end(p)) EXPECT_EQ(p.notes.ladder->face, support(p)) << move_text(p);
        for (const auto& [_, held] : out.state.alternatives.value().items)
            for (const Program& p : held.programs)
                EXPECT_FALSE(p.notes.ladder && p.notes.held_backward) << move_text(p);
    }
}

TEST(LadderTests, AStratsSlabBoostOffALandingReachesItsMoveOntoTheGoal) {
    // corner_jump_cancel: the corner jump cancel back onto start, then the slab boost onto the obstacle face. The
    // same slab boost is also one of the cancel's moves onto the goal; that move now lands only on the goal, so this
    // strat builds its own landing on the obstacle face and its move onto the goal from there.
    const Outcome out = cancel_landing([](Program&) { return NodeStatus::feasible; });
    const Ladder& ladder = frame_start_ladder(out.state);
    std::optional<std::int64_t> strat;
    for (std::int64_t i : after_the_cancel(ladder))
        if (ladder.strats[static_cast<std::size_t>(i)].jumps[1].kind == JumpKind::slab_boost) strat = i;
    ASSERT_TRUE(strat.has_value());
    bool landed = false, onto_goal = false;
    for (const Program& p : out.taken) {
        if (!p.notes.ladder || p.notes.ladder->strat != *strat || !grounded_end(p)) continue;
        landed = landed || support(p) == "obstacle";
        onto_goal = onto_goal || support(p) == "goal";
    }
    EXPECT_TRUE(landed);
    EXPECT_TRUE(onto_goal);
}

TEST(LadderTests, EveryStratIsBuiltInSolveOrderAndOnlyOnce) {
    // Each fixture with held moves solving: the strats in the order their moves are first taken never go back in
    // solve order, and a strat's moves are taken together.
    for (const std::string name : {"blip", "blip_up", "corner_blip", "corner_blip_up", "corner_jump_cancel", "grind",
                                   "normal_step", "slab_boost"}) {
        SCOPED_TRACE(name);
        const Scene scene = stepping_scene(name);
        Options o;
        o.guide = start_to_goal(scene);
        o.max_prefixes = 500;
        o.evaluate = held_moves_solve;
        const Outcome out = frontier(scene, o);
        const Ladder& ladder = frame_start_ladder(out.state);
        std::vector<std::int64_t> order;
        for (const Program& p : out.taken)
            if (p.notes.ladder && (order.empty() || order.back() != p.notes.ladder->strat))
                order.push_back(p.notes.ladder->strat);
        for (std::size_t i = 1; i < order.size(); ++i) {
            const auto before = order.begin() + static_cast<std::ptrdiff_t>(i);
            EXPECT_EQ(before, std::find(order.begin(), before, order[i])) << order[i];
            EXPECT_FALSE(solved_before(ladder.strats.at(static_cast<std::size_t>(order[i])),
                                       ladder.strats.at(static_cast<std::size_t>(order[i - 1]))));
        }
    }
}

TEST(FasterTakeoffTests, EachSteppingFixturesFrameStartAfterEveryNodeFails) {
    // Every node solve fails and no arrival is kept: the frame start's own moves (decision depth 1), node-solved or
    // emitted (move_text), in the order the search takes them, until the search is exhausted.
    const std::map<std::string, std::string> expected{
        {"blip", R"(["|jump|goal@10", "blip|jump|goal@12", "blip|jump|goal@12", "slab_boost|jump|air@7",
                     "slab_boost|jump|air@8", "|jump|goal@11", "blip|jump|goal@13", "blip|jump|goal@13",
                     "blip|jump|goal@13", "corner_blip|jump|@12", "corner_blip|jump|@12", "|jump|start@12"])"},
        {"blip_up", R"(["|jump|goal@15", "|run|goal@10", "|run|higher@10", "|jump|goal@16", "|jump|goal@17",
                        "|jump|goal@18", "|run|goal@11", "|jump|goal@19", "|jump|start@12", "|jump|higher@15",
                        "blip_up|jump|@15", "corner_blip_up|jump|@15", "corner_blip_up|jump|@15", "blip_up|jump|@15",
                        "blip_up|jump|@15", "|jump|start@12", "blip_up|jump|@15", "corner_blip_up|jump|@15",
                        "corner_blip_up|jump|@15"])"},
        {"corner_blip", R"(["|jump|goal@14", "|run|goal@8", "|jump|goal@15", "|jump|goal@16", "|jump|goal@17",
                            "|run|goal@9", "|jump|goal@18", "|jump|start@12", "|jump|higher@13",
                            "blip|jump|higher@14", "corner_blip|jump|@14", "corner_blip|jump|@14",
                            "blip|jump|higher@14", "blip|jump|higher@14", "|jump|start@12", "blip|jump|higher@14",
                            "corner_blip|jump|@14", "corner_blip|jump|@14"])"},
        {"corner_blip_up", R"(["|jump|goal@14", "|run|goal@8", "|jump|goal@15", "|jump|goal@16", "|jump|goal@17",
                               "|run|goal@9", "|jump|goal@18", "|jump|start@12", "|jump|higher@14",
                               "blip_up|jump|@14", "corner_blip_up|jump|@14", "corner_blip_up|jump|@14",
                               "blip_up|jump|@14", "blip_up|jump|@14", "|jump|start@12", "blip_up|jump|@14",
                               "corner_blip_up|jump|@14", "corner_blip_up|jump|@14"])"},
        {"corner_jump_cancel", R"(["|jump|goal@12", "slab_boost|jump|air@1", "corner_jump_cancel|jump|air@1",
                                   "normal_step|run|obstacle@1", "|jump|goal@13", "slab_boost|jump|air@2",
                                   "corner_jump_cancel|jump|air@2", "normal_step|run|obstacle@1",
                                   "slab_boost|jump|air@1", "corner_jump_cancel|jump|air@1", "slab_boost|jump|air@2",
                                   "corner_jump_cancel|jump|air@2", "|jump|obstacle@10", "blip|jump|obstacle@12", "corner_blip|jump|@12",
                                   "corner_blip|jump|@12", "blip|jump|obstacle@12", "corner_blip|jump|@12",
                                   "corner_blip|jump|@12", "blip|jump|obstacle@12", "blip|jump|obstacle@12",
                                   "blip|jump|obstacle@12", "blip|jump|obstacle@12", "|jump|start@12",
                                   "blip|jump|obstacle@12", "corner_blip|jump|@12", "corner_blip|jump|@12",
                                   "blip|jump|obstacle@12", "corner_blip|jump|@12", "corner_blip|jump|@12"])"},
        {"grind", R"(["|jump|goal@12", "grind|jump|air@1", "grind|jump|air@1", "|jump|start@12"])"},
        {"normal_step", R"(["|jump|goal@10", "blip|jump|goal@12", "normal_step|run|goal@1", "blip|jump|goal@12",
                            "slab_boost|jump|air@1", "normal_step|run|goal@2", "|jump|goal@11", "blip|jump|goal@13",
                            "blip|jump|goal@13", "blip|jump|goal@13", "slab_boost|jump|air@2",
                            "normal_step|run|goal@3", "|jump|goal@12", "blip|jump|goal@14", "blip|jump|goal@14",
                            "blip|jump|goal@14", "slab_boost|jump|air@3", "corner_blip|jump|@12",
                            "corner_blip|jump|@12", "|jump|start@12", "|jump|start@12", "blip|jump|goal@12",
                            "corner_blip|jump|@12", "corner_blip|jump|@12"])"},
        {"slab_boost", R"(["|jump|goal@10", "blip|jump|goal@12", "normal_step|run|goal@1", "blip|jump|goal@12",
                           "slab_boost|jump|air@1", "normal_step|run|goal@2", "|jump|goal@11", "blip|jump|goal@13",
                           "blip|jump|goal@13", "blip|jump|goal@13", "slab_boost|jump|air@2",
                           "normal_step|run|goal@3", "|jump|goal@12", "blip|jump|goal@14", "blip|jump|goal@14",
                           "blip|jump|goal@14", "slab_boost|jump|air@3", "corner_blip|jump|@12",
                           "corner_blip|jump|@12", "|jump|start@12", "|jump|start@12", "blip|jump|goal@12",
                           "corner_blip|jump|@12", "corner_blip|jump|@12"])"}};
    for (const auto& [name, moves] : expected) {
        SCOPED_TRACE(name);
        const Scene scene = stepping_scene(name);
        Options o;
        o.guide = start_to_goal(scene);
        o.max_prefixes = 500;
        o.evaluate = [](const Program&) { return NodeStatus::oracle_rejected; };
        const Outcome out = frontier(scene, o);
        EXPECT_EQ(Termination::exhausted, out.termination);
        Array found;
        for (const Program& p : out.taken)
            if (p.notes.decision_depth.value_or(0) == 1) found.push_back(text(move_text(p)));
        EXPECT_TRUE(json_eq(json(moves), array(found))) << dumps(array(found), false, true);
    }
}

}  // namespace
}  // namespace pkc
