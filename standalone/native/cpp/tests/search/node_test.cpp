// The faster take-offs of an ordinary decision (faster_takeoffs, expand_type) through the Frontier with the real
// gate. Where the gate drops the move a test needs, the test moves a block or the start state until the move exists.
#include "pkc/search/node.hpp"

#include <algorithm>
#include <array>
#include <cmath>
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
#include "pkc/coefficients.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/io/search_records.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/movement/transfer_table.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/feasibility.hpp"
#include "pkc/search/frontier.hpp"
#include "pkc/search/goals.hpp"
#include "pkc/work.hpp"
#include "search/anchors/policy_internal.hpp"
#include "search/application_internal.hpp"
#include "search/comparison_records.hpp"
#include "search/exclusion_records.hpp"
#include "search/node_internal.hpp"
#include "search/result_records.hpp"
#include "support/compiler.hpp"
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
using test::waiting;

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
                   R"({"types": ["normal"]})");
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

// step35 with the start position at x `x`.
Scene step35_from(double x) {
    return prepare_scene(test::replaced(with_block(step_request(), "goal", box({3.5, 1, -1, 4.5, 2, 1})),
                                        {"initial", "position", "0"}, real(x)));
}

// From start (top 2) low is a run-off whose roof underside is 2 above it (a grind
// from low); goal is a jump.
Value ceiling_request(double low, std::optional<double> lid = std::nullopt, std::optional<double> ledge = std::nullopt) {
    Array blocks{block("start", box({0, 1, 0, 2, 2, 2})), block("low", box({2, low - 1, 0, 3, low, 4})),
                 block("roof", box({2, low + 2, 2, 3, low + 3, 4})), block("goal", box({6, 2, 0, 7, 3, 2}))};
    if (lid) blocks.push_back(block("lid", box({0, *lid, 0, 1, *lid + 1, 1})));
    if (ledge) blocks.push_back(block("ledge", box({2, 1, 0, 3, *ledge, 2})));
    return request("[-10, -8, -10, 20, 12, 10]", R"({"position": [1, 2, 1], "velocity": [0, -0.0784000015258789, 0], "yaw": -90})",
                   blocks, R"({"types": ["normal", "ceiling"]})");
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
                   R"({"types": ["normal", "ceiling"]})");
}

// Slab is half a block above start and flush with it: a walking step-up, or a slab boost.
// Moved two blocks toward the start (start ends at x 1, slab 1..2, goal at x 4): with the real gate the first-tick
// step onto the slab only exists there.
Scene stepup2(double goal = 2) {
    return prepare_scene(request("[-10, -5, -10, 20, 12, 10]", kRunning,
                                 {block("start", box({-2, 0, -2, 1, 1, 2})), block("slab", box({1, 0, -2, 2, 1.5, 2})),
                                  block("goal", box({4, goal - 1, -1, 5, goal, 1}))},
                                 R"({"types": ["normal", "stepping"]})"));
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
    BackwardRules backward_rules;
    std::function<std::vector<MovementChoice>(MovementType, const GenerationContext&)> choices;  // unset: generated
    std::function<std::optional<ReachVerdict>(const GateLabel& label, bool jumping)> answer_query;
    std::function<void(const Value& event)> record;  // the search records' sink
    std::int64_t expansions = 1;  // the run stops after this many
    std::function<NodeStatus(const Program&)> evaluate;  // each node solve's status (unset: feasible)
    // Set: every node is solved, ending where its decision stood, with its aim past a turnaround or not, and every
    // faster landing on a face can land where a slower one does.
    std::optional<bool> aims_past_turn;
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

// FasterTakeoffTests.frontier: one expansion, a 20 s deadline, policy context {version 1, span 0}, every node
// feasible, no program filter; the run policy's ordinary decision is a program on the ground.
Outcome frontier(const Scene& scene, const Options& o = {}) {
    FrontierRun run(scene);
    Outcome out;
    if (o.screen) run.screen = [&o](Program& p) { return o.screen(p); };
    run.evaluate = [&o, &out](Program& p, OrderedMap<NodeEntry>&) {
        out.taken.push_back(p);
        Program answer = p;
        if (o.aims_past_turn) {
            answer.notes.decision_point_tick = p.profile.duration;
            answer.notes.decision_point_source = "validated_node";
            answer.notes.aims_past_turn = o.aims_past_turn;
        }
        return NodeEvaluation{o.evaluate ? o.evaluate(p) : NodeStatus::feasible, answer, std::nullopt, true, std::nullopt};
    };
    if (o.aims_past_turn) run.lands = [](const Program&, const Program&) { return true; };
    run.policy_context = DecisionPolicy{};
    run.seconds = 20;
    run.guide_points = o.guide;
    run.backward_rules = o.backward_rules;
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
        Object root = fields(to_value(empty_program(scene.initial, kVerticalThreshold)));
        put(root, "terminalSupport", text(scene.start_block));
        initial = {program_from_value(object(root))};
    }
    for (Program& p : initial) p = annotated(p, scene, o.policy == Policy::turnaround);
    run.expansions = o.expansions;
    const MovementSettings cfg = movement_settings(scene);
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

bool has_case(const Profile& p, MovementCase kind) {
    return std::any_of(p.case_events.begin(), p.case_events.end(),
                       [&](const CaseEvent& e) { return e.movement_case == kind; });
}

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

// Waiting reserves registered for the root decision (its node is null): (kind, landing face key, the total it
// resumes from).
Value reserves(const Continuation& state, const Value& node = kNull) {
    std::vector<std::pair<std::string, Value>> found;
    for (const auto& [name, h] : state.alternatives.value().items) {
        const Value search = search_of(h.programs.at(0));
        if (!is_truthy(search) || !json_eq(node, key(search, "node")) ||
            h.next >= static_cast<std::int64_t>(h.programs.size()))
            continue;
        const Value row = array({key(search, "kind"), key(search, "key"), key(search, "start")});
        found.emplace_back("(" + sort_text(items(row)[0]) + ", " + sort_text(items(row)[1]) + ", " +
                               sort_text(items(row)[2]) + ")",
                           row);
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
    for (auto at = saved.pending.begin(); at != saved.pending.end();)
        at = dead(at->second) ? saved.pending.erase(at) : std::next(at);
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
    const MovementSettings domain = movement_settings(s);
    GenerationContext context;
    context.program = std::make_shared<const Program>(program);
    context.state = boundary_state(program);
    context.scene = std::make_shared<const GenerationScene>(s);
    context.any_start = true;
    context.launch = AnchorScene(s).launch_of(program);
    std::map<std::string, std::int64_t> found;
    for (MovementType kind : domain.types)
        for (const MovementChoice& choice : generate_choices(kind, context)) {
            const std::optional<Program> child = append_choice(program, choice);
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
    // the launch face, which bounds nothing: start has no N, so its run transfers are tried within the run cap, every
    // one screened out, and it reserves nothing.
    const Scene s = prepare_scene(request(
        "[-10, -5, -10, 20, 12, 10]", R"({"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": -90})",
        {block("start", box({0, 0, 0, 1, 1, 1})), block("pad", box({2, 0, 0, 3, 1, 1})), block("rest", box({3, 0, 0, 4, 1, 1})),
         block("goal", box({12, 0, 0, 13, 1, 1}))},
        R"({"types": ["normal"]})"));
    Object root_value = fields(to_value(empty_program(s.initial, kVerticalThreshold)));
    put(root_value, "terminalSupport", text("start"));
    const Program root = program_from_value(object(root_value));
    GenerationContext context;
    context.program = std::make_shared<const Program>(root);
    context.state = boundary_state(root);
    context.scene = std::make_shared<const GenerationScene>(s);
    context.any_start = true;
    context.launch = AnchorScene(s).launch_of(root);
    std::optional<Program> decision;
    for (const MovementChoice& c : generate_choices(MovementType::normal, context)) {
        const std::optional<Program> child = append_choice(root, c);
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
    // (goal, past a jump's reach, has no transfer at all.)
    EXPECT_TRUE(json_eq(json(R"([["[\"face\", \"start\"]", null, "unreached"]])"), candidates(r.state)));
    EXPECT_TRUE(json_eq(json("[]"), reserves(r.state)));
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

// A held hop's natural fit is written with the point its room runs through, when it has one, and a ceiling hit's hop
// also with its fit to the ceiling; a plain hop's with neither.
TEST(SearchRecordsTests, CandidateWritesAHeldHopsCeilingFitAndThePointItsRoomRunsThrough) {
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
    event.fate = SearchEventKind::held_same_face;
    NaturalFit landing{{3., .5}, {6., .5}, 1.5, 2.5, false, std::nullopt};
    event.fit = std::optional<NaturalFit>{landing};
    const Value plain = written(event);
    EXPECT_FALSE(get(fields(key(plain, "fit")), "via"));
    EXPECT_FALSE(get(fields(plain), "ceilingFit"));
    landing.via = std::array<double, 2>{2.3, .5};
    event.fit = std::optional<NaturalFit>{landing};
    event.ceiling_fit = NaturalFit{{2.3, .5}, {6., .5}, .1, .3, false, std::nullopt};
    const Value hit = written(event);
    EXPECT_TRUE(json_eq(json("[2.3, 0.5]"), key(key(hit, "fit"), "via")));
    EXPECT_TRUE(json_eq(json(R"({"q": [2.3, 0.5], "g": [6.0, 0.5], "room": 0.1, "travel": 0.3, "fits": false})"),
                        key(hit, "ceilingFit")));
}

void expect_same_fit(const NaturalFit& expected, const NaturalFit& actual);  // below

// A held hop's fit, as the saved search state keeps it (its reserve), round-trips with its ceiling part and the point
// its room runs through, and without them for a plain hop.
TEST(SearchRecordsTests, AHeldHopsFitRoundTripsWithItsCeilingPart) {
    const NaturalFit to_ceiling{{2.3, .5}, {6., .5}, .1, .3, false, std::nullopt};
    for (const HopFit& fit : {HopFit{{{3., .5}, {6., .5}, 1.5, 2.5, false, std::nullopt}, "start", 9, std::nullopt},
                              HopFit{{{3., .5}, {6., .5}, 1.7, 2.5, true, std::array<double, 2>{2.3, .5}}, "start", 9,
                                     to_ceiling}}) {
        const HopFit back = codec::from_value<HopFit>(codec::encode(fit), "fit");
        expect_same_fit(fit.fit, back.fit);
        EXPECT_EQ(fit.fit.via, back.fit.via);
        EXPECT_EQ(fit.face, back.face);
        EXPECT_EQ(fit.total, back.total);
        ASSERT_EQ(fit.ceiling.has_value(), back.ceiling.has_value());
        if (fit.ceiling) expect_same_fit(*fit.ceiling, *back.ceiling);
    }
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
    EXPECT_TRUE(test::identical(codec::encode(waiting(off.state.pending)), codec::encode(waiting(on.state.pending))));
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
    for (const Program& p : waiting(on.state.pending)) {
        const std::string id = program_key(p);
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
    // A candidate carries its sibling key exactly when it has a program, the program's own.
    std::map<std::string, std::string> siblings;
    for (const Value& event : events)
        if (as_text(key(event, "event")) == "candidate") {
            EXPECT_EQ(is_null(key(event, "candidate")), is_null(key(event, "sibling")));
            if (!is_null(key(event, "candidate")))
                siblings[as_text(key(event, "candidate"))] = as_text(key(event, "sibling"));
        }
    const AnchorScene anchors(s);
    for (const Program& p : waiting(on.state.pending)) {
        EXPECT_EQ(sibling_key(anchors, p), siblings[program_key(p)]);
        EXPECT_EQ(std::optional<std::string>(sibling_key(anchors, p)), p.notes.sibling);  // every queued child carries it
    }
}

TEST(FasterTakeoffTests, JumpNowReachingTheNextAnchorQueuesNoRunTicks) {
    const Scene s = step35();
    Outcome r = frontier(s);
    // Pending: the jump back onto start, one per rectangle of its top (the goal clips it into three).
    EXPECT_TRUE(json_eq(json("[[0], [0, 0, 0]]"), array({runs(r.emitted), runs(waiting(r.state.pending))})));
    // The test's arrival exists: a jump-now onto the goal (one jump, no run tick).
    bool arrival = false;
    for (const Program& p : r.emitted) arrival = arrival || (support(p) == "goal" && local_counts(p).J == 1 && local_counts(p).R == 0);
    EXPECT_TRUE(arrival);
    // The goal's N is the jump-now arrival, which no run-up jump beats: the goal's transfers are unreached below it,
    // and its first run-up total past N waits for that arrival.
    std::int64_t N = 0;
    for (const Program& p : r.emitted) N = support(p) == "goal" ? duration(p) : N;
    EXPECT_TRUE(json_eq(array({array({array({text("next"), text(R"(["face", "goal"])"), integer_value(N + 1)})}),
                               json(R"([["[\"face\", \"goal\"]", null, "unreached"]])")}),
                        array({reserves(r.state), candidates(r.state)})));
    Options o;
    o.policy = Policy::none;
    r = frontier(s, o);
    EXPECT_TRUE(contains(runs(waiting(r.state.pending)), integer_value(1)));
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

TEST(FasterTakeoffTests, AMoveIsBackwardOnlyPastThirtyPercentOfTheLastMove) {
    // Block a lies beside start, its far edge short of the decision point: landing on it gives up some of the way to the
    // guide. How much is read from the verdict without a last move.
    const Scene s = prepare_scene(request("[-10, -5, -10, 40, 12, 10]", kRunning,
                                          {block("start", box({-2, 0, -2, 3, 1, 2})), block("a", box({0, 0, 2, 1, 1.5, 3})),
                                           block("goal", box({20, 1, 2, 21, 2, 3}))},
                                          R"({"types": ["normal"]})"));
    Object root = fields(to_value(empty_program(s.initial, kVerticalThreshold)));
    put(root, "terminalSupport", text(s.start_block));
    Program decision = program_from_value(object(root));
    decision.notes.decision_point = std::vector<double>{1.6, .5};
    Options o;
    o.guide = {GuidePoint{1.6, 1., .5}, GuidePoint{20., 2., 2.5}};
    o.backward_rules.closer = RuleMode::on;
    o.backward_rules.closer_margin = .01;
    // The held verdicts of the jumps onto a, and the margins every context of the expansion judged with: the decision's
    // own and those after its run ticks.
    const auto onto_a = [&](std::optional<double> last_move) {
        decision.notes.last_move = last_move;
        o.initial = std::vector<Program>{decision};
        std::vector<BackwardVerdict> held;
        std::set<double> margins;
        o.choices = [&](MovementType kind, const GenerationContext& context) {
            margins.insert(context.forward.value().rules.closer_margin.value());
            std::vector<MovementChoice> made = generate_choices(kind, context);
            for (const MovementChoice& c : made)
                if (c.terminal_support == std::optional<std::string>("a") && c.profile.jump.at(0) && c.backward_verdict)
                    held.push_back(*c.backward_verdict);
            return made;
        };
        frontier(s, o);
        EXPECT_EQ(1u, margins.size());
        return std::pair{held, *margins.begin()};
    };
    const auto [alone, own] = onto_a(std::nullopt);
    ASSERT_FALSE(alone.empty());
    EXPECT_EQ(.01, own);  // no last move: the setting's margin
    const double back = alone.front().need.value(), share = 1. - kNaturalFitFactor;
    ASSERT_GT(back, .01);
    EXPECT_EQ(.01, onto_a(.02).second);  // 30% of a short last move is less
    const auto [past, margin] = onto_a(.99 * back / share);
    ASSERT_FALSE(past.empty());
    EXPECT_EQ(share * (.99 * back / share), margin);
    EXPECT_EQ(margin, past.front().margin.value());
    EXPECT_TRUE(onto_a(1.01 * back / share).first.empty());
}

TEST(FasterTakeoffTests, AnExpansionAndItsChildrenKeepTheDecisionsDeferredSide) {
    const Scene s = step35();
    Object root = fields(to_value(empty_program(s.initial, kVerticalThreshold)));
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
    // step35 started half a block further along start: the hop back onto start has that much less room before start's
    // far edge, so it misses at the state its landing rows bind (MoveFitTests check the fit itself).
    const Scene s = step35_from(1.);
    // A guide leg toward the goal gives the real fit.
    const std::vector<GuidePoint> guide{GuidePoint{1., 1., .5},
                                        GuidePoint{4., 2., 0.}};
    const char* search_key = R"(["same_face", "start"])";
    const auto hops = [](const std::vector<Program>& programs) {
        Array out;
        for (const Program& p : programs)
            if (support(p) == "start" && local_counts(p).J) out.push_back(node_value(p));
        return array(out);
    };
    EXPECT_FALSE(items(hops(waiting(frontier(s).state.pending))).empty());
    // step35's own hop fits at the state its landing rows bind, so it is queued at once.
    Options at35;
    at35.guide = {GuidePoint{.5, 1., .5}, GuidePoint{4., 2., 0.}};
    at35.keep_emitted = true;
    const Outcome queued = frontier(step35(), at35);
    EXPECT_FALSE(items(hops(waiting(queued.state.pending))).empty());
    EXPECT_TRUE(items(with_key(queued.state, search_key)).empty());
    // While the arrival on goal is alive the hop back onto start is held, not queued.
    // The goal clips start's top into three rectangles, each hop onto it its own program. A hop onto either strip past
    // the goal's z span is another branch of the decision (the -z strip's lands far enough back to fit), so only the
    // hop onto the rectangle holding the start position is generated: its only other branch is the arrival on goal.
    Options o;
    o.guide = guide;
    o.keep_emitted = true;
    o.choices = [](MovementType kind, const GenerationContext& context) {
        std::vector<MovementChoice> kept;
        for (MovementChoice& c : generate_choices(kind, context)) {
            const Profile& f = c.profile;
            const std::optional<Region> landing =
                f.jump.at(0) && c.terminal_support == std::optional<std::string>("start")
                    ? contact_rectangle(f.position_constraints, f.case_events, f.contact_events.back())
                    : std::nullopt;
            if (!landing || ((*landing)[0] <= 1. && 1. <= (*landing)[2] && (*landing)[1] <= .5 && .5 <= (*landing)[3]))
                kept.push_back(std::move(c));
        }
        return kept;
    };
    Outcome r = frontier(s, o);
    EXPECT_TRUE(json_eq(json("[[0], []]"), array({runs(r.emitted), hops(waiting(r.state.pending))})));
    const Value entry = only(with_key(r.state, search_key));
    EXPECT_TRUE(json_eq(json(R"(["held", 0])"), array({key(entry, "outcome"), key(entry, "k")})));
    EXPECT_LE(test::number(key(entry, "room")), kNaturalFitFactor * test::number(key(entry, "travel")));
    // Once it died, the goal's first run-up total at or past its N (the arrival) comes back before the hop: a faster
    // take-off reserve, a copy of the decision, goes first (O11's restore order).
    o.keep_emitted = false;
    r = frontier(s, o);
    EXPECT_TRUE(json_eq(json("[]"), hops(waiting(r.state.pending))));
    Array back;
    for (const Program& p : waiting(r.state.pending))
        back.push_back(array({key(search_of(p), "kind"), key(search_of(p), "key")}));
    EXPECT_TRUE(json_eq(json(R"([["next", "[\"face\", \"goal\"]"]])"), array(back)));
    // A faster take-off reserve restored in the same pass keeps it waiting: the goal's next-fewest total after its
    // kept 3-run transfer.
    o.screen = late(3);
    r = frontier(s, o);
    EXPECT_TRUE(json_eq(json("[3]"), runs(r.emitted)));
    ASSERT_EQ(1u, r.emitted.size());
    Array restored;
    for (const Program& p : waiting(r.state.pending))
        restored.push_back(array({key(search_of(p), "kind"), key(search_of(p), "start")}));
    EXPECT_TRUE(json_eq(array({array({text("next"), integer_value(duration(r.emitted[0]) + 1)})}), array(restored)));
    // With nothing else below its decision it is held all the same and comes back at the next restore.
    o.screen = [](const Program& p) {
        return support(p) == "start" ? Value{nullptr} : json(R"({"reason": "no_program"})");
    };
    r = frontier(s, o);
    EXPECT_TRUE(json_eq(array({json("[]"), key(entry, "nodes")}), array({array(to_values(r.emitted)), hops(waiting(r.state.pending))})));
    Array outcomes;
    const Value entries = with_key(r.state, search_key);
    for (const Value& e : items(entries)) outcomes.push_back(key(e, "outcome"));
    EXPECT_TRUE(json_eq(json(R"(["held"])"), array(outcomes)));
    // On a long start face the hop has room to spare toward a far goal: it naturally fits and is built at once.
    const Scene far = prepare_scene(request("[-10, -5, -10, 30, 12, 10]", kRunning,
                                            {block("start", box({-2, 0, -2, 12, 1, 2})),
                                             block("goal", box({14, 1, -1, 15, 2, 1}))},
                                            R"({"types": ["normal"]})"));
    Options fits;
    fits.guide = {GuidePoint{.5, 1., .5}, GuidePoint{14.5, 2., 0.}};
    const Outcome built_hop = frontier(far, fits);
    EXPECT_FALSE(items(hops(waiting(built_hop.state.pending))).empty());
    EXPECT_TRUE(items(with_key(built_hop.state, search_key)).empty());
}

// The most hops in a row that a search takes when the goal is never reached and the player never moves, and how often the
// limit on held hops refused one: each hop back onto start misses, is held, and is restored once everything else below
// its decision died. `aims_past_turn` is Options'.
struct HopChain {
    std::int64_t most = 0, refused = 0;
};
HopChain hop_chain(std::optional<bool> aims_past_turn) {
    Options o;
    o.aims_past_turn = aims_past_turn;
    o.guide = {GuidePoint{1., 1., .5}, GuidePoint{4., 2., 0.}};
    o.expansions = 500;
    o.screen = [](const Program& p) {
        return support(p) == "start" ? Value{nullptr} : json(R"({"reason": "no_program"})");
    };
    HopChain chain;
    o.record = [&chain](const Value& event) {
        const Value* proof = get(fields(event), "proof");
        if (proof && !is_null(*proof) && test::is(get_or_null(fields(*proof), "reason"), "held_hop_limit"))
            ++chain.refused;
    };
    o.choices = [](MovementType kind, const GenerationContext& context) {  // the hop onto the start position's rectangle
        std::vector<MovementChoice> kept;
        for (MovementChoice& c : generate_choices(kind, context)) {
            const Profile& f = c.profile;
            if (!f.jump.at(0) || c.terminal_support != std::optional<std::string>("start")) continue;
            const std::optional<Region> on = contact_rectangle(f.position_constraints, f.case_events, f.contact_events.back());
            if ((*on)[0] <= 1. && 1. <= (*on)[2] && (*on)[1] <= .5 && .5 <= (*on)[3]) kept.push_back(std::move(c));
        }
        return kept;
    };
    const Outcome out = frontier(step35_from(1.), o);
    EXPECT_EQ(Termination::exhausted, out.termination);
    for (const Program& p : out.taken) chain.most = std::max(chain.most, local_counts(p).J);
    return chain;
}

TEST(FasterTakeoffTests, AtMostThreeHeldHopsAreRestoredInARow) {
    const HopChain chain = hop_chain(std::nullopt);
    EXPECT_EQ(kMostHeldHops, chain.most);
    EXPECT_EQ(1, chain.refused);
}

TEST(FasterTakeoffTests, PastATurnaroundOnlyTheLimitEndsHeldHops) {
    // The second hop lands where the first can, so it is dropped once solved. Aiming past a turnaround none is compared.
    const HopChain dropped = hop_chain(false), limited = hop_chain(true);
    EXPECT_EQ(2, dropped.most);
    EXPECT_EQ(0, dropped.refused);
    EXPECT_EQ(kMostHeldHops, limited.most);
    EXPECT_EQ(1, limited.refused);
}

// A 1-wide start flush with a half block as wide: a jump can land back on start beside the half block and blip past its
// corner, which leaves the player on a pretend face over start. `lid`: a ceiling over it all.
Scene half_block(double goal = 1.5, std::optional<double> lid = std::nullopt) {
    Array blocks{block("start", box({0, 0, 0, 1, 1, 1})), block("mid", box({1, 0, 0, 1.5, 1.5, 1})),
                 block("goal", box({2.5, 0, 0, 3.5, goal, 1}))};
    if (lid) blocks.push_back(block("lid", box({-5, *lid, -5, 10, *lid + 1, 5})));
    return prepare_scene(request("[-10, -5, -10, 20, 12, 10]",
                                 R"({"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": -90})",
                                 blocks, R"({"types": ["normal", "stepping"]})"));
}

bool ends_on_pretend_start(const AnchorScene& anchors, const Program& p) {
    const std::optional<Launch> launch = anchors.takeoff_launch(p);
    return launch && !launch->supported && launch->face == "start";
}

TEST(FasterTakeoffTests, AJumpOntoAPretendFaceOverItsFaceIsAHopBackOntoIt) {
    const Scene s = half_block();
    const AnchorScene anchors(s);
    Options o;
    o.guide = {GuidePoint{.5, 1., .5}, GuidePoint{3.5, 1.5, .5}};
    o.keep_emitted = true;
    // The hops held after one expansion, by where they end: on start itself or on a pretend face over it. None waits.
    const auto held = [&](const Outcome& r) {
        for (const Program& p : waiting(r.state.pending))
            EXPECT_FALSE(p.profile.jump.at(p.notes.decision_point_tick.value()) &&
                         (support(p) == "start" || ends_on_pretend_start(anchors, p)));
        std::vector<Program> on, over;
        for (const auto& [_, reserve] : r.state.alternatives.value().items)
            for (const Program& p : reserve.programs)
                if (p.notes.held_hops && !p.notes.takeoff_search) (support(p) == "start" ? on : over).push_back(p);
        for (const std::vector<Program>* hops : {&on, &over})
            for (const Program& p : *hops) EXPECT_EQ("start", p.notes.held_hops->face);
        return std::pair{on, over};
    };
    auto [on, over] = held(frontier(s, o));
    EXPECT_FALSE(on.empty());
    ASSERT_FALSE(over.empty());
    for (const Program& p : over) EXPECT_EQ(1, p.notes.held_hops->count);
    // From the pretend face, both the next one over start and start itself are again hops back.
    Program next = over.front();
    next.notes.decision_point_tick = next.profile.duration;
    o.initial = std::vector<Program>{next};
    std::tie(on, over) = held(frontier(s, o));
    ASSERT_FALSE(on.empty());
    ASSERT_FALSE(over.empty());
    for (const std::vector<Program>* hops : {&on, &over})
        for (const Program& p : *hops) EXPECT_EQ(2, p.notes.held_hops->count);
}

TEST(FasterTakeoffTests, HopsOverTheLaunchFaceCountTowardTheThreeHeldHops) {
    // Only the blips onto pretend faces over start are generated. Without the cap each leads to the next for ever.
    const Scene s = half_block();
    const AnchorScene anchors(s);
    Options o;
    o.guide = {GuidePoint{.5, 1., .5}, GuidePoint{3.5, 1.5, .5}};
    o.expansions = 500;
    o.choices = [](MovementType kind, const GenerationContext& context) {
        std::vector<MovementChoice> kept;
        for (MovementChoice& c : generate_choices(kind, context))
            if (std::any_of(c.profile.case_events.begin(), c.profile.case_events.end(),
                            [](const CaseEvent& e) { return e.movement_case == MovementCase::corner_blip; }))
                kept.push_back(std::move(c));
        return kept;
    };
    const Outcome out = frontier(s, o);
    EXPECT_EQ(Termination::exhausted, out.termination);
    std::int64_t most = 0;
    for (const Program& p : out.taken)
        if (ends_on_pretend_start(anchors, p)) most = std::max(most, local_counts(p).J);
    EXPECT_EQ(kMostHeldHops, most);
}

// One hop on start with the same inputs ends on start itself (`on`) or on the pretend face over it (`over`), 0.104
// higher. The goal is as high as start, so a jump from either lands on it in 12 ticks.
struct TwoLaunches {
    Scene scene = half_block(1.);
    InteractionGate gate{scene};
    AnchorScene anchors{scene};
    Program on, over;

    TwoLaunches() {
        Program start = empty_program(scene.initial, kVerticalThreshold);
        start.terminal_support = "start";
        on = jump(start, "start", true);
        over = jump(start, "start", false);
    }
    // The first generated jump from `p` that ends on `face` or, not `supported`, on a pretend face over it.
    Program jump(const Program& p, const std::string& face, bool supported = true) {
        for (const MovementType kind : {MovementType::normal, MovementType::stepping})
            for (const MovementChoice& choice : generate_choices(kind, test::context(p, gate))) {
                if (!choice.profile.jump.at(0)) continue;
                const std::optional<Program> child = append_choice(p, choice);
                const std::optional<Launch> landing = child ? anchors.takeoff_launch(*child) : std::nullopt;
                if (landing && landing->face == face && landing->supported == supported) return *child;
            }
        throw std::runtime_error("no jump onto " + face);
    }
    double height(const Program& p, const Program& at) const { return p.profile.position.at(at.profile.duration); }
};

TEST(SiblingTests, LaunchesAtTwoHeightsWithTheSameInputsAreSiblingsOnTheNextLanding) {
    TwoLaunches t;
    ASSERT_EQ(duration(t.on), duration(t.over));
    EXPECT_NE(sibling_key(t.anchors, t.on), sibling_key(t.anchors, t.over));  // two landings: two heights
    Program from_on = t.jump(t.on, "goal"), from_over = t.jump(t.over, "goal");
    for (int moves = 0; moves < 2; ++moves) {  // the landings after the two launches, then those after one more jump
        SCOPED_TRACE(moves);
        EXPECT_EQ(duration(from_on), duration(from_over));
        EXPECT_EQ(sibling_key(t.anchors, from_on), sibling_key(t.anchors, from_over));
        EXPECT_NE(program_key(from_on), program_key(from_over));
        EXPECT_EQ(1., t.height(from_on, t.on));  // each keeps the height it launched from
        EXPECT_NEAR(1.104, t.height(from_over, t.over), 1e-3);
        from_on = t.jump(from_on, "goal");
        from_over = t.jump(from_over, "goal");
    }
}

TEST(SiblingTests, SiblingsHaveTheSameInputsAndLandingAndNothingElseInCommon) {
    TwoLaunches t;
    const Program base = t.jump(t.over, "goal");
    const auto same = [&](const std::function<void(Program&)>& change) {
        Program p = base;
        change(p);
        return sibling_key(t.anchors, p) == sibling_key(t.anchors, base);
    };
    const auto flip = [](std::vector<bool>& ticks) { ticks.at(3) = !ticks.at(3); };
    EXPECT_FALSE(same([&](Program& p) { flip(p.profile.jump); }));
    EXPECT_FALSE(same([&](Program& p) { flip(p.profile.sneak); }));
    EXPECT_FALSE(same([&](Program& p) { flip(p.profile.grounded); }));
    EXPECT_FALSE(same([&](Program& p) { flip(p.profile.ladder_ticks); }));
    EXPECT_FALSE(same([](Program& p) { p.terminal_support = "mid"; }));
    // An arrival above an anchor names it as its support too.
    EXPECT_FALSE(same([](Program& p) { p.profile.position.back() += .1; }));
    const std::vector<Program> run = test::children(t.scene, base, false, "goal");  // one more tick
    ASSERT_FALSE(run.empty());
    EXPECT_NE(sibling_key(t.anchors, run.front()), sibling_key(t.anchors, base));

    EXPECT_TRUE(same([](Program& p) { p.profile.position.at(3) += .1; }));
    EXPECT_TRUE(same([](Program& p) { p.profile.velocity.at(3) += .1; }));
    EXPECT_TRUE(same([](Program& p) { p.profile.contact_events.front().face = "mid"; }));
    EXPECT_TRUE(same([](Program& p) { p.profile.case_events.clear(); }));
    EXPECT_TRUE(same([](Program& p) { p.profile.position_constraints.pop_back(); }));
    EXPECT_TRUE(same([](Program& p) { p.notes.decision_node = std::optional<std::string>{"other"}; }));
}

TEST(SiblingTests, TheNextLandingsOfTwoLaunchesWaitTogether) {
    // Both landings of the hop are expanded before a next landing of either is taken: they end on fewer ticks.
    TwoLaunches t;
    t.on.notes.decision_node = std::optional<std::string>{"on"};
    t.over.notes.decision_node = std::optional<std::string>{"over"};
    Options o;
    o.initial = std::vector<Program>{t.on, t.over};
    o.expansions = 2;
    const Outcome r = frontier(t.scene, o);
    EXPECT_EQ(2, r.state.expanded);
    std::map<std::string, std::set<std::string>> parents;  // sibling key -> the launches its waiting landings are from
    for (const Program& p : waiting(r.state.pending))
        if (!p.notes.takeoff_search)  // a copy of its launch
            parents[p.notes.sibling.value()].insert(p.notes.decision_parent.value().value());
    EXPECT_TRUE(std::any_of(parents.begin(), parents.end(), [](const auto& group) {
        return group.second == std::set<std::string>{"on", "over"};
    }));
}

TEST(SiblingTests, EachSiblingMeetsTheCeilingAtItsOwnHeight) {
    // A jump's head peaks at 4.049 from start and at 4.153 from the pretend face over it. The lid starts at 4.1.
    REQUIRE_WORKER();
    TwoLaunches t;
    const Program from_on = t.jump(t.on, "goal"), from_over = t.jump(t.over, "goal");
    const auto status = [](const Scene& scene, const Program& p) {
        return test::node_solve(scene, p).evaluation.status;
    };
    EXPECT_EQ(NodeStatus::feasible, status(t.scene, from_on));
    EXPECT_EQ(NodeStatus::feasible, status(t.scene, from_over));
    const Scene lidded = half_block(1., 4.1);
    EXPECT_EQ(NodeStatus::feasible, status(lidded, from_on));
    EXPECT_NE(NodeStatus::feasible, status(lidded, from_over));
}

TEST(FasterTakeoffTests, WithoutNTheFirstScreenedRunCountIsQueuedAndTheNextRestoredWhenItDies) {
    // The goal's jump-now and 1- and 2-run arrivals are screened out, so the goal has no N: its fewest-total transfer
    // within the run cap is the 3-run one, and the next total waits for it.
    const Scene s = step35();
    const char* goal = R"(["face", "goal"])";
    auto next_total = [&](const Outcome& o) {
        return array({array({text("next"), text(goal), integer_value(duration(o.emitted.at(0)) + 1)})});
    };
    const Outcome r = frontier(s, screened(late(3)));
    EXPECT_TRUE(json_eq(json("[3]"), runs(r.emitted)));
    EXPECT_TRUE(json_eq(json("[0, 0, 0]"), runs(waiting(r.state.pending))));  // the hop onto each of start's three rectangles
    ASSERT_FALSE(r.emitted.empty());
    EXPECT_TRUE(json_eq(next_total(r), reserves(r.state)));
    Array kept;
    const Value onto_goal = with_key(r.state, goal);
    for (const Value& e : items(onto_goal))
        kept.push_back(array({key(e, "outcome"), key(e, "k"), key(e, "total"), key(e, "N")}));
    EXPECT_TRUE(json_eq(array({array({text("kept"), integer_value(3), integer_value(duration(r.emitted[0])), kNull})}),
                        array(kept)));
    const Continuation saved = test::saved_and_resumed(r.state);
    // While the 3-run arrival is alive the reserve waits and the queued hop is expanded instead.
    Options o = screened(late(3));
    o.continuation = saved;
    o.live = r.emitted;
    const Outcome alive = frontier(s, o);
    EXPECT_TRUE(json_eq(next_total(r), reserves(alive.state)));
    EXPECT_FALSE(alive.emitted.empty());
    for (const Program& p : alive.emitted) EXPECT_EQ(2, local_counts(p).J);
    o.live.clear();
    const Outcome again = frontier(s, o);
    EXPECT_TRUE(json_eq(json("[4]"), runs(again.emitted)));
    EXPECT_TRUE(json_eq(next_total(again), reserves(again.state)));
}

TEST(FasterTakeoffTests, AWalkOffCountsItsWalkOffInputInItsAirtime) {
    // goal is flush with start and one lower; with every jump screened out the goal has no N, and its fewest-total
    // transfer is a walk-off (the jump-now proposals land on goal before their screens, so walk-offs onto it are
    // built).
    const Scene s = prepare_scene(request("[-10, -6, -10, 20, 12, 10]", kRunning,
                                          {block("start", box({-2, 0, -2, 1, 1, 2})), block("goal", box({1, -1, -2, 4, 0, 2}))},
                                          R"({"types": ["normal"]})"));
    const Outcome r = frontier(s, screened([](const Program& p) {
                                   return any_jump(p) ? json(R"({"reason": "no_program"})") : Value{nullptr};
                               }));
    const Value kept = only(with_key(r.state, R"(["face", "goal"])"));
    std::vector<Program> all = r.emitted;
    for (const Program& p : waiting(r.state.pending)) all.push_back(p);
    const Program child = only_node(all, items(key(kept, "nodes")).at(0));
    const test::Counts c = local_counts(child);
    EXPECT_EQ(0, c.J);
    // The comparison counts the walk-off input as a run input; the take-off search counts it in the airtime.
    EXPECT_TRUE(json_eq(
        array({text("kept"), integer_value(c.R - 1), integer_value(c.A + 1), integer_value(duration(child))}),
        array({key(kept, "outcome"), key(kept, "k"), key(kept, "A"), key(kept, "total")})));
}

TEST(FasterTakeoffTests, NoRunOptionOrReservePastTheCap) {
    const Scene s = prepare_scene(step_request());
    const std::int64_t cap = max_takeoff_run_ticks();
    Outcome r = frontier(s, screened(late(cap + 1)));
    EXPECT_TRUE(json_eq(json("[[], [0], []]"), array({array(to_values(r.emitted)), runs(waiting(r.state.pending)), reserves(r.state)})));
    r = frontier(s, screened(late(cap)));
    EXPECT_TRUE(json_eq(array({array({integer_value(cap)}), json("[]")}), array({runs(r.emitted), reserves(r.state)})));
}

TEST(FasterTakeoffTests, AStepNoSlabBoostCoversTakesUpToTenRunTicks) {
    // Goal is `rise` above start, 0.4 past it in player space. Nine run ticks on start and one that leaves it come
    // before the step at most (owner, 2026-12-26: "up to 11 total run ticks").
    const auto scene_from = [](double x, double rise) {
        return prepare_scene(test::replaced(
            request("[-10, -5, -10, 20, 12, 10]", kRunning,
                    {block("start", box({-2, 0, -2, 3, 1, 2})), block("goal", box({4, 0, -1, 5, 1 + rise, 1}))},
                    R"({"types": ["normal", "stepping"]})"),
            {"initial", "position", "0"}, real(x)));
    };
    // The walked moves onto goal the take-off search queues when only those of `ticks` ticks pass the screens.
    const auto stepped = [](const Scene& s, std::int64_t ticks, Options o = {}) {
        o.screen = [ticks](const Program& p) {
            return support(p) == "goal" && (any_jump(p) || duration(p) != ticks) ? json(R"({"reason": "no_program"})")
                                                                                  : Value{nullptr};
        };
        const Outcome r = frontier(s, o);
        std::vector<Program> all = r.emitted;
        for (const Program& p : waiting(r.state.pending)) all.push_back(p);
        return static_cast<std::size_t>(std::count_if(all.begin(), all.end(), [&](const Program& p) {
            return support(p) == "goal" && duration(p) == ticks && !any_jump(p) &&
                   has_case(p.profile, MovementCase::normal_step);
        }));
    };
    for (const double rise : {0., .1875, .375}) {
        SCOPED_TRACE(rise);
        EXPECT_GT(stepped(scene_from(2.5, rise), 4), 0u);   // 3 run ticks, then the step
        EXPECT_GT(stepped(scene_from(0.9, rise), 11), 0u);  // 10
        EXPECT_EQ(0u, stepped(scene_from(0.9, rise), 12));  // 11
    }
    // A slab boost covers a higher step with more run-up than one tick.
    EXPECT_GT(stepped(scene_from(3.2, .5), 2), 0u);
    EXPECT_EQ(0u, stepped(scene_from(2.5, .5), 4));
    // As a walk-off, a step with no rise is not built onto a face no jump-now reaches; a step up is.
    Options no_jump;
    no_jump.answer_query = [](const GateLabel& label, bool jumping) -> std::optional<ReachVerdict> {
        if (!jumping || label.owner != "goal") return std::nullopt;
        ReachVerdict out;
        out.ruled_out = true;
        return out;
    };
    EXPECT_EQ(0u, stepped(scene_from(2.5, 0), 4, no_jump));
    EXPECT_GT(stepped(scene_from(2.5, .1875), 4, no_jump), 0u);
    // Onto a slightly lower goal the step ends on a pretend face at start's height, where no jump lands: the question is
    // then whether one lands on goal.
    const auto over = [](const Outcome& r) {
        std::vector<Program> all = r.emitted;
        for (const Program& p : waiting(r.state.pending)) all.push_back(p);
        return std::count_if(all.begin(), all.end(), [](const Program& p) {
            return !any_jump(p) && has_case(p.profile, MovementCase::step_over) && p.profile.position.back() == 1.;
        });
    };
    EXPECT_GT(over(frontier(scene_from(2.5, -.0625))), 0);
    EXPECT_EQ(0, over(frontier(scene_from(2.5, -.0625), no_jump)));
    EXPECT_EQ(0, over(frontier(scene_from(2.5, -.125))));
}

// The rectangles of start the run ticks of `p` (its first R inputs) hold the player in, in order.
std::vector<Region> run_tick_rectangles(const Program& p) {
    std::vector<Region> out;
    const std::size_t runs = static_cast<std::size_t>(local_counts(p).R);
    for (const ContactEvent& e : p.profile.contact_events)
        if (out.size() < runs && e.axis == Axis::y && e.direction == -1 && e.face.value_or("") == "start")
            out.push_back(contact_rectangle(p.profile.position_constraints, p.profile.case_events, e).value());
    return out;
}

// Whether a run tick of `rectangles` holds the player in another rectangle than the one before it.
bool switches(const std::vector<Region>& rectangles) {
    return std::adjacent_find(rectangles.begin(), rectangles.end(), std::not_equal_to<>()) != rectangles.end();
}

TEST(FasterTakeoffTests, ARunTickBaseIsScreenedOnlyWhenItSwitchedRectangle) {
    // step35's start top has three rectangles (the goal's side clips its +x edge, x 3.2..3.3 for z -1.3..1.3); no
    // goal arrival passes, so the take-off search builds its run-tick bases up to the cap. A base (run ticks only, on
    // start) reaches the screen only when its newest run tick holds another rectangle than the one before it (the
    // first run tick holds the start point's, so it never switches).
    const Scene s = step35();
    const std::int64_t cap = max_takeoff_run_ticks();
    const Screen none_arrive = late(cap + 1);
    auto base = [](const Program& p) {
        return support(p) == "start" && p.profile.duration > 0 && !local_counts(p).J && grounded_end(p);
    };
    std::vector<Program> seen;
    frontier(s, screened([&](const Program& p) {
        seen.push_back(p);
        return none_arrive(p);
    }));
    std::size_t bases = 0;
    for (const Program& p : seen)
        if (base(p)) {
            ++bases;
            const std::vector<Region> r = run_tick_rectangles(p);
            ASSERT_GE(r.size(), 2u);
            EXPECT_NE(r[r.size() - 2], r.back()) << program_key(p);
        }
    EXPECT_GT(bases, 0u);
    // Rejecting every switched base drops whatever its runs lead to; the transfers after staying bases are still
    // screened.
    seen.clear();
    frontier(s, screened([&](const Program& p) {
        seen.push_back(p);
        return base(p) ? json(R"({"reason": "no_program"})") : none_arrive(p);
    }));
    std::size_t after_runs = 0;
    for (const Program& p : seen)
        if (!base(p) && local_counts(p).R) {
            ++after_runs;
            EXPECT_FALSE(switches(run_tick_rectangles(p))) << program_key(p);
        }
    EXPECT_GT(after_runs, 0u);
}

Value program_keys(const std::vector<Program>& programs) {  // the programs' keys, sorted
    std::vector<std::string> keys;
    for (const Program& p : programs) keys.push_back(program_key(p));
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
    // Not trivially equal: an ordinary root queues no run tick where the policy-free run does (beside the hop onto each
    // of start's three rectangles).
    EXPECT_TRUE(json_eq(json("[0, 0, 0]"), runs(waiting(frontier(s).state.pending))));
    EXPECT_TRUE(json_eq(json("[0, 0, 0, 1]"), runs(waiting(plain.state.pending))));
    EXPECT_TRUE(json_eq(array({program_keys(plain.emitted), program_keys(waiting(plain.state.pending))}),
                      array({program_keys(turned.emitted), program_keys(waiting(turned.state.pending))})));
    ASSERT_TRUE(turned.state.alternatives.has_value());
    EXPECT_TRUE(turned.state.alternatives->items.empty());
}

TEST(FasterTakeoffTests, ATurnaroundStopsAtTheRunCap) {
    // Every node fails, so only the runs keep the search going: it ends by itself, having jumped after each run count
    // up to the cap.
    Options o;
    o.policy = Policy::turnaround;
    o.expansions = 500;
    o.evaluate = [](const Program&) { return NodeStatus::oracle_rejected; };
    const Outcome out = frontier(step35(), o);
    EXPECT_EQ(Termination::exhausted, out.termination);
    std::set<std::int64_t> before_jump;
    for (const Program& p : out.taken)
        if (any_jump(p)) before_jump.insert(local_counts(p).R);
    ASSERT_FALSE(before_jump.empty());
    EXPECT_EQ(0, *before_jump.begin());
    EXPECT_EQ(max_takeoff_run_ticks(), *before_jump.rbegin());
    EXPECT_EQ(static_cast<std::size_t>(max_takeoff_run_ticks() + 1), before_jump.size());
}

TEST(FasterTakeoffTests, RunoffOntoTheBlockNLandsOnIsQueuedWhenItLandsFirst) {
    // middle is flush with start and one lower; jumping now lands on it (N) slower than running off it,
    // although the run-off plus the jump to goal takes longer than N.
    const Scene s = prepare_scene(request("[-10, -6, -10, 20, 12, 10]", kRunning,
                                          {block("start", box({-2, 0, -2, 1, 1, 2})), block("middle", box({1, -1, -2, 4, 0, 2})),
                                           block("goal", box({6, -1, -1, 7, 0, 1}))},
                                          R"({"types": ["normal"]})"));
    const Outcome r = frontier(s);
    const std::int64_t jumped =
        min_of(durations(waiting(r.state.pending), [](const Program& p) { return support(p) == "middle" && local_counts(p).J; }));
    const std::vector<std::int64_t> runoffs =
        durations(waiting(r.state.pending), [](const Program& p) { return support(p) == "middle" && !local_counts(p).J; });
    EXPECT_FALSE(runoffs.empty());
    ASSERT_FALSE(runoffs.empty());
    EXPECT_LT(*std::max_element(runoffs.begin(), runoffs.end()), jumped);
    // Without a reachability gate in this test a run-off onto goal is built too; middle is the point.
    Array kept;
    for (const Value& rec : logs(r.state))
        if (test::is(key(rec, "outcome"), "kept")) kept.push_back(array({key(rec, "key"), key(rec, "N")}));
    EXPECT_TRUE(contains(array(kept), array({text(R"(["face", "middle"])"), integer_value(jumped)})));
}

TEST(FasterTakeoffTests, RunoffCompetesWithTheJumpOntoTheSameBlockNotN) {
    const Scene s = ceil35();
    const char* low_key = R"(["face", "low"])";
    const Value search_key = text(low_key);
    // The reserves of low: (kind, the total each resumes from).
    const auto low_reserves = [&](const Continuation& state) {
        Array out;
        const Value held = reserves(state);
        for (const Value& row : items(held))
            if (json_eq(search_key, items(row).at(1))) out.push_back(array({items(row).at(0), items(row).at(2)}));
        return array(out);
    };
    const auto lands = [](const Continuation& state, bool jump) {
        std::vector<std::pair<std::int64_t, std::int64_t>> found;
        for (const Program& p : waiting(state.pending))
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
    // start takes the record's k run ticks, then its walk-off input (a run input in the comparison counts).
    const std::int64_t fell = as_int(items(only(lands(r.state, false))).at(1));
    const Value record = only(with_key(r.state, low_key));
    const Value k = key(record, "k");
    EXPECT_TRUE(json_eq(array({array({integer_value(as_int(k) + 1), integer_value(fell)})}), lands(r.state, false)));
    EXPECT_LT(N, fell);
    // Low's own jump-now landing bounds it, not the goal's.
    EXPECT_TRUE(json_eq(array({text("kept"), integer_value(fell), integer_value(jumped)}),
                        array({key(record, "outcome"), key(record, "total"), key(record, "N")})));
    // Its next-fewest total comes back when the kept walk-off dies.
    const Value next = only(low_reserves(r.state));
    EXPECT_TRUE(json_eq(text("next"), items(next).at(0)));
    EXPECT_GT(as_int(items(next).at(1)), fell);
    // When no run-off lands on low before a jump would, none is queued: low is unreached below its N, and its first
    // total at or past N waits for its jump-now arrival.
    r = frontier(s, screened([](const Program& p) {
        return support(p) == "low" && !local_counts(p).J ? json(R"({"reason": "no_program"})") : Value{nullptr};
    }));
    EXPECT_TRUE(json_eq(array({json("[]"), array({array({search_key, kNull, text("unreached")})})}),
                        array({lands(r.state, false), candidates(r.state, kNull, search_key)})));
    const Value past = only(low_reserves(r.state));
    EXPECT_GE(as_int(items(past).at(1)), jumped);
    // A block no jump-now reaches is not run off onto either. The gate's query hook rules out the jumping queries on
    // low, so neither a jump nor a walk-off onto it is built: it is unreached.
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
    EXPECT_TRUE(json_eq(array({json("[]"), json("[]"), array({array({search_key, kNull, text("unreached")})})}),
                        array({lands(r.state, true), lands(r.state, false), candidates(r.state, kNull, search_key)})));
}

TEST(FasterTakeoffTests, ARestoredFaceWhoseTotalsBelowNFailWaitsForItsJumpNowArrivals) {
    // ceil35: low's fewest transfer is a walk-off below low's own N (its jump-now landing). Once that walk-off dies,
    // low's next total comes back; with every later walk-off onto low screened out, nothing below N is built, so
    // low's first total at or past N waits for its jump-now arrivals.
    const Scene s = ceil35();
    const char* low = R"(["face", "low"])";
    const auto walks_off = [](const Program& p) { return support(p) == "low" && !local_counts(p).J; };
    Outcome r = frontier(s);
    const Value kept = only(with_key(r.state, low));
    const std::int64_t T = as_int(key(kept, "total")), N = as_int(key(kept, "N"));
    ASSERT_LT(T + 1, N);  // a total below N is left to try
    Options o = screened([&](const Program& p) {
        return walks_off(p) && duration(p) > T ? json(R"({"reason": "no_program"})") : Value{nullptr};
    });
    // The walk-off's branch dies: it and every move after it (no jump in its first T inputs).
    o.continuation = without(r.state, [T](const Program& p) {
        return duration(p) >= T &&
               std::none_of(p.profile.jump.begin(), p.profile.jump.begin() + T, [](bool j) { return j; });
    });
    // It comes back as a pending copy of the decision; each pass stops at the next emitted program.
    Array restored;
    for (int pass = 0; pass < 5 && restored.empty(); ++pass) {
        r = frontier(s, o);
        o.continuation = test::saved_and_resumed(r.state);
        const Value onto_low = with_key(r.state, low);
        for (const Value& rec : items(onto_low))
            if (as_int(key(rec, "round")) == 1) restored.push_back(array({key(rec, "outcome"), key(rec, "N")}));
    }
    EXPECT_TRUE(json_eq(array({array({text("unreached"), integer_value(N)})}), array(restored)));
    std::optional<std::int64_t> waits;
    const Value held = reserves(r.state);
    for (const Value& row : items(held))
        if (test::is(items(row).at(1), low)) waits = as_int(items(row).at(2));
    ASSERT_TRUE(waits.has_value());
    EXPECT_GE(*waits, N);
}

TEST(FasterTakeoffTests, RunStepIsOneBranchOfOneOrTwoRunTicks) {
    // A walking step-up onto slab takes 0 or 1 run ticks (owner: "4 yes"). slab's N is its fastest jump-now landing,
    // the 2-tick slab boost, so the first-tick step (1 tick) is built at once and the step after one run tick (2
    // ticks, at N) only once slab's jump-now arrivals died; a step after more run ticks never.
    const Scene s = stepup2();
    const Value search_key = text(R"(["face", "slab"])");
    const auto slab_reserves = [&](const Continuation& state) {
        Array out;
        const Value held = reserves(state);
        for (const Value& row : items(held))
            if (json_eq(search_key, items(row).at(1))) out.push_back(array({items(row).at(0), items(row).at(2)}));
        return array(out);
    };
    const auto slab_jumps = [](const Program& p) { return support(p) == "slab" && local_counts(p).J > 0; };
    const auto steps = [](const Continuation& state) {
        std::set<std::int64_t> found;
        for (const Program& p : waiting(state.pending))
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
    // The first-tick step (R 1) is taken at once; the log counts no run tick before it, its step input being the first
    // input of its airtime. slab's next total, 2, is at its N, so it waits for slab's jump-now arrivals.
    const Outcome first = frontier(s);
    EXPECT_TRUE(json_eq(json("[1]"), steps(first.state)));
    EXPECT_TRUE(json_eq(array({array({search_key, integer_value(0), text("kept")})}),
                        candidates(first.state, kNull, search_key)));
    EXPECT_TRUE(json_eq(json(R"([["next", 2]])"), slab_reserves(first.state)));
    // When the first-tick step fails, slab is unreached below its N and its total 2 waits for those arrivals; once they
    // died, the step after one run tick (R 2) is built, and when that fails too, no later step.
    const std::vector<std::pair<Screen, std::vector<std::int64_t>>> cases{{early(2), {2}}, {early(3), {}}};
    for (const auto& [screen, expected] : cases) {
        SCOPED_TRACE(expected.empty() ? std::string("runs=[]") : "runs=[" + std::to_string(expected[0]) + "]");
        const Outcome r = frontier(s, screened(screen));
        EXPECT_TRUE(json_eq(json("[]"), steps(r.state)));
        EXPECT_TRUE(json_eq(array({array({search_key, kNull, text("unreached")})}),
                            candidates(r.state, kNull, search_key)));
        EXPECT_TRUE(json_eq(json(R"([["next", 2]])"), slab_reserves(r.state)));
        Options o = screened(screen);
        o.continuation = without(r.state, slab_jumps);
        const Outcome after = frontier(s, o);
        EXPECT_TRUE(json_eq(ints(expected), steps(after.state)));
    }
}

TEST(FasterTakeoffTests, AFacesOwnJumpNowLandingBoundsOnlyThatFace) {
    // From ceil35 (with and without a lid .5 above head height, whose hits land too) each face's N in the take-off log
    // is the fastest queued jump-now landing on that face, a kept transfer is below its own face's N, and some face's
    // kept transfer is at or past another face's N: no face bounds another.
    for (const std::optional<double> lid : {std::optional<double>{}, std::optional<double>{4.3}}) {
        SCOPED_TRACE(lid ? "lid" : "no lid");
        const Scene s = ceil35(lid);
        const Outcome r = frontier(s);
        const AnchorScene anchors(s);
        std::vector<Program> all = r.taken;
        for (const Program& p : waiting(r.state.pending)) all.push_back(p);
        std::map<std::string, std::int64_t> jump_now;  // by the face key's text
        const EntryKey own{EntryKind::face, "start", std::nullopt};
        for (const Program& p : all)
            if (local_counts(p).J == 1 && !local_counts(p).R)  // the decision's own jump-now children
                if (const std::optional<Launch> l = anchors.takeoff_launch(p); l && face_key(*l) != own) {
                    const std::string face = as_text(codec::encode(face_key(*l)));
                    const auto [it, added] = jump_now.emplace(face, duration(p));
                    if (!added) it->second = std::min(it->second, duration(p));
                }
        std::optional<std::int64_t> fewest_N, latest_kept;
        for (const Value& rec : logs(r.state)) {
            if (!is_null(key(rec, "node")) || test::is(key(rec, "outcome"), "held")) continue;
            const std::string face = as_text(key(rec, "key"));
            const auto own = jump_now.find(face);
            SCOPED_TRACE(face);
            EXPECT_TRUE(json_eq(own == jump_now.end() ? kNull : integer_value(own->second), key(rec, "N")));
            if (own != jump_now.end()) fewest_N = std::min(fewest_N.value_or(own->second), own->second);
            if (!test::is(key(rec, "outcome"), "kept")) continue;
            const std::int64_t total = as_int(key(rec, "total"));
            if (own != jump_now.end()) EXPECT_LT(total, own->second);
            latest_kept = std::max(latest_kept.value_or(total), total);
        }
        ASSERT_TRUE(fewest_N);
        if (lid) continue;  // under the lid every face's run-ups are slower than its own jump-now landing
        // Without it, low's walk-off is kept past the goal's N.
        ASSERT_TRUE(latest_kept);
        EXPECT_GE(*latest_kept, *fewest_N);
    }
}

TEST(FasterTakeoffTests, APretendFaceIsLeftOnTheNextInput) {
    // A blip-up's decision stands over the higher top at its landing tick's start height with nothing under the feet:
    // its take-offs run no ticks along it. Each program past it jumps, falls or steps on its next input, and the take-off
    // search offers falling onto the higher top itself as a walk-off.
    Scene scene;
    const Program blip_up = test::stepping_program("blip_up", scene);
    const std::int64_t n = blip_up.profile.duration;
    MovementSearch& search = scene.movement_search ? *scene.movement_search : scene.movement_search.emplace();
    search.types = std::vector<MovementType>{MovementType::normal, MovementType::stepping};
    Options o;
    o.initial = std::vector<Program>{blip_up};
    const Outcome r = frontier(scene, o);
    std::vector<Program> past = r.taken;
    for (const Program& p : waiting(r.state.pending)) past.push_back(p);
    std::size_t longer = 0;
    for (const Program& p : past) {
        if (p.profile.duration <= n) continue;
        ++longer;
        const Profile& q = p.profile;
        EXPECT_FALSE(q.grounded.at(n + 1) && !q.jump.at(n) && q.position.at(n + 1) == q.position.at(n))
            << "a run along the pretend face, " << q.duration << " inputs";
    }
    EXPECT_GT(longer, 0u);
    const AnchorScene anchors(scene);
    const std::optional<Launch> launch = anchors.takeoff_launch(blip_up);
    ASSERT_TRUE(launch && !launch->supported);
    InteractionGate gate(scene);
    std::set<std::pair<EntryKey, StartClass>> keys;
    for (const TakeoffEntry& e : faster_takeoff_entries(gate, launch, {MovementType::normal, MovementType::stepping})) {
        keys.insert({e.key, e.start});
        EXPECT_EQ(0, e.first);  // a pretend face holds no runs
        EXPECT_EQ(0, e.last);
    }
    EXPECT_TRUE(keys.count({EntryKey{EntryKind::face, launch->face, std::nullopt}, StartClass::walk_off}));
}

TEST(FasterTakeoffTests, EachPretendFaceGetsItsTwoInputFall) {
    // After a blip-up, corner blip or corner blip-up the player stands on a pretend face, which is left on the next
    // input. Its fall onto the face under it, the walk-off input and one air input, is built whenever a jump-now
    // proposal lands there.
    for (const char* name : {"blip_up", "corner_blip", "corner_blip_up"}) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program pretend = test::stepping_program(name, scene);
        const std::int64_t n = pretend.profile.duration;
        MovementSearch& search = scene.movement_search ? *scene.movement_search : scene.movement_search.emplace();
        search.types = std::vector<MovementType>{MovementType::normal, MovementType::stepping};
        ASSERT_FALSE(AnchorScene(scene).takeoff_launch(pretend).value().supported);
        Options o;
        o.initial = std::vector<Program>{pretend};
        const Outcome r = frontier(scene, o);
        std::vector<Program> past = r.taken;
        for (const Program& p : waiting(r.state.pending)) past.push_back(p);
        const bool falls = std::any_of(past.begin(), past.end(), [&](const Program& p) {
            return duration(p) == n + 2 && !p.profile.jump.at(n) && grounded_end(p) && p.terminal_support;
        });
        EXPECT_TRUE(falls);
        // It leaves on the next input: nothing runs along the pretend face first.
        for (const Program& p : past)
            if (duration(p) > n + 1) EXPECT_FALSE(p.profile.grounded.at(n + 1) && !p.terminal_support);
    }
}

TEST(FasterTakeoffTests, ASlabBoostLandsLikeATwoTickJumpAndSetsItsFacesN) {
    // The slab boost's choice is its jump tick and the next input, which lands on slab: slab's N. goal is out of jump
    // reach, so it has no transfer.
    const Scene s = stepup2(3);
    const Outcome r = frontier(s);
    std::optional<Program> boost;
    for (const Program& p : waiting(r.state.pending)) {
        const Program& typed = p;
        bool slab_boost = false;
        for (const CaseEvent& e : typed.profile.case_events)
            slab_boost = slab_boost || e.movement_case == MovementCase::slab_boost;
        if (grounded_end(typed) && support(typed) == "slab" && !local_counts(typed).R && slab_boost) {
            boost = p;
            break;
        }
    }
    ASSERT_TRUE(boost.has_value());
    EXPECT_EQ(2, boost->profile.duration);
    // No run-up jump fits under slab's N = 2; only the first-tick walking step-up is built.
    const char* slab = R"(["face", "slab"])";
    Array all;
    const Value onto_slab = with_key(r.state, slab);
    for (const Value& rec : items(onto_slab)) all.push_back(array({key(rec, "k"), key(rec, "N"), key(rec, "outcome")}));
    EXPECT_TRUE(json_eq(json(R"([[0, 2, "kept"]])"), array(all)));
    // Its next total, at N, waits for the boost (among slab's jump-now arrivals) and keeps its landing.
    Array next;
    for (const auto& [name, h] : r.state.alternatives.value().items) {
        const Value search = search_of(h.programs.at(0));
        if (test::is(key(search, "key"), slab)) next.push_back(search);
    }
    const Value held = only(array(next));
    EXPECT_TRUE(json_eq(json(R"([2, 2])"), array({key(held, "start"), key(held, "N")})));
    EXPECT_TRUE(contains(key(held, "landings"), object({{"ticks", integer_value(2)},
                                                        {"face", text(R"(["face", "slab"])")},
                                                        {"node", node_value(*boost)}})));
}

TEST(FasterTakeoffTests, WithoutNAFacesCeilingHitIsCountedByItsLanding) {
    // Every landing off start without a ceiling hit, or without a run tick, is screened out: no jump-now child lands
    // elsewhere, so low has no N, and its fewest-total transfer within the run cap is a hit after one run tick.
    const Scene s = prepare_scene(covered_request(4.3));
    const Screen screen = [](const Program& p) {
        return grounded_end(p) && support(p) != "start" && (!hits(p) || local_counts(p).R < 1)
                   ? json(R"({"reason": "no_program"})")
                   : Value{nullptr};
    };
    const Outcome r = frontier(s, screened(screen));
    const Value kept = only(with_key(r.state, R"(["face", "low"])"));
    // The kept hit's whole move, landed on low: its total is its own end.
    const Program child = only_node(waiting(r.state.pending), items(key(kept, "nodes")).at(0));
    EXPECT_TRUE(hits(child) && grounded_end(child) && support(child) == "low");
    EXPECT_TRUE(json_eq(array({text("kept"), integer_value(1), integer_value(child.profile.duration), kNull}),
                        array({key(kept, "outcome"), key(kept, "k"), key(kept, "total"), key(kept, "N")})));
}

TEST(FasterTakeoffTests, ARunoffCompetesWithACeilingJumpOntoItsBlock) {
    // A jump-now lid hit lands on low before the unhit jump would; a run-off must land before it.
    // Started at x 1.2 moving at .25: with the real gate a run-off from x 1 at rest lands on low too late for any run
    // count.
    const Scene s =
        prepare_scene(test::replaced(test::replaced(covered_request(4.3), {"initial", "position", "0"}, real(1.2)),
                                     {"initial", "velocity", "0"}, real(.25)));
    const char* search_key = R"(["face", "low"])";
    const std::vector<Program> pending = waiting(frontier(s).state.pending);
    // The jump-now lid hit's whole move onto low: its landing is its own end.
    const std::int64_t bound = min_of(durations(
        pending, [](const Program& p) { return hits(p) && !local_counts(p).R && support(p) == "low"; }));
    const std::int64_t unhit = min_of(
        durations(pending, [](const Program& p) { return support(p) == "low" && local_counts(p).J && !hits(p); }));
    EXPECT_LT(bound, unhit);
    const auto runoffs = [](std::int64_t minimum) -> Screen {
        return [minimum](const Program& p) {
            return grounded_end(p) && support(p) == "low" && !local_counts(p).J && local_counts(p).R < minimum
                       ? json(R"({"reason": "no_program"})")
                       : Value{nullptr};
        };
    };
    // With walk-offs after fewer than two run ticks screened out, the one after two (k 2: the comparison counts the
    // walk-off input as a run input) lands below the hit; after three it would not, so low is unreached below N.
    Outcome r = frontier(s, screened(runoffs(3)));
    const Value kept = only(with_key(r.state, search_key));
    EXPECT_TRUE(json_eq(array({integer_value(bound), integer_value(2), text("kept")}),
                        array({key(kept, "N"), key(kept, "k"), key(kept, "outcome")})));
    const std::int64_t A = as_int(key(kept, "A"));
    EXPECT_LT(2 + A, bound);
    EXPECT_GE(3 + A, bound);
    r = frontier(s, screened(runoffs(4)));
    const Value unreached = only(with_key(r.state, search_key));
    EXPECT_TRUE(json_eq(array({integer_value(bound), kNull, text("unreached")}),
                        array({key(unreached, "N"), key(unreached, "k"), key(unreached, "outcome")})));
}

TEST(FasterTakeoffTests, EachFaceWaitsOnlyForItsOwnJumpNowArrivals) {
    // a is a quick landing, b a slow one; goal needs three run ticks (screen). The goal sits at x 3.5: with the real
    // gate the three-run-tick jump reaches it there, not at x 5.
    const Scene s = prepare_scene(request("[-10, -5, -10, 20, 12, 10]", kRunning,
                                          {block("start", box({-2, 0, -2, 3, 1, 2})), block("goal", box({3.5, 1, -1, 4.5, 2, 1})),
                                           block("a", box({0, 0, 2, 1, 1.5, 3})), block("b", box({0, -2, -4, 1, -1, -3}))},
                                          R"({"types": ["normal"], "maxInputs": 40})"));
    const auto landing = [](const Continuation& state, const char* name) {
        return min_of(durations(waiting(state.pending), [name](const Program& p) { return support(p) == name && local_counts(p).J; }));
    };
    const Value goal = text(R"(["face", "goal"])"), a = text(R"(["face", "a"])");
    auto kept = [&](const Continuation& state, const Value& face) {
        Array out;
        for (const Value& rec : logs(state))
            if (test::is(key(rec, "outcome"), "kept") && json_eq(face, key(rec, "key")))
                out.push_back(array({key(rec, "k"), key(rec, "total"), key(rec, "N"), key(rec, "round")}));
        return array(out);
    };
    // The goal's jump-now arrival is screened out, so the goal has no N: its 3-run jump is queued in the decision's own
    // expansion, waiting for no other face.
    Outcome r = frontier(s, screened(late(3)));
    EXPECT_TRUE(json_eq(json("[3]"), runs(r.emitted)));
    ASSERT_EQ(1u, r.emitted.size());
    EXPECT_TRUE(
        json_eq(array({array({integer_value(3), integer_value(duration(r.emitted[0])), kNull, integer_value(0)})}),
                kept(r.state, goal)));
    // a's own jump-now landing bounds it: no run-up onto a beats it, so a's first total at or past it waits for a's
    // arrivals, and comes back once they died.
    const std::int64_t na = landing(r.state, "a");
    std::optional<std::int64_t> waits;
    const Value held = reserves(r.state);
    for (const Value& row : items(held))
        if (json_eq(a, items(row).at(1))) waits = as_int(items(row).at(2));
    ASSERT_TRUE(waits.has_value());
    EXPECT_GE(*waits, na);
    Options o = screened(late(3));
    o.continuation = without(r.state, [](const Program& p) { return support(p) == "a"; });
    r = frontier(s, o);
    const Value onto_a = kept(r.state, a);
    ASSERT_FALSE(items(onto_a).empty());
    for (const Value& rec : items(onto_a)) {
        EXPECT_GE(as_int(items(rec).at(1)), *waits);
        EXPECT_TRUE(json_eq(array({integer_value(na), integer_value(1)}), array({items(rec).at(2), items(rec).at(3)})));
    }
}

TEST(FasterTakeoffTests, DeadlineInsideTheFasterTakeoffStepRedoesItOnResume) {
    const Scene s = step35();
    const Screen late3 = late(3);
    const Outcome whole = frontier(s, screened(late3));
    const Outcome interrupted = frontier(s, screened([&late3](const Program& p) {
        if (local_counts(p).R >= 2) throw Timeout(Termination::deadline);
        return late3(p);
    }));
    // Pending: the hop onto each of start's three rectangles.
    EXPECT_TRUE(json_eq(json(R"(["deadline", [], [0, 0, 0], []])"),
                      array({codec::encode(interrupted.termination), array(to_values(interrupted.emitted)),
                             runs(waiting(interrupted.state.pending)), reserves(interrupted.state)})));
    ASSERT_TRUE(interrupted.state.expansion.has_value());
    // The take-off step runs after the expansion's types (kind == types.size()).
    EXPECT_EQ(static_cast<std::int64_t>(movement_settings(s).types.size()),
              interrupted.state.expansion->kind);
    // The resumed call also expands one more queued program; arrivals stay alive so no reserve fires.
    Options o = screened(late3);
    o.continuation = test::saved_and_resumed(interrupted.state);
    o.keep_emitted = true;
    const Outcome rest = frontier(s, o);
    std::vector<Program> first_jumps;
    for (const Program& p : rest.emitted)
        if (local_counts(p).J == 1) first_jumps.push_back(p);
    EXPECT_TRUE(json_eq(program_keys(whole.emitted), program_keys(first_jumps)));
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
    for (const ProgramQueue* queue : {&state.pending, &state.ready})
        for (const Program& p : waiting(*queue)) programs.push_back(p);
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
    // Ordinary moves and faster take-offs from each stepping fixture's start, as they are built today. A move onto a
    // face of several rectangles (the fixtures' lower faces are rings of seven) is one program per rectangle in reach
    // whose rows reach together, but for duplicates (duplicate_moves).
    const std::map<std::string, std::string> expected{
        {"blip", R"(["blip|jump|goal@12", "blip|jump|goal@12",
                     "corner_blip|jump|@12", "corner_blip|jump|@12", "slab_boost|jump|goal@8", "|jump|goal@10",
                     "|jump|start@12", "|jump|start@12"])"},
        {"blip_up", R"(["blip_up|jump|@15", "blip_up|jump|@15", "blip_up|jump|@15", "blip_up|jump|@15",
                        "blip_up|jump|@15", "blip_up|jump|@15",
                        "corner_blip_up|jump|goal@15", "corner_blip_up|jump|goal@15", "corner_blip_up|jump|goal@15",
                        "corner_blip_up|jump|goal@15", "corner_blip_up|jump|goal@15", "corner_blip_up|jump|goal@15",
                        "|jump|goal@15", "|jump|goal@15", "|jump|goal@15", "|jump|goal@15", "|jump|goal@15",
                        "|jump|goal@15", "|jump|higher@15", "|jump|start@12", "|run|goal@10",
                        "|run|goal@10", "|run|higher@10"])"},
        {"corner_blip", R"(["blip|jump|higher@14", "blip|jump|higher@14", "blip|jump|higher@14", "blip|jump|higher@14",
                            "corner_blip|jump|goal@14", "corner_blip|jump|goal@14", "corner_blip|jump|goal@14",
                            "corner_blip|jump|goal@14", "|jump|goal@14", "|jump|goal@14", "|jump|goal@14",
                            "|jump|goal@14", "|jump|goal@14", "|jump|goal@14", "|jump|higher@13", "|jump|start@12",
                            "|run|goal@8", "|run|goal@8"])"},
        {"corner_blip_up", R"(["blip_up|jump|@14", "blip_up|jump|@14", "blip_up|jump|@14", "blip_up|jump|@14",
                               "corner_blip_up|jump|goal@14", "corner_blip_up|jump|goal@14",
                               "corner_blip_up|jump|goal@14", "corner_blip_up|jump|goal@14", "|jump|goal@14",
                               "|jump|goal@14", "|jump|goal@14",
                               "|jump|goal@14", "|jump|goal@14", "|jump|goal@14", "|jump|higher@14",
                               "|jump|start@12", "|run|goal@8", "|run|goal@8"])"},
        {"corner_jump_cancel", R"(["blip|jump|obstacle@12", "blip|jump|obstacle@12", "blip|jump|obstacle@12",
                                   "blip|jump|obstacle@12", "blip|jump|obstacle@12", "corner_blip|jump|@12",
                                   "corner_blip|jump|@12", "corner_blip|jump|goal@12",
                                   "corner_jump_cancel+blip|jump|obstacle@2", "corner_jump_cancel+blip|jump|obstacle@2",
                                   "corner_jump_cancel|jump|goal@2", "corner_jump_cancel|jump|start@2",
                                   "normal_step|run|obstacle@1", "slab_boost|jump|obstacle@2", "|jump|goal@12",
                                   "|jump|goal@12", "|jump|obstacle@10", "|jump|start@12", "|jump|start@12",
                                   "|jump|start@12"])"},
        {"grind", R"(["grind|jump|goal@2", "grind|jump|start@2", "|jump|goal@12", "|jump|start@12"])"},
        {"normal_step", R"(["blip|jump|goal@12", "corner_blip|jump|@12", "corner_blip|jump|@12",
                            "normal_step|run|goal@1", "slab_boost|jump|goal@2", "|jump|goal@10", "|jump|start@12"])"},
        {"slab_boost", R"(["blip|jump|goal@12", "corner_blip|jump|@12", "corner_blip|jump|@12",
                           "normal_step|run|goal@1", "slab_boost|jump|goal@2", "|jump|goal@10", "|jump|start@12"])"}};
    for (const auto& [name, moves] : expected) {
        SCOPED_TRACE(name);
        const Value raw = key(test::stepping_fixture(name), "request");
        const Scene scene = prepare_scene(
            object(with(fields(raw), "movementSearch", json(R"({"types": ["normal", "ceiling", "stepping"]})"))));
        const Value found = built(frontier(scene));
        EXPECT_TRUE(json_eq(json(moves), found)) << dumps(found, false, true);
    }
}

// A stepping fixture's request; grind's and corner_jump_cancel's start slower than the fixture's .25, at which the
// player is off start (its edge .1 ahead) before the run ticks these tests need.
Value stepping_request(const std::string& name) {
    const Value raw = key(test::stepping_fixture(name), "request");
    if (name != "grind" && name != "corner_jump_cancel") return raw;
    return test::replaced(raw, {"initial", "velocity", "0"}, real(.1));
}

// stepping_request's scene with the movement types the frontier runs.
Scene stepping_scene(const std::string& name) {
    const Value raw = stepping_request(name);
    return prepare_scene(
        object(with(fields(raw), "movementSearch", json(R"({"types": ["normal", "ceiling", "stepping"]})"))));
}

TEST(FasterTakeoffTests, AnArrivalAboveTheGoalSetsTheGoalsN) {
    // The blip-up fixture with the higher face as the goal: jump-now blip-ups end on pretend faces above it. They arrive
    // on the goal, so the fastest is the goal's N, and the search after run ticks has no entry for a pretend face there.
    const Scene s = prepare_scene(test::replaced(
        object(with(fields(stepping_request("blip_up")), "movementSearch",
                    json(R"({"types": ["normal", "ceiling", "stepping"]})"))),
        {"goalBlock"}, text("higher")));
    const Outcome r = frontier(s);
    std::vector<Program> all = r.emitted;
    for (const Program& p : waiting(r.state.pending)) all.push_back(p);
    std::optional<std::int64_t> fastest, above;
    for (const Program& p : all) {
        if (support(p) != "higher" || local_counts(p).R || !any_jump(p)) continue;
        fastest = std::min(fastest.value_or(duration(p)), duration(p));
        if (has_case(p.profile, MovementCase::blip_up)) above = std::min(above.value_or(duration(p)), duration(p));
    }
    ASSERT_TRUE(above);
    const Array entries = logs(r.state);
    std::size_t onto_goal = 0;
    for (const Value& entry : entries) {
        const std::string face = as_text(key(entry, "key"));
        EXPECT_EQ(std::string::npos, face.find(R"("pretend_face", "higher")")) << face;
        if (face != R"(["face", "higher"])") continue;
        ++onto_goal;
        EXPECT_TRUE(json_eq(integer_value(*fastest), key(entry, "N")));
    }
    EXPECT_GT(onto_goal, 0u);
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

TEST(FasterTakeoffTests, EachSteppingFixturesFrameStartAfterEveryNodeFails) {
    // Every node solve fails and no arrival is kept: the frame start's own moves (decision depth 1), node-solved or
    // emitted (move_text), until the search is exhausted, compared as a multiset: among moves of equal priority the
    // search takes them in generation order, which is the transfer table's, not a contract. A move onto a face of
    // several rectangles is one program per rectangle in reach whose rows reach together, but for duplicates.
    // `expected` lists those without run ticks before their departure (a walk-off's or step's own input aside).
    const std::map<std::string, std::string> expected{
        {"blip", R"(["|jump|goal@10", "blip|jump|goal@12", "blip|jump|goal@12", "slab_boost|jump|goal@8",
                     "slab_boost|jump|goal@9", "|jump|start@12",
                     "corner_blip|jump|@12", "corner_blip|jump|@12", "|jump|start@12"])"},
        {"blip_up", R"(["|jump|goal@15", "|jump|goal@15", "|jump|goal@15", "|jump|goal@15", "|jump|goal@15",
                        "|jump|goal@15", "|run|goal@10", "|run|goal@10", "|run|higher@10",
                        "|jump|higher@15", "blip_up|jump|@15", "corner_blip_up|jump|goal@15", "blip_up|jump|@15",
                        "blip_up|jump|@15", "corner_blip_up|jump|goal@15", "blip_up|jump|@15", "blip_up|jump|@15",
                        "corner_blip_up|jump|goal@15", "corner_blip_up|jump|goal@15", "blip_up|jump|@15",
                        "|jump|start@12", "corner_blip_up|jump|goal@15", "corner_blip_up|jump|goal@15"])"},
        {"corner_blip", R"(["|jump|goal@14", "|jump|goal@14", "|jump|goal@14", "|jump|goal@14",
                            "|jump|goal@14", "|jump|goal@14", "|run|goal@8", "|run|goal@8", "|jump|higher@13",
                            "blip|jump|higher@14", "corner_blip|jump|goal@14", "corner_blip|jump|goal@14",
                            "blip|jump|higher@14", "blip|jump|higher@14", "blip|jump|higher@14", "|jump|start@12",
                            "corner_blip|jump|goal@14", "corner_blip|jump|goal@14"])"},
        {"corner_blip_up", R"(["|jump|goal@14", "|jump|goal@14", "|jump|goal@14", "|jump|goal@14",
                               "|jump|goal@14", "|jump|goal@14", "|run|goal@8", "|run|goal@8", "|jump|higher@14",
                               "blip_up|jump|@14", "corner_blip_up|jump|goal@14", "corner_blip_up|jump|goal@14",
                               "blip_up|jump|@14", "blip_up|jump|@14", "blip_up|jump|@14", "|jump|start@12",
                               "corner_blip_up|jump|goal@14", "corner_blip_up|jump|goal@14"])"},
        {"corner_jump_cancel", R"(["|jump|goal@12", "|jump|goal@12", "corner_jump_cancel+blip|jump|obstacle@2",
                                   "corner_jump_cancel+blip|jump|obstacle@2", "corner_jump_cancel|jump|goal@2",
                                   "corner_jump_cancel|jump|start@2",
                                   "normal_step|run|obstacle@1", "slab_boost|jump|obstacle@2", "|jump|obstacle@10",
                                   "blip|jump|obstacle@12", "corner_blip|jump|@12", "corner_blip|jump|@12",
                                   "blip|jump|obstacle@12", "blip|jump|obstacle@12", "blip|jump|obstacle@12",
                                   "blip|jump|obstacle@12", "|jump|start@12", "|jump|start@12", "|jump|start@12",
                                   "corner_blip|jump|goal@12"])"},
        {"grind", R"(["|jump|goal@12", "grind|jump|goal@2", "grind|jump|start@2", "|jump|start@12"])"},
        {"normal_step", R"(["|jump|goal@10", "slab_boost|jump|goal@2", "blip|jump|goal@12", "normal_step|run|goal@1",
                            "corner_blip|jump|@12", "corner_blip|jump|@12", "|jump|start@12"])"},
        {"slab_boost", R"(["|jump|goal@10", "slab_boost|jump|goal@2", "blip|jump|goal@12", "normal_step|run|goal@1",
                           "corner_blip|jump|@12", "corner_blip|jump|@12", "|jump|start@12"])"}};
    for (const auto& [name, moves] : expected) {
        SCOPED_TRACE(name);
        const Scene scene = stepping_scene(name);
        Options o;
        o.guide = start_to_goal(scene);
        o.expansions = 500;
        o.evaluate = [](const Program&) { return NodeStatus::oracle_rejected; };
        const Outcome out = frontier(scene, o);
        EXPECT_EQ(Termination::exhausted, out.termination);
        // Every listed move is still built; a move without run ticks before its departure (a walk-off's or step's own
        // input counts in R) is a listed one; every move with run ticks is a transfer onto another face than start
        // within the run cap: once every node failed, each face's next totals come back one by one up to the cap.
        std::multiset<std::string> found, wanted;
        std::size_t after_runs = 0;
        const Value listed = json(moves);
        for (const Value& m : items(listed)) wanted.insert(as_text(m));
        for (const Program& p : out.taken) {
            if (p.notes.decision_depth.value_or(0) != 1) continue;
            found.insert(move_text(p));
            const test::Counts c = local_counts(p);
            const std::int64_t runs = c.J ? c.R : c.R - 1;
            if (runs == 0) {
                EXPECT_TRUE(wanted.count(move_text(p))) << move_text(p);
                continue;
            }
            ++after_runs;
            EXPECT_LE(runs, max_takeoff_run_ticks()) << move_text(p);
            EXPECT_NE("start", support(p)) << move_text(p);
        }
        for (const std::string& m : std::set<std::string>(wanted.begin(), wanted.end()))
            EXPECT_LE(wanted.count(m), found.count(m)) << m;
        EXPECT_GT(after_runs, 0u);
    }
}

// complete_moves against direct enumeration: generate_choices and append_choice in a fresh context per prefix, as the
// airtime test enumerates, with the search's gate, frame, types and feet filter and the decision's point.

// The frame start standing on the scene's start face, annotated as the DFS's root.
Program start_on(FrontierRun& run) {
    Program root = annotated(empty_program(run.scene.initial, kVerticalThreshold), run.scene, false);
    root.terminal_support = run.gate.geometry().start_face(run.scene).name;
    return root;
}

// The forward choices after `base` that append, with their programs; `ask` narrows the context's wanted moves.
std::vector<std::pair<MovementChoice, Program>> appended(FrontierRun& run, const NodeSearch& search, const Program& base,
                                                         const Program& decision,
                                                         const std::function<void(GenerationContext&)>& ask = {}) {
    const NodeFrame& f = search.frame;
    GenerationContext c;
    c.program = std::make_shared<const Program>(base);
    c.state = boundary_state(base);
    c.gate = &run.gate;
    c.frame_id = f.frame_id;
    c.decision_point = decision.notes.decision_point;
    c.launch = run.anchors.launch_of(base).value();
    c.feet_allowed_fn = feet_allowed_fn(run.anchors, f.anchors, f.group_end, f.task_face, base);
    if (ask) ask(c);
    std::vector<std::pair<MovementChoice, Program>> out;
    for (const MovementType kind : f.types)
        for (const MovementChoice& choice : generate_choices(kind, c))
            if (!choice.backward_verdict)
                if (std::optional<Program> child = append_choice(base, choice)) out.emplace_back(choice, *child);
    return out;
}

struct ReferenceMove {
    MovementChoice first;
    Program program;
};

// A plain run tick, described physically rather than by the search's rules: one grounded input on the base's named
// support, no jump, no contact but standing on that support, and no case but a step back onto it with no rise.
bool run_tick(const Program& base, const MovementChoice& choice, const Program& child) {
    const Profile& p = choice.profile;
    const auto standing = [&](const ContactEvent& e) {
        return e.axis == Axis::y && e.direction == -1 && p.grounded.at(e.offset) && e.face == base.terminal_support;
    };
    const auto level = [&](const CaseEvent& e) {
        return e.movement_case == MovementCase::normal_step && e.plane == p.position.at(0) &&
               e.face == base.terminal_support;
    };
    return p.duration == 1 && !p.jump.at(0) && std::all_of(p.case_events.begin(), p.case_events.end(), level) &&
           std::all_of(p.contact_events.begin(), p.contact_events.end(), standing) && base.terminal_support &&
           child.terminal_support == base.terminal_support && grounded_end(child);
}

// The moves from `base`: each child but a run tick. Every choice from the ground lands, so a child that ends in the
// air is a failure.
std::vector<ReferenceMove> reference_moves(FrontierRun& run, const NodeSearch& search, const Program& base,
                                           const Program& decision) {
    std::vector<ReferenceMove> out;
    for (const auto& [first, child] : appended(run, search, base, decision)) {
        if (!grounded_end(child)) ADD_FAILURE() << "a choice from the ground ends in the air: " << program_key(child);
        if (!run_tick(base, first, child)) out.push_back({first, child});
    }
    return out;
}

// The landing face of a move that ends grounded, as the take-off search keys it (the goal for one that ends above it);
// none on no face.
std::optional<EntryKey> landing_key(FrontierRun& run, const Program& p) {
    const Face& goal = run.gate.geometry().goal_face(run.gate.scene());
    if (goal_arrival(p, goal)) return EntryKey{EntryKind::face, goal.name, std::nullopt};
    const std::optional<Launch> l = run.anchors.takeoff_launch(p);
    return l ? std::optional<EntryKey>{face_key(*l)} : std::nullopt;
}

// The take-off search's scenes: the stepping fixtures and four scenes of several landing faces.
std::vector<std::pair<std::string, Scene>> takeoff_scenes() {
    std::vector<std::pair<std::string, Scene>> scenes{
        {"step35", step35()}, {"ceil35", ceil35()}, {"ceil35 lid", ceil35(4.3)},
        {"widening", prepare_scene(request("[-10, -5, -10, 20, 12, 10]", kRunning,
                                           {block("start", box({-2, 0, -2, 3, 1, 2})),
                                            block("goal", box({3.5, 1, -1, 4.5, 2, 1})),
                                            block("a", box({0, 0, 2, 1, 1.5, 3})),
                                            block("b", box({0, -2, -4, 1, -1, -3}))},
                                           R"({"types": ["normal"], "maxInputs": 40})"))}};
    for (const char* name : {"blip", "blip_up", "corner_blip", "corner_blip_up", "corner_jump_cancel", "grind",
                             "normal_step", "slab_boost"})
        scenes.emplace_back(name, stepping_scene(name));
    return scenes;
}

// The screens the take-off search runs under in those scenes: every screen passing; the goal's arrivals before three
// run ticks screened out (so its N goes); its jump-now arrivals and walk-offs before two run ticks screened out, which
// ties corner_jump_cancel's 2-run walk-off onto the goal (1 tick) with its 1-run cancel (2 ticks); and the jump-now
// arrivals on pretend faces screened out, so a pretend face's run-up blip is bounded by the cap.
std::vector<std::pair<const char*, Screen>> takeoff_screens() {
    const Screen tie = [](const Program& p) {
        const test::Counts c = local_counts(p);
        return support(p) == "goal" && (c.J ? c.R == 0 : c.R < 3) ? json(R"({"reason": "no_program"})")
                                                                  : Value{nullptr};
    };
    const Screen pretend_later = [](const Program& p) {
        const test::Counts c = local_counts(p);
        return grounded_end(p) && !p.terminal_support && c.J && !c.R ? json(R"({"reason": "no_program"})")
                                                                     : Value{nullptr};
    };
    return {{"every screen passing", Screen{}}, {"late", late(3)}, {"tie", tie}, {"pretend later", pretend_later}};
}

// The expansion's queued jump-now landings from `root`, each with its child's node, as the frontier passes them to
// the take-off search.
std::vector<ExpansionLanding> jump_now_landings(const NodeSearch& search, const Program& root) {
    const double x = search.frame.scene.initial.position[0], z = search.frame.scene.initial.position[2];
    std::vector<ExpansionLanding> landings;
    for (const MovementType kind : search.frame.types)
        for (const ProposalRecord& r :
             expand_type(search, root, kind, {x, x, z, z}, true, {}, [] {}))
            if (r.outcome == ProposalOutcome::queued)
                for (ExpansionLanding l : r.ordinary.value().landings) {
                    l.node = r.child->notes.decision_node.value_or(std::optional<std::string>{});
                    landings.push_back(l);
                }
    return landings;
}

// Each face's N: its fastest queued jump-now landing.
std::map<EntryKey, std::int64_t> faces_N(const std::vector<ExpansionLanding>& landings) {
    std::map<EntryKey, std::int64_t> N;
    for (const ExpansionLanding& l : landings) N[l.face] = N.count(l.face) ? std::min(N[l.face], l.ticks) : l.ticks;
    return N;
}

// A reference transfer: its total ticks after the decision, its program key and its run count.
using ReferenceTransfers = std::map<EntryKey, std::vector<std::tuple<std::int64_t, std::string, std::int64_t>>>;

// The transfers from `root`, by landing face, rebuilt from full generation: the bases are the start and its plain run
// ticks (run_tick) up to the cap, each history once; a transfer is any other move from a base onto another face (a
// pretend face its own) with run ticks its start allows (a jump 1 to the cap, a walk-off or a walking step-up of at
// most 0.42 0 to one less, a higher one 0 or 1), a walk-off only onto a face a jump-now proposal lands on, that
// `screen` passes.
ReferenceTransfers reference_transfers(FrontierRun& run, const NodeSearch& search, const Program& root,
                                       const Screen& screen) {
    const EntryKey own = landing_key(run, root).value();
    const std::int64_t cap = max_takeoff_run_ticks();
    std::set<EntryKey> jumped;
    for (const auto& [choice, child] : appended(run, search, root, root))
        if (choice.profile.jump.at(0) && grounded_end(child))
            if (const std::optional<EntryKey> face = landing_key(run, child)) jumped.insert(*face);
    ReferenceTransfers transfers;
    std::vector<Program> level{root};
    std::set<std::string> bases{program_key(root)};
    for (std::int64_t k = 0; k <= cap && !level.empty(); ++k) {
        std::vector<Program> next;
        for (const Program& base : level)
            for (const auto& [choice, child] : appended(run, search, base, root)) {
                if (run_tick(base, choice, child)) {
                    if (bases.insert(program_key(child)).second) next.push_back(child);
                    continue;
                }
                const std::optional<EntryKey> face = grounded_end(child) ? landing_key(run, child) : std::nullopt;
                if (!face || *face == own) continue;
                const bool jumps = choice.profile.jump.at(0);
                double rise = 0;  // a walking step-up's
                for (const CaseEvent& e : choice.profile.case_events)
                    if (!jumps && e.movement_case == MovementCase::normal_step)
                        rise = e.plane - choice.profile.position.at(0);
                const bool steps = rise > 0;
                const bool runs_allowed = jumps ? k >= 1 : rise > f32(.42) ? k <= 1 : k <= cap - 1;
                if (!runs_allowed || (!jumps && !steps && !jumped.count(*face))) continue;
                Program named = child;  // an arrival names the goal, as the search composes it
                const Face& goal = run.gate.geometry().goal_face(run.gate.scene());
                if (goal_arrival(named, goal)) named.terminal_support = goal.name;
                if (screen && !is_null(screen(named))) continue;
                transfers[*face].emplace_back(duration(child) - duration(root), program_key(named), k);
            }
        level = std::move(next);
    }
    return transfers;
}

TEST(FasterTakeoffTests, EachFacesQueuedRunTransfersAreItsFewestTotalBelowItsOwnN) {
    // From each scene's start, against a reference rebuilt from the generators: the bases are the start and its plain
    // run ticks (run_tick) up to the cap, each history once; a transfer is any other move from a base onto another
    // face (a pretend face its own) with run ticks its start allows (a jump 1 to the cap, a walk-off 0 to one less, a
    // walking step-up 0 or 1), a walk-off only onto a face a jump-now proposal lands on. Each face's N is its fastest
    // queued jump-now landing (the expansion's). The take-off search queues, per face, exactly the transfers at that
    // face's fewest total below its N (any total without one), ties included, and nothing onto the start face.
    const std::vector<std::pair<std::string, Scene>> scenes = takeoff_scenes();
    const std::function<void()> no_budget = [] {};
    std::size_t faces_with_transfers = 0, without_N = 0, tied_counts = 0;
    std::size_t onto_pretend = 0;
    const auto check = [&](const Scene& scene, const Screen& screen) {
        FrontierRun run(scene);
        if (screen) run.screen = [&screen](Program& p) { return screen(p); };
        const NodeSearch search = run.node_search();
        const Program root = start_on(run);
        const EntryKey own = landing_key(run, root).value();
        const double x = scene.initial.position[0], z = scene.initial.position[2];
        // Each face's N: the expansion's queued jump-now landings.
        const std::vector<ExpansionLanding> landings = jump_now_landings(search, root);
        const std::map<EntryKey, std::int64_t> N = faces_N(landings);
        const ReferenceTransfers transfers = reference_transfers(run, search, root, screen);
        std::map<EntryKey, std::set<std::string>> expected;
        for (const auto& [face, found] : transfers) {
            std::optional<std::int64_t> fewest;
            for (const auto& [total, key_text, k] : found)
                if ((!N.count(face) || total < N.at(face)) && (!fewest || total < *fewest)) fewest = total;
            if (!fewest) continue;
            std::set<std::int64_t> counts;  // the run counts tied at the fewest total
            for (const auto& [total, key_text, k] : found)
                if (total == *fewest) {
                    expected[face].insert(key_text);
                    counts.insert(k);
                }
            if (!N.count(face)) ++without_N;
            if (counts.size() > 1) ++tied_counts;
            if (face.kind == EntryKind::pretend_face) ++onto_pretend;
        }
        faces_with_transfers += expected.size();
        // The take-off search's queued transfers, by face.
        const FasterTakeoffs out = faster_takeoffs(search, root, landings, {x, x, z, z}, {}, no_budget);
        std::map<EntryKey, std::set<std::string>> queued;
        for (const FasterTakeoffs::Queued& q : out.queued) {
            const std::optional<EntryKey> face = landing_key(run, q.child);
            ASSERT_TRUE(face.has_value());
            EXPECT_NE(own, *face);
            queued[*face].insert(q.identity);
        }
        EXPECT_EQ(expected.size(), queued.size());
        for (const auto& [face, keys] : expected) {
            SCOPED_TRACE(as_text(codec::encode(face)));
            EXPECT_EQ(keys, queued[face]);
        }
    };
    for (const auto& [name, scene] : scenes)
        for (const auto& [screen_name, screen] : takeoff_screens()) {
            SCOPED_TRACE(name + ", " + screen_name);
            check(scene, screen);
        }
    EXPECT_GT(faces_with_transfers, 0u);
    EXPECT_GT(without_N, 0u);
    EXPECT_GT(tied_counts, 0u);
    EXPECT_GT(onto_pretend, 0u);
}

// ---- landings compared by where they can land (solved_landing, beaten_by), with real solves

// `program` with the end its own solve found, going as far as it can along +x, one free tick past its end included.
Program solved_along_x(const Scene& scene, const Program& program) {
    Objective ahead = direction_objective(1., 0.);
    ahead.coast = 1.;
    return test::node_solve(scene, program, ahead).evaluation.program;
}

// `like`, a slower program, as if solved to end at `point` with `speed`.
Program ending(Program like, std::array<double, 2> point, std::array<double, 2> speed) {
    like.notes.decision_node = std::optional<std::string>{"slower"};
    like.notes.decision_point = std::vector<double>{point[0], point[1]};
    like.notes.decision_velocity = std::vector<double>{speed[0], speed[1]};
    like.notes.decision_point_tick = like.profile.duration;
    return like;
}

// A hop on start in 12 ticks, solved, and one after 2 run ticks, beside a guide straight along +x.
struct TwoHops {
    Scene scene = test::flat_scene();
    FrontierRun run{scene};
    Program faster, slower;
    std::array<double, 2> at{}, speed{};  // the faster one's end

    TwoHops() {
        GuidePlan guides;
        guides.anchors = {"start", "goal"};
        guides.points = {GuidePoint{.5, 1., .5}, GuidePoint{20., 1., .5}};
        guides.sets = {{point_box(guides.points[0])}, {NumBox{20., 1., -50., 20., 1., 50.}}};
        run.guides = guides;
        faster = solved_along_x(scene, test::generated(scene, {{true, "start"}}));
        slower = test::generated(scene, {{false, "start"}, {false, "start"}, {true, "start"}});
        const SearchNotes& n = faster.notes;
        at = {n.decision_point->at(0), n.decision_point->at(1)};
        speed = {n.decision_velocity->at(0), n.decision_velocity->at(1)};
        run.landings = {solved_landing(run.node_search(), faster).value()};
    }
    bool beaten(const Program& by) {
        const NodeSearch search = run.node_search();
        const std::optional<SolvedLanding> landing = solved_landing(search, by);
        return landing && beaten_by(search, *landing);
    }
};

TEST(BeatenLandingTests, AFasterLandingBeatsOneWhoseEndItsPathReaches) {
    REQUIRE_WORKER();
    TwoHops t;
    const auto [x, z] = t.at;
    const auto [vx, vz] = t.speed;
    ASSERT_LT(duration(t.faster), duration(t.slower));
    // Its own end is one its path reaches.
    EXPECT_TRUE(t.beaten(ending(t.slower, {x, z}, {vx, vz})));
    EXPECT_TRUE(t.beaten(ending(t.slower, {x, z}, {vx - .05, vz})));
    // Its solve found the most position plus speed there is, so nothing further on, or as far and faster, is reached.
    EXPECT_FALSE(t.beaten(ending(t.slower, {x + .05, z}, {vx, vz})));
    EXPECT_FALSE(t.beaten(ending(t.slower, {x, z}, {vx + .05, vz})));
    // Nor is more speed sideways than it can have beside that much along.
    EXPECT_FALSE(t.beaten(ending(t.slower, {x, z}, {vx, vz + .5})));
    EXPECT_FALSE(t.beaten(ending(t.slower, {x, z}, {vx, vz - .5})));
    // Nor a spot off its landing rectangle.
    EXPECT_FALSE(t.beaten(ending(t.slower, {x, 40.}, {0., 0.})));
}

TEST(BeatenLandingTests, AFasterLandingStaysInItsOwnPlaces) {
    REQUIRE_WORKER();
    TwoHops t;
    const auto [x, z] = t.at;
    const Program same = ending(t.slower, t.at, t.speed);
    const Region here{x - .1, z - .1, x + .1, z + .1}, away{x - 2., z - .1, x - 1., z + .1};
    Program& faster = *t.run.landings[0].program;
    faster.own_places = {{duration(faster), {away}}};
    EXPECT_FALSE(t.beaten(same));
    faster.own_places = {{duration(faster), {away, here}}};
    EXPECT_TRUE(t.beaten(same));
}

TEST(BeatenLandingTests, OnlyLandingsOnOneFaceWithFewerTicksAreCompared) {
    TwoHops t;
    std::size_t asked = 0;
    t.run.lands = [&](const Program&, const Program&) { return ++asked > 0; };
    const Program same = ending(t.slower, t.at, t.speed);
    EXPECT_TRUE(t.beaten(same));
    asked = 0;
    SolvedLanding& faster = t.run.landings[0];
    const SolvedLanding kept = faster;
    faster.face = EntryKey{EntryKind::pretend_face, "start", 1.2};  // over start is not on it
    EXPECT_FALSE(t.beaten(same));
    faster = kept;
    faster.reached = 1;
    EXPECT_FALSE(t.beaten(same));
    faster = kept;
    faster.program = std::make_shared<Program>(same);  // as many ticks
    EXPECT_FALSE(t.beaten(same));
    faster = kept;
    // Programs that are not compared at all.
    const NodeSearch search = t.run.node_search();
    const auto not_compared = [&](const std::function<void(Program&)>& change) {
        Program p = same;
        change(p);
        return !solved_landing(search, p) && !t.beaten(p);
    };
    EXPECT_TRUE(not_compared([](Program& p) { p.notes.aims_past_turn = true; }));
    EXPECT_TRUE(not_compared([](Program& p) { p.notes.decision_point_tick = 0; }));  // unsolved: its parent's point
    EXPECT_TRUE(not_compared([](Program& p) { p.notes.takeoff_search.emplace(); }));
    EXPECT_TRUE(not_compared([](Program& p) { p.terminal_support.reset(); }));  // on no face
    EXPECT_FALSE(not_compared([](Program& p) { p.notes.aims_past_turn = false; }));
    const Program start = annotated(start_on(t.run), t.scene, false);
    EXPECT_TRUE(solved(start));
    EXPECT_FALSE(solved_landing(search, start));
    EXPECT_EQ(0u, asked);
}

TEST(BeatenLandingTests, APretendFaceIsItsOwnFaceAtItsHeight) {
    for (const char* name : {"blip_up", "corner_blip", "corner_blip_up"}) {
        SCOPED_TRACE(name);
        Scene scene;
        Program p = test::stepping_program(name, scene);
        p.notes.decision_point_tick = duration(p);
        FrontierRun run(scene);
        run.guide_points = {GuidePoint{0., 0., 0.}, GuidePoint{30., 0., 0.}};
        const std::optional<Launch> launch = run.anchors.takeoff_launch(p);
        ASSERT_TRUE(launch && !launch->supported);
        EXPECT_EQ((EntryKey{EntryKind::pretend_face, launch->face, launch->feet}),
                  solved_landing(run.node_search(), p).value().face);
    }
}

TEST(BeatenLandingTests, AnArrivalOnTheGroupsEndCountsAsReachingIt) {
    // The frame searches up to its group's end; a landing on that face from the next frame reached as many anchors.
    TwoHops t;
    NodeSearch search = t.run.node_search();
    search.frame.anchors = {"goal"};
    search.frame.guide_plan.points.push_back(GuidePoint{30., 1., .5});
    Program arrival = test::generated(t.scene, {{true, "goal"}});
    arrival.notes.decision_point_tick = duration(arrival);
    ASSERT_EQ(0, search.frame.group_end);
    EXPECT_EQ(1, solved_landing(search, arrival).value().reached);
}

TEST(BeatenLandingTests, TheLaterReal11LandingOnB2IsNotBeaten) {
    // Onto b2: a jump at tick 8 lands at 17. A hop, then a jump at 12, lands at 21, further along toward b3 and faster:
    // the best route uses it.
    REQUIRE_WORKER();
    const auto [scene, policy, task] = test::real11_anchors();
    FrontierRun run(scene);
    run.guides = build_guides(scene, task, policy);
    NodeSearch search = run.node_search();
    search.frame.anchors = policy.anchors;
    std::vector<test::GeneratedMove> early(8, {false, "b1"});
    early.push_back({true, "b2", 9});
    const std::vector<test::GeneratedMove> late{{true, "b1", 12}, {true, "b2", 9}};
    std::vector<SolvedLanding> both;
    for (const std::vector<test::GeneratedMove>& moves : {early, late}) {
        const Program p = test::generated(scene, moves);
        Program at = p;
        at.notes.decision_point = std::vector<double>{scene.initial.position[0], scene.initial.position[2]};
        const auto [prepared, analysis] = run.gate.analyzed(std::make_shared<const Program>(at));
        const ProgramAim aim = run.anchors.program_aim(at, *run.guides, policy.anchors, prepared->result.route,
                                                       &analysis->envelopes);
        EXPECT_FALSE(aim.past_turn);
        both.push_back(solved_landing(search, test::node_solve(scene, p, aim.objective).evaluation.program).value());
    }
    ASSERT_EQ(17, duration(*both[0].program));
    ASSERT_EQ(21, duration(*both[1].program));
    ASSERT_TRUE(both[0].face == both[1].face);
    ASSERT_EQ(both[0].reached, both[1].reached);
    run.landings = {both[0]};
    EXPECT_FALSE(beaten_by(search, both[1]));
}

// A take-off reserve as hold_takeoffs holds it: a copy of the program `expanded` whose take-off search reserved it,
// named by `key`.
Program held_takeoff(const Program& expanded, const HeldTakeoff& reserve, const std::string& key) {
    Program held = expanded;
    held.notes.needs_node_solve.reset();
    held.notes.takeoff_search = reserve.search;
    held.notes.decision_node = std::optional<std::string>{key};
    held.notes.decision_parent = reserve.search.node;
    return held;
}

TEST(FasterTakeoffTests, AReservedTotalWaitsOnlyForJumpNowLandingsNoSlowerThanIt) {
    // Onto the slab, "one run tick, then step" and the slab boost both take 2 ticks. When the boost fails, the step is
    // tried, whatever became of the slower landings on the slab.
    const Scene s = stepup2();
    FrontierRun run(s);
    const NodeSearch search = run.node_search();
    const Program root = start_on(run);
    const double x = s.initial.position[0], z = s.initial.position[2];
    const EntryKey slab{EntryKind::face, "slab", std::nullopt};
    const std::vector<ExpansionLanding> landings{{2, slab, "boost"}, {3, slab, "blip"}, {12, slab, "jump"}};
    // The reserve onto the slab a search leaves, as its total and the jump-now landings it waits on.
    const auto reserved = [&](const Program& program, const std::optional<std::vector<ExpansionLanding>>& now) {
        const FasterTakeoffs out = faster_takeoffs(search, program, now, {x, x, z, z}, {}, [] {});
        std::optional<std::pair<std::int64_t, std::vector<std::string>>> found;
        for (const HeldTakeoff& r : out.reserves) {
            if (r.search.key != slab) continue;
            EXPECT_FALSE(found);
            found.emplace(r.search.start.value(), std::vector<std::string>{});
            for (const std::optional<std::string>& node : r.watch)
                for (const char* name : {"boost", "blip", "jump"})
                    if (node == std::optional<std::string>(name)) found->second.push_back(name);
        }
        return found.value();
    };
    const auto first = reserved(root, landings);
    ASSERT_EQ(2, first.first);
    EXPECT_EQ((std::vector<std::string>{"boost"}), first.second);
    // The search after it, for total 2, keeps its transfers and reserves total 3, which waits for the blip as well.
    HeldTakeoff two;
    two.search.key = slab;
    two.search.landings = landings;
    two.search.start = 2;
    two.search.landing_limit = 2;
    two.search.round = 1;
    const auto next = reserved(held_takeoff(root, two, "two"), std::nullopt);
    ASSERT_EQ(3, next.first);
    EXPECT_EQ((std::vector<std::string>{"boost", "blip"}), next.second);
}

TEST(FasterTakeoffTests, ARestoredReserveQueuesItsFacesNextFewestTotal) {
    // Each reserve, restored round by round as hold_takeoffs holds it, makes its moves again from its decision and
    // queues, onto its face alone, exactly the reference's transfers at that face's fewest total from the reserve's
    // start, below the face's N while the start is, ties included.
    const std::function<void()> no_budget = [] {};
    std::size_t restores = 0, queued_some = 0, past_N = 0;
    for (const auto& [name, scene] : takeoff_scenes())
        for (const auto& [screen_name, screen] : takeoff_screens()) {
            SCOPED_TRACE(name + ", " + screen_name);
            FrontierRun run(scene);
            if (screen) run.screen = [&screen = screen](Program& p) { return screen(p); };
            const NodeSearch search = run.node_search();
            const Program root = start_on(run);
            const double x = scene.initial.position[0], z = scene.initial.position[2];
            const std::vector<ExpansionLanding> landings = jump_now_landings(search, root);
            const std::map<EntryKey, std::int64_t> N = faces_N(landings);
            const ReferenceTransfers transfers = reference_transfers(run, search, root, screen);
            const FasterTakeoffs first = faster_takeoffs(search, root, landings, {x, x, z, z}, {}, no_budget);
            std::vector<std::pair<Program, HeldTakeoff>> held;  // each reserve with the program that reserved it
            for (const HeldTakeoff& r : first.reserves) held.emplace_back(root, r);
            while (!held.empty()) {
                const auto [expanded, reserve] = held.back();
                held.pop_back();
                const Program kept = held_takeoff(expanded, reserve, "reserve " + std::to_string(restores++));
                const FasterTakeoffs out =
                    faster_takeoffs(search, kept, std::nullopt, {x, x, z, z}, {}, no_budget);
                const EntryKey face = reserve.search.key.value();
                const std::int64_t start = reserve.search.start.value();
                const bool bounded = N.count(face) && start < N.at(face);
                if (!bounded && N.count(face)) ++past_N;
                std::optional<std::int64_t> fewest;
                const auto onto = transfers.find(face);
                if (onto != transfers.end())
                    for (const auto& [total, key_text, k] : onto->second)
                        if (total >= start && (!bounded || total < N.at(face)) && (!fewest || total < *fewest))
                            fewest = total;
                std::set<std::string> expected, queued;
                if (fewest)
                    for (const auto& [total, key_text, k] : onto->second)
                        if (total == *fewest) expected.insert(key_text);
                for (const FasterTakeoffs::Queued& q : out.queued) {
                    EXPECT_EQ(face, landing_key(run, q.child));
                    queued.insert(q.identity);
                }
                SCOPED_TRACE(canonical_json(codec::encode(reserve.search)));
                EXPECT_EQ(expected, queued);
                if (!queued.empty()) ++queued_some;
                for (const HeldTakeoff& r : out.reserves) held.emplace_back(kept, r);
            }
        }
    EXPECT_GT(restores, 0u);
    EXPECT_GT(queued_some, 0u);
    EXPECT_GT(past_N, 0u);
}

TEST(FasterTakeoffTests, AskingForOneTransferMakesExactlyItsPartOfFullGeneration) {
    // From each scene's start and its run ticks: asked for one take-off entry (how it leaves, its landing face, its
    // airtime), generation makes exactly the moves of full generation that leave that way and land on that face after
    // that airtime, in their order; asked for the run tick alone, exactly full generation's plain runs. Every move
    // but a plain run or one back onto the start face belongs to some entry.
    const auto leaves_by = [](const MovementChoice& choice) {
        if (choice.profile.jump.at(0)) return StartClass::jumping;
        for (const CaseEvent& e : choice.profile.case_events)
            if (e.input == 0 && e.movement_case == MovementCase::normal_step)
                return step_class(e.plane - choice.profile.position.at(0));
        return StartClass::walk_off;
    };
    const auto keys = [](const std::vector<std::pair<MovementChoice, Program>>& moves) {
        std::vector<std::string> out;
        for (const auto& [choice, child] : moves) out.push_back(program_key(child));
        return out;
    };
    std::size_t entries = 0;
    for (const auto& [name, scene] : takeoff_scenes()) {
        SCOPED_TRACE(name);
        FrontierRun run(scene);
        const NodeSearch search = run.node_search();
        const Program root = start_on(run);
        const EntryKey own = landing_key(run, root).value();
        std::vector<Program> bases{root};
        for (const auto& [choice, child] : appended(run, search, root, root))
            if (run_tick(root, choice, child)) bases.push_back(child);
        ASSERT_GT(bases.size(), 1u);
        for (const Program& base : bases) {
            SCOPED_TRACE(program_key(base));
            const std::vector<std::pair<MovementChoice, Program>> full = appended(run, search, base, root);
            std::vector<std::pair<MovementChoice, Program>> runs;
            for (const auto& move : full)
                if (run_tick(base, move.first, move.second)) runs.push_back(move);
            EXPECT_EQ(keys(runs), keys(appended(run, search, base, root, [](GenerationContext& c) {
                          c.wanted_fn = [](StartClass, const Launch&, std::int64_t) { return false; };
                      })));
            std::vector<bool> owned(full.size(), false);
            for (std::size_t i = 0; i < full.size(); ++i)
                owned[i] = run_tick(base, full[i].first, full[i].second) || landing_key(run, full[i].second) == own;
            for (const TakeoffEntry& entry :
                 faster_takeoff_entries(run.gate, run.anchors.takeoff_launch(base), search.frame.types)) {
                std::vector<std::pair<MovementChoice, Program>> expected;
                for (std::size_t i = 0; i < full.size(); ++i) {
                    const auto& [choice, child] = full[i];
                    if (run_tick(base, choice, child) || leaves_by(choice) != entry.start ||
                        face_key(run.anchors.takeoff_launch(child).value()) != entry.key ||  // the table's own key
                        duration(child) - duration(base) != entry.airtime)
                        continue;
                    expected.push_back(full[i]);
                    owned[i] = true;
                }
                EXPECT_EQ(keys(expected), keys(appended(run, search, base, root, [&](GenerationContext& c) {
                              c.wanted_fn = [&](StartClass leaves, const Launch& target, std::int64_t airtime) {
                                  return leaves == entry.start && face_key(target) == entry.key &&
                                         airtime == entry.airtime;
                              };
                              c.run_tick_wanted = false;
                          })))
                    << canonical_json(codec::encode(entry.key));
                ++entries;
            }
            for (std::size_t i = 0; i < full.size(); ++i)
                EXPECT_TRUE(owned[i]) << "no entry makes " << program_key(full[i].second);
        }
    }
    EXPECT_GT(entries, 0u);
}

// `base` after `runs` more plain run ticks, each the first in generation order.
Program after_runs(FrontierRun& run, const NodeSearch& search, Program base, const Program& decision, int runs) {
    for (int i = 0; i < runs; ++i) {
        std::optional<Program> next;
        for (const auto& [choice, child] : appended(run, search, base, decision))
            if (!next && run_tick(base, choice, child)) next = child;
        EXPECT_TRUE(next) << "no plain run after " << i;
        if (!next) return base;
        base = *next;
    }
    return base;
}

std::string side_text(const MovementChoice* choice) {  // a choice's side tag, "" without one
    if (!choice || !choice->side_variant) return "";
    return choice->side_variant->key + (choice->side_variant->forward ? "+" : "-");
}

using MoveId = std::tuple<std::string, std::string, std::string>;  // last visit, key, side tag

std::set<MoveId> move_ids(const std::vector<CompletedMove>& moves) {
    std::set<MoveId> out;
    for (const CompletedMove& m : moves) out.emplace(m.last_visited_face, program_key(m.program), side_text(&m.first));
    return out;
}

std::set<MoveId> move_ids(FrontierRun& run, const std::vector<ReferenceMove>& moves) {
    std::set<MoveId> out;
    for (const ReferenceMove& m : moves)
        out.emplace(run.anchors.launch(m.program).value().second, program_key(m.program), side_text(&m.first));
    return out;
}

std::vector<std::string> move_keys(const std::vector<CompletedMove>& moves) {  // in order
    std::vector<std::string> out;
    for (const CompletedMove& m : moves) out.push_back(program_key(m.program));
    return out;
}

bool has_key(const std::vector<std::string>& keys, const std::string& k) {
    return std::find(keys.begin(), keys.end(), k) != keys.end();
}

const std::function<void()> kNoBudget = [] {};

// complete_moves from `base`, checked against the reference: the same (last visit, key, side tags) set, no key twice
// and the same order in a second call.
std::vector<CompletedMove> checked_moves(FrontierRun& run, const NodeSearch& search, const Program& base,
                                         const Program& decision) {
    const std::vector<CompletedMove> moves = complete_moves(search, base, decision, kNoBudget);
    const std::vector<std::string> keys = move_keys(moves);
    EXPECT_EQ(keys.size(), std::set<std::string>(keys.begin(), keys.end()).size());
    EXPECT_EQ(keys, move_keys(complete_moves(search, base, decision, kNoBudget)));
    EXPECT_EQ(move_ids(run, reference_moves(run, search, base, decision)), move_ids(moves));
    return moves;
}

bool hits_ceiling(const MovementChoice& choice) {
    const auto& events = choice.profile.contact_events;
    return std::any_of(events.begin(), events.end(), [](const ContactEvent& e) { return e.role == ContactRole::ceiling; });
}

void expect_same_side(const std::optional<SideVariant>& expected, const std::optional<SideVariant>& actual) {
    ASSERT_EQ(expected.has_value(), actual.has_value());
    if (!expected) return;
    EXPECT_EQ(expected->key, actual->key);
    EXPECT_EQ(expected->forward, actual->forward);
    ASSERT_EQ(expected->crossings.size(), actual->crossings.size());
    for (std::size_t i = 0; i < expected->crossings.size(); ++i) {
        const SideCrossing &e = expected->crossings[i], &a = actual->crossings[i];
        EXPECT_TRUE(e.row == a.row);
        EXPECT_EQ(e.movement_case, a.movement_case);
        EXPECT_EQ(e.face, a.face);
        EXPECT_EQ(e.side, a.side);
    }
}

TEST(CompleteMoveTests, DirectMovesAreHopsJumpsStepsAndBoostsButNotARunTick) {
    FrontierRun run(stepup2());
    const NodeSearch search = run.node_search();
    const Program root = start_on(run);
    const std::string start = root.terminal_support.value();
    const std::vector<CompletedMove> moves = checked_moves(run, search, root, root);
    const CompletedMove *hop = nullptr, *step = nullptr, *boost = nullptr;
    for (const CompletedMove& m : moves) {
        // Every input through the landing counts once: the choice's own inputs, no extra tick.
        EXPECT_EQ(m.first.profile.duration, duration(m.program) - duration(root));
        EXPECT_FALSE(support(m.program) == start && duration(m.program) == 1 && !any_jump(m.program))
            << "a run tick on start";
        if (support(m.program) == start && any_jump(m.program) && m.program.profile.case_events.empty()) hop = &m;
        if (has_case(m.first.profile, MovementCase::normal_step) && !any_jump(m.program) && duration(m.program) == 1)
            step = &m;
        if (has_case(m.first.profile, MovementCase::slab_boost) && duration(m.program) == 2) boost = &m;
    }
    ASSERT_TRUE(hop);
    ASSERT_TRUE(step);
    ASSERT_TRUE(boost);
    const std::string slab = step->first.profile.case_events.at(0).face.value();
    EXPECT_NE(start, slab);
    for (const CompletedMove* m : {hop, step, boost}) EXPECT_TRUE(grounded_end(m->program));
    EXPECT_EQ(slab, support(step->program));
    EXPECT_EQ(slab, support(boost->program));
    EXPECT_TRUE(std::any_of(moves.begin(), moves.end(), [&](const CompletedMove& m) {
        return support(m.program) == slab && any_jump(m.program) && m.program.profile.case_events.empty();
    })) << "no ordinary jump onto the slab";

    NodeSearch normal = search;  // stepping off: its cases go, the hop stays
    normal.frame.types = {MovementType::normal};
    const std::vector<CompletedMove> plain = checked_moves(run, normal, root, root);
    EXPECT_TRUE(has_key(move_keys(plain), program_key(hop->program)));
    for (const CompletedMove& m : plain) EXPECT_TRUE(m.program.profile.case_events.empty());
}

TEST(CompleteMoveTests, AOneInputCrossingOntoAnotherFaceIsAMoveNotARun) {
    // After plain runs on start, goal (at start's height) is one grounded input away: like a run tick, the crossing
    // stands at offset 0 with no jump or case, but on goal, so it ends the transfer there.
    for (const auto& fixture : {std::make_pair("grind", 1), std::make_pair("corner_jump_cancel", 2)}) {
        SCOPED_TRACE(fixture.first);
        const int runs = fixture.second;
        FrontierRun run(stepping_scene(fixture.first));
        const NodeSearch search = run.node_search();
        const Program root = start_on(run);
        const Program base = after_runs(run, search, root, root, runs);
        ASSERT_EQ(runs, duration(base));
        const std::vector<CompletedMove> moves = checked_moves(run, search, base, root);
        const auto crossing = std::find_if(moves.begin(), moves.end(), [&](const CompletedMove& m) {
            return support(m.program) == "goal" && duration(m.program) == runs + 1 && !any_jump(m.program);
        });
        ASSERT_NE(moves.end(), crossing) << "no one-input crossing onto goal";
        const auto& events = crossing->first.profile.contact_events;
        ASSERT_EQ(1u, events.size());
        EXPECT_EQ(0, events[0].offset);
        EXPECT_EQ(std::optional<std::string>("goal"), events[0].face);
        // Standing on start is the run, never a move.
        const Program next = after_runs(run, search, base, root, 1);
        EXPECT_FALSE(has_key(move_keys(moves), program_key(next)));
    }
}

TEST(CompleteMoveTests, TheSearchLinksAOneInputCrossingAsADecisionNodeAndARunTickAsNone) {
    // Expanding the grind fixture's start after one run: the crossing onto goal is a walk-off, a decision node like any
    // landing; the next run tick on start is prepended to a later move.
    FrontierRun run(stepping_scene("grind"));
    const NodeSearch search = run.node_search();
    const Program root = start_on(run);
    Program base = after_runs(run, search, root, root, 1);
    base.notes = root.notes;  // the decision's annotations
    const double x = run.scene.initial.position[0], z = run.scene.initial.position[2];
    const std::vector<ProposalRecord> proposals =
        expand_type(search, base, MovementType::normal, {x, x, z, z}, false, {}, kNoBudget);
    const ProposalRecord *crossing = nullptr, *next_run = nullptr;
    for (const ProposalRecord& r : proposals) {
        if (!r.child || duration(*r.child) != 2 || any_jump(*r.child)) continue;
        if (support(*r.child) == "goal") crossing = &r;
        if (support(*r.child) == "start") next_run = &r;
    }
    ASSERT_TRUE(crossing);
    ASSERT_TRUE(next_run);
    EXPECT_TRUE(crossing->meaningful);
    EXPECT_EQ(1, crossing->child->notes.decision_depth);
    // The record's key is the linked child's: linking sets only search notes, which the key leaves out.
    EXPECT_EQ(program_key(*crossing->child), crossing->identity);
    EXPECT_EQ(node_identity(crossing->identity, search.frame.policy_context), crossing->child->notes.decision_node);
    EXPECT_FALSE(next_run->meaningful);
    EXPECT_EQ(0, next_run->child->notes.decision_depth);
}

TEST(CompleteMoveTests, AFlightLandsEverywhereItsStartCan) {
    // A ceiling hit, grind or corner jump cancel is one whole move from the take-off to its landing: its moves land on
    // every face its start can.
    {
        SCOPED_TRACE("ceil35 lid 4.3 ledge 2.4");
        FrontierRun run(ceil35(4.3, 2.4));
        const NodeSearch search = run.node_search();
        const Program root = start_on(run);
        std::set<std::string> landings;  // the ceiling hits' landings' supports
        for (const CompletedMove& m : checked_moves(run, search, root, root))
            if (hits_ceiling(m.first)) {
                EXPECT_TRUE(grounded_end(m.program));
                landings.insert(support(m.program));
            }
        EXPECT_TRUE(landings.count(root.terminal_support.value()) && landings.count("ledge"))
            << "the ceiling hit lands on start or ledge only";
    }
    for (const auto& [name, kind] : {std::make_pair("grind", MovementCase::grind),
                                     std::make_pair("corner_jump_cancel", MovementCase::corner_jump_cancel)}) {
        SCOPED_TRACE(name);
        FrontierRun run(stepping_scene(name));
        const NodeSearch search = run.node_search();
        const Program root = start_on(run);
        std::set<std::string> completed;  // the case's whole moves
        for (const CompletedMove& m : checked_moves(run, search, root, root))
            if (has_case(m.first.profile, kind)) {
                EXPECT_TRUE(grounded_end(m.program));
                completed.insert(program_key(m.program));
            }
        std::set<std::string> direct;  // the case's whole moves, generated directly
        for (const auto& [choice, child] : appended(run, search, root, root))
            if (has_case(choice.profile, kind)) {
                EXPECT_TRUE(grounded_end(child));
                direct.insert(program_key(child));
            }
        EXPECT_FALSE(direct.empty());
        EXPECT_EQ(direct, completed);
    }
    // A corner jump cancel's whole moves with two blips onto the same face at the same tick by different rows: both
    // stay.
    FrontierRun run(stepping_scene("corner_jump_cancel"));
    const NodeSearch search = run.node_search();
    const Program root = start_on(run);
    std::map<std::pair<std::string, std::int64_t>, std::set<std::string>> blips;  // face, ticks
    for (const ReferenceMove& m : reference_moves(run, search, root, root))
        if (has_case(m.first.profile, MovementCase::corner_jump_cancel) &&
            has_case(m.first.profile, MovementCase::blip))
            blips[{support(m.program), duration(m.program)}].insert(program_key(m.program));
    const auto twin = std::find_if(blips.begin(), blips.end(), [](const auto& b) { return b.second.size() >= 2; });
    ASSERT_NE(blips.end(), twin) << "no two blips after one corner jump cancel";
    const std::vector<std::string> keys = move_keys(complete_moves(search, root, root, kNoBudget));
    for (const std::string& k : twin->second) EXPECT_TRUE(has_key(keys, k));
}

TEST(CompleteMoveTests, EachSteppingCaseEndsGroundedWithItsSupportAndLastVisit) {
    // Step, slab boost and blip end on the upper face; blip-up over it without a support; a corner blip or blip-up past
    // the corner without one, its lower face last visited; a grind or corner jump cancel lands after its flight.
    for (const std::string name : {"blip", "blip_up", "corner_blip", "corner_blip_up", "corner_jump_cancel", "grind",
                                   "normal_step", "slab_boost"}) {
        SCOPED_TRACE(name);
        const MovementCase kind =
            codec::from_value<MovementCase>(key(test::stepping_fixture(name), "case"), "case");
        FrontierRun run(stepping_scene(name));
        const NodeSearch search = run.node_search();
        const Program root = start_on(run);
        const std::vector<CompletedMove> moves = checked_moves(run, search, root, root);
        const std::vector<ReferenceMove> reference = reference_moves(run, search, root, root);
        const bool flight = kind == MovementCase::grind || kind == MovementCase::corner_jump_cancel;
        const bool unsupported = kind == MovementCase::blip_up || kind == MovementCase::corner_blip ||
                                 kind == MovementCase::corner_blip_up;
        const CompletedMove* handoff = nullptr;  // the first grounded end without a support, in reach
        std::set<std::string> landed;  // a flight's whole moves' supports
        std::size_t examples = 0;
        for (const CompletedMove& m : moves) {
            EXPECT_TRUE(grounded_end(m.program));
            if (flight) {
                if (!has_case(m.first.profile, kind)) continue;
                ++examples;
                landed.insert(support(m.program));
                if (m.program.terminal_support) EXPECT_EQ(*m.program.terminal_support, m.last_visited_face);
                continue;
            }
            const auto& cases = m.program.profile.case_events;
            if (cases.empty() || cases.back().movement_case != kind) continue;
            ++examples;
            const CaseEvent& e = cases.back();
            if (!unsupported) {
                EXPECT_EQ(e.face, m.program.terminal_support);
                EXPECT_EQ(e.face.value(), m.last_visited_face);
                continue;
            }
            EXPECT_FALSE(m.program.terminal_support);
            EXPECT_EQ(kind == MovementCase::blip_up ? e.face.value() : e.lower_face.value(), m.last_visited_face);
            // The same end as the direct generator's: height, vertical velocity and rows (its rectangles among them).
            const auto same = std::find_if(reference.begin(), reference.end(), [&](const ReferenceMove& r) {
                return program_key(r.program) == program_key(m.program);
            });
            ASSERT_NE(reference.end(), same);
            const Profile &a = same->program.profile, &b = m.program.profile;
            EXPECT_EQ(a.position.back(), b.position.back());
            EXPECT_EQ(a.velocity.back(), b.velocity.back());
            EXPECT_TRUE(a.position_constraints == b.position_constraints);
            EXPECT_TRUE(test::identical(codec::encode(a.case_events), codec::encode(b.case_events)));
            // Generation checks each state's rows alone, so a rectangle pair the screen's reach analysis rejects can be
            // built; nothing follows such an end.
            if (!handoff && test::in_reach(run.scene, m.program)) handoff = &m;
        }
        EXPECT_GT(examples, 0u);
        if (flight) EXPECT_GT(landed.size(), 1u);  // the start's whole moves land on more than one face
        if (!unsupported) continue;
        // The grounded end is a new decision: its next choices start from its boundary state, jumping or not, and its
        // moves are the reference's from there, a return to the last-visited face included.
        ASSERT_TRUE(handoff);
        const Program& next = handoff->program;
        const ScalarState state = boundary_state(next);
        EXPECT_TRUE(state.on_ground);
        bool jumps = false, runs = false;
        for (const auto& [choice, _] : appended(run, search, next, root)) {
            EXPECT_EQ(state.on_ground, choice.initial.on_ground);
            EXPECT_EQ(state.position, choice.initial.position);
            EXPECT_EQ(state.velocity, choice.initial.velocity);
            EXPECT_EQ(state.previous_horizontal_collision, choice.initial.previous_horizontal_collision);
            (choice.profile.jump.at(0) ? jumps : runs) = true;
        }
        EXPECT_TRUE(jumps);
        EXPECT_TRUE(runs);
        // A walk-off from there is a move of its own: no jump, and it lands on a face.
        const std::vector<CompletedMove> onward = checked_moves(run, search, next, root);
        EXPECT_TRUE(std::any_of(onward.begin(), onward.end(), [&](const CompletedMove& m) {
            const auto& jump = m.program.profile.jump;
            return std::none_of(jump.begin() + duration(next), jump.end(), [](bool j) { return j; }) &&
                   m.program.terminal_support && m.program.profile.case_events.size() == next.profile.case_events.size();
        })) << "no walk-off from the grounded end";
    }
}

TEST(CompleteMoveTests, GroundSteppingCasesReachTheirOwnFaceOnTheirSteppingTick) {
    // A ground stepping case moves at the height where its case stops the move: on its top for a normal step or slab
    // boost, the attempted jump's for a corner jump cancel. Its tick's phases have finite heights and still reach the
    // case's own face, on every completed move that holds the case.
    for (const std::string name : {"normal_step", "slab_boost", "corner_jump_cancel"}) {
        SCOPED_TRACE(name);
        const MovementCase kind = codec::from_value<MovementCase>(key(test::stepping_fixture(name), "case"), "case");
        FrontierRun run(stepping_scene(name));
        const NodeSearch search = run.node_search();
        const Program root = start_on(run);
        std::size_t examples = 0;
        for (const CompletedMove& m : complete_moves(search, root, root, kNoBudget)) {
            const auto& cases = m.program.profile.case_events;
            const auto event = std::find_if(cases.begin(), cases.end(), [&](const CaseEvent& e) {
                return e.movement_case == kind;
            });
            if (event == cases.end()) continue;
            ++examples;
            const auto program = std::make_shared<const Program>(m.program);
            EXPECT_TRUE(test::envelopes_reach(run.gate, *program, event->face.value(), event->input));
            const auto analysis = run.gate.analysis(program);
            ASSERT_TRUE(analysis);
            const PhaseBoxes& tick = analysis->envelopes.phases.at(event->input);
            for (const SpaceBox* phase : {&tick.y, &tick.x, &tick.z})
                EXPECT_TRUE(std::isfinite(phase->y[0]) && std::isfinite(phase->y[1]));
        }
        EXPECT_GT(examples, 0u);
    }
}

TEST(CompleteMoveTests, ARunOffAfterRunsCountsItsOwnInputs) {
    FrontierRun run(ceil35());
    const NodeSearch search = run.node_search();
    const Program root = start_on(run);
    const Program base = after_runs(run, search, root, root, 4);  // four plain run ticks on start
    ASSERT_EQ(4, duration(base));
    const std::vector<CompletedMove> moves = checked_moves(run, search, base, root);
    const auto run_off = std::find_if(moves.begin(), moves.end(), [](const CompletedMove& m) {
        return support(m.program) == "low" && !any_jump(m.program);
    });
    ASSERT_NE(moves.end(), run_off);
    const Program reference = append_choice(base, run_off->first).value();
    EXPECT_EQ(program_key(reference), program_key(run_off->program));
    EXPECT_EQ(duration(reference) - 4, duration(run_off->program) - duration(base));
    EXPECT_EQ(run_off->first.profile.duration, duration(run_off->program) - duration(base));
    for (std::size_t t = 0; t < 4; ++t) {  // the runs before it stay as they were
        EXPECT_EQ(base.profile.jump.at(t), run_off->program.profile.jump.at(t));
        EXPECT_EQ(base.profile.grounded.at(t), run_off->program.profile.grounded.at(t));
    }
    for (std::size_t t = 0; t <= 4; ++t) EXPECT_EQ(base.profile.position.at(t), run_off->program.profile.position.at(t));
}

TEST(CompleteMoveTests, ACeilingHitsWholeMoveEndsOnTheGround) {
    FrontierRun run(ceil35(4.3, 2.4));
    const NodeSearch search = run.node_search();
    const Program root = start_on(run);
    const std::vector<CompletedMove> moves = checked_moves(run, search, root, root);
    EXPECT_TRUE(std::any_of(moves.begin(), moves.end(), [](const CompletedMove& m) { return hits_ceiling(m.first); }));
    for (const CompletedMove& m : moves) EXPECT_TRUE(grounded_end(m.program));
}

TEST(CompleteMoveTests, EachMoveIsItsChoicesAppendedToTheBaseWithTheirMetadata) {
    for (const std::string name : {"stepup2", "ceil35", "corner_jump_cancel"}) {
        SCOPED_TRACE(name);
        FrontierRun run(name == "stepup2" ? stepup2() : name == "ceil35" ? ceil35(4.3, 2.4) : stepping_scene(name));
        const NodeSearch search = run.node_search();
        const Program root = start_on(run);
        const std::vector<ReferenceMove> reference = reference_moves(run, search, root, root);
        const std::vector<CompletedMove> moves = checked_moves(run, search, root, root);
        ASSERT_FALSE(moves.empty());
        for (const CompletedMove& m : moves) {
            // The move is its one choice appended to the base.
            const std::optional<Program> rebuilt = append_choice(root, m.first);
            ASSERT_TRUE(rebuilt);
            const std::string k = program_key(m.program);
            EXPECT_EQ(k, program_key(*rebuilt));
            EXPECT_EQ(duration(*rebuilt), duration(m.program));
            EXPECT_EQ(rebuilt->terminal_support, m.program.terminal_support);
            EXPECT_EQ(rebuilt->profile.landing_phase, m.program.profile.landing_phase);
            EXPECT_TRUE(test::identical(codec::encode(rebuilt->profile.contact_events),
                                        codec::encode(m.program.profile.contact_events)));
            // The originating choice: its side tag and relative rows.
            const auto same = std::find_if(reference.begin(), reference.end(), [&](const ReferenceMove& r) {
                return program_key(r.program) == k;
            });
            ASSERT_NE(reference.end(), same);
            expect_same_side(same->first.side_variant, m.first.side_variant);
            EXPECT_TRUE(same->first.profile.position_constraints == m.first.profile.position_constraints);
        }
    }
}

TEST(CompleteMoveTests, ASideTagSurvivesAndABackwardVariantIsNoMove) {
    {
        FrontierRun run(stepup2());
        const Program root = start_on(run);
        std::optional<MovementChoice> step;  // a real walking step onto the slab
        for (const auto& [choice, child] : appended(run, run.node_search(), root, root))
            if (!step && has_case(choice.profile, MovementCase::normal_step) && choice.profile.duration == 1)
                step = choice;
        ASSERT_TRUE(step);
        ASSERT_FALSE(step->profile.position_constraints.empty());
        MovementChoice tagged = *step;  // its entry row as an adjacent side
        tagged.side_variant =
            SideVariant{"adjacent", false,
                        {{step->profile.position_constraints.front(), MovementCase::normal_step,
                          step->profile.case_events.at(0).face.value(), AxisSide::z_minus}}};
        std::vector<MovementChoice> offered{tagged, tagged};
        run.choices = [&offered](MovementType kind, const GenerationContext&) {
            return kind == MovementType::stepping ? offered : std::vector<MovementChoice>{};
        };
        const std::vector<CompletedMove> once = complete_moves(run.node_search(), root, root, kNoBudget);
        ASSERT_EQ(1u, once.size());
        expect_same_side(tagged.side_variant, once[0].first.side_variant);
        EXPECT_FALSE(once[0].first.backward_verdict);
        offered = {tagged};
        offered[0].backward_verdict =
            BackwardVerdict{BackwardReason::side_behind, AxisSide::z_minus, std::nullopt, std::nullopt, std::nullopt};
        EXPECT_TRUE(complete_moves(run.node_search(), root, root, kNoBudget).empty());
    }
    // A backward ceiling hit's whole move is no move; its unmarked siblings (the hit's other landings) stay.
    FrontierRun run(ceil35(4.3, 2.4));
    const Program root = start_on(run);
    std::optional<std::string> marked;  // the move marked backward
    std::set<std::string> expected;     // the other ceiling moves
    run.choices = [&](MovementType kind, const GenerationContext& c) {
        if (kind != MovementType::ceiling) return std::vector<MovementChoice>{};
        std::vector<MovementChoice> out = generate_choices(kind, c);
        for (MovementChoice& choice : out) {
            const std::optional<Program> end = append_choice(*c.program, choice);
            if (!end || choice.backward_verdict) continue;
            if (marked) {
                expected.insert(program_key(*end));
                continue;
            }
            marked = program_key(*end);
            choice.backward_verdict =
                BackwardVerdict{BackwardReason::closer, std::nullopt, .25, .01, BackwardMeasures{.25, std::nullopt}};
        }
        return out;
    };
    const std::vector<CompletedMove> moves = complete_moves(run.node_search(), root, root, kNoBudget);
    ASSERT_TRUE(marked);
    EXPECT_FALSE(expected.empty());
    const std::vector<std::string> keys = move_keys(moves);
    EXPECT_EQ(expected, std::set<std::string>(keys.begin(), keys.end()));
}

TEST(CompleteMoveTests, EnumerationNeverScreensAndADeadlineLeavesNoPartialResult) {
    FrontierRun run(ceil35(4.3, 2.4));
    NodeSearch search = run.node_search();
    search.screen_fn = [](Program&, NodeEffects&) -> std::optional<ScreenProof> {
        ADD_FAILURE() << "complete_moves screened a program";
        return std::nullopt;
    };
    const Program root = start_on(run);
    const std::vector<std::string> whole = move_keys(complete_moves(search, root, root, kNoBudget));
    bool armed = false;  // set once the first type's moves are generated, mid-enumeration
    search.choices_fn = [&armed](MovementType kind, const GenerationContext& c) {
        std::vector<MovementChoice> out = generate_choices(kind, c);
        armed = armed || !out.empty();
        return out;
    };
    const std::function<void()> deadline = [&armed] {
        if (armed) throw Timeout(Termination::deadline);
    };
    try {
        complete_moves(search, root, root, deadline);
        ADD_FAILURE() << "the deadline did not stop the enumeration";
    } catch (const Timeout& timeout) {
        EXPECT_EQ(Termination::deadline, timeout.termination);
    }
    EXPECT_TRUE(armed);
    EXPECT_EQ(whole, move_keys(complete_moves(search, root, root, kNoBudget)));
}

TEST(CompleteMoveTests, AGrindLandsFlushInTwoInputsOrLowerLater) {
    // The grind fixture with start's top and the last block lowered as in the lower-floor grind test.
    const Value raw = key(test::stepping_fixture("grind"), "request");
    const Value blocks = key(raw, "blocks");
    const std::string last = std::to_string(items(blocks).size() - 1);
    Value lowered = test::replaced(raw, {"blocks", "0", "boxes", "0", "3"}, real(.55));
    lowered = test::replaced(lowered, {"blocks", last, "boxes", "0", "4"}, real(.5));
    FrontierRun run(prepare_scene(
        object(with(fields(lowered), "movementSearch", json(R"({"types": ["normal", "ceiling", "stepping"]})")))));
    const NodeSearch search = run.node_search();
    const Program root = start_on(run);
    // Each grind start's (its entry and the underside rectangle on the next state: its rows on states 0 and 1 named
    // grind:outside or case:finite) whole moves' landing ticks.
    const auto durations = [&](const auto& moves) {
        std::map<std::string, std::set<std::int64_t>> out;
        for (const auto& m : moves) {
            if (!has_case(m.first.profile, MovementCase::grind)) continue;
            std::vector<ConstraintRow> start;
            for (const ConstraintRow& r : m.first.profile.position_constraints)
                if (r.t1 && *r.t1 <= 1 &&
                    (r.name == std::string("grind:outside") || r.name == std::string("case:finite")))
                    start.push_back(r);
            out[canonical_json(to_value(start))].insert(duration(m.program));
        }
        return out;
    };
    const std::vector<CompletedMove> moves = checked_moves(run, search, root, root);
    const auto found = durations(moves);
    EXPECT_EQ(durations(reference_moves(run, search, root, root)), found);
    const auto both = std::find_if(found.begin(), found.end(), [](const auto& prefix) {
        return prefix.second.count(2) && *prefix.second.rbegin() > 2;
    });
    ASSERT_NE(found.end(), both) << "no grind landing both flush and lower";
}

// moves_after_runs against a reference rebuilt from the decision at every run count: each level's plain runs
// (run_tick) from the level before, each history once, the reference's moves from each base, and the preparation
// limits from the chains of one and two of the returns the decision itself generates.

// The inputs of the reference's moves from `decision` that jump first and land back on its face, shortest first, each
// once.
std::vector<std::int64_t> generated_returns(FrontierRun& run, const NodeSearch& search, const Program& decision) {
    std::set<std::int64_t> out;
    for (const ReferenceMove& m : reference_moves(run, search, decision, decision))
        if (m.first.profile.jump.at(0) && m.program.terminal_support == decision.terminal_support)
            out.insert(duration(m.program) - duration(decision));
    return {out.begin(), out.end()};
}

// The ladder's chains on the decision's face alone: plain runs stay within the take-off cap and below the shortest
// chain of one return; a prepared return's runs and duration stay below the shortest chain of two.
struct ReferenceLimits {
    std::int64_t runs = 0;
    std::optional<std::int64_t> two;
};

ReferenceLimits reference_limits(FrontierRun& run, const NodeSearch& search, const Program& decision) {
    if (!decision.terminal_support) return {};
    const std::vector<std::int64_t> returns = generated_returns(run, search, decision);
    ReferenceLimits out{max_takeoff_run_ticks(), std::nullopt};
    for (const std::int64_t a : returns) {
        out.runs = std::min(out.runs, a - 1);
        for (const std::int64_t b : returns)
            if (!out.two || a + b < *out.two) out.two = a + b;
    }
    return out;
}

struct ReferenceGroup {
    std::int64_t runs = 0;
    Program base;
    std::vector<ReferenceMove> moves;
};

struct ReferencePrepared {
    std::vector<std::vector<Program>> levels;  // each run count's bases, those without moves included
    std::vector<ReferenceGroup> groups;        // the bases with moves
};

ReferencePrepared reference_prepared(FrontierRun& run, const NodeSearch& search, const Program& decision) {
    const ReferenceLimits limits = reference_limits(run, search, decision);
    ReferencePrepared out;
    std::set<std::string> keys;
    for (std::vector<Program> level{decision}; !level.empty();) {
        const auto runs = static_cast<std::int64_t>(out.levels.size());
        std::vector<Program> next;
        std::set<std::string> next_keys;
        for (const Program& base : level) {
            ReferenceGroup group{runs, base, {}};
            for (ReferenceMove& m : reference_moves(run, search, base, decision)) {
                const bool back = m.first.profile.jump.at(0) && m.program.terminal_support == decision.terminal_support;
                if (runs > 0 && back && limits.two && duration(m.program) - duration(decision) >= *limits.two) continue;
                if (keys.insert(program_key(m.program)).second) group.moves.push_back(std::move(m));
            }
            if (!group.moves.empty()) out.groups.push_back(std::move(group));
            if (runs < limits.runs)
                for (const auto& [choice, child] : appended(run, search, base, decision))
                    if (run_tick(base, choice, child) &&
                        next_keys.insert(program_key(child)).second)
                        next.push_back(child);
        }
        out.levels.push_back(std::move(level));
        level = std::move(next);
    }
    return out;
}

// A prepared move: its run count, base key, key, support, last visit and its choice's side tag.
using PreparedId = std::tuple<std::int64_t, std::string, std::string, std::string, std::string, std::string>;

std::vector<PreparedId> prepared_ids(const Program& decision, const std::vector<PreparedMoves>& groups) {
    std::vector<PreparedId> out;
    for (const PreparedMoves& g : groups)
        for (const CompletedMove& m : g.moves)
            out.emplace_back(duration(*g.base) - duration(decision), program_key(*g.base),
                             program_key(m.program), support(m.program), m.last_visited_face,
                             side_text(&m.first));
    return out;
}

std::vector<PreparedId> prepared_ids(FrontierRun& run, const ReferencePrepared& reference) {
    std::vector<PreparedId> out;
    for (const ReferenceGroup& g : reference.groups)
        for (const ReferenceMove& m : g.moves)
            out.emplace_back(g.runs, program_key(g.base), program_key(m.program), support(m.program),
                             run.anchors.launch(m.program).value().second, side_text(&m.first));
    return out;
}

// moves_after_runs from `decision`, checked against the reference: the same moves in the same order by run count, base
// and identity, no key twice, the same output from a second call; each base plain runs on the decision's face, each
// move grounded, never a run, and its choice appended to its own base.
std::vector<PreparedMoves> checked_prepared(FrontierRun& run, const NodeSearch& search, const Program& decision) {
    const std::vector<PreparedMoves> groups = moves_after_runs(search, decision, kNoBudget);
    const std::vector<PreparedId> ids = prepared_ids(decision, groups);
    std::set<std::string> keys;
    for (const PreparedId& id : ids) EXPECT_TRUE(keys.insert(std::get<2>(id)).second) << "a move twice";
    EXPECT_EQ(ids, prepared_ids(decision, moves_after_runs(search, decision, kNoBudget)));
    EXPECT_EQ(prepared_ids(run, reference_prepared(run, search, decision)), ids);
    for (const PreparedMoves& g : groups) {
        EXPECT_FALSE(g.moves.empty());
        EXPECT_EQ(decision.terminal_support, g.base->terminal_support);
        for (auto t = static_cast<std::size_t>(duration(decision)); t < static_cast<std::size_t>(duration(*g.base)); ++t)
            EXPECT_TRUE(g.base->profile.grounded.at(t) && !g.base->profile.jump.at(t)) << "a base that is not runs";
        for (const CompletedMove& m : g.moves) {
            EXPECT_TRUE(grounded_end(m.program));
            const std::optional<Program> rebuilt = append_choice(*g.base, m.first);
            if (!rebuilt) {
                ADD_FAILURE() << "a choice that does not append to its base";
                continue;
            }
            EXPECT_FALSE(run_tick(*g.base, m.first, *rebuilt)) << "a run as a move";
            EXPECT_EQ(program_key(*rebuilt), program_key(m.program));
        }
    }
    return groups;
}

// The moves after `runs` plain runs.
std::vector<const CompletedMove*> moves_at(const Program& decision, const std::vector<PreparedMoves>& groups,
                                           std::int64_t runs) {
    std::vector<const CompletedMove*> out;
    for (const PreparedMoves& g : groups)
        if (duration(*g.base) - duration(decision) == runs)
            for (const CompletedMove& m : g.moves) out.push_back(&m);
    return out;
}

std::set<std::int64_t> run_counts(const Program& decision, const std::vector<PreparedMoves>& groups) {
    std::set<std::int64_t> out;
    for (const PreparedMoves& g : groups) out.insert(duration(*g.base) - duration(decision));
    return out;
}

std::set<std::int64_t> up_to(std::int64_t last) {  // 0 through `last`
    std::set<std::int64_t> out;
    for (std::int64_t i = 0; i <= last; ++i) out.insert(i);
    return out;
}

bool jumps_first(const CompletedMove& m) { return m.first.profile.jump.at(0); }

TEST(PreparedMoveTests, AOneInputCrossingEndsTheTransferAndSeedsNoRuns) {
    const auto crossing = [](const Program& decision, const std::vector<PreparedMoves>& groups, std::int64_t runs) {
        const std::vector<const CompletedMove*> moves = moves_at(decision, groups, runs);
        const auto found = std::find_if(moves.begin(), moves.end(), [&](const CompletedMove* m) {
            return support(m->program) == "goal" && duration(m->program) == runs + 1 && !jumps_first(*m);
        });
        return found == moves.end() ? nullptr : *found;
    };
    const auto seeds = [](const std::vector<PreparedMoves>& groups, const CompletedMove& move) {
        return std::any_of(groups.begin(), groups.end(), [&](const PreparedMoves& g) {
            return program_key(*g.base) == program_key(move.program);
        });
    };
    {
        SCOPED_TRACE("grind");  // its grind returns in 2: one run
        FrontierRun run(stepping_scene("grind"));
        const NodeSearch search = run.node_search();
        const Program root = start_on(run);
        ASSERT_EQ(1, reference_limits(run, search, root).runs);
        const std::vector<PreparedMoves> groups = checked_prepared(run, search, root);
        const CompletedMove* found = crossing(root, groups, 1);
        ASSERT_TRUE(found);
        EXPECT_FALSE(seeds(groups, *found));
    }
    SCOPED_TRACE("corner_jump_cancel");  // its corner jump cancel returns in 2: one run, the crossing needs two
    FrontierRun run(stepping_scene("corner_jump_cancel"));
    const NodeSearch search = run.node_search();
    const Program root = start_on(run);
    ASSERT_EQ(1, reference_limits(run, search, root).runs);
    EXPECT_EQ(up_to(1), run_counts(root, checked_prepared(run, search, root)));
    NodeSearch normal = search;  // normal alone: the 12-input jump is the shortest return
    normal.frame.types = {MovementType::normal};
    ASSERT_EQ(11, reference_limits(run, normal, root).runs);
    const std::vector<PreparedMoves> groups = checked_prepared(run, normal, root);
    const CompletedMove* found = crossing(root, groups, 2);
    ASSERT_TRUE(found);
    EXPECT_FALSE(seeds(groups, *found));
    const Program base = after_runs(run, normal, root, root, 2);
    EXPECT_TRUE(has_key(move_keys(checked_moves(run, normal, base, root)), program_key(found->program)));
}

TEST(PreparedMoveTests, WalkOffsAndWalkingStepsAreMovesAfterEveryAllowedRunCount) {
    // Goal level with start, then .05 and .08 lower: the walk-off onto it stands there at its first input while the
    // drop is less than the base's fall per input, and lands after one input in the air otherwise.
    const Value raw = key(test::stepping_fixture("grind"), "request");
    const std::string last = std::to_string(items(key(raw, "blocks")).size() - 1);  // goal, top 1 as start's
    for (const double drop : {0., .05, .08}) {
        SCOPED_TRACE(drop);
        const Value lowered = test::replaced(raw, {"blocks", last, "boxes", "0", "4"}, real(1. - drop));
        FrontierRun run(prepare_scene(
            object(with(fields(lowered), "movementSearch", json(R"({"types": ["normal", "ceiling", "stepping"]})")))));
        const NodeSearch search = run.node_search();
        const Program root = start_on(run);
        ASSERT_EQ(1, reference_limits(run, search, root).runs);
        const std::vector<PreparedMoves> groups = checked_prepared(run, search, root);
        const bool standing = drop < -boundary_state(after_runs(run, search, root, root, 1)).velocity;
        std::size_t walk_offs = 0;
        for (const CompletedMove* m : moves_at(root, groups, 1)) {
            if (support(m->program) != "goal" || jumps_first(*m)) continue;
            // Level with start, goal is also stepped onto from over neither face, a case with no landing contact.
            if (has_case(m->first.profile, MovementCase::normal_step)) {
                EXPECT_EQ(0., drop);
                continue;
            }
            ++walk_offs;
            const Profile& p = m->first.profile;
            EXPECT_EQ(standing ? 1 : 2, p.duration);
            ASSERT_EQ(1u, p.contact_events.size());
            EXPECT_EQ(std::optional<std::string>("goal"), p.contact_events[0].face);
            EXPECT_EQ(p.duration - 1, p.contact_events[0].offset);
            EXPECT_EQ(standing, p.grounded.at(p.contact_events[0].offset));
        }
        EXPECT_GT(walk_offs, 0u);
    }
    {
        SCOPED_TRACE("stepup2");  // the slab boost lands elsewhere: the 12-input jump is the shortest return
        FrontierRun run(stepup2());
        const NodeSearch search = run.node_search();
        const Program root = start_on(run);
        ASSERT_EQ(11, reference_limits(run, search, root).runs);
        const std::vector<PreparedMoves> groups = checked_prepared(run, search, root);
        for (const std::int64_t runs : {2, 11}) {
            SCOPED_TRACE(runs);
            const std::vector<const CompletedMove*> moves = moves_at(root, groups, runs);
            const auto lands = [&](MovementCase kind, std::int64_t ticks) {
                return std::any_of(moves.begin(), moves.end(), [&](const CompletedMove* m) {
                    return has_case(m->first.profile, kind) && support(m->program) == "slab" &&
                           duration(m->program) == runs + ticks;
                });
            };
            EXPECT_TRUE(lands(MovementCase::normal_step, 1)) << "no walking step";
            EXPECT_TRUE(lands(MovementCase::slab_boost, 2)) << "no slab boost";
        }
    }
    SCOPED_TRACE("ceil35");  // no ceiling: the 12-input jump is the shortest return
    FrontierRun run(ceil35());
    const NodeSearch search = run.node_search();
    const Program root = start_on(run);
    ASSERT_EQ(11, reference_limits(run, search, root).runs);
    const std::vector<PreparedMoves> groups = checked_prepared(run, search, root);
    const std::vector<const CompletedMove*> last_count = moves_at(root, groups, 11);
    const auto run_off = std::find_if(last_count.begin(), last_count.end(), [](const CompletedMove* m) {
        return support(m->program) == "low" && !any_jump(m->program);
    });
    ASSERT_NE(last_count.end(), run_off);
    EXPECT_EQ(12, local_counts((*run_off)->program).R);  // the comparison counts the walk-off input as a run
    // A twelfth run would leave moves, but the runs stop at 11.
    const Program twelve = after_runs(run, search, root, root, 12);
    const std::vector<CompletedMove> beyond = complete_moves(search, twelve, root, kNoBudget);
    EXPECT_TRUE(std::any_of(beyond.begin(), beyond.end(),
                            [](const CompletedMove& m) { return support(m.program) == "low"; }));
    EXPECT_EQ(up_to(11), run_counts(root, groups));
}

TEST(PreparedMoveTests, EveryRunCountKeepsItsMovesWhateverAnotherCountFinds) {
    // Normal alone, the goal a block up: no jump from the start reaches it, later run counts do, and every count up to
    // the cap keeps its moves, a hop back onto start included.
    FrontierRun run(prepare_scene(step_request()));
    const NodeSearch search = run.node_search();
    const Program root = start_on(run);
    ASSERT_EQ(11, reference_limits(run, search, root).runs);
    const std::vector<PreparedMoves> groups = checked_prepared(run, search, root);
    std::set<std::int64_t> onto_goal, hops;  // the run counts with a jump onto goal, with one back onto start
    for (const PreparedMoves& g : groups)
        for (const CompletedMove& m : g.moves)
            if (jumps_first(m)) (support(m.program) == "goal" ? onto_goal : hops).insert(duration(*g.base));
    EXPECT_EQ(up_to(11), hops);
    ASSERT_FALSE(onto_goal.empty());
    EXPECT_FALSE(onto_goal.count(0));
    EXPECT_GT(onto_goal.size(), 1u) << "no count after the first that reaches goal";
    // A count whose moves are all withheld keeps its run, so later counts keep theirs; one without its run ends the
    // growth there and leaves the earlier counts as they were.
    const std::vector<PreparedId> ids = prepared_ids(root, groups);
    const auto at_two = [&](bool runs) {
        NodeSearch seam = search;
        seam.choices_fn = [&, runs](MovementType kind, const GenerationContext& c) {
            std::vector<MovementChoice> out = generate_choices(kind, c);
            if (!c.state.on_ground || duration(*c.program) != 2) return out;
            std::vector<MovementChoice> kept;
            for (MovementChoice& choice : out) {
                const std::optional<Program> child = append_choice(*c.program, choice);
                if (child && run_tick(*c.program, choice, *child) == runs) kept.push_back(std::move(choice));
            }
            return kept;
        };
        return prepared_ids(root, moves_after_runs(seam, root, kNoBudget));
    };
    std::vector<PreparedId> but_two, to_two;
    for (const PreparedId& id : ids) {
        if (std::get<0>(id) != 2) but_two.push_back(id);
        if (std::get<0>(id) <= 2) to_two.push_back(id);
    }
    EXPECT_EQ(but_two, at_two(true));
    EXPECT_EQ(to_two, at_two(false));
}

TEST(PreparedMoveTests, AFlightAfterRunsLandsOnItsOwnBase) {
    // A ceiling hit after runs is built whole on its base: its moves there land on more than one face.
    FrontierRun run(ceil35(4.3, 2.4));
    const NodeSearch search = run.node_search();
    const Program root = start_on(run);
    std::map<const Program*, std::set<std::string>> landings;  // a base after runs: its ceiling hits' supports
    for (const PreparedMoves& g : checked_prepared(run, search, root))
        for (const CompletedMove& m : g.moves)
            if (duration(*g.base) > 0 && hits_ceiling(m.first)) {
                landings[g.base.get()].insert(support(m.program));
            }
    EXPECT_TRUE(std::any_of(landings.begin(), landings.end(), [](const auto& l) { return l.second.size() > 1; }))
        << "no ceiling hit after runs lands on two faces";
}

TEST(PreparedMoveTests, EachSteppingFixtureAfterRunsMatchesTheReference) {
    for (const std::string name : {"blip", "blip_up", "corner_blip", "corner_blip_up", "corner_jump_cancel", "grind",
                                   "normal_step", "slab_boost"}) {
        SCOPED_TRACE(name);
        FrontierRun run(stepping_scene(name));
        const NodeSearch search = run.node_search();
        const Program root = start_on(run);
        const std::vector<PreparedMoves> groups = checked_prepared(run, search, root);
        if (name == "corner_jump_cancel") {  // alternatives at one support and tick stay apart
            std::map<std::tuple<std::int64_t, std::string, std::int64_t>, std::size_t> alike;  // runs, support, ticks
            for (const PreparedMoves& g : groups)
                for (const CompletedMove& m : g.moves) ++alike[{duration(*g.base), support(m.program), duration(m.program)}];
            EXPECT_TRUE(std::any_of(alike.begin(), alike.end(), [](const auto& a) { return a.second > 1; }));
        }
        if (name != "blip_up") continue;
        // After three runs a walk-off blips up as it lands, and ends grounded without a support.
        const std::vector<const CompletedMove*> moves = moves_at(root, groups, 3);
        EXPECT_TRUE(std::any_of(moves.begin(), moves.end(), [](const CompletedMove* m) {
            return !jumps_first(*m) && has_case(m->program.profile, MovementCase::blip_up) && !m->program.terminal_support;
        })) << "no walk-off into a blip-up after three runs";
    }
}

TEST(PreparedMoveTests, AGroundedEndWithoutASupportExpandsOnlyItself) {
    FrontierRun run(stepping_scene("blip_up"));
    const NodeSearch search = run.node_search();
    const Program root = start_on(run);
    const std::vector<CompletedMove> moves = complete_moves(search, root, root, kNoBudget);
    // In reach: generation checks each state's rows alone, so a rectangle pair the screen's reach analysis rejects can
    // be built, and nothing follows it.
    const auto end = std::find_if(moves.begin(), moves.end(), [&](const CompletedMove& m) {
        return !m.program.terminal_support && test::in_reach(run.scene, m.program);
    });
    ASSERT_NE(moves.end(), end);
    // Its boundary state with the root's decision point: a test annotation, not a solved witness.
    Program decision = end->program;
    decision.notes.decision_point = root.notes.decision_point;
    const std::vector<PreparedMoves> groups = checked_prepared(run, search, decision);
    ASSERT_EQ(1u, groups.size());
    EXPECT_EQ(program_key(decision), program_key(*groups[0].base));
    EXPECT_EQ(move_ids(complete_moves(search, decision, decision, kNoBudget)), move_ids(groups[0].moves));
}

TEST(PreparedMoveTests, EachRunBaseIsExpandedOnce) {
    FrontierRun run(prepare_scene(step_request()));
    NodeSearch search = run.node_search();
    const Program root = start_on(run);
    const ReferencePrepared reference = reference_prepared(run, search, root);
    ASSERT_EQ(12u, reference.levels.size());  // no runs through 11
    std::map<std::string, int> expected;      // each base, expanded once for normal
    for (const auto& level : reference.levels)
        for (const Program& base : level) expected[program_key(base)] = 1;
    std::map<std::string, int> calls;  // the generation requests at each grounded program
    std::function<void(std::vector<MovementChoice>&, const Program&)> alter;
    search.choices_fn = [&](MovementType kind, const GenerationContext& c) {
        if (c.state.on_ground) ++calls[program_key(*c.program)];
        std::vector<MovementChoice> out = generate_choices(kind, c);
        if (alter) alter(out, *c.program);
        return out;
    };
    const auto runs_of = [&](const std::vector<MovementChoice>& choices, const Program& base) {
        std::vector<std::size_t> out;
        for (std::size_t i = 0; i < choices.size(); ++i) {
            const std::optional<Program> child = append_choice(base, choices[i]);
            if (child && run_tick(base, choices[i], *child)) out.push_back(i);
        }
        return out;
    };
    const std::vector<PreparedId> ids = prepared_ids(root, moves_after_runs(search, root, kNoBudget));
    EXPECT_EQ(expected, calls);
    EXPECT_EQ(prepared_ids(run, reference), ids);
    // A run offered twice is one base.
    calls.clear();
    alter = [&](std::vector<MovementChoice>& out, const Program& base) {
        for (const std::size_t i : runs_of(out, base)) out.push_back(out[i]);
    };
    EXPECT_EQ(ids, prepared_ids(root, moves_after_runs(search, root, kNoBudget)));
    EXPECT_EQ(expected, calls);
    // A backward run is no base: only the decision is expanded.
    calls.clear();
    alter = [&](std::vector<MovementChoice>& out, const Program& base) {
        for (const std::size_t i : runs_of(out, base))
            out[i].backward_verdict = BackwardVerdict{BackwardReason::side_behind, AxisSide::z_minus, std::nullopt,
                                                      std::nullopt, std::nullopt};
    };
    std::vector<PreparedId> immediate;
    for (const PreparedId& id : ids)
        if (std::get<0>(id) == 0) immediate.push_back(id);
    EXPECT_EQ(immediate, prepared_ids(root, moves_after_runs(search, root, kNoBudget)));
    EXPECT_EQ((std::map<std::string, int>{{program_key(root), 1}}), calls);
}

TEST(PreparedMoveTests, EveryBaseAndFlightKeepsTheDecisionsContext) {
    {
        // A guide toward the goal and a deferred side: each generation request after runs (grounded: every move is
        // whole, so none is in flight) has the decision's point, heading and side, with its own program's state and
        // inputs left.
        FrontierRun run(ceil35(4.3, 2.4));
        run.guide_points = start_to_goal(run.scene);
        NodeSearch search = run.node_search();
        Program decision = start_on(run);
        decision.notes.deferred_side = "goal X-";
        std::optional<Forward> heading;
        bool prepared = false;  // a request after runs
        search.choices_fn = [&](MovementType kind, const GenerationContext& c) {
            const Program& p = *c.program;
            EXPECT_EQ(decision.notes.decision_point, c.decision_point);
            EXPECT_EQ(std::optional<std::string>("goal X-"), c.deferred_side);
            EXPECT_TRUE(c.forward);
            if (!heading) heading = c.forward;
            if (heading && c.forward) {
                EXPECT_EQ(heading->point, c.forward->point);
                EXPECT_EQ(heading->allowed, c.forward->allowed);
                EXPECT_EQ(heading->target, c.forward->target);
                EXPECT_EQ(heading->target_face, c.forward->target_face);
            }
            const ScalarState state = boundary_state(p);
            EXPECT_EQ(state.on_ground, c.state.on_ground);
            EXPECT_EQ(state.position, c.state.position);
            EXPECT_EQ(state.velocity, c.state.velocity);
            EXPECT_TRUE(c.state.on_ground);
            prepared = prepared || (duration(p) > 0 && !p.profile.jump.at(0));
            return generate_choices(kind, c);
        };
        EXPECT_FALSE(moves_after_runs(search, decision, kNoBudget).empty());
        EXPECT_TRUE(prepared);
    }
    // The hop back onto start that does not naturally fit with this guide (FasterTakeoffTests holds it) is a move: no
    // fit filters them.
    FrontierRun run(step35());
    run.guide_points = {GuidePoint{.5, 1., .5}, GuidePoint{4., 2., 0.}};
    const NodeSearch search = run.node_search();
    const Program root = start_on(run);
    const std::vector<PreparedMoves> groups = moves_after_runs(search, root, kNoBudget);
    const std::vector<const CompletedMove*> immediate = moves_at(root, groups, 0);
    EXPECT_TRUE(std::any_of(immediate.begin(), immediate.end(), [](const CompletedMove* m) {
        return support(m->program) == "start" && jumps_first(*m);
    }));
}

TEST(PreparedMoveTests, MovesFromAPriorLandingMatchTheReferenceAndADeadlineLeavesNoResult) {
    FrontierRun run(ceil35(4.3, 2.4));
    NodeSearch search = run.node_search();
    search.screen_fn = [](Program&, NodeEffects&) -> std::optional<ScreenProof> {
        ADD_FAILURE() << "moves_after_runs screened a program";
        return std::nullopt;
    };
    const Program root = start_on(run);
    // The decision: a real landing back on start after a ceiling hit, annotated as the DFS's root is.
    const std::vector<CompletedMove> first = complete_moves(search, root, root, kNoBudget);
    const auto back = std::find_if(first.begin(), first.end(), [&](const CompletedMove& m) {
        return hits_ceiling(m.first) && support(m.program) == "start";
    });
    ASSERT_NE(first.end(), back);
    const Program decision = annotated(back->program, run.scene, false);
    ASSERT_GT(duration(decision), 0);
    const std::vector<PreparedMoves> groups = checked_prepared(run, search, decision);
    const PreparedMoves* prepared = nullptr;  // a base after runs with a ceiling hit's whole move
    const CompletedMove* landing = nullptr;
    for (const PreparedMoves& g : groups)
        for (const CompletedMove& m : g.moves)
            if (!landing && duration(*g.base) > duration(decision) && hits_ceiling(m.first)) {
                prepared = &g;
                landing = &m;
            }
    ASSERT_TRUE(landing);
    EXPECT_GT(duration(*prepared->base), duration(decision));
    // A deadline once a prepared base is expanding leaves no result; the next call gives the whole one.
    bool armed = false;
    search.choices_fn = [&](MovementType kind, const GenerationContext& c) {
        if (c.state.on_ground && duration(*c.program) > duration(decision)) armed = true;
        return generate_choices(kind, c);
    };
    const std::function<void()> deadline = [&armed] {
        if (armed) throw Timeout(Termination::deadline);
    };
    try {
        moves_after_runs(search, decision, deadline);
        ADD_FAILURE() << "the deadline did not stop the enumeration";
    } catch (const Timeout& timeout) {
        EXPECT_EQ(Termination::deadline, timeout.termination);
    }
    EXPECT_TRUE(armed);
    EXPECT_EQ(prepared_ids(decision, groups),
              prepared_ids(decision, moves_after_runs(search, decision, kNoBudget)));
}

TEST(PreparedMoveTests, RunsStayBelowTheShortestReturnAndAPreparedReturnBelowTwo) {
    // The ticks from the decision of each jump back onto start, among `moves`.
    const auto returns = [](const Program& decision, const std::vector<const CompletedMove*>& moves) {
        std::set<std::int64_t> out;
        for (const CompletedMove* m : moves)
            if (jumps_first(*m) && support(m->program) == "start") out.insert(duration(m->program) - duration(decision));
        return out;
    };
    const auto all = [](const std::vector<CompletedMove>& moves) {
        std::vector<const CompletedMove*> out;
        for (const CompletedMove& m : moves) out.push_back(&m);
        return out;
    };
    {
        SCOPED_TRACE("ceil35 lid 4.3 ledge 2.4");  // the lid's return in 6: runs 0 through 5, a prepared return below 12
        FrontierRun run(ceil35(4.3, 2.4));
        NodeSearch search = run.node_search();
        const Program root = start_on(run);
        ASSERT_EQ((std::vector<std::int64_t>{6, 12}), generated_returns(run, search, root));
        std::set<std::int64_t> expanded;  // the run counts of the grounded programs expanded
        search.choices_fn = [&](MovementType kind, const GenerationContext& c) {
            if (c.state.on_ground) expanded.insert(duration(*c.program));
            return generate_choices(kind, c);
        };
        const std::vector<PreparedMoves> groups = checked_prepared(run, search, root);
        EXPECT_EQ(up_to(5), expanded);
        EXPECT_EQ((std::set<std::int64_t>{6, 12}), returns(root, moves_at(root, groups, 0)));
        // After one run: the 6-input return stays, the 12-input one goes, the landings elsewhere stay however late.
        const Program one = after_runs(run, search, root, root, 1);
        const std::vector<CompletedMove> raw = complete_moves(search, one, root, kNoBudget);
        ASSERT_TRUE(returns(root, all(raw)).count(13));
        std::set<std::int64_t> kept;
        for (const std::int64_t ticks : returns(root, all(raw)))
            if (ticks < 12) kept.insert(ticks);
        EXPECT_TRUE(kept.count(7));
        const std::vector<const CompletedMove*> after_one = moves_at(root, groups, 1);
        EXPECT_EQ(kept, returns(root, after_one));
        EXPECT_TRUE(std::any_of(after_one.begin(), after_one.end(), [](const CompletedMove* m) {
            return support(m->program) != "start" && duration(m->program) >= 12;
        })) << "no late landing elsewhere after one run";
        // Normal alone: no ceiling shortens the runs.
        search.frame.types = {MovementType::normal};
        expanded.clear();
        ASSERT_EQ((std::vector<std::int64_t>{12}), generated_returns(run, search, root));
        checked_prepared(run, search, root);
        EXPECT_EQ(up_to(11), expanded);
    }
    {
        SCOPED_TRACE("grind");  // the grind's return in 2: one run, a prepared return below 4
        FrontierRun run(stepping_scene("grind"));
        const NodeSearch search = run.node_search();
        const Program root = start_on(run);
        ASSERT_EQ((std::vector<std::int64_t>{2, 12}), generated_returns(run, search, root));
        const std::vector<PreparedMoves> groups = checked_prepared(run, search, root);
        EXPECT_EQ(up_to(1), run_counts(root, groups));
        // Without runs every return stays, the 12-input jump past 4 included.
        EXPECT_EQ((std::set<std::int64_t>{2, 12}), returns(root, moves_at(root, groups, 0)));
        // After one run the ceiling return ties two grinds (1 + 3 = 4) and goes; the grind's stays, and so does the
        // ceiling hit's landing on goal.
        const Program one = after_runs(run, search, root, root, 1);
        const std::vector<CompletedMove> raw = complete_moves(search, one, root, kNoBudget);
        const auto tie = std::find_if(raw.begin(), raw.end(), [&](const CompletedMove& m) {
            return hits_ceiling(m.first) && support(m.program) == "start" && duration(m.program) == 4;
        });
        ASSERT_NE(raw.end(), tie);
        const auto sibling = std::find_if(raw.begin(), raw.end(), [&](const CompletedMove& m) {
            return hits_ceiling(m.first) && support(m.program) == "goal";
        });
        ASSERT_NE(raw.end(), sibling);
        const std::vector<const CompletedMove*> after_one = moves_at(root, groups, 1);
        const std::set<std::int64_t> prepared = returns(root, after_one);
        EXPECT_TRUE(prepared.count(3));
        EXPECT_FALSE(prepared.count(4));
        std::vector<std::string> keys;
        for (const CompletedMove* m : after_one) keys.push_back(program_key(m->program));
        EXPECT_FALSE(has_key(keys, program_key(tie->program)));
        EXPECT_TRUE(has_key(keys, program_key(sibling->program)));
    }
    SCOPED_TRACE("stepup2");  // a slab boost lands sooner, but elsewhere: the 12-input return sets the runs
    FrontierRun run(stepup2());
    NodeSearch search = run.node_search();
    const Program root = start_on(run);
    const TransferTable& table = run.gate.transfers(run.gate.geometry().launch_on("start"));
    ASSERT_TRUE(std::any_of(table.ground.begin(), table.ground.end(), [](const GroundMove& m) {
        return m.kind == GroundKind::slab_boost && m.target.face == "slab" && m.airtime == 2;
    }));
    // The table lists no two-input corner jump cancel back onto start: nothing of start lies past slab's corners, so on
    // the cancel's second state its rows and every rectangle of start contradict.
    EXPECT_FALSE(std::any_of(table.starts.begin(), table.starts.end(), [](const AirborneStart& s) {
        return s.kind == StartKind::corner_jump_cancel &&
               std::any_of(s.endings.begin(), s.endings.end(),
                           [](const FlightEnding& e) { return e.target.face == "start" && e.airtime == 2; });
    }));
    ASSERT_EQ((std::vector<std::int64_t>{12}), generated_returns(run, search, root));
    std::set<std::int64_t> expanded;
    search.choices_fn = [&](MovementType kind, const GenerationContext& c) {
        if (c.state.on_ground) expanded.insert(duration(*c.program));
        return generate_choices(kind, c);
    };
    checked_prepared(run, search, root);
    EXPECT_EQ(up_to(11), expanded);
}

// Natural fit against the compiled constraints: each expected state is where the prepared plan's own region rows bind,
// and each expected fit is the public natural_fit on that region over the model's inputs from the decision to it.

// The search's own guides: the production guide plan over start, the anchors and the task's goal.
void production_guides(FrontierRun& run, NodeSearch& search) {
    search.frame.guide_plan = build_guides(run.scene, goal_spec(run.scene, kNull), anchor_settings(json("{}"), run.scene));
}

void expect_same_fit(const NaturalFit& expected, const NaturalFit& actual) {
    EXPECT_EQ(expected.q, actual.q);
    EXPECT_EQ(expected.g, actual.g);
    EXPECT_EQ(expected.room, actual.room);
    EXPECT_EQ(expected.travel, actual.travel);
    EXPECT_EQ(expected.fits, actual.fits);
}

// The states from `from` on where the prepared plan's `contact:region` rows bound exactly `regions`' bounding box (each
// side once), from the plan's walls.
std::set<std::int64_t> region_row_states(const GatePrepared& prepared, const std::vector<Region>& regions,
                                         std::int64_t from = 0) {
    const Region box = bounding_region(regions);
    std::map<std::int64_t, std::multiset<std::size_t>> sides;  // by state, the box sides its rows bound
    for (const ConstraintRow& row : prepared.result.plan.walls) {
        if (row.name != "contact:region" || row.t1.value() < from) continue;
        const std::size_t side = (row.mode == ConstraintMode::x ? 0 : 1) + 2 * (row.cmp == Comparison::less_equal);
        sides[*row.t1].insert(row.rhs == box[side] ? side : 4);
    }
    std::set<std::int64_t> out;
    for (const auto& [state, bound] : sides)
        if (bound == std::multiset<std::size_t>{0, 1, 2, 3}) out.insert(state);
    return out;
}

// natural_fit from `decision`'s point and velocity on `regions` toward `target`, over `model`'s inputs [begin, end),
// its room through `via` when given.
NaturalFit sliced_fit(const Program& decision, const Model& model, const std::vector<Region>& regions,
                      const std::vector<NumBox>& target, std::int64_t begin, std::int64_t end,
                      const std::vector<Region>& via = {}) {
    const auto slice = [&](const std::vector<double>& v) {
        return std::vector<double>(v.begin() + begin, v.begin() + end);
    };
    return natural_fit(*decision.notes.decision_point, *decision.notes.decision_velocity, regions, target,
                       slice(model.magnitude), slice(model.friction), via);
}

// The live hop back onto start's rectangle holding the start position at `run`'s frame start (expand_type with
// `search`'s screen and guides; a hop onto each rectangle is its own program), checked against the plan: the 12-input
// jump lands at its last input, whose region rows bind the state before it, so its fit is
// natural_fit on the landing contact's regions through state 11 and its total all 12
// inputs. It fits there when `fits`; through the vertical completion at 12 it would miss either way.
void expect_live_hop(FrontierRun& run, NodeSearch search, bool fits) {
    const Program root = start_on(run);
    const double x = run.scene.initial.position[0], z = run.scene.initial.position[2];
    const std::vector<ProposalRecord> proposals = expand_type(search, root, MovementType::normal, {x, x, z, z},
                                                              true, {}, kNoBudget);
    const ProposalRecord* hop = nullptr;
    for (const ProposalRecord& r : proposals)
        if (r.child && support(*r.child) == "start") {
            const Profile& f = r.child->profile;
            const std::optional<Region> on =
                contact_rectangle(f.position_constraints, f.case_events, f.contact_events.back());
            if (!on || (*on)[0] > x || x > (*on)[2] || (*on)[1] > z || z > (*on)[3]) continue;
            ASSERT_EQ(nullptr, hop) << "two hops";
            hop = &r;
        }
    ASSERT_TRUE(hop && hop->ordinary && hop->ordinary->fit);
    const Program& landing = *hop->child;
    ASSERT_EQ(12, duration(landing));
    const auto [prepared, analysis] = run.gate.analyzed(std::make_shared<const Program>(landing));
    ASSERT_TRUE(prepared && analysis);
    const auto& events = prepared->result.route.profile.profile.contact_events;
    ASSERT_EQ(1u, events.size());
    ASSERT_EQ(Axis::y, events[0].axis);
    ASSERT_EQ("start", events[0].face.value());
    const std::vector<Region> regions = contact_regions(landing.profile, events[0]);
    EXPECT_EQ(std::set<std::int64_t>{11}, region_row_states(*prepared, regions));
    const std::vector<NumBox>& target = search.frame.guide_plan.sets.at(1);
    const HopFit& fit = *hop->ordinary->fit;
    expect_same_fit(sliced_fit(root, *analysis->envelopes.model, regions, target, 0, 11), fit.fit);
    EXPECT_EQ(fits, fit.fit.fits);
    EXPECT_EQ("start", fit.face);
    EXPECT_EQ(12, fit.total);
    EXPECT_EQ(fits ? ProposalOutcome::queued : ProposalOutcome::held, hop->outcome);
    EXPECT_FALSE(sliced_fit(root, *analysis->envelopes.model, regions, target, 0, 12).fits);
}

TEST(MoveFitTests, AHopBackOntoItsFaceIsMeasuredWhereItsLandingRowsBind) {
    {
        SCOPED_TRACE("step_request, the search's screen and guides");
        FrontierRun run(prepare_scene(step_request()));
        NodeSearch search = run.node_search();
        search.screen_fn = {};
        production_guides(run, search);
        expect_live_hop(run, search, true);
    }
    for (const auto& [x, fits] : {std::pair{.5, true}, {1., false}}) {
        SCOPED_TRACE("step35 from x " + std::to_string(x) + ", the hold test's guide");
        FrontierRun run(step35_from(x));
        run.guide_points = {GuidePoint{x, 1., .5}, GuidePoint{4., 2., 0.}};
        expect_live_hop(run, run.node_search(), fits);
    }
}

// A copy of `p` carrying `decision`'s notes, as compose (search/node) links an appended move before its screen; the
// gate's cache keys a program by its physics, never its notes.
Program linked_to(const Program& decision, const Program& p) {
    Program out = p;
    const SearchNotes& from = decision.notes;
    out.notes.decision_point = from.decision_point;
    out.notes.decision_velocity = from.decision_velocity;
    out.notes.decision_point_source = from.decision_point_source;
    out.notes.decision_point_tick = from.decision_point_tick;
    out.notes.deferred_side = from.deferred_side;
    out.notes.decision_turnaround = from.decision_turnaround;
    return out;
}

// Whether `search`'s screen passes `p` as a move of `decision`, leaving its analysis in the gate's cache.
bool passes(const NodeSearch& search, const Program& decision, const Program& p) {
    Program linked = linked_to(decision, p);
    NodeEffects effects;
    return !search.screen(linked, effects);
}

// `groups` from `decision` with only what `search`'s screen passes, as the live search keeps them: each run-prepared
// base and each move.
std::vector<PreparedMoves> screened(const NodeSearch& search, const Program& decision,
                                    std::vector<PreparedMoves> groups) {
    std::vector<PreparedMoves> out;
    for (PreparedMoves& g : groups) {
        if (duration(*g.base) > duration(decision) && !passes(search, decision, *g.base)) continue;
        std::vector<CompletedMove> kept;
        for (CompletedMove& m : g.moves)
            if (passes(search, decision, m.program)) kept.push_back(std::move(m));
        if (kept.empty()) continue;
        g.moves = std::move(kept);
        out.push_back(std::move(g));
    }
    return out;
}

// measure_moves over moves_after_runs from `decision`, each move measured right after its screen (and its run-prepared
// base's), as the hold measures a hop: a big expansion screened whole would evict earlier analyses from the gate's
// cache before they are read. Groups, their order and their sharing are measure_moves' own.
std::vector<PreparedMoves> measured(const NodeSearch& search, const Program& decision,
                                    const std::function<void()>& budget = kNoBudget) {
    std::vector<PreparedMoves> out;
    for (PreparedMoves& g : moves_after_runs(search, decision, kNoBudget)) {
        const bool runs = duration(*g.base) > duration(decision);
        std::optional<PreparedMoves> kept;
        for (CompletedMove& m : g.moves) {
            if ((runs && !passes(search, decision, *g.base)) || !passes(search, decision, m.program)) continue;
            std::vector<PreparedMoves> one =
                measure_moves(search, decision, {PreparedMoves{g.base, {std::move(m)}, std::nullopt}}, budget);
            if (one.empty()) continue;  // its move pruned, or its run position (then every move of the group)
            if (!kept) kept = std::move(one.front());
            else kept->moves.push_back(std::move(one.front().moves.front()));
        }
        if (kept) out.push_back(std::move(*kept));
    }
    return out;
}

// The group of `runs` plain runs, null without one.
const PreparedMoves* group_at(const Program& decision, const std::vector<PreparedMoves>& groups, std::int64_t runs) {
    for (const PreparedMoves& g : groups)
        if (duration(*g.base) - duration(decision) == runs) return &g;
    return nullptr;
}

// The region the prepared plan's rows named `name` bind at `state`, each side none bounds closed by `reach`.
Region wall_region(const GatePrepared& prepared, const std::string& name, std::int64_t state,
                   const SpaceBox* reach = nullptr) {
    Region out{-INFINITY, -INFINITY, INFINITY, INFINITY};
    for (const ConstraintRow& row : prepared.result.plan.walls) {
        if (row.name != name || row.t1 != state || row.t2 || row.mode == ConstraintMode::y) continue;
        const std::size_t axis = row.mode == ConstraintMode::x ? 0 : 1;
        if (row.cmp == Comparison::greater_equal) out[axis] = std::max(out[axis], row.rhs);
        else out[axis + 2] = std::min(out[axis + 2], row.rhs);
    }
    if (reach)
        for (std::size_t axis = 0; axis < 2; ++axis) {
            const Interval& range = axis == 0 ? reach->x : reach->z;
            if (std::isinf(out[axis])) out[axis] = range[0];
            if (std::isinf(out[axis + 2])) out[axis + 2] = range[1];
        }
    return out;
}

// The region every horizontal row the prepared plan binds at `state` alone bounds, whatever its name: all the rows that
// hold the player then.
Region tick_region(const GatePrepared& prepared, std::int64_t state) {
    Region out{-INFINITY, -INFINITY, INFINITY, INFINITY};
    for (const ConstraintRow& row : prepared.result.plan.walls) {
        if (row.t1 != state || (row.t2 && row.t2 != row.t1) ||
            (row.mode != ConstraintMode::x && row.mode != ConstraintMode::z))
            continue;
        const std::size_t axis = row.mode == ConstraintMode::x ? 0 : 1;
        if (row.cmp == Comparison::greater_equal) out[axis] = std::max(out[axis], row.rhs);
        else out[axis + 2] = std::min(out[axis + 2], row.rhs);
    }
    return out;
}

// The states the prepared plan's rows named `name` bind from `from` on.
std::set<std::int64_t> wall_states(const GatePrepared& prepared, const std::string& name, std::int64_t from = 0) {
    std::set<std::int64_t> out;
    for (const ConstraintRow& row : prepared.result.plan.walls)
        if (row.name == name && row.t1 && *row.t1 >= from) out.insert(*row.t1);
    return out;
}

// A measurement of natural_fit on `regions` from `decision` through `state`, its room through `via` when given.
void expect_measured(const FitMeasure& m, std::int64_t state, const Program& decision, const GateAnalysis& analysis,
                     const std::vector<Region>& regions, const std::vector<NumBox>& target,
                     const std::vector<Region>& via = {}) {
    EXPECT_EQ(state, m.state);
    EXPECT_FALSE(m.neutral);
    ASSERT_TRUE(m.fit);
    expect_same_fit(sliced_fit(decision, *analysis.envelopes.model, regions, target, duration(decision), state, via),
                    *m.fit);
}

// The ceiling a position of `program` at `state` is reached through: its route's upward contact's rectangles within
// every row at the hit, when the hit binds before `state` and after `decision`; none otherwise.
std::vector<Region> through_ceiling(const GatePrepared& prepared, const Program& program, const Program& decision,
                                    std::int64_t state) {
    for (const ContactEvent& e : prepared.result.route.profile.profile.contact_events) {
        if (e.axis != Axis::y || e.direction != 1 || !e.face) continue;
        const std::int64_t hit = contact_region_offset(e);
        if (hit >= state || hit < duration(decision)) continue;
        const Region bounds = rows_region(tick_rows(program.profile.position_constraints, hit));
        std::vector<Region> out;
        for (const Region& r : contact_regions(program.profile, e))
            if (const std::optional<Region> part = within(r, bounds)) out.push_back(*part);
        return out;
    }
    return {};
}

// A move's single landing contact in its prepared route from input `start`, its rectangle (the program's rows) and
// that plan's analysis.
struct Landed {
    std::shared_ptr<const GatePrepared> prepared;
    std::shared_ptr<const GateAnalysis> analysis;
    ContactEvent landing;
    std::vector<Region> regions;
};

Landed landed(FrontierRun& run, const Program& program, std::int64_t start) {
    const auto [prepared, analysis] = run.gate.analyzed(std::make_shared<const Program>(program));
    Landed out{prepared, analysis, {}, {}};
    if (!prepared) return out;
    int found = 0;
    for (const ContactEvent& e : prepared->result.route.profile.profile.contact_events)
        if (e.axis == Axis::y && e.direction == -1 && e.offset >= start) {
            out.landing = e;
            out.regions = contact_regions(program.profile, e);
            ++found;
        }
    EXPECT_EQ(1, found) << "landings from " << start;
    return out;
}

// Every measurement of `groups` in order: state, neutral, room, travel and verdict.
std::vector<std::tuple<std::int64_t, bool, double, double, bool>> fit_measures(const std::vector<PreparedMoves>& groups) {
    std::vector<std::tuple<std::int64_t, bool, double, double, bool>> out;
    const auto add = [&](const FitMeasure& m) {
        out.emplace_back(m.state, m.neutral, m.fit ? m.fit->room : -1., m.fit ? m.fit->travel : -1.,
                         m.fit && m.fit->fits);
    };
    for (const PreparedMoves& g : groups) {
        if (g.run_fit) add(*g.run_fit);
        for (const CompletedMove& m : g.moves) {
            if (!m.fit) continue;
            for (const CaseFit& c : m.fit->cases) add(c.measure);
            if (m.fit->landing) add(*m.fit->landing);
        }
    }
    return out;
}

// The gate work a measurement leaves alone: analyses (hits and misses), approach builds, reach checks
// and exclusions; a counter never counted reads zero.
std::map<std::string, std::int64_t> analysis_work(const InteractionGate& gate) {
    std::map<std::string, std::int64_t> out;
    for (const char* name : {"analysisHits", "analysisMisses", "approachBuilds"}) {
        const std::int64_t* found = gate.metrics().counts.find(std::string(name));
        out[name] = found ? *found : 0;
    }
    out["checked"] = gate.checked;
    out["exclusions"] = static_cast<std::int64_t>(gate.exclusions.size());
    return out;
}

Scene finish_beyond(const std::string& name);
Scene finish_beyond(Value raw);

TEST(MoveFitTests, MeasuringBuildsNoEnvelopes) {
    // One fresh run per scene: a measurement builds and asks no analysis, approach or choice, and screens nothing.
    for (const std::string& name : {"slab", "cancel", "lid"}) {
        SCOPED_TRACE(name);
        FrontierRun run(name == "slab"    ? stepup2()
                        : name == "lid" ? ceil35(4.3, 2.4)
                                        : finish_beyond("corner_jump_cancel"));
        run.guide_points = start_to_goal(run.scene);
        std::int64_t requests = 0, screens = 0;
        run.choices = [&](MovementType kind, const GenerationContext& context) {
            ++requests;
            return generate_choices(kind, context);
        };
        run.screen = [&](Program&) {
            ++screens;
            return Value{nullptr};
        };
        NodeSearch search = run.node_search();
        production_guides(run, search);
        const Program decision = start_on(run);
        const std::vector<PreparedMoves> raw =
            screened(search, decision, moves_after_runs(search, decision, kNoBudget));
        const std::map<std::string, std::int64_t> generated = analysis_work(run.gate);
        const std::int64_t asked = requests, screened_count = screens;
        ASSERT_GT(screens, 0);
        const std::vector<PreparedMoves> out = measure_moves(search, decision, raw, kNoBudget);
        EXPECT_EQ(generated, analysis_work(run.gate));
        EXPECT_EQ(asked, requests);
        EXPECT_EQ(screened_count, screens);
        EXPECT_EQ(prepared_ids(decision, raw), prepared_ids(decision, out));
        const auto measures = fit_measures(out);
        EXPECT_TRUE(std::any_of(measures.begin(), measures.end(), [](const auto& m) { return std::get<3>(m) > 0.; }));
        EXPECT_EQ(measures, fit_measures(measure_moves(search, decision, raw, kNoBudget)));
    }
    // A cold gate whose compiler doubles every magnitude: the fit travels by the gate's own coefficients, so compiling
    // elsewhere does not pass.
    FrontierRun run(stepup2());
    run.guide_points = start_to_goal(run.scene);
    NodeSearch search = run.node_search();
    production_guides(run, search);
    const Program decision = start_on(run);
    const std::vector<PreparedMoves> raw =
        screened(search, decision, moves_after_runs(search, decision, kNoBudget));
    const std::vector<PreparedMoves> plain = measure_moves(search, decision, raw, kNoBudget);
    FrontierRun stub(run.scene);
    stub.guide_points = run.guide_points;
    std::int64_t calls = 0;
    stub.gate.coefficient_compiler = [&](const CoefficientRequest& request) {
        ++calls;
        Coefficients out = compile_coefficients(request);
        for (double& m : out.magnitude) m *= 2.;
        return out;
    };
    NodeSearch doubled = stub.node_search();
    production_guides(stub, doubled);
    const std::vector<PreparedMoves> out =
        measure_moves(doubled, start_on(stub), screened(doubled, start_on(stub), raw), kNoBudget);
    EXPECT_GT(calls, 0);
    const std::vector<NumBox>& target = doubled.frame.guide_plan.sets.at(1);
    int landings = 0;
    for (std::size_t i = 0; i < out.size(); ++i)
        for (std::size_t j = 0; j < out[i].moves.size(); ++j) {
            const CompletedMove& m = out[i].moves[j];
            if (!m.fit || !m.fit->cases.empty() || !m.fit->landing || !m.fit->landing->fit) continue;
            ++landings;
            const Landed l = landed(stub, m.program, duration(*out[i].base));
            ASSERT_TRUE(l.analysis);
            expect_measured(*m.fit->landing, m.fit->landing->state, decision, *l.analysis, l.regions,
                            target);
            EXPECT_NE(plain[i].moves[j].fit->landing->fit->travel, m.fit->landing->fit->travel);
        }
    EXPECT_GT(landings, 0);
}

TEST(MoveFitTests, MeasuringKeepsEveryMoveInItsOrderWithItsSharing) {
    for (const std::string& name : {"lid", "corner_jump_cancel", "slab"}) {
        SCOPED_TRACE(name);
        FrontierRun run(name == "lid" ? ceil35(4.3, 2.4) : name == "slab" ? stepup2() : stepping_scene(name));
        run.guide_points = start_to_goal(run.scene);
        std::int64_t requests = 0, screens = 0;
        run.choices = [&](MovementType kind, const GenerationContext& context) {
            ++requests;
            return generate_choices(kind, context);
        };
        run.screen = [&](Program&) {
            ++screens;
            return Value{nullptr};
        };
        const NodeSearch search = run.node_search();
        const Program decision = start_on(run);
        const std::vector<PreparedMoves> raw =
            screened(search, decision, moves_after_runs(search, decision, kNoBudget));
        for (const PreparedMoves& g : raw) {
            EXPECT_FALSE(g.run_fit);
            for (const CompletedMove& m : g.moves) EXPECT_FALSE(m.fit);
        }
        std::int64_t calls = 0;
        const std::int64_t generated = requests, screened_count = screens;
        const std::vector<PreparedMoves> out = measure_moves(search, decision, raw, [&] { ++calls; });
        EXPECT_EQ(generated, requests) << "measuring requested choices";
        EXPECT_EQ(screened_count, screens) << "measuring screened";
        EXPECT_EQ(prepared_ids(decision, raw), prepared_ids(decision, out));
        ASSERT_EQ(raw.size(), out.size());
        bool any = false;
        for (std::size_t i = 0; i < raw.size(); ++i) {
            EXPECT_EQ(raw[i].base.get(), out[i].base.get());
            ASSERT_EQ(raw[i].moves.size(), out[i].moves.size());
            for (std::size_t j = 0; j < raw[i].moves.size(); ++j) {
                const CompletedMove &a = raw[i].moves[j], &b = out[i].moves[j];
                EXPECT_TRUE(json_eq(to_value(a.program), to_value(b.program)));
                EXPECT_TRUE(json_eq(to_value(a.first), to_value(b.first)));
                any = any || b.fit;
            }
        }
        EXPECT_TRUE(any) << "nothing measured";
        // The same measurements again; a deadline part way leaves nothing, and a retry measures the same.
        const auto measures = fit_measures;
        EXPECT_EQ(measures(out), measures(measure_moves(search, decision, raw, kNoBudget)));
        ASSERT_GT(calls, 1);
        std::int64_t left = calls / 2;
        EXPECT_THROW(measure_moves(search, decision, raw,
                                   [&] {
                                       if (--left < 0) throw Timeout(Termination::deadline);
                                   }),
                     Timeout);
        EXPECT_EQ(measures(out), measures(measure_moves(search, decision, raw, kNoBudget)));
        // Without a guide every move stays, unmeasured.
        FrontierRun bare(run.scene);
        const NodeSearch unguided = bare.node_search();
        const Program root = start_on(bare);
        const std::vector<PreparedMoves> moves = moves_after_runs(unguided, root, kNoBudget);
        const std::vector<PreparedMoves> plain = measure_moves(unguided, root, moves, kNoBudget);
        EXPECT_EQ(prepared_ids(root, moves), prepared_ids(root, plain));
        EXPECT_TRUE(measures(plain).empty());
    }
}

// The measured hops of one frame start by the path the hold took to them, and its other jumps with a landing. Every hop
// is a whole move (a ceiling hit's or corner jump cancel's included), measured by its rows. A ceiling hit's hop is
// also counted by its two parts: held by its ceiling alone, held by its landing alone, or fitting with both; or with
// its hit at the decision itself, where the ceiling part is neutral.
struct HoldPaths {
    int fitting = 0, held = 0, case_end = 0, others = 0;
    int ceiling_held = 0, landing_held = 0, ceiling_fitting = 0, ceiling_neutral = 0;
    int over = 0;  // onto a pretend face over the decision's, past a corner
};

// Every jump of `run`'s frame start in an expansion of each type, checked against measure_moves from the same decision
// with no runs. A hop by what the expansion reports (a jump whose landings are all on the decision's face: a grounded
// child on it, or a flight with a landing and none on another face) is matched to its one prepared move (the same
// program, or a landing of the same flight at the hop's ticks), whose route's last landing contact must be on that
// face. Its fit is the move's destination measure, the hold's outcome follows it, and it equals natural_fit over the
// analysis's own model on that contact's rectangles (a corner area merged with the landing is those too) within every
// row at the destination's state, outside the code the two share. A ceiling hit's hop is also measured on its ceiling
// rectangle at its hit (the route's upward contact, held the same way), its landing's room runs through that rectangle,
// and it is queued only when both fit. Any other jump has no fit.
void expect_hold_matches_prepared_fit(FrontierRun& run, const NodeSearch& search, HoldPaths& paths) {
    const Program root = start_on(run);
    const std::int64_t start = duration(root);
    const std::string face = support(root);
    const std::vector<NumBox>& target = search.frame.guide_plan.sets.at(1);
    const std::vector<PreparedMoves> groups = measured(search, root);
    const PreparedMoves* now = group_at(root, groups, 0);
    const double x = run.scene.initial.position[0], z = run.scene.initial.position[2];
    for (const MovementType kind : {MovementType::normal, MovementType::ceiling, MovementType::stepping}) {
        const std::vector<ProposalRecord> proposals =
            expand_type(search, root, kind, {x, x, z, z}, true, {}, kNoBudget);
        for (const ProposalRecord& r : proposals) {
            if (!r.child || !r.ordinary || r.outcome == ProposalOutcome::held_backward) continue;
            const Program& child = *r.child;
            SCOPED_TRACE(move_text(child));
            EXPECT_TRUE(child.profile.grounded.back());  // every move is whole
            const std::int64_t landed = duration(child) - start;  // a whole move lands at its end
            const bool hop = child.profile.jump.at(start) && r.ordinary->landings.empty() && support(child) == face;
            const std::optional<Launch> end = search.anchors->takeoff_launch(child);
            if (child.profile.jump.at(start) && end && !end->supported && end->face == face) {
                // Past a corner onto a pretend face over the decision's: a hop, measured at its landing on that face.
                ASSERT_TRUE(r.ordinary->fit && now);
                const auto same = std::find_if(now->moves.begin(), now->moves.end(), [&](const CompletedMove& m) {
                    return program_key(m.program) == program_key(child);
                });
                ASSERT_NE(now->moves.end(), same);
                const std::vector<CaseFit>& cases = same->fit.value().cases;
                const auto below = std::find_if(cases.begin(), cases.end(), [&](const CaseFit& c) {
                    return c.input + 1 == duration(child) && !c.after;
                });
                ASSERT_NE(cases.end(), below);
                const NaturalFit &hold = r.ordinary->fit->fit, &prepared_fit = below->measure.fit.value();
                EXPECT_EQ(face, r.ordinary->fit->face);
                EXPECT_EQ(prepared_fit.room, hold.room);
                EXPECT_EQ(prepared_fit.travel, hold.travel);
                EXPECT_EQ(hold.fits ? ProposalOutcome::queued : ProposalOutcome::held, r.outcome);
                ++paths.over;
                continue;
            }
            if (!hop) {
                EXPECT_FALSE(r.ordinary->fit);
                if (child.profile.jump.at(start)) ++paths.others;
                continue;
            }
            const std::string key = program_key(child);
            ASSERT_TRUE(now);
            std::vector<const CompletedMove*> same;
            for (const CompletedMove& m : now->moves)
                if (jumps_first(m) && support(m.program) == face &&
                    duration(m.program) == start + landed && program_key(m.program) == key)
                    same.push_back(&m);
            ASSERT_EQ(1u, same.size());
            const CompletedMove& m = *same.front();
            const auto [prepared, analysis] = run.gate.analyzed(std::make_shared<const Program>(m.program));
            ASSERT_TRUE(prepared && analysis);
            const ContactEvent *landing = nullptr, *ceiling = nullptr;
            for (const ContactEvent& e : prepared->result.route.profile.profile.contact_events)
                if (e.axis == Axis::y && e.face) (e.direction == -1 ? landing : ceiling) = &e;
            ASSERT_TRUE(landing);
            EXPECT_EQ(face, *landing->face);
            ASSERT_TRUE(m.fit);
            const FitMeasure* at = m.fit->landing                ? &*m.fit->landing
                                   : m.fit->destination_case ? &m.fit->cases.at(*m.fit->destination_case).measure
                                                             : nullptr;
            ASSERT_TRUE(at && at->fit && r.ordinary->fit);
            const HopFit& fit = *r.ordinary->fit;
            expect_same_fit(*at->fit, fit.fit);
            EXPECT_EQ(face, fit.face);
            EXPECT_EQ(landed, fit.total);
            EXPECT_EQ(fit.fit.fits && (!fit.ceiling || fit.ceiling->fits) ? ProposalOutcome::queued
                                                                           : ProposalOutcome::held,
                      r.outcome);
            // A contact's rectangles within every row at `state`.
            const auto held_at = [&](const ContactEvent& e, std::int64_t state) {
                const Region bounds = rows_region(tick_rows(m.program.profile.position_constraints, state));
                std::vector<Region> regions;
                for (const Region& r : contact_regions(m.program.profile, e))
                    if (const std::optional<Region> part = within(r, bounds)) regions.push_back(*part);
                return regions;
            };
            const std::vector<Region> via = through_ceiling(*prepared, m.program, root, at->state);
            EXPECT_EQ(static_cast<bool>(ceiling), static_cast<bool>(m.fit->ceiling));
            EXPECT_EQ(static_cast<bool>(ceiling), !via.empty());
            // A hit at the decision itself is neutral (no travel yet), so the hop carries no ceiling part.
            const bool neutral = ceiling && contact_region_offset(*ceiling) == start;
            EXPECT_EQ(ceiling && !neutral, static_cast<bool>(fit.ceiling));
            if (neutral) ++paths.ceiling_neutral;
            if (ceiling && !neutral && fit.ceiling && m.fit->ceiling) {
                const std::int64_t hit = contact_region_offset(*ceiling);
                EXPECT_EQ(hit, m.fit->ceiling->state);
                expect_same_fit(*m.fit->ceiling->fit, *fit.ceiling);
                expect_same_fit(sliced_fit(root, *analysis->envelopes.model, via, target, start, hit), *fit.ceiling);
                if (!fit.ceiling->fits && fit.fit.fits) ++paths.ceiling_held;
                if (fit.ceiling->fits && !fit.fit.fits) ++paths.landing_held;
                if (fit.ceiling->fits && fit.fit.fits) ++paths.ceiling_fitting;
            }
            expect_same_fit(sliced_fit(root, *analysis->envelopes.model, held_at(*landing, at->state), target, start,
                                       at->state, via),
                            fit.fit);
            ++(hop_fits(fit) ? paths.fitting : paths.held);
            if (!m.fit->landing) ++paths.case_end;
        }
    }
}

// A lid at `lid` over all of start (x 0-1.5, z 0-2, top 2), the goal far off at x 9: start's jumps hit the lid.
Scene lidded(double lid) {
    return prepare_scene(request("[-10, -8, -10, 20, 12, 10]",
                                 R"({"position": [1, 2, 1], "velocity": [0, -0.0784000015258789, 0], "yaw": -90})",
                                 {block("start", box({0, 1, 0, 1.5, 2, 2})),
                                  block("lid", box({0, lid, 0, 1.5, lid + 1, 2})),
                                  block("goal", box({9, 2, 0, 10, 3, 2}))},
                                 R"({"types": ["normal", "ceiling"], "maxInputs": 40})"));
}

// The lid at 4.3 over long_start's x- end (blocks x 1.6-2 and z 0 to `lid_z`, player space x 1.3-2.3 and z -0.3 to
// lid_z + 0.3), the player starting at (`x`, 1) (past the lid at x 1): a hop that hits it lands back on start nearer
// than a free jump reaches.
Scene lid_over_long_start(double x = 1., double lid_z = 2.) {
    const std::string initial =
        R"({"position": [)" + float_text(x) + R"(, 2, 1], "velocity": [0, -0.0784000015258789, 0], "yaw": -90})";
    return prepare_scene(request("[-10, -8, -10, 40, 12, 10]", initial.c_str(),
                                 {block("start", box({0, 1, 0, 20, 2, 2})),
                                  block("lid", box({1.6, 4.3, 0, 2, 5.3, lid_z})),
                                  block("goal", box({30, 2, 0, 31, 3, 2}))},
                                 R"({"types": ["normal", "ceiling"], "maxInputs": 40})"));
}

TEST(MoveFitTests, TheHoldAndThePreparedFitAgreeOnEveryJump) {
    // Each scene is there for a path through the hold: a grounded hop that fits (step_request) or is held (step35 from
    // x 1, where the goal clips start into three rectangles: the hops onto the main one and the +z strip are held, the
    // one onto the -z strip lands far enough back to fit); a ceiling hit's hop back onto start alone, under a higher
    // and a lower lid (hit at the decision itself, a neutral ceiling part), over a long start under a lid past the
    // start position, and starting under that lid by
    // its +x edge, which leaves the ceiling part too little room; a corner jump cancel (corner_jump_cancel with start
    // run under its landing and the goal moved off) whose flush landing back on start is its case's position after; and
    // every stepping fixture's frame start, whose moves also land on other faces. Each scene must still find its paths,
    // so none passes empty.
    const Scene lid_long = lid_over_long_start();
    Value cancel = key(test::stepping_fixture("corner_jump_cancel"), "request");
    cancel = test::replaced(cancel, {"blocks", "0", "boxes", "0", "3"}, real(3.));
    cancel = test::replaced(cancel, {"blocks", "2", "boxes", "0", "0"}, real(9.));
    cancel = test::replaced(cancel, {"blocks", "2", "boxes", "0", "3"}, real(11.));
    const Scene cancel_scene = prepare_scene(
        object(with(fields(cancel), "movementSearch", json(R"({"types": ["normal", "ceiling", "stepping"]})"))));
    // Each scene's guide (none: start to the goal's middle; step_request takes the production guides) and paths
    // {fitting, held, case_end, others}. A move onto a face of several rectangles counts once per rectangle, but for
    // duplicates and those whose own places the screen rules out (duplicate_moves).
    using Guide = std::optional<std::vector<GuidePoint>>;
    std::vector<std::tuple<std::string, Scene, Guide, HoldPaths>> scenes{
        {"step_request", prepare_scene(step_request()), std::nullopt, {1, 0, 0, 0}},
        {"step35 from x 1", step35_from(1.), std::vector<GuidePoint>{GuidePoint{1., 1., .5}, GuidePoint{4., 2., 0.}},
         {1, 2, 0, 1}},
        {"lid at 4.3", lidded(4.3), std::nullopt, {0, 2, 0, 0}},
        {"lid at 4", lidded(4.), std::nullopt, {1, 1, 0, 0}},
        {"lid over a long start", lid_long, std::nullopt, {2, 0, 0, 0}},
        {"under a long start's lid by its +x edge", lid_over_long_start(2.2), std::nullopt, {1, 1, 0, 0}},
        {"cancel onto start", cancel_scene, std::nullopt, {4, 1, 1, 7}}};
    // Each fixture's {fitting, held, case_end, others}. A grind's or corner jump cancel's whole move back onto start is
    // a hop too (the cancel's ends at its position after, on its jump tick).
    for (const auto& [name, paths] : std::vector<std::pair<std::string, HoldPaths>>{
             {"blip", {1, 1, 0, 4}}, {"blip_up", {0, 1, 0, 13}}, {"corner_blip", {0, 1, 0, 12}},
             {"corner_blip_up", {0, 1, 0, 12}}, {"corner_jump_cancel", {1, 3, 1, 11}},
             {"grind", {0, 2, 0, 2}}, {"normal_step", {0, 1, 0, 4}}, {"slab_boost", {0, 1, 0, 4}}})
        scenes.emplace_back(name, stepping_scene(name), std::nullopt, paths);
    // A ceiling hit's hop through each of its paths, somewhere among the scenes (counted, so a scene that stops
    // reaching one fails): held by its ceiling alone, by its landing alone, fitting with both, and hitting at the
    // decision itself. Also the hops onto a pretend face over the start.
    HoldPaths ceilings;
    for (const auto& [name, scene, guide, expected] : scenes) {
        SCOPED_TRACE(name);
        FrontierRun run(scene);
        run.guide_points = guide ? *guide : start_to_goal(scene);
        NodeSearch search = run.node_search();
        search.screen_fn = {};
        if (name == "step_request") production_guides(run, search);
        HoldPaths paths;
        expect_hold_matches_prepared_fit(run, search, paths);
        ceilings.ceiling_held += paths.ceiling_held;
        ceilings.landing_held += paths.landing_held;
        ceilings.ceiling_fitting += paths.ceiling_fitting;
        ceilings.ceiling_neutral += paths.ceiling_neutral;
        EXPECT_EQ(expected.fitting, paths.fitting);
        EXPECT_EQ(expected.held, paths.held);
        EXPECT_EQ(expected.case_end, paths.case_end);
        EXPECT_EQ(expected.others, paths.others + paths.over);  // jumps that do not end on the face itself
        ceilings.over += paths.over;
    }
    EXPECT_GT(ceilings.over, 0);
    EXPECT_GT(ceilings.ceiling_held, 0);
    EXPECT_GT(ceilings.landing_held, 0);
    EXPECT_GT(ceilings.ceiling_fitting, 0);
    EXPECT_GT(ceilings.ceiling_neutral, 0);
}

// A start face running far along x, with the task beyond it: every jump from the frame start lands back on start.
Scene long_start() {
    return prepare_scene(request("[-10, -8, -10, 40, 12, 10]",
                                 R"({"position": [1, 2, 1], "velocity": [0, -0.0784000015258789, 0], "yaw": -90})",
                                 {block("start", box({0, 1, 0, 20, 2, 2})), block("goal", box({30, 2, 0, 31, 3, 2}))},
                                 R"({"types": ["normal"]})"));
}

TEST(MoveFitTests, TheHoldBuildsNoEnvelopes) {
    // Every analysis an expansion with a measured hop builds is one of generation's approaches.
    FrontierRun run(long_start());
    run.guide_points = start_to_goal(run.scene);
    NodeSearch search = run.node_search();
    search.screen_fn = [](Program&, NodeEffects&) { return std::optional<ScreenProof>{}; };
    const Program root = start_on(run);
    const double x = run.scene.initial.position[0], z = run.scene.initial.position[2];
    const std::map<std::string, std::int64_t> before = analysis_work(run.gate);
    const std::vector<ProposalRecord> records =
        expand_type(search, root, MovementType::normal, {x, x, z, z}, true, {}, kNoBudget);
    const std::map<std::string, std::int64_t> after = analysis_work(run.gate);
    const auto hops = std::count_if(records.begin(), records.end(),
                                    [](const ProposalRecord& r) { return r.ordinary && r.ordinary->fit; });
    EXPECT_GT(hops, 0);
    EXPECT_EQ(after.at("analysisMisses") - before.at("analysisMisses"),
              after.at("approachBuilds") - before.at("approachBuilds"));
}

// long_start with an arm along +z at its low x end: one L-shaped start face of two rectangles.
Scene l_start() {
    return prepare_scene(request("[-10, -8, -10, 40, 12, 20]",
                                 R"({"position": [1, 2, 1], "velocity": [0, -0.0784000015258789, 0], "yaw": -90})",
                                 {block("start", box({0, 1, 0, 20, 2, 2})), block("arm", box({0, 1, 2, 2, 2, 10})),
                                  block("goal", box({30, 2, 0, 31, 3, 2}))},
                                 R"({"types": ["normal"]})"));
}

// The jumps from the frame start that land back on start, with the real screen (no test screen).
struct ScreenedLandings {
    FrontierRun run;
    NodeSearch search;
    std::string start;
    std::vector<Program> landed;
    explicit ScreenedLandings(const Scene& scene) : run(scene) {
        run.guide_points = start_to_goal(run.scene);
        search = run.node_search();
        search.screen_fn = nullptr;
        start = run.gate.geometry().start_face(run.scene).name;
        const Program root = start_on(run);
        for (auto& [choice, program] : appended(run, search, root, root))
            if (program.profile.jump.at(0) && support(program) == start) {
                // A child carries its decision's point; the frame root's is the initial position.
                program.notes.decision_point = std::vector<double>{run.scene.initial.position[0],
                                                                   run.scene.initial.position[2]};
                landed.push_back(program);
            }
    }
    // The landing contact on start each program ends on.
    static ContactEvent& landing(Program& program) {
        for (auto e = program.profile.contact_events.rbegin(); e != program.profile.contact_events.rend(); ++e)
            if (e->axis == Axis::y && e->direction == -1) return *e;
        throw std::logic_error("no landing");
    }
};

TEST(NodeScreenTests, ALandingHeldInTheNotchContradictsItsRectangle) {
    // On an L-shaped face each landing is its own program whose rows hold one rectangle, so its reach can't lie in the
    // notch, off both rectangles, without contradicting them: the screen rejects it. Test data, not movement:
    // two rows at each landing's state hold the player 0.3 into the notch on both axes.
    ScreenedLandings s(l_start());
    ASSERT_FALSE(s.landed.empty());
    const std::vector<Region>& cover = s.run.gate.geometry().face(s.start).cover;
    ASSERT_EQ(2u, cover.size());
    const double x = std::min(cover[0][2], cover[1][2]) + .3, z = std::min(cover[0][3], cover[1][3]) + .3;
    for (const Region& r : cover) ASSERT_FALSE(r[0] <= x && x <= r[2] && r[1] <= z && z <= r[3]);  // off the face
    const Region bounds = bounding_region(cover);
    ASSERT_TRUE(bounds[0] <= x && x <= bounds[2] && bounds[1] <= z && z <= bounds[3]);  // in the notch
    for (Program program : s.landed) {
        NodeEffects untouched;
        EXPECT_FALSE(s.search.screen(program, untouched));  // the control: aims and passes
        const std::int64_t state = contact_region_offset(ScreenedLandings::landing(program));
        for (const auto& [mode, at] : {std::pair{ConstraintMode::x, x}, std::pair{ConstraintMode::z, z}}) {
            ConstraintRow row;
            row.cmp = Comparison::greater_equal;
            row.mode = mode;
            row.name = "test:notch";
            row.rhs = at;
            row.t1 = state;
            program.profile.position_constraints.push_back(row);
        }
        EXPECT_TRUE(s.run.gate.analysis(std::make_shared<const Program>(program))->envelopes.contradiction);
        NodeEffects effects;
        const std::optional<ScreenProof> proof = s.search.screen(program, effects);
        EXPECT_TRUE(proof);
    }
}

TEST(NodeScreenTests, AContradictedProgramIsRejectedByItsRelaxedSolve) {
    // Test data, not movement: a row at each landing's state 0.5 past what the program's reach allows contradicts its
    // envelopes, which the screen never builds: the relaxed solve rejects the program.
    ScreenedLandings s(long_start());
    ASSERT_FALSE(s.landed.empty());
    for (Program program : s.landed) {
        const std::int64_t state = contact_region_offset(ScreenedLandings::landing(program));
        const auto analysis = s.run.gate.analysis(std::make_shared<const Program>(program));
        ConstraintRow row;
        row.cmp = Comparison::greater_equal;
        row.mode = ConstraintMode::x;
        row.name = "test:past_reach";
        row.rhs = analysis->envelopes.states.at(static_cast<std::size_t>(state)).x[1] + .5;
        row.t1 = state;
        program.profile.position_constraints.push_back(row);
        NodeEffects effects;
        std::optional<ScreenProof> proof;
        ASSERT_NO_THROW(proof = s.search.screen(program, effects));
        ASSERT_TRUE(proof);
        EXPECT_EQ(ProofReason::disk_control_relaxation_infeasible, std::get<ProgramProof>(*proof).reason);
    }
}

// A ground case's position before its input `state`, from the plan: every row there, within one jump tick (0.7, the
// user's speed limit) of its position after (every row at the next state) on every side.
Region ground_band(const GatePrepared& prepared, std::int64_t state) {
    Region after = tick_region(prepared, state + 1);
    for (std::size_t axis = 0; axis < 2; ++axis) after[axis] -= .7, after[axis + 2] += .7;
    return within(tick_region(prepared, state), after).value();
}

// A corner case's area past its corner at `state`, from the plan: every row there (its crossing, its Z edge's outside
// and, along that edge, its tangent rows), open only on its far Z side.
Region corner_rows(const GatePrepared& prepared, std::int64_t state) { return tick_region(prepared, state); }

// The rectangle the rows hold on a face at a state: the rows' region `at` (the program's one rectangle there), or none
// when they leave nothing.
std::vector<Region> face_pieces(const Region& at) {
    if (const std::optional<Region> in = within(at, at)) return {*in};
    return {};
}

// The landing contact of `m`'s route from `start` whose region rows bind at `state`, if any.
const ContactEvent* landing_at(const GatePrepared& prepared, std::int64_t start, std::int64_t state) {
    for (const ContactEvent& e : prepared.result.route.profile.profile.contact_events)
        if (e.axis == Axis::y && e.direction == -1 && e.face && e.offset >= start && contact_region_offset(e) == state)
            return &e;
    return nullptr;
}

// `m`'s case position `c` (its case at `c.input`), from the plan: its own rectangles within every row of its state (a
// ground case's band, a corner's area, or the regions of a landing contact that binds at a corner's state); empty when
// nothing is left.
std::vector<Region> expected_position(const GatePrepared& prepared, const Program& base, const CompletedMove& m,
                                      const CaseFit& c) {
    const auto e = std::find_if(m.program.profile.case_events.begin(), m.program.profile.case_events.end(),
                                [&](const CaseEvent& event) { return event.input == c.input; });
    if (e == m.program.profile.case_events.end()) {
        ADD_FAILURE() << "no case at " << c.input;
        return {};
    }
    const Stepping s = stepping(*e);
    const auto one = [](const std::optional<Region>& r) {
        return r ? std::vector<Region>{*r} : std::vector<Region>{};
    };
    if (!c.after) {
        if (s.landing)
            return face_pieces(tick_region(prepared, s.landing->input));
        return one(within(ground_band(prepared, e->input), tick_region(prepared, e->input)));
    }
    if (s.after == After::top) return face_pieces(tick_region(prepared, s.state));
    if (const ContactEvent* landing = landing_at(prepared, duration(base), s.state)) {
        std::vector<Region> out;
        for (const Region& r : contact_regions(m.program.profile, *landing))
            if (const std::optional<Region> in = within(r, tick_region(prepared, s.state))) out.push_back(*in);
        return out;
    }
    return {corner_rows(prepared, s.state)};
}

// Measures `c` on expected_position at its state (input + 1 after, else its input): a kept move's position is never
// empty.
void expect_position(const GatePrepared& prepared, const GateAnalysis& analysis, const Program& decision,
                     const Program& base, const CompletedMove& m, const CaseFit& c, const std::vector<NumBox>& target) {
    if (c.measure.neutral) return;
    const std::vector<Region> regions = expected_position(prepared, base, m, c);
    ASSERT_FALSE(regions.empty()) << "a kept move's position is empty";
    const std::int64_t state = c.after ? c.input + 1 : c.input;
    expect_measured(c.measure, state, decision, analysis, regions, target,
                    through_ceiling(prepared, m.program, decision, state));
}

// `m`'s case position `c` when it is a ground case's lower position or the area past a corner (its own rows leave
// sides open there), checked as expect_position; false for any other position.
bool expect_owned_position(const GatePrepared& prepared, const GateAnalysis& analysis, const Program& decision,
                           const Program& base, const CompletedMove& m, const CaseFit& c,
                           const std::vector<NumBox>& target) {
    const auto e = std::find_if(m.program.profile.case_events.begin(), m.program.profile.case_events.end(),
                                [&](const CaseEvent& event) { return event.input == c.input; });
    if (e == m.program.profile.case_events.end()) {
        ADD_FAILURE() << "no case at " << c.input;
        return false;
    }
    const Stepping s = stepping(*e);
    if (c.after ? s.after != After::corner : s.landing || s.after == After::underside) return false;
    expect_position(prepared, analysis, decision, base, m, c, target);
    return true;
}

TEST(MoveFitTests, RunsAndASlabBoostAreMeasuredWhereTheirRowsBind) {
    // stepup2 after three runs: the last run's support rows bind start at 2, the boost's outside row start at 3 and
    // its region rows slab at 4, where its landing's rows bind too (one measurement); the move completes at 5.
    for (const bool production : {false, true}) {
        SCOPED_TRACE(production ? "production guides" : "a point guide");
        FrontierRun run(stepup2());
        run.guide_points = start_to_goal(run.scene);
        NodeSearch search = run.node_search();
        if (production) production_guides(run, search);
        const std::vector<NumBox>& target = search.frame.guide_plan.sets.at(1);
        const Program decision = start_on(run);
        const std::vector<PreparedMoves> groups = measured(search, decision);
        // run fit, boost lower, boost upper at p = 3: start's face has the room for the runs toward the point guide
        // only, the boost's band before its input misses, and slab's region has the room.
        const std::vector<bool> verdicts{!production, false, true};
        for (const std::int64_t runs : {0, 1, 3}) {
            SCOPED_TRACE(runs);
            const PreparedMoves* g = group_at(decision, groups, runs);
            ASSERT_TRUE(g);
            if (runs == 0) {
                EXPECT_FALSE(g->run_fit);
            } else {
                const auto [base_prepared, base_analysis] = run.gate.analyzed(g->base);
                ASSERT_TRUE(base_prepared && base_analysis);
                ASSERT_TRUE(g->run_fit);
                const std::int64_t last = *wall_states(*base_prepared, "contact:region").rbegin();
                EXPECT_EQ(runs - 1, last);
                if (runs == 1) {
                    EXPECT_TRUE(g->run_fit->neutral && !g->run_fit->fit);
                    EXPECT_EQ(0, g->run_fit->state);
                } else {
                    expect_measured(*g->run_fit, last, decision, *base_analysis,
                                    contact_regions(g->base->profile,
                                                    base_prepared->result.route.profile.profile.contact_events.back()),
                                    target);
                    EXPECT_EQ(verdicts[0], g->run_fit->fit->fits);
                }
            }
            int boosts = 0, steps = 0;
            for (const CompletedMove& m : g->moves) {
                if (has_case(m.first.profile, MovementCase::normal_step)) {
                    ++steps;
                    EXPECT_FALSE(m.fit) << "a walking step";
                }
                if (!has_case(m.first.profile, MovementCase::slab_boost)) continue;
                ++boosts;
                EXPECT_EQ(runs + 2, duration(m.program));
                const Landed l = landed(run, m.program, runs);
                ASSERT_TRUE(l.analysis);
                ASSERT_TRUE(m.fit);
                const TransferFit& fit = *m.fit;
                ASSERT_EQ(2u, fit.cases.size()) << "a third measurement";
                EXPECT_FALSE(fit.landing);
                EXPECT_EQ(std::optional<std::size_t>{1}, fit.destination_case);
                EXPECT_EQ(runs, fit.cases[0].input);
                EXPECT_EQ(runs, fit.cases[1].input);
                EXPECT_FALSE(fit.cases[0].after);
                EXPECT_TRUE(fit.cases[1].after);
                EXPECT_EQ(runs, *wall_states(*l.prepared, "case:outside", runs).begin());
                const std::int64_t upper = runs + 1;
                EXPECT_EQ(std::set<std::int64_t>{upper}, wall_states(*l.prepared, "case:region"));
                EXPECT_EQ(upper, contact_region_offset(l.landing)) << "the landing's rows bind with the case's";
                if (runs == 0) {
                    EXPECT_TRUE(fit.cases[0].measure.neutral && !fit.cases[0].measure.fit);
                    EXPECT_EQ(0, fit.cases[0].measure.state);
                } else {
                    // The band within a jump tick of the top's rectangle on every side: start's own extent never
                    // cuts it.
                    const Region band = ground_band(*l.prepared, runs);
                    EXPECT_TRUE(std::none_of(band.begin(), band.end(), [](double v) { return std::isinf(v); }));
                    EXPECT_TRUE(expect_owned_position(*l.prepared, *l.analysis, decision, *g->base, m,
                                                      fit.cases[0], target));
                }
                expect_measured(fit.cases[1].measure, upper, decision, *l.analysis,
                                {wall_region(*l.prepared, "case:region", upper)}, target);
                if (runs == 3) {
                    EXPECT_EQ(verdicts[1], fit.cases[0].measure.fit->fits);
                    EXPECT_EQ(verdicts[2], fit.cases[1].measure.fit->fits);
                    EXPECT_EQ(std::optional<bool>{verdicts[1] && verdicts[2]}, case_fits(fit, runs));
                }
            }
            EXPECT_GT(boosts, 0);
            if (runs == 3) EXPECT_GT(steps, 0);
        }
    }
    {
        // After eight and nine runs a boost crosses start's z+ edge: the last run's support rows bind start at p - 1,
        // the boost's outside row z >= 2.3001 at p (past start's z <= 2.2999: support is read before the motion) and
        // its region rows slab at p + 1. Its lower position is the band past that edge, within a jump tick of slab: it
        // fits both times. The upper misses both times.
        SCOPED_TRACE("z+ boost, production guides");
        FrontierRun run(stepup2());
        run.guide_points = start_to_goal(run.scene);
        NodeSearch search = run.node_search();
        production_guides(run, search);
        const std::vector<NumBox>& target = search.frame.guide_plan.sets.at(1);
        const Program decision = start_on(run);
        const std::vector<PreparedMoves> groups = measured(search, decision);
        for (const std::int64_t runs : {8, 9}) {
            SCOPED_TRACE(runs);
            const PreparedMoves* g = group_at(decision, groups, runs);
            ASSERT_TRUE(g && g->run_fit);
            EXPECT_EQ(runs - 1, g->run_fit->state);
            int boosts = 0, found = 0;
            for (const CompletedMove& m : g->moves) {
                if (!has_case(m.first.profile, MovementCase::slab_boost)) continue;
                ++boosts;
                const Landed l = landed(run, m.program, runs);
                ASSERT_TRUE(l.analysis && m.fit);
                if (!(ground_band(*l.prepared, runs)[1] > 0)) continue;  // the z+ edge's outside row
                ++found;
                const TransferFit& fit = *m.fit;
                ASSERT_EQ(2u, fit.cases.size());
                // The last run's support; the landing on slab has no rows of its own, its rectangle is the case's
                // region rows.
                EXPECT_EQ(std::set<std::int64_t>{runs - 1}, wall_states(*l.prepared, "contact:region", runs - 1));
                EXPECT_EQ(std::set<std::int64_t>{runs}, wall_states(*l.prepared, "case:outside", runs - 1));
                EXPECT_EQ(std::set<std::int64_t>{runs + 1}, wall_states(*l.prepared, "case:region"));
                EXPECT_TRUE(expect_owned_position(*l.prepared, *l.analysis, decision, *g->base, m,
                                                  fit.cases[0], target));
                ASSERT_TRUE(fit.cases[0].measure.fit);
                EXPECT_TRUE(fit.cases[0].measure.fit->fits);
                expect_measured(fit.cases[1].measure, runs + 1, decision, *l.analysis,
                                {wall_region(*l.prepared, "case:region", runs + 1)}, target);
                EXPECT_FALSE(fit.cases[1].measure.fit->fits);
                EXPECT_EQ(std::optional<bool>{false}, case_fits(fit, runs));
            }
            EXPECT_EQ(2, boosts) << "both slab entries";
            EXPECT_EQ(1, found);
        }
    }
    // With slab the next anchor (goal still the task) the boost onto it is the jump being prepared for: no transfer fit,
    // and the runs keep theirs.
    FrontierRun run(stepup2());
    run.guide_points = start_to_goal(run.scene);
    NodeSearch search = run.node_search();
    search.frame.anchors = {"slab"};
    search.frame.group_end = 1;
    GuidePlan& plan = search.frame.guide_plan;
    plan.anchors.insert(plan.anchors.begin() + 1, "slab");
    plan.points.insert(plan.points.begin() + 1, GuidePoint{1.5, 1.5, .5});
    plan.sets.insert(plan.sets.begin() + 1, std::vector<NumBox>{{1.5, 1.5, .5, 1.5, 1.5, .5}});
    const Program decision = start_on(run);
    EXPECT_EQ("slab", run.anchors.next_anchor(decision, search.frame.anchors, search.frame.task_face));
    const std::vector<PreparedMoves> groups = measured(search, decision);
    const PreparedMoves* g = group_at(decision, groups, 3);
    ASSERT_TRUE(g && g->run_fit && g->run_fit->fit);
    EXPECT_EQ(2, g->run_fit->state);
    int boosts = 0;
    for (const CompletedMove& m : g->moves)
        if (has_case(m.first.profile, MovementCase::slab_boost)) {
            ++boosts;
            EXPECT_FALSE(m.fit);
        }
    EXPECT_GT(boosts, 0);
}

TEST(MoveFitTests, EachLandingOfACeilingHitIsMeasuredAtItsOwnRows) {
    FrontierRun run(ceil35(4.3, 2.4));
    run.guide_points = start_to_goal(run.scene);
    NodeSearch search = run.node_search();
    const std::vector<NumBox>& target = search.frame.guide_plan.sets.at(1);
    const Program root = start_on(run);
    // One run: the ceiling hit's whole moves land on low, roof, start and ledge, each measured where its own landing
    // rows bind, its room running through the lid. The room runs to ledge's far part, though at state 4 the player gets
    // only to x 1.93 of it: the fit judges the room a move leaves, not its reach.
    const std::map<std::string, std::pair<std::int64_t, bool>> expected{
        {"low", {13, false}}, {"roof", {8, true}}, {"start", {6, false}}, {"ledge", {4, true}}};
    // The ceiling hit's land ending on `face` after `runs` runs from `decision`, at `state`; at the frame start the hit
    // lands on all four.
    const auto check = [&](const Program& decision, std::int64_t runs, const std::string& face, std::int64_t state,
                           std::optional<bool> fits) {
        const std::vector<PreparedMoves> groups = measured(search, decision);
        const PreparedMoves* g = group_at(decision, groups, runs);
        ASSERT_TRUE(g);
        std::set<std::string> faces;  // the ceiling hit's whole moves' landings
        for (const CompletedMove& m : g->moves)
            if (hits_ceiling(m.first)) faces.insert(support(m.program));
        if (runs == 1 && &decision == &root)
            ASSERT_TRUE(faces.count("low") && faces.count("roof") && faces.count("start") && faces.count("ledge"))
                << "no ceiling hit landing on all four";
        int found = 0;
        for (const CompletedMove& m : g->moves) {
            // The ceiling hit's land endings (a blip onto a face has no landing contact of its own).
            if (!hits_ceiling(m.first) || !m.first.profile.case_events.empty() || support(m.program) != face) continue;
            ++found;
            const std::int64_t start = duration(*g->base);
            const Landed l = landed(run, m.program, start);
            ASSERT_TRUE(l.analysis);
            EXPECT_EQ(std::set<std::int64_t>{state}, region_row_states(*l.prepared, l.regions, start));
            EXPECT_EQ(state + 1, duration(m.program));
            ASSERT_TRUE(m.fit && m.fit->landing);
            EXPECT_TRUE(m.fit->cases.empty());
            const std::vector<Region> via = through_ceiling(*l.prepared, m.program, decision, state);
            EXPECT_FALSE(via.empty()) << "a ceiling hit's landing is reached through its ceiling";
            expect_measured(*m.fit->landing, state, decision, *l.analysis, l.regions, target, via);
            if (fits) EXPECT_EQ(*fits, m.fit->landing->fit->fits);
        }
        EXPECT_EQ(1, found) << face;
    };
    for (const auto& [face, at] : expected) {
        SCOPED_TRACE(face);
        check(root, 1, face, at.first, at.second);
    }
    // The roof has the room after four runs too.
    check(root, 4, "roof", 11, true);
    // From a decision six inputs in: one run and the ceiling hit's roof landing slice the model over [6, 14), not from
    // the base.
    const std::vector<CompletedMove> moves = complete_moves(search, root, root, kNoBudget);
    const auto six = std::find_if(moves.begin(), moves.end(), [](const CompletedMove& m) {
        return duration(m.program) == 6 && support(m.program) == "start";
    });
    ASSERT_NE(moves.end(), six);
    Program prior = six->program;  // test annotations, no solved witness
    prior.notes.decision_point = std::vector<double>{1.2, .9};
    prior.notes.decision_velocity = std::vector<double>{.05, .14};
    check(prior, 1, "roof", 14, std::nullopt);
}

TEST(MoveFitTests, ACeilingHitsMoveIsFitToTheCeilingThenThroughIt) {
    // Every measured whole move from the frame start, at every run count, against the helpers outside the code they
    // share: a ceiling hit's (its route's upward contact) is measured on its rectangle at its hit, within every row
    // there, over the inputs from the decision to the hit (neutral when it binds at the
    // decision itself), and its destination's room runs through that rectangle; a grind's or a corner jump cancel's
    // (an underside or corner case, no upward contact) has no ceiling part. Counts each cell, so a scene that stops
    // reaching one fails.
    std::map<std::string, int> cells;
    const std::vector<std::pair<std::string, Scene>> scenes{
        {"ceil35 lid", ceil35(4.3, 2.4)},          {"lid at 4.3", lidded(4.3)},
        {"lid at 4", lidded(4.)},                  {"lid over a long start", lid_over_long_start()},
        {"by the lid's edge", lid_over_long_start(2.2)},
        // A lid only to the -z side (player space z up to 0.8): from z 1, a hop under it turns toward -z and back.
        {"a lid beside the way", lid_over_long_start(1., .5)},
        {"grind", stepping_scene("grind")},
        {"corner_jump_cancel", stepping_scene("corner_jump_cancel")}};
    for (const auto& [name, scene] : scenes) {
        SCOPED_TRACE(name);
        FrontierRun run(scene);
        run.guide_points = start_to_goal(run.scene);
        NodeSearch search = run.node_search();
        const std::vector<NumBox>& target = search.frame.guide_plan.sets.at(1);
        const Program decision = start_on(run);
        const std::int64_t start = duration(decision);
        for (const PreparedMoves& g : measured(search, decision))
            for (const CompletedMove& m : g.moves) {
                if (!m.fit) continue;
                SCOPED_TRACE(move_text(m.program));
                const auto [prepared, analysis] = run.gate.analyzed(std::make_shared<const Program>(m.program));
                const ContactEvent* hit = nullptr;
                for (const ContactEvent& e : prepared->result.route.profile.profile.contact_events)
                    if (e.axis == Axis::y && e.direction == 1 && e.face) hit = &e;
                const bool cancelled = has_case(m.first.profile, MovementCase::grind) ||
                                       has_case(m.first.profile, MovementCase::corner_jump_cancel);
                if (!hit) {
                    EXPECT_FALSE(m.fit->ceiling);
                    if (cancelled) ++cells["grind or cancel, no ceiling part"];
                    continue;
                }
                EXPECT_FALSE(cancelled);
                ASSERT_TRUE(m.fit->ceiling);
                const std::int64_t state = contact_region_offset(*hit);
                EXPECT_EQ(state, m.fit->ceiling->state);
                const std::vector<Region> via = through_ceiling(*prepared, m.program, decision, state + 1);
                ASSERT_FALSE(via.empty());
                if (state == start) {
                    EXPECT_TRUE(m.fit->ceiling->neutral && !m.fit->ceiling->fit);
                    ++cells["ceiling at the decision"];
                } else {
                    expect_measured(*m.fit->ceiling, state, decision, *analysis, via, target);
                    ++cells[m.fit->ceiling->fit->fits ? "ceiling fits" : "ceiling misses"];
                }
                const FitMeasure* at = m.fit->landing ? &*m.fit->landing
                                       : m.fit->destination_case
                                           ? &m.fit->cases.at(*m.fit->destination_case).measure
                                           : nullptr;
                ASSERT_TRUE(at && at->fit);
                EXPECT_TRUE(at->fit->via) << "the destination's room runs through the ceiling";
                // The straight room to the same Q is never longer than the room through the ceiling.
                if (at->fit->via) {
                    const std::array<double, 2> p{(*decision.notes.decision_point)[0],
                                                  (*decision.notes.decision_point)[1]};
                    const double direct = std::hypot(at->fit->q[0] - p[0], at->fit->q[1] - p[1]);
                    EXPECT_GE(at->fit->room, direct - 1e-12);
                    if (at->fit->room > direct + 1e-9) ++cells["bent room longer than straight"];
                }
            }
    }
    for (const char* cell : {"grind or cancel, no ceiling part", "ceiling at the decision", "ceiling fits",
                             "ceiling misses", "bent room longer than straight"})
        EXPECT_GT(cells[cell], 0) << cell;
}

// A stepping fixture's request, as it is or changed, with its task moved to a new finish beyond both stepping faces.
Scene finish_beyond(const std::string& name) { return finish_beyond(key(test::stepping_fixture(name), "request")); }
Scene finish_beyond(Value raw) {
    Array blocks = items(key(raw, "blocks"));
    blocks.push_back(block("finish", box({8., 0., -1., 9., 1., 2.})));
    raw = object(with(fields(raw), "blocks", array(blocks)));
    raw = object(with(fields(raw), "goalBlock", text("finish")));
    return prepare_scene(object(with(fields(raw), "movementSearch", json(R"({"types": ["normal", "ceiling", "stepping"]})"))));
}

// The test scenes and each stepping fixture, also with its task moved beyond both stepping faces.
std::vector<std::pair<std::string, Scene>> inventory_scenes() {
    std::vector<std::pair<std::string, Scene>> scenes{{"step35", step35()},
                                                      {"stepup2", stepup2()},
                                                      {"ceil35", ceil35()},
                                                      {"ceil35 lid", ceil35(4.3, 2.4)},
                                                      {"step_request", prepare_scene(step_request())}};
    for (const std::string name : {"blip", "blip_up", "corner_blip", "corner_blip_up", "corner_jump_cancel", "grind",
                                   "normal_step", "slab_boost"}) {
        scenes.emplace_back(name, stepping_scene(name));
        scenes.emplace_back(name + " finish", finish_beyond(name));
    }
    return scenes;
}

// Every move moves_after_runs generates from the frame start of the inventory scenes has a reach analysis without a
// contradiction or one the screen proves before any solve. Generation checks each state's rows against the approach
// reach and the move's constrained states against each other (rows_together), never against the states before the
// move, so the analysis still finds moves with a state farther from one before the move than the inputs between can
// travel (the blip-up fixtures' blip-ups and corner blip-ups after runs, the corner fixtures' walk-offs onto the goal).
TEST(PreparedMoveTests, EveryGeneratedMoveThatContradictsItsOwnReachIsScreened) {
    const std::vector<std::pair<std::string, Scene>> scenes = inventory_scenes();
    std::size_t contradicted = 0;
    for (const auto& [name, scene] : scenes) {
        SCOPED_TRACE(name);
        FrontierRun run(scene);
        run.guide_points = start_to_goal(run.scene);
        const NodeSearch search = run.node_search();
        NodeSearch screen = search;  // the real screen, no test screen
        screen.screen_fn = nullptr;
        const Program decision = start_on(run);
        std::size_t moves = 0;
        for (const PreparedMoves& g : moves_after_runs(search, decision, kNoBudget))
            for (const CompletedMove& m : g.moves) {
                ++moves;
                const auto analysis = run.gate.analysis(std::make_shared<const Program>(m.program));
                ASSERT_TRUE(analysis) << move_text(m.program);
                const std::optional<ReachContradiction>& c = analysis->envelopes.contradiction;
                if (!c) continue;
                ++contradicted;
                EXPECT_EQ(ProofReason::norm_reach_contradiction, c->reason) << move_text(m.program);
                EXPECT_LT(c->previous_state.value_or(duration(*g.base)), duration(*g.base)) << move_text(m.program);
                Program screened = m.program;
                NodeEffects effects;
                EXPECT_TRUE(screen.screen(screened, effects)) << move_text(m.program);
            }
        EXPECT_GT(moves, 0u);
    }
    EXPECT_GT(contradicted, 0u);
}

// Every move of `groups` from `decision` measured as the contract says: none for a move that does not jump first or
// whose visits after its base reach the next anchor.
void expect_measured_moves(FrontierRun& run, const NodeSearch& search, const Program& decision,
                           const std::vector<PreparedMoves>& groups) {
    const std::string next = run.anchors.next_anchor(decision, search.frame.anchors, search.frame.task_face);
    for (const PreparedMoves& g : groups)
        for (const CompletedMove& m : g.moves) {
            bool reaches = false;
            for (const Visit& v : run.anchors.visits(m.program))
                reaches = reaches || (v.first > duration(*g.base) && v.second == next);
            EXPECT_EQ(jumps_first(m) && !reaches, m.fit.has_value()) << move_text(m.program);
        }
}

TEST(MoveFitTests, SteppingPositionsAreMeasuredOnTheirOwnRegions) {
    // In the original fixtures the jump whose lower landing is on goal visits the next anchor: it has no transfer fit.
    // No walk-off, crossing, walking step or walk into a blip-up has one.
    for (const std::string name : {"blip_up", "corner_blip", "corner_blip_up", "corner_jump_cancel", "normal_step"}) {
        SCOPED_TRACE(name);
        FrontierRun run(stepping_scene(name));
        run.guide_points = start_to_goal(run.scene);
        const NodeSearch search = run.node_search();
        const Program decision = start_on(run);
        const std::vector<PreparedMoves> groups = measured(search, decision);
        expect_measured_moves(run, search, decision, groups);
        int exempt = 0;
        for (const PreparedMoves& g : groups)
            for (const CompletedMove& m : g.moves)
                if (jumps_first(m) && !m.fit && !m.program.terminal_support) ++exempt;
        // corner_jump_cancel's corner ends on goal were never possible (rows_reachable): it has none.
        if (name != "normal_step" && name != "corner_jump_cancel")
            EXPECT_GT(exempt, 0) << "no blip-up or corner end visiting goal";
    }
    {
        // A corner jump cancel, then a blip onto obstacle from a lower landing on start: four positions, two cases. Its
        // alike alternative blipping from goal, the next anchor, stays unmeasured beside it.
        SCOPED_TRACE("cancel then blip");
        FrontierRun run(stepping_scene("corner_jump_cancel"));
        run.guide_points = start_to_goal(run.scene);
        NodeSearch search = run.node_search();
        const std::vector<NumBox>& target = search.frame.guide_plan.sets.at(1);
        const Program decision = start_on(run);
        const std::vector<PreparedMoves> groups = measured(search, decision);
        const PreparedMoves* g = group_at(decision, groups, 0);
        ASSERT_TRUE(g);
        int found = 0;
        std::map<std::string, bool> blips;  // the cancel's blips by lower face: measured
        for (const CompletedMove& m : g->moves) {
            // The cancel's whole moves: its case, then a landing or a blip (the move's second case).
            if (!has_case(m.first.profile, MovementCase::corner_jump_cancel)) continue;
            const bool blip = has_case(m.first.profile, MovementCase::blip);
            if (blip) blips[m.first.profile.case_events.at(1).lower_face.value()] = m.fit.has_value();
            if (!m.fit) continue;
            const auto [prepared, analysis] = run.gate.analyzed(std::make_shared<const Program>(m.program));
            ASSERT_TRUE(prepared && analysis);
            const Landed l{prepared, analysis, {}, {}};
            const TransferFit& fit = *m.fit;
            ASSERT_GE(fit.cases.size(), 2u);
            EXPECT_TRUE(fit.cases[0].measure.neutral) << "the cancel starts at the decision";
            EXPECT_EQ(1, fit.cases[1].measure.state);
            EXPECT_EQ(1, *wall_states(*prepared, "case:cross_x").begin());
            EXPECT_TRUE(
                expect_owned_position(*prepared, *analysis, decision, *g->base, m, fit.cases[1], target));
            if (!blip || m.first.profile.case_events.at(1).lower_face != "start") continue;
            ++found;
            ASSERT_EQ(4u, fit.cases.size());
            EXPECT_EQ(std::optional<std::size_t>{3}, fit.destination_case);
            EXPECT_FALSE(fit.landing);
            EXPECT_EQ((std::vector<std::int64_t>{0, 0, 1, 1}),
                      (std::vector<std::int64_t>{fit.cases[0].input, fit.cases[1].input, fit.cases[2].input,
                                                 fit.cases[3].input}));
            EXPECT_EQ(std::set<std::int64_t>{1}, wall_states(*l.prepared, "case:lower_landing"));
            EXPECT_EQ(1, fit.cases[2].measure.state);
            expect_position(*l.prepared, *l.analysis, decision, *g->base, m, fit.cases[2], target);
            expect_measured(fit.cases[3].measure, 2, decision, *l.analysis,
                            {wall_region(*l.prepared, "case:region", 2)}, target);
        }
        EXPECT_EQ(1, found);
        EXPECT_EQ((std::map<std::string, bool>{{"goal", false}, {"start", true}}), blips);
        // After one run the cancel's position before its input is measured: in front of obstacle's X side, within a
        // jump tick of it, a strip its own rows bound on every side.
        const PreparedMoves* run1 = group_at(decision, groups, 1);
        ASSERT_TRUE(run1);
        int cancels = 0;
        for (const CompletedMove& m : run1->moves) {
            if (!has_case(m.first.profile, MovementCase::corner_jump_cancel) || !m.fit) continue;
            ++cancels;
            const auto [prepared, analysis] = run.gate.analyzed(std::make_shared<const Program>(m.program));
            ASSERT_TRUE(prepared && analysis);
            const Region strip = ground_band(*prepared, 1);
            EXPECT_TRUE(std::none_of(strip.begin(), strip.end(), [](double v) { return std::isinf(v); }));
            ASSERT_FALSE(m.fit->cases.empty());
            EXPECT_FALSE(m.fit->cases[0].after);
            expect_measured(m.fit->cases[0].measure, 1, decision, *analysis, {strip}, target);
        }
        EXPECT_GT(cancels, 0);
    }
    {
        // With the task beyond both faces, blip_up's two 15-input corner blip-ups: lower landing on goal, upper past
        // the corner on opposite z sides, beside the higher face's z edge along its x run, open on the far z side.
        // Q sits at that run's far end on each side; the decision point (z 0.5) is nearer the z+
        // side, so only the z- upper has room to fit.
        SCOPED_TRACE("blip_up, finish beyond");
        FrontierRun run(finish_beyond("blip_up"));
        run.guide_points = start_to_goal(run.scene);
        NodeSearch search = run.node_search();
        const std::vector<NumBox>& target = search.frame.guide_plan.sets.at(1);
        const Program decision = start_on(run);
        const std::vector<PreparedMoves> groups = measured(search, decision);
        expect_measured_moves(run, search, decision, groups);
        const PreparedMoves* g = group_at(decision, groups, 0);
        ASSERT_TRUE(g);
        std::map<bool, NaturalFit> upper;  // by toward z+
        for (const CompletedMove& m : g->moves) {
            if (duration(m.program) != 15 || !has_case(m.program.profile, MovementCase::corner_blip_up)) continue;
            const auto [prepared, analysis] = run.gate.analyzed(std::make_shared<const Program>(m.program));
            ASSERT_TRUE(prepared && analysis);
            ASSERT_TRUE(m.fit);
            const TransferFit& fit = *m.fit;
            ASSERT_EQ(2u, fit.cases.size());
            EXPECT_EQ(std::optional<std::size_t>{1}, fit.destination_case);
            const std::int64_t lower = *wall_states(*prepared, "case:lower_landing").begin(), after = lower + 1;
            EXPECT_EQ(15, after);
            EXPECT_EQ(std::set<std::int64_t>{after}, wall_states(*prepared, "case:cross_x"));
            EXPECT_EQ(lower, fit.cases[0].measure.state);
            expect_position(*prepared, *analysis, decision, *g->base, m, fit.cases[0], target);
            EXPECT_TRUE(
                expect_owned_position(*prepared, *analysis, decision, *g->base, m, fit.cases[1], target));
            ASSERT_TRUE(fit.cases[0].measure.fit && fit.cases[1].measure.fit);
            upper[corner_rows(*prepared, after)[1] > 0] = *fit.cases[1].measure.fit;
            EXPECT_EQ(std::optional<bool>{fit.cases[0].measure.fit->fits && fit.cases[1].measure.fit->fits},
                      case_fits(fit, fit.cases[0].input));
        }
        ASSERT_EQ(2u, upper.size()) << "one per z side";
        EXPECT_TRUE(upper[false].fits);
        EXPECT_FALSE(upper[true].fits);
        EXPECT_EQ(upper[false].q[0], upper[true].q[0]) << "the z edge's far end";
        EXPECT_LT(upper[false].q[1], 0.);
        EXPECT_GT(upper[true].q[1], 0.);
        EXPECT_NE(upper[false].room, upper[true].room);
    }
    {
        // corner_jump_cancel with the finish beyond: goal's top (x from 0.7) never reaches the strip before obstacle's
        // x side (x to 0.55) where a corner blip lands, so no corner blip lands on goal; every corner blip generated has
        // both positions measured.
        SCOPED_TRACE("corner_jump_cancel, finish beyond");
        FrontierRun run(finish_beyond("corner_jump_cancel"));
        run.guide_points = start_to_goal(run.scene);
        const NodeSearch search = run.node_search();
        const Program decision = start_on(run);
        const std::vector<PreparedMoves> groups = measured(search, decision);
        expect_measured_moves(run, search, decision, groups);
        int corners = 0;
        for (const PreparedMoves& g : groups)
            for (const CompletedMove& m : g.moves) {
                if (!has_case(m.program.profile, MovementCase::corner_blip)) continue;
                const CaseEvent& e = m.program.profile.case_events.back();
                EXPECT_NE("goal", e.lower_face.value());
                const auto analysis = run.gate.analysis(std::make_shared<const Program>(m.program));
                ASSERT_TRUE(analysis);
                EXPECT_FALSE(analysis->envelopes.contradiction);
                if (!m.fit) continue;
                ++corners;
                for (const CaseFit& c : m.fit->cases) EXPECT_TRUE(c.measure.fit) << c.input << (c.after ? " after" : "");
            }
        EXPECT_GT(corners, 0);
    }
}

TEST(MoveFitTests, ACornerJumpCancelsTickIsBoundByEachLandingOnIt) {
    // corner_jump_cancel with the finish beyond, the search's guides: the cancel's whole moves land on start and goal
    // and blip onto obstacle from each. Its jump tick past obstacle's corner, state 1, is where each landing's rows
    // bind too, so that landing is the cancel's position after, measured once: the landing's face within the cancel's
    // own rows (past the x face, beside the z edge along its run). On start that is only start's sliver beyond
    // obstacle's x face, too close to the decision to fit; on goal, goal's part up to the z edge's far end, which fits.
    // A blip from either face has its lower landing on that tick,
    // in the same place.
    FrontierRun run(finish_beyond("corner_jump_cancel"));
    run.guide_points = start_to_goal(run.scene);
    NodeSearch search = run.node_search();
    production_guides(run, search);
    const std::vector<NumBox>& target = search.frame.guide_plan.sets.at(1);
    const Program decision = start_on(run);
    const std::vector<PreparedMoves> groups = measured(search, decision);
    const PreparedMoves* g = group_at(decision, groups, 0);
    ASSERT_TRUE(g);
    std::map<std::string, NaturalFit> corner;  // by the face the cancel's position after is on
    std::map<std::string, int> ends;           // landings by face, blips by lower face
    for (const CompletedMove& m : g->moves) {
        // The cancel's whole moves: its case first, then a landing or a blip.
        if (!has_case(m.first.profile, MovementCase::corner_jump_cancel)) continue;
        SCOPED_TRACE(move_text(m.program));
        ASSERT_TRUE(m.fit);
        const auto [prepared, analysis] = run.gate.analyzed(std::make_shared<const Program>(m.program));
        ASSERT_TRUE(prepared && analysis);
        const TransferFit& fit = *m.fit;
        ASSERT_GE(fit.cases.size(), 2u);
        EXPECT_TRUE(fit.cases[0].measure.neutral);
        EXPECT_TRUE(fit.cases[1].after);
        EXPECT_EQ(1, fit.cases[1].measure.state);
        EXPECT_TRUE(expect_owned_position(*prepared, *analysis, decision, *g->base, m, fit.cases[1], target));
        ASSERT_TRUE(fit.cases[1].measure.fit);
        // A plain landing's contact rows, or a blip's lower landing rows, bind at the jump tick.
        const bool blip = has_case(m.first.profile, MovementCase::blip);
        const ContactEvent* landing = landing_at(*prepared, 0, 1);
        ASSERT_EQ(!blip, landing != nullptr);
        const std::string face =
            blip ? m.first.profile.case_events.at(1).lower_face.value() : landing->face.value();
        const Region on = blip ? wall_region(*prepared, "case:lower_landing", 1)
                               : contact_regions(m.program.profile, *landing).at(0);
        const std::vector<Region> held = expected_position(*prepared, *g->base, m, fit.cases[1]);
        ASSERT_EQ(1u, held.size());
        const Region& r = held.front();
        EXPECT_EQ(wall_region(*prepared, "case:outside", 1)[1], r[1]) << "past the z edge";
        if (face == "start") {
            EXPECT_EQ(wall_region(*prepared, "case:cross_x", 1)[0], r[0]) << "past the x face";
            EXPECT_EQ(on[2], r[2]) << "start's sliver";
        } else {
            EXPECT_EQ(on[0], r[0]);
            EXPECT_EQ(wall_region(*prepared, "case:finite", 1)[2], r[2]) << "the z edge's far end";
        }
        if (corner.count(face)) expect_same_fit(corner.at(face), *fit.cases[1].measure.fit);
        else corner[face] = *fit.cases[1].measure.fit;
        if (blip) {
            ++ends["blip from " + face];
            ASSERT_EQ(4u, fit.cases.size());
            EXPECT_FALSE(fit.landing);
            const std::int64_t lower = *wall_states(*prepared, "case:lower_landing").begin();
            EXPECT_EQ(1, lower);
            EXPECT_EQ(lower, fit.cases[2].measure.state);
            EXPECT_EQ(held, expected_position(*prepared, *g->base, m, fit.cases[2]));
            expect_position(*prepared, *analysis, decision, *g->base, m, fit.cases[2], target);
            expect_measured(fit.cases[3].measure, lower + 1, decision, *analysis,
                            {wall_region(*prepared, "case:region", lower + 1)}, target);
        } else {
            ++ends[support(m.program)];
            EXPECT_EQ(face, support(m.program));
            EXPECT_EQ(2u, fit.cases.size());
            EXPECT_FALSE(fit.landing) << "the landing is the cancel's position after";
            EXPECT_EQ(std::optional<std::size_t>{1}, fit.destination_case);
        }
    }
    EXPECT_EQ((std::map<std::string, int>{{"blip from goal", 1}, {"blip from start", 1}, {"goal", 1}, {"start", 1}}),
              ends);
    ASSERT_EQ(2u, corner.size());
    EXPECT_FALSE(corner.at("start").fits);
    EXPECT_TRUE(corner.at("goal").fits);
}

TEST(MoveFitTests, ACornerAfterACeilingIsMeasuredOnItsOwnRows) {
    // A lid over start's x+ end: the jump hits it, and its whole move continues into a corner blip past slab's z sides.
    // The area past the corner is the blip's own rows (beside slab's z edge, along its x run, open on its far z side) at
    // state 6 at the frame start and 7 after one run, its room through the lid: both sides fit both times. The lower
    // landing the state before is on start in front of slab's x face, within the blip's own rows (x to the outside row,
    // z within slab's span), the same for both sides.
    FrontierRun run(prepare_scene(
        request("[-10, -5, -10, 20, 12, 10]", kRunning,
                {block("start", box({-2, 0, -2, 1, 1, 2})), block("slab", box({1, 0, 0, 2, 1.5, 1})),
                 block("lid", box({0, 3.3, 0, 1, 4.3, 1})), block("goal", box({4, 1, -1, 5, 2, 1}))},
                R"({"types": ["normal", "stepping", "ceiling"]})")));
    run.guide_points = start_to_goal(run.scene);
    NodeSearch search = run.node_search();
    production_guides(run, search);
    const std::vector<NumBox>& target = search.frame.guide_plan.sets.at(1);
    const Program decision = start_on(run);
    const std::vector<PreparedMoves> groups = measured(search, decision);
    for (const std::int64_t runs : {0, 1}) {
        SCOPED_TRACE(runs);
        const PreparedMoves* g = group_at(decision, groups, runs);
        ASSERT_TRUE(g);
        if (runs == 1) ASSERT_TRUE(g->run_fit && g->run_fit->neutral && g->run_fit->state == 0);
        std::set<bool> sides;  // toward z+
        std::set<std::array<double, 2>> lowers;  // the lower landings' Q
        for (const CompletedMove& m : g->moves) {
            // The ceiling hit's whole move into the corner blip.
            if (!hits_ceiling(m.first) || !has_case(m.first.profile, MovementCase::corner_blip)) continue;
            SCOPED_TRACE(move_text(m.program));
            ASSERT_TRUE(m.fit);
            const auto [prepared, analysis] = run.gate.analyzed(std::make_shared<const Program>(m.program));
            ASSERT_TRUE(prepared && analysis);
            const std::int64_t after = runs + 6;
            const auto at = std::find_if(m.fit->cases.begin(), m.fit->cases.end(),
                                         [](const CaseFit& c) { return c.after; });
            ASSERT_NE(m.fit->cases.end(), at);
            EXPECT_EQ(after, at->measure.state);
            EXPECT_TRUE(expect_owned_position(*prepared, *analysis, decision, *g->base, m, *at, target));
            ASSERT_TRUE(at->measure.fit);
            EXPECT_TRUE(at->measure.fit->fits);
            EXPECT_TRUE(at->measure.fit->via) << "its room runs through the lid";
            const Region rows = corner_rows(*prepared, after);
            EXPECT_TRUE(std::any_of(rows.begin(), rows.end(), [](double v) { return std::isinf(v); }));
            sides.insert(rows[1] > 0.);
            const auto lower = std::find_if(m.fit->cases.begin(), m.fit->cases.end(), [&](const CaseFit& c) {
                return !c.after && c.input == at->input;
            });
            ASSERT_NE(m.fit->cases.end(), lower);
            EXPECT_EQ(after - 1, lower->measure.state);
            EXPECT_TRUE(wall_states(*prepared, "case:lower_landing").count(after - 1));
            // On start in front of slab's x face, within its z span (the blip's own rows, not start's strips beside
            // slab).
            const std::vector<Region> held = expected_position(*prepared, *g->base, m, *lower);
            ASSERT_EQ(1u, held.size());
            const Region front = wall_region(*prepared, "case:outside", after - 1),
                         span = wall_region(*prepared, "case:finite", after - 1);
            EXPECT_EQ(front[2], held.front()[2]);
            EXPECT_EQ(span[1], held.front()[1]);
            EXPECT_EQ(span[3], held.front()[3]);
            expect_position(*prepared, *analysis, decision, *g->base, m, *lower, target);
            ASSERT_TRUE(lower->measure.fit);
            lowers.insert(lower->measure.fit->q);
        }
        EXPECT_EQ((std::set<bool>{false, true}), sides);
        EXPECT_EQ(1u, lowers.size()) << "both sides' lower landings are measured in one place";
    }
}

TEST(MoveFitTests, EveryPositionIsBoundByEveryRowAtItsTick) {
    // Over the inventory scenes with the search's guides: every case position and final landing is measured on its own
    // rectangles in the plan within every row of its state (another case's on that tick included). A flight case's own
    // rows at its lower landing cut it for each flight case somewhere: the face's rows alone would leave more. A
    // blip-up's side cuts a rectangle that runs past it only when it has a place of its own before it (duplicate_moves):
    // here the strip between a pillar and the lower face's -z edge, the player starting level with it.
    std::map<MovementCase, int> cut;  // lower landings narrower than their face's pieces, by case
    std::vector<std::pair<std::string, Scene>> scenes = inventory_scenes();
    const Value blip_up =
        test::replaced(with_block(key(test::stepping_fixture("blip_up"), "request"), "start", box({-2., 1., -3., 1., 2., 1.})),
                       {"initial", "position", "2"}, real(-2.5));
    Array blocks = items(key(blip_up, "blocks"));
    blocks.push_back(block("pillar", box({1.5, .25, -2., 2.2, 3., -1.2})));
    scenes.emplace_back("blip_up past a pillar",
                        finish_beyond(object(with(fields(blip_up), "blocks", array(blocks)))));
    for (const auto& [name, scene] : scenes) {
        SCOPED_TRACE(name);
        FrontierRun run(scene);
        run.guide_points = start_to_goal(run.scene);
        NodeSearch search = run.node_search();
        production_guides(run, search);
        const std::vector<NumBox>& target = search.frame.guide_plan.sets.at(1);
        const Program decision = start_on(run);
        for (const PreparedMoves& g : measured(search, decision))
            for (const CompletedMove& m : g.moves) {
                if (!m.fit) continue;
                SCOPED_TRACE(move_text(m.program));
                const auto [prepared, analysis] = run.gate.analyzed(std::make_shared<const Program>(m.program));
                ASSERT_TRUE(prepared && analysis);
                for (const CaseFit& c : m.fit->cases) {
                    expect_position(*prepared, *analysis, decision, *g.base, m, c, target);
                    const auto e = std::find_if(m.program.profile.case_events.begin(),
                                                m.program.profile.case_events.end(),
                                                [&](const CaseEvent& event) { return event.input == c.input; });
                    const Stepping s = stepping(*e);
                    if (c.after || !s.landing) continue;
                    if (face_pieces(wall_region(*prepared, "case:lower_landing", c.input)) !=
                        face_pieces(tick_region(*prepared, c.input)))
                        ++cut[e->movement_case];
                }
                if (!m.fit->landing || m.fit->landing->neutral) continue;
                // The final landing: the last landing contact from the move's input, within every row of its state.
                const ContactEvent* last = nullptr;
                for (const ContactEvent& e : prepared->result.route.profile.profile.contact_events)
                    if (e.axis == Axis::y && e.direction == -1 && e.face && e.offset >= duration(*g.base) &&
                        (!last || contact_region_offset(e) >= contact_region_offset(*last)))
                        last = &e;
                ASSERT_TRUE(last);
                const std::int64_t state = contact_region_offset(*last);
                std::vector<Region> regions;
                for (const Region& r : contact_regions(m.program.profile, *last))
                    if (const std::optional<Region> in = within(r, tick_region(*prepared, state))) regions.push_back(*in);
                ASSERT_FALSE(regions.empty()) << "a kept move's landing is empty";
                expect_measured(*m.fit->landing, state, decision, *analysis, regions, target);
            }
    }
    for (const MovementCase kind :
         {MovementCase::blip, MovementCase::blip_up, MovementCase::corner_blip, MovementCase::corner_blip_up}) {
        SCOPED_TRACE(as_text(codec::encode(kind)));
        EXPECT_GT(cut[kind], 0);
    }
}

TEST(MoveFitTests, ANotchSlabBoostsBandIsClosedOnlyTowardItsRectangle) {
    // A slab-high L on the floor (player space: tall x -.3..2.3 by z -2.3..2.3, long x -.3..4.3 by z -2.3..0.3; notch
    // x >= 2.3, z >= .3), the start in the notch at (4, .6), the goal past +x. A slab boost from the notch enters by
    // the notch way (rows x >= 2.3001 and z >= .3001), over the edge it shares with its rectangle. Its position before
    // its input lies within a jump tick of the rectangle it boosts onto, so the band is closed only across that edge:
    // along the notch's other bound it runs on past a jump tick. Each such position is measured as the plan's rows give
    // it; toward the goal the fit takes the band's far x end (4.9999 onto the long rectangle),
    // which a band also closed a jump tick past x 2.3 (3.0001) would not reach.
    FrontierRun run(prepare_scene(request(
        "[-10, -5, -10, 20, 12, 10]",
        R"({"position": [4.0, 1, 0.6], "velocity": [0, -0.0784000015258789, 0], "yaw": 90})",
        {block("start", box({-4, 0, -3, 6, 1, 3})), block("tall", box({0, 1, -2, 2, 1.5, 2})),
         block("long", box({2, 1, -2, 4, 1.5, 0})), block("goal", box({8, 0, -1, 9, 2, 1}))},
        R"({"types": ["normal", "stepping"]})")));
    run.guide_points = start_to_goal(run.scene);
    NodeSearch search = run.node_search();
    production_guides(run, search);
    const std::vector<NumBox>& target = search.frame.guide_plan.sets.at(1);
    const Program decision = start_on(run);
    std::set<std::string> entered;  // the notch's edges crossed by a measured boost
    for (const PreparedMoves& g : measured(search, decision))
        for (const CompletedMove& m : g.moves) {
            if (!m.fit || !has_case(m.first.profile, MovementCase::slab_boost)) continue;
            SCOPED_TRACE(move_text(m.program));
            const auto [prepared, analysis] = run.gate.analyzed(std::make_shared<const Program>(m.program));
            ASSERT_TRUE(prepared && analysis);
            const CaseFit& before = m.fit->cases.at(0);
            ASSERT_FALSE(before.after);
            const Region way = wall_region(*prepared, "case:outside", before.input);
            if (!(std::fabs(way[0] - 2.3001) < 1e-6 && std::fabs(way[1] - .3001) < 1e-6)) continue;  // not the notch
            const Region band = ground_band(*prepared, before.input), onto = tick_region(*prepared, before.input + 1);
            // Onto the tall rectangle (x <= 2.2999) it crosses x 2.3: closed there, open past a jump tick along z.
            const bool across_x = onto[2] < 2.3;
            entered.insert(across_x ? "x" : "z");
            EXPECT_NEAR((across_x ? onto[2] : onto[3]) + .7, band[across_x ? 2 : 3], 1e-9);
            EXPECT_GT(band[across_x ? 3 : 2] - (across_x ? way[1] : way[0]), .7);
            for (const CaseFit& c : m.fit->cases)
                expect_position(*prepared, *analysis, decision, *g.base, m, c, target);
        }
    EXPECT_EQ((std::set<std::string>{"x", "z"}), entered) << "measured notch boosts by the edge they cross";
}

TEST(MoveFitTests, ACasesVerdictNeedsBothPositions) {
    const auto measure = [](std::int64_t state, std::optional<bool> fits, bool neutral = false) {
        FitMeasure m{state, std::nullopt, neutral};
        if (fits) {
            m.fit.emplace();
            m.fit->fits = *fits;
        }
        return m;
    };
    const auto pair = [&](FitMeasure lower, FitMeasure after) {
        return TransferFit{{{3, false, lower}, {3, true, after}}, std::nullopt, 1, std::nullopt};
    };
    EXPECT_EQ(std::optional<bool>{true}, case_fits(pair(measure(3, true), measure(4, true)), 3));
    EXPECT_EQ(std::optional<bool>{false}, case_fits(pair(measure(3, true), measure(4, false)), 3));
    EXPECT_EQ(std::optional<bool>{true}, case_fits(pair(measure(3, std::nullopt, true), measure(4, true)), 3));
    // A position measured nowhere but not at the decision is missing data, which never passes.
    EXPECT_ANY_THROW(case_fits(pair(measure(3, false), measure(4, std::nullopt)), 3));
    EXPECT_EQ(std::nullopt, case_fits(pair(measure(3, true), measure(4, true)), 5)) << "no case there";
}

TEST(MoveFitTests, AGrindsLandingsAreMeasuredAtTheirOwnRowsAfterRuns) {
    // The lowered grind with the task beyond: one grind flight lands flush on start in two inputs and on goal in five,
    // their landing rows binding one input before each; one run shifts both by one.
    Value raw = stepping_request("grind");
    const std::string last = std::to_string(items(key(raw, "blocks")).size() - 1);
    raw = test::replaced(raw, {"blocks", "0", "boxes", "0", "3"}, real(.55));
    raw = test::replaced(raw, {"blocks", last, "boxes", "0", "4"}, real(.5));
    Array blocks = items(key(raw, "blocks"));
    blocks.push_back(block("finish", box({7., 0., -1., 8., 1., 2.})));
    raw = object(with(fields(raw), "blocks", array(blocks)));
    raw = object(with(fields(raw), "goalBlock", text("finish")));
    FrontierRun run(prepare_scene(
        object(with(fields(raw), "movementSearch", json(R"({"types": ["normal", "ceiling", "stepping"]})")))));
    run.guide_points = start_to_goal(run.scene);
    NodeSearch search = run.node_search();
    const std::vector<NumBox>& target = search.frame.guide_plan.sets.at(1);
    const Program decision = start_on(run);
    const std::vector<PreparedMoves> groups = measured(search, decision);
    expect_measured_moves(run, search, decision, groups);
    for (const std::int64_t runs : {0, 1}) {
        SCOPED_TRACE(runs);
        const PreparedMoves* g = group_at(decision, groups, runs);
        ASSERT_TRUE(g);
        std::map<std::string, std::int64_t> states;  // per landing face, from one grind flight
        for (const CompletedMove& m : g->moves) {
            if (!has_case(m.first.profile, MovementCase::grind)) continue;
            const Landed l = landed(run, m.program, runs);
            ASSERT_TRUE(l.analysis && m.fit && m.fit->landing);
            EXPECT_TRUE(m.fit->cases.empty()) << "an underside binds no region";
            const std::set<std::int64_t> bound = region_row_states(*l.prepared, l.regions, runs);
            ASSERT_EQ(1u, bound.size());
            const std::int64_t state = *bound.begin();
            expect_measured(*m.fit->landing, state, decision, *l.analysis, l.regions, target);
            states[support(m.program)] = state;
            EXPECT_EQ(state + 1, duration(m.program));
        }
        EXPECT_EQ((std::map<std::string, std::int64_t>{{"goal", runs + 4}, {"start", runs + 1}}), states);
    }
}

}  // namespace
}  // namespace pkc
