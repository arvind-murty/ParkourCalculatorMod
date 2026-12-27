#include "support/search.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>

#include "pkc/canonical.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/io/search_records.hpp"
#include "search/anchors/guide_records.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/comparison.hpp"
#include "schema.hpp"
#include "search/application_internal.hpp"
#include "search/exclusion_records.hpp"
#include "support/movement.hpp"
#include "support/numerics.hpp"
#include "support/values.hpp"
#include "support/process.hpp"

namespace pkc::test {

Value route() {
    const std::optional<Profile> jump = ordinary_jump_program_profile(1., 1., .005);  // its whole vertical trace
    return object({{"version", integer_value(2)},
                   {"initial", json(R"({"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0],
                                        "yaw": -90})")},  // at rest, as the trace starts
                   {"faces", json(R"([{"bounds": [0, 1, 0, 1], "top": 1}, {"bounds": [3, 4, 0, 1], "top": 1}])")},
                   {"profile", codec::encode(evidence_profile(codec::encode(jump.value())))}});
}

Object flat_request() {
    return fields(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-10, -5, -10, 20, 12, 10],
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0.25, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "start", "goalBlock": "goal", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]}, {"id": "goal", "boxes": [[5, 0, -1, 6, 1, 1]]}],
        "movementSearch": {"types": ["normal"]}})"));
}

Scene flat_scene() { return prepare_scene(object(flat_request())); }

Continuation saved_and_resumed(const Continuation& continuation) {
    DfsState state;
    auto frame = std::make_shared<Frame>();
    frame->generation.report.emplace();
    frame->generation.report->continuation = continuation;
    state.frames.push_back(frame);
    const DfsState resumed = dfs_state_from_value(loads(dumps(to_value(state), false, true)));
    return resumed.frames.at(0)->generation.report.value().continuation;
}

std::vector<Program> waiting(const ProgramQueue& queue) {
    std::vector<Program> out;
    for (const auto& [_, program] : queue) out.push_back(program);
    return out;
}

ProgramQueue queue_of(const std::vector<Program>& programs) {
    ProgramQueue out;
    for (const Program& program : programs) out.emplace(PriorityKey{}, program);
    return out;
}

Counts local_counts(const Program& program) {
    const ComparisonLabel c = comparison_label(program, 0, std::nullopt, "", ComparisonMode::ordinary);
    return {c.T, c.J.value(), c.R.value(), c.A.value()};
}

Counts local_counts(const Value& program) { return local_counts(program_from_value(program)); }

FrontierRun::FrontierRun(const Scene& s) : scene(s), gate(s), anchors(s) {}

NodeSearch FrontierRun::node_search() {
    NodeSearch search;
    search.records = static_cast<bool>(record);
    NodeFrame& f = search.frame;
    f.goal_face = gate.geometry().goal_face(scene).name;
    f.scene = scene;
    f.scene.goal_face = f.goal_face;
    f.task_face = f.goal_face;
    if (latched) f.hard_latches.insert("start→goal");
    f.latch_revision = latched ? 1 : 0;
    f.transfers = {};
    f.guide_plan.anchors = {gate.geometry().start_face(scene).name, f.goal_face};
    f.guide_plan.points = guide_points;
    for (const GuidePoint& p : guide_points) f.guide_plan.sets.push_back({{p[0], p[1], p[2], p[0], p[1], p[2]}});
    if (guides) f.guide_plan = *guides;
    f.backward_rules = backward_rules;
    f.motion = MotionBound{};
    f.caps = caps;
    const MovementSettings domain = movement_settings(scene);
    f.types = domain.types;
    f.policy_context = policy_context;
    search.gate = &gate;
    search.anchors = &anchors;
    search.landings = &landings;
    search.lands_fn = lands;
    search.choices_fn = choices;
    const auto given = screen;
    InteractionGate* const analyses = &gate;
    search.screen_fn = [given, analyses](Program& p, NodeEffects&) -> std::optional<ScreenProof> {
        const Value proof = given ? given(p) : kNull;
        if (!is_null(proof)) return codec::from_value<ScreenProof>(proof, "proof");
        // As the real screen does before passing a program: the natural fit reads the analysis it leaves cached.
        analyses->analyzed(std::make_shared<const Program>(p));
        return std::nullopt;
    };
    return search;
}

bool FrontierRun::node_eligible(Program& program) {
    const NodeSearch search = node_search();
    NodeEffects effects;
    return search.eligible(program, effects);
}

std::function<void()> stop_after_expansions(const Generation& generation, std::int64_t limit) {
    const Continuation* saved = generation.continuation();
    return [&generation, last = (saved ? saved->expanded : 0) + limit] {
        const Continuation* c = generation.continuation();
        if (c && !c->expansion && c->ready.empty() && c->expanded >= last)
            throw Timeout(Termination::generation_suspended);
    };
}

Frontier FrontierRun::frontier(Generation& generation, const MovementSettings& settings, std::vector<Program> initial) {
    FrontierOptions options;
    options.scene = scene;
    options.settings = settings;
    options.initial_programs = std::move(initial);
    options.policy_context = policy_context;
    options.comparison_policy = kComparisonPolicyVersion;
    FrontierHooks hooks;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    const std::function<void()> stop = expansions ? stop_after_expansions(generation, *expansions) : [] {};
    hooks.budget = [deadline, stop] {
        if (std::chrono::steady_clock::now() >= deadline) throw Timeout(Termination::deadline);
        stop();
    };
    hooks.priority = priority ? priority : [](const Program& p) {
        return priority_key(comparison_label(p, 0, std::nullopt, "", ComparisonMode::ordinary));
    };
    hooks.ineligibility = [this](Program& p) {
        if (!eligible || eligible(p)) return std::optional<ExclusionProof>{};
        ExclusionProof proof;
        proof.reason = ExclusionReason::stage_policy;
        return std::optional<ExclusionProof>{proof};
    };
    hooks.frame_work = [this, reported = std::size_t{0}]() mutable {
        std::vector<NodeId> added;
        const std::vector<Program> all = live ? live() : std::vector<Program>{};
        for (; reported < all.size(); ++reported)
            added.push_back(all[reported].notes.decision_node.value_or(NodeId{}));
        return added;
    };
    hooks.evaluate_node = evaluate;
    hooks.node_search = [this](std::string&) { return node_search(); };
    hooks.apply = [](const NodeEffects&, const std::string&) {};
    hooks.landed = [this](SolvedLanding landing) { landings.push_back(std::move(landing)); };
    hooks.ordinary = [this](const Program& p) { return ordinary ? ordinary(p) : false; };
    hooks.termination = [] { return std::optional<Termination>{}; };
    if (record) hooks.record = [sink = record](SearchEvent event) {
        TemporaryDirectory directory;
        const auto path = directory.path() / "event.jsonl";
        {
            SearchRecords writer(path.string(), false);
            writer.write(event);
        }
        std::ifstream input(path);
        sink(loads(std::string(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>())));
    };
    return Frontier(generation, std::move(options), std::move(hooks));
}

std::vector<Program> children(const Scene& base, const Program& parent, bool jump, const std::string& support,
                              InteractionGate* gate) {
    GenerationContext context;
    context.program = std::make_shared<Program>(parent);
    context.state = boundary_state(parent);
    context.gate = gate;
    if (!gate) context.scene = std::make_shared<const GenerationScene>(base);
    context.launch = AnchorScene(base).launch_of(parent);
    std::vector<Program> out;
    for (const MovementChoice& c : generate_choices(MovementType::normal, context))
        if (static_cast<bool>(c.profile.jump.at(0)) == jump && c.terminal_support && *c.terminal_support == support)
            if (std::optional<Program> child = append_choice(parent, c)) out.push_back(std::move(*child));
    return out;
}

Program generated(const Scene& base, const std::vector<GeneratedMove>& moves) {
    Program p = empty_program(base.initial, kVerticalThreshold);
    const double x = base.initial.position.at(0), z = base.initial.position.at(2);
    // Whether a run's support rectangle (its newest contact:region rows) holds the start's x and z.
    auto holds_start = [&](const Program& run) {
        std::int64_t newest = -1;
        for (const ConstraintRow& r : run.profile.position_constraints)
            if (r.name == std::string("contact:region") && r.t1) newest = std::max(newest, *r.t1);
        std::vector<ConstraintRow> support;
        for (const ConstraintRow& r : run.profile.position_constraints)
            if (r.name == std::string("contact:region") && r.t1 == newest) support.push_back(r);
        const Region on = rows_region(support);
        return !support.empty() && on[0] <= x && x <= on[2] && on[1] <= z && z <= on[3];
    };
    for (const auto& [jump, support, ticks] : moves) {
        std::vector<Program> found = children(base, p, jump, support);
        if (ticks)
            found.erase(std::remove_if(found.begin(), found.end(),
                                       [&, ticks = *ticks](const Program& child) {
                                           return child.profile.duration - p.profile.duration != ticks;
                                       }),
                        found.end());
        if (found.empty()) throw std::out_of_range("no " + support + " choice");
        // Each support rectangle is its own program: a run keeps to the one holding the start when there is one.
        const auto held = jump ? found.end() : std::find_if(found.begin(), found.end(), holds_start);
        p = held == found.end() ? found.front() : *held;
    }
    return p;
}

Value flight(const Scene& base, std::int64_t runs) {
    std::vector<GeneratedMove> moves(static_cast<std::size_t>(runs), {false, "start"});
    moves.push_back({true, "goal"});
    return to_value(generated(base, moves));
}

Real11Anchors real11_anchors() {
    const Value request = fixture("anchor-feasibility/real11-anchors.json");
    Scene scene = prepare_scene(key(request, "request"));
    // The case names the oracle by its old name; anchor_settings accepts only numerical_oracle (which nothing reads).
    Object search = fields(key(request, "anchorSearch"));
    put(search, "feasibilityPolicy", text("numerical_oracle"));
    AnchorPolicy policy = anchor_settings(object(std::move(search)), scene);
    FaceGoal task = goal_spec(scene, key(request, "terminalGoal"));
    return {std::move(scene), std::move(policy), std::move(task)};
}

Program real11_onto_b3(const Scene& scene) {
    std::vector<GeneratedMove> moves(8, {false, "b1"});
    moves.push_back({true, "b2", 9});
    moves.insert(moves.end(), 2, {false, "b2"});
    moves.push_back({true, "b3", 9});
    return generated(scene, moves);
}

ProgramSolve node_solve(const Scene& scene, Program program, const Objective& objective) {
    program.notes.decision_node = std::optional<std::string>{"n"};
    program.notes.decision_depth = 1;
    SolveCaseOptions options;
    options.worker = worker();
    return solve_program(scene, program, options, 30, objective);
}

GuidePlan guide_plan(const Value& stub) {
    Object completed = fields(codec::encode(GuidePlan{}));
    put(completed, "coverPhase", text("post"));
    for (const auto& [k, v] : fields(stub)) put(completed, k, v);
    if (const Value* turns = get(completed, "turns")) {
        Array filled;
        for (const Value& t : items(*turns)) {
            Object turn = fields(codec::encode(GuideTurn{}));
            for (const auto& [k, v] : fields(t)) put(turn, k, v);
            filled.push_back(object(std::move(turn)));
        }
        put(completed, "turns", array(std::move(filled)));
    }
    return codec::from_value<GuidePlan>(object(std::move(completed)), "guide plan");
}

MotionBound motion(const Value& stub) { return codec::from_value<MotionBound>(stub, "motion"); }

Value key_content(const Program& program, bool sibling) {
    Program p = program;
    p.last_tick.reset();
    p.profile.generated_units.clear();
    p.guide_seed_yaw.reset();
    p.repair_state.reset();
    p.parent_ticks.reset();
    p.prefix_chain.reset();
    p.notes = SearchNotes{};
    if (sibling) p.turned.reset();
    const std::vector<ConstraintRow>& rows = program.profile.position_constraints;
    const std::vector<std::int64_t> owners = program.profile.constraint_owners.value_or(std::vector<std::int64_t>{});
    std::vector<std::pair<std::string, std::pair<ConstraintRow, std::int64_t>>> kept;
    for (std::size_t i = 0; i < rows.size(); ++i) {
        if (sibling && rows[i].part) continue;
        ConstraintRow row = rows[i];
        row.name.reset();
        const std::int64_t owner = i < owners.size() ? owners[i] : 0;
        kept.push_back({canonical_json(array({to_value(row), integer_value(owner)})), {row, owner}});
    }
    std::sort(kept.begin(), kept.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    p.profile.position_constraints.clear();
    p.profile.constraint_owners.emplace();
    for (const auto& [bytes, row] : kept) {
        p.profile.position_constraints.push_back(row.first);
        p.profile.constraint_owners->push_back(row.second);
    }
    return to_value(p);
}

std::vector<std::string> key_disagreements(const std::vector<Program>& programs) {
    struct Keys {
        std::string sibling, program, physics, sibling_content, content;
    };
    std::vector<Keys> keys;
    std::vector<std::string> out;
    for (std::size_t i = 0; i < programs.size(); ++i) {
        const Program& p = programs[i];
        keys.push_back({sibling_key(p), program_key(p), program_physics_key(p), canonical_json(key_content(p, true)),
                        canonical_json(key_content(p, false))});
        const ProgramKeys both = program_keys(p);
        if (both.sibling != keys.back().sibling || both.program != keys.back().program)
            out.push_back("program " + std::to_string(i) + ": program_keys differs from the single keys");
        Program fresh = p;
        fresh.prefix_chain.reset();
        if (sibling_key(fresh) != keys.back().sibling || program_key(fresh) != keys.back().program ||
            program_physics_key(fresh) != keys.back().physics)
            out.push_back("program " + std::to_string(i) + ": a key differs hashed from tick 0");
    }
    for (std::size_t i = 0; i < keys.size(); ++i)
        for (std::size_t j = i + 1; j < keys.size(); ++j) {
            const Keys &a = keys[i], &b = keys[j];
            const std::string pair = "programs " + std::to_string(i) + ", " + std::to_string(j) + ": ";
            if ((a.sibling == b.sibling) != (a.sibling_content == b.sibling_content))
                out.push_back(pair + "sibling key disagrees with sibling content");
            if ((a.program == b.program) != (a.content == b.content))
                out.push_back(pair + "program key disagrees with content");
            if (a.program == b.program && a.physics != b.physics) out.push_back(pair + "one program, two physics keys");
        }
    return out;
}

}  // namespace pkc::test
