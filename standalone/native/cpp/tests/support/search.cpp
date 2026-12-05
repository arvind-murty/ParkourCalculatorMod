#include "support/search.hpp"

#include <chrono>
#include <fstream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>

#include "pkc/canonical.hpp"
#include "pkc/io/search_records.hpp"
#include "search/anchors/guide_records.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/comparison.hpp"
#include "schema.hpp"
#include "search/application_internal.hpp"
#include "search/exclusion_records.hpp"
#include "support/values.hpp"
#include "support/process.hpp"

namespace pkc::test {

Value route(int jumps) {
    Array blocks, airtimes, run_bounds;
    for (int i = 0; i < jumps + 1; ++i)
        blocks.push_back(object({{"bounds", array({integer_value(3 * i), integer_value(3 * i + 1), integer_value(0),
                                                   integer_value(1)})},
                                 {"top", integer_value(1)}}));
    for (int i = 0; i < jumps; ++i) {
        airtimes.push_back(integer_value(12));
        run_bounds.push_back(json("[0, 2]"));
    }
    return object({{"version", integer_value(1)},
                   {"initial", json(R"({"position": [0.5, 1, 0.5], "velocity": [0, 0, 0], "yaw": -90})")},
                   {"blocks", array(blocks)},
                   {"airtimes", array(airtimes)},
                   {"runBounds", array(run_bounds)},
                   {"maxTotalRunTicks", integer_value(4)}});
}

Object flat_request() {
    return fields(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-10, -5, -10, 20, 12, 10],
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0.25, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "start", "goalBlock": "goal", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "start", "boxes": [[-2, 0, -2, 3, 1, 2]]}, {"id": "goal", "boxes": [[5, 0, -1, 6, 1, 1]]}],
        "movementSearch": {"types": ["normal"], "maxInputs": 30, "maxPrefixes": 96, "maxQueuedPrefixes": 128,
                           "maxChoicesPerType": 16}})"));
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

Counts local_counts(const Program& program) {
    const ComparisonLabel c = comparison_label(program, 0, std::nullopt, "", ComparisonMode::ordinary);
    return {c.T, c.J.value.value(), c.R.value.value(), c.A.value.value()};
}

Counts local_counts(const Value& program) { return local_counts(program_from_value(program)); }

FrontierRun::FrontierRun(const Scene& s) : scene(s), gate(s), anchors(s) {}

NodeSearch FrontierRun::node_search() {
    NodeSearch search;
    search.records = static_cast<bool>(record);
    NodeFrame& f = search.frame;
    f.scene = scene;
    f.goal_block = scene.goal_block;
    f.goal_blocks = {f.goal_block};
    f.task_block = f.goal_block;
    if (latched) f.hard_latches.insert("start→goal");
    f.latch_revision = latched ? 1 : 0;
    f.transfers = {};
    f.guide_plan.anchors = {scene.start_block, f.goal_block};
    f.guide_plan.points = guide_points;
    f.turnaround_margin = flt(.3);
    f.motion = MotionBound{};
    f.caps = caps;
    const MovementDomain domain = movement_settings(scene).domain;
    f.max_inputs = domain.max_inputs;
    f.types = domain.types;
    f.policy_context = policy_context;
    search.gate = &gate;
    search.anchors = &anchors;
    search.choices_fn = choices;
    const auto given = screen;
    search.screen_fn = [given](Program& p, NodeEffects&) -> std::optional<ScreenProof> {
        const Value proof = given ? given(p) : kNull;
        if (is_null(proof)) return std::nullopt;
        return codec::from_value<ScreenProof>(proof, "proof");
    };
    return search;
}

bool FrontierRun::node_eligible(Program& program) {
    const NodeSearch search = node_search();
    NodeEffects effects;
    return search.eligible(program, effects);
}

Frontier FrontierRun::frontier(Generation& generation, const MovementSettings& settings, std::vector<Program> initial) {
    FrontierOptions options;
    options.scene = scene;
    options.settings = settings;
    options.initial_programs = std::move(initial);
    options.policy_context = policy_context;
    options.threshold = 0.;
    options.comparison_policy = kComparisonPolicyVersion;
    FrontierHooks hooks;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    hooks.budget = [deadline] {
        if (std::chrono::steady_clock::now() >= deadline) throw Timeout(Termination::deadline);
    };
    hooks.priority = [](const Program& p, const std::string& identity) {  // processing_key
        return priority_key(comparison_label(p, 0, std::nullopt, identity, ComparisonMode::ordinary));
    };
    hooks.ineligibility = [this](Program& p) {
        if (!eligible || eligible(p)) return std::optional<ExclusionProof>{};
        ExclusionProof proof;
        proof.reason = ExclusionReason::stage_policy;
        return std::optional<ExclusionProof>{proof};
    };
    hooks.live_programs = [this] { return live ? live() : std::vector<Program>{}; };
    hooks.evaluate_node = evaluate;
    hooks.node_search = [this](std::string&) { return node_search(); };
    hooks.apply = [](const NodeEffects&, const std::string&) {};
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

Value flight(const Scene& base, std::int64_t runs) {
    auto scene = std::make_shared<const GenerationScene>(base);
    const auto step = [&scene](const Program& parent, bool jump, const std::string& support) {
        GenerationContext context;
        context.program = std::make_shared<Program>(parent);
        context.state = boundary_state(parent);
        context.max_inputs = 20;
        context.threshold = Num{0., false};
        context.scene = scene;
        for (const MovementChoice& c : generate_choices(MovementType::normal, context))
            if (static_cast<bool>(c.profile.jump.at(0)) == jump && c.terminal_support.value &&
                *c.terminal_support.value == support) {
                const std::optional<Program> child = append_choice(parent, c);
                if (!child) throw std::invalid_argument("append_choice returned no program");
                return *child;
            }
        throw std::out_of_range("no " + support + " choice");
    };
    Program p = empty_program(base.initial, 0.);
    for (std::int64_t r = 0; r < runs; ++r) p = step(p, false, "start");
    return to_value(step(p, true, "goal"));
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

}  // namespace pkc::test
