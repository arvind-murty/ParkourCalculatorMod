#include "support/search.hpp"

#include <chrono>
#include <memory>

#include "pkc/canonical.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/comparison.hpp"
#include "schema.hpp"
#include "support/values.hpp"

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

Value flat_scene() { return prepare_scene(object(flat_request())); }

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
    const Value c = comparison_label(program, 0, std::nullopt, "", "ordinary", {}, {});
    return {as_int(key(c, "T")), as_int(key(c, "J")), as_int(key(c, "R")), as_int(key(c, "A"))};
}

Counts local_counts(const Value& program) { return local_counts(program_from_value(program)); }

FrontierRun::FrontierRun(const Value& s) : scene(s), gate(s), anchors(s), policy_context(json(R"({"version": 1})")) {}

NodeSearch FrontierRun::node_search() {
    NodeSearch search;
    NodeFrame& f = search.frame;
    f.scene = scene;
    f.goal_block = as_text(key(scene, "goalBlock"));
    f.goal_blocks = {f.goal_block};
    f.task_block = f.goal_block;
    f.hard_latches = latched ? object({{"start→goal", json(R"({"revision": 1})")}}) : json("{}");
    f.latch_revision = latched ? 1 : 0;
    f.transfers = json("{}");
    f.guide_plan = object({{"anchors", array({key(scene, "startBlock"), text(f.goal_block)})}, {"points", array(guide_points)}});
    f.turnaround_margin = real(.3);
    f.motion = json("{}");
    f.request = caps;
    f.max_inputs = as_int(key(movement_settings(scene), "maxInputs"));
    for (const Value& t : items(key(movement_settings(scene), "types"))) f.types.push_back(as_text(t));
    f.policy_context = policy_context;
    search.gate = &gate;
    search.anchors = &anchors;
    search.choices_fn = choices;
    const auto given = screen;
    search.screen_fn = [given](Program& p, NodeEffects&) { return given ? given(p) : Value{nullptr}; };
    return search;
}

bool FrontierRun::node_eligible(Value& program) {
    const NodeSearch search = node_search();
    NodeEffects effects;
    Program p = program_from_value(program);
    return search.eligible(p, effects);
}

Frontier FrontierRun::frontier(Generation& generation, const Value& settings, std::vector<Value> initial) {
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
        if (std::chrono::steady_clock::now() >= deadline) throw Timeout("deadline");
    };
    hooks.priority = [](const Value& p, const std::string& identity) {  // processing_key
        return priority_key(comparison_label(program_from_value(p), 0, std::nullopt, identity, "ordinary", {}, {}));
    };
    hooks.eligible = [this](Value& p) { return eligible ? eligible(p) : true; };
    hooks.live_programs = [this] { return live ? live() : std::vector<Value>{}; };
    hooks.evaluate_node = evaluate;
    hooks.node_search = [this](Value&) { return node_search(); };
    hooks.apply = [](const NodeEffects&, const Value&) {};
    hooks.ordinary = [this](const Value& p) { return ordinary ? ordinary(p) : false; };
    hooks.termination = [] { return Value{nullptr}; };
    return Frontier(generation, std::move(options), std::move(hooks));
}

}  // namespace pkc::test
