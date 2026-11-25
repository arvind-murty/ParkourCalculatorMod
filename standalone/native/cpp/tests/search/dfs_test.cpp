// search/dfs.evaluate_node: tests/unit/search/test_anchor_dfs.py's AnchorDFSTests decision check that returns before
// any solve. The Python test reached the check through its faked DFS (run_tree's node_probe); here the probe's program
// goes to evaluate_node directly.
#include "pkc/search/dfs.hpp"

#include <optional>
#include <string>

#include <gtest/gtest.h>

#include "pkc/scene/normalize.hpp"
#include "search/application_internal.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

// tests/support/anchor_policy.scene().
Value scene() {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "maxWallHits": 0,
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": 0},
        "geometryBounds": [-5, -5, -5, 12, 10, 10], "startBlock": "start", "goalBlock": "goal",
        "blocks": [{"id": "start", "boxes": [[0, 0, 0, 1, 1, 1]]}, {"id": "mid", "boxes": [[4, 0, 0, 5, 2, 1]]},
                   {"id": "optional", "boxes": [[6, 0, 0, 7, 2, 1]]}, {"id": "goal", "boxes": [[0, 0, 2, 1, 3, 3]]}],
        "objective": {"axis": "Z", "sense": "MAX"}, "movementSearch": {"types": ["normal"], "maxInputs": 60}})"));
}

Value filled(const Value& item, std::int64_t n) { return array(Array(static_cast<std::size_t>(n), item)); }

Value solid_of(const Value& s, const std::string& block) {
    for (const Value& b : items(key(s, "blocks")))
        if (as_text(key(b, "id")) == block)
            return items(key(key(s, "collisionScene"), "solids")).at(static_cast<std::size_t>(as_int(key(b, "solidIndex"))));
    throw std::out_of_range("StopIteration: no block " + block);
}

// tests/support/anchor_policy.history(s, []): the empty program on the start block.
Value empty_history(const Value& s) {
    Object p = fields(empty_program(key(s, "initial"), 0.));
    Object profile = fields(key(object(p), "profile"));
    put(profile, "duration", integer_value(0));
    put(profile, "position", filled(real(1.), 1));
    put(profile, "velocity", filled(real(0.), 1));
    put(profile, "grounded", filled(boolean(true), 1));
    put(profile, "jump", json("[]"));
    put(profile, "sneak", json("[]"));
    put(profile, "ladderTicks", filled(boolean(false), 1));
    put(profile, "contactEvents", json("[]"));
    put(p, "profile", object(profile));
    put(p, "terminalSupport", key(s, "startBlock"));
    return object(p);
}

// test_anchor_dfs.extend(s, parent, target, n).
Value extend(const Value& s, const Value& parent, const std::string& target, std::int64_t n) {
    Object p = fields(empty_history(s));
    Object profile = fields(key(object(p), "profile"));
    const std::int64_t start = as_int(key(key(parent, "profile"), "duration"));
    put(profile, "duration", integer_value(n));
    put(profile, "position", filled(real(1.), n + 1));
    put(profile, "velocity", filled(real(0.), n + 1));
    put(profile, "grounded", filled(boolean(true), n + 1));
    Array jump(static_cast<std::size_t>(n), boolean(false));
    const Array& parent_jump = items(key(key(parent, "profile"), "jump"));
    for (std::size_t t = 0; t < parent_jump.size(); ++t) jump.at(t) = parent_jump[t];
    jump.at(static_cast<std::size_t>(start)) = boolean(true);
    put(profile, "jump", array(jump));
    put(profile, "sneak", filled(boolean(false), n));
    put(profile, "ladderTicks", filled(boolean(false), n + 1));
    Array events = items(key(key(parent, "profile"), "contactEvents"));
    events.push_back(object({{"offset", integer_value(n - 1)}, {"axis", text("Y")}, {"direction", integer_value(-1)},
                             {"boxes", array({solid_of(s, target)})}}));
    put(profile, "contactEvents", array(events));
    put(p, "profile", object(profile));
    put(p, "terminalSupport", text(target));
    const Value* depth = get(fields(parent), "decisionDepth");
    put(p, "decisionDepth", integer_value((depth ? as_int(*depth) : 0) + 1));
    return object(p);
}

TEST(AnchorDFSTests, AnUnsolvedForwardSideVariantIsTight) {
    const Value s = scene();
    // The first frame's root (the probe's parent): the empty start program, which the DFS gives no decisionDepth.
    const Value p = extend(s, empty_history(s), "mid", 10);
    Object q = fields(p);
    put(q, "decisionNode", text("node:forward"));
    put(q, "sideVariant", json(R"({"forward": true, "row": {"mode": "Z", "t1": 4, "cmp": "LE", "rhs": 1.0, "name": "case:outside"}})"));
    NodeOptions options;
    options.solve_interval = 2;  // run_tree(interval=2): solveEveryDecisionLevels
    const std::optional<NodeEvaluation> checked =
        evaluate_node(object(with(fields(s), "goalBlock", text("mid"))), object(q), NodeHooks{}, options);
    ASSERT_TRUE(checked.has_value());
    EXPECT_TRUE(py_eq(json(R"(["untested", "tight"])"),
                      array({key(checked->result, "status"), key(checked->result, "sideOutcome")})));
}

}  // namespace
}  // namespace pkc
