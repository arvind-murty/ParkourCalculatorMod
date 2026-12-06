#include "make_case.hpp"

#include <cmath>
#include <fstream>
#include <stdexcept>

#include "pkc/canonical.hpp"
#include "value_ops.hpp"

namespace learned_search {

using pkc::Array;
using pkc::Value;
using pkc::array;
using pkc::boolean;
using pkc::integer_value;
using pkc::object;
using pkc::real;
using pkc::text;

namespace {

// A whole number as a JSON integer, as the case files write them.
Value number(double value) {
    return value == std::floor(value) ? integer_value(static_cast<std::int64_t>(value)) : real(value);
}

template <std::size_t N>
Value numbers(const std::array<double, N>& values) {
    Array items;
    for (const double value : values) items.push_back(number(value));
    return array(std::move(items));
}

Value names(const std::vector<std::string>& values) {
    Array items;
    for (const auto& name : values) items.push_back(text(name));
    return array(std::move(items));
}

}  // namespace

Value make_case(const CaseSpec& spec) {
    Array blocks;
    for (const auto& block : spec.blocks) {
        Array boxes;
        for (const auto& box : block.boxes) boxes.push_back(numbers(box));
        blocks.push_back(object({{"id", text(block.id)}, {"boxes", array(std::move(boxes))}}));
    }
    Value request = object({
        {"version", integer_value(1)},
        {"sceneModel", text("collision_boxes")},
        {"geometryBounds", numbers(spec.geometry_bounds)},
        {"initial", object({{"position", numbers(spec.position)},
                            {"velocity", numbers(spec.velocity)},
                            {"yaw", number(spec.yaw)}})},
        {"startBlock", text(spec.start)},
        {"goalBlock", text(spec.goal)},
        {"blocks", array(std::move(blocks))},
        {"inputs", object({{"force45", boolean(true)}, {"sprint", boolean(true)}, {"incomingSprint", boolean(false)}})},
        {"objective", object({{"axis", text(spec.objective_axis)}, {"sense", text(spec.objective_sense)}})},
        {"maxWallHits", integer_value(0)},
        {"ceilingHits", boolean(true)},
        {"maxContactCombinations", integer_value(0)},
        {"maxRunTicksPerJump", integer_value(64)},
        {"maxTotalRunTicks", integer_value(64)},
        {"movementSearch", object({{"types", names(spec.movement_types)},
                                   {"maxInputs", integer_value(spec.max_inputs)},
                                   {"maxPrefixes", integer_value(2048)},
                                   {"maxQueuedPrefixes", integer_value(384)},
                                   {"maxChoicesPerType", integer_value(16)}})},
    });
    Value settings = object({
        {"seconds", integer_value(spec.seconds)},
        {"candidate_seconds", integer_value(2)},
        {"max_solver_calls", integer_value(spec.max_solver_calls)},
        {"max_candidates", integer_value(20)},
        {"beam_width", integer_value(8)},
        {"unknown_slots", integer_value(1)},
        {"spatial_seconds", integer_value(5)},
        {"spatial_calls", integer_value(6)},
        {"spatial_candidates", integer_value(4)},
        {"spatial_prefixes", integer_value(128)},
        {"objective_gap", real(.25)},
    });
    return object({
        {"request", std::move(request)},
        {"settings", std::move(settings)},
        {"provenance", spec.provenance},
        {"terminalGoal", object({{"kind", text("landing")}, {"block", text(spec.goal)}})},
        {"discoverySettings", object({{"version", integer_value(1)},
                                      {"maxGraphExpansions", integer_value(5000)},
                                      {"maxGuideMaterializations", integer_value(50)}})},
        {"anchorSearch", object({{"version", integer_value(1)},
                                 {"anchors", names(spec.anchors)},
                                 {"turnaround", object({{"degrees", integer_value(110)}, {"spatialMargin", real(.3)}})},
                                 {"solveEveryDecisionLevels", integer_value(1)},
                                 {"feasibilityPolicy", text("numerical_oracle")},
                                 {"observability", boolean(true)}})},
    });
}

void write_case(const std::string& path, const CaseSpec& spec) {
    std::ofstream out(path);
    out << pkc::dumps(make_case(spec), false, false) << '\n';
    if (!out) throw std::runtime_error("cannot write " + path);
}

}  // namespace learned_search
