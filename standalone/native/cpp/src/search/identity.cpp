// Solve identity.
#include "pkc/search/identity.hpp"

#include <string>

#include "../coefficient_records.hpp"
#include "../schema.hpp"
#include "../value_ops.hpp"
#include "anchors/adapter_records.hpp"
#include "result_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/search/engine.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kHalfWidth = f32(0.6) / 2;  // half the player's width
const double kBodyHeight = f32(1.8);     // the player's height

}  // namespace

std::string solve_identity(const Scene& scene, const Program& program, const Objective& objective,
                           const EvaluateOptions& options, const Coefficients& coefficients) {
    const Value route = object({{"adapter", options.adapter_identity ? codec::encode(*options.adapter_identity) : kNull},
                                {"policy", codec::encode(options.policy)}, {"nodeQuery", boolean(options.node_query)}});
    return digest(object({{"version", integer_value(1)}, {"initial", to_value(scene.initial)},
                          {"geometry", to_value(scene.collision_scene.value())}, {"inputs", to_value(scene.inputs)},
                          {"program", text(program_physics_key(program))},
                          {"objective", to_value(objective)}, {"route", route},
                          {"body", array({real(kHalfWidth), real(kBodyHeight)})},
                          {"coefficients", codec::encode(coefficients)}}));
}

}  // namespace pkc
