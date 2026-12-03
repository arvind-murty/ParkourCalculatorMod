// The prepared scene's JSON form.
#include "pkc/scene/scene.hpp"

#include <stdexcept>

#include "../value_ops.hpp"
#include "pkc/vertical.hpp"
#include "records.hpp"

namespace pkc {

Scene scene_from_value(const Value& value) { return codec::from_value<Scene>(value, "scene"); }
Value to_value(const Scene& scene) { return codec::encode(scene); }
Value to_value(const Support& support) { return codec::encode(support); }
Value to_value(const CollisionScene& collision) { return codec::encode(collision); }
Value to_value(const SceneInitial& initial) { return codec::encode(initial); }
Value to_value(const InputPolicy& inputs) { return codec::encode(inputs); }
Value to_value(const Objective& objective) { return codec::encode(objective); }
Value to_value(const Box& box) { return codec::encode(box); }

Value scene_without_search(Scene scene) {
    scene.movement_search.reset();
    return to_value(scene);
}

const Support& support_named(const Scene& scene, const std::string& id) {
    for (const Support& support : scene.blocks)
        if (support.id == id) return support;
    throw std::invalid_argument("Unknown block '" + id + "'");
}

namespace {
const double kHalfWidth = f32(0.6) / 2;  // half the player's width
}  // namespace

Region center_bounds(const Support& support) {
    const Region& b = support.bounds;
    const Num half = flt(kHalfWidth);
    return {sub(b[0], half), add(b[1], half), sub(b[2], half), add(b[3], half)};
}

bool supports(const Support& support, double x, double z) {
    const Region& b = support.bounds;
    return x + kHalfWidth > b[0].value && x - kHalfWidth < b[1].value && z + kHalfWidth > b[2].value &&
           z - kHalfWidth < b[3].value;
}

}  // namespace pkc
