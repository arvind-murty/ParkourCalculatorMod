// The prepared scene's JSON form.
#include "pkc/scene/scene.hpp"

#include <stdexcept>

#include "../codec.hpp"
#include "../value_ops.hpp"
#include "pkc/vertical.hpp"

namespace pkc::codec {

PKC_RECORD(Support);
PKC_RECORD(CollisionScene);
PKC_RECORD(SceneInitial);
PKC_RECORD(InputPolicy);
PKC_RECORD(Objective);
PKC_RECORD(Scene);

template <class R, class V>
void describe(R& s, V& v, Support*) {
    v.req("id", s.id);
    v.opt("sourceBlock", s.source_block);
    v.opt("solidIndex", s.solid_index);
    v.req("bounds", s.bounds);
    v.req("top", s.top);
}

template <class R, class V>
void describe(R& c, V& v, CollisionScene*) {
    v.req("version", c.version);
    v.req("profile", c.profile);
    v.req("bounds", c.bounds);
    v.req("solids", c.solids);
    v.req("stepHeight", c.step_height);
    v.opt("ladders", c.ladders);
}

template <class R, class V>
void describe(R& i, V& v, SceneInitial*) {
    v.req("position", i.position);
    v.req("velocity", i.velocity);
    v.req("yaw", i.yaw);
}

template <class R, class V>
void describe(R& p, V& v, InputPolicy*) {
    v.req("force45", p.force45);
    v.req("sprint", p.sprint);
    v.req("incomingSprint", p.incoming_sprint);
    v.req("forward", p.forward);
    v.req("strafe", p.strafe);
}

template <class R, class V>
void describe(R& o, V& v, Objective*) {
    v.req("axis", o.axis);
    v.req("sense", o.sense);
}

template <class R, class V>
void describe(R& s, V& v, Scene*) {
    v.req("version", s.version);
    v.req("sceneModel", s.scene_model);
    v.opt("geometryBounds", s.geometry_bounds);
    v.req("initial", s.initial);
    v.req("startBlock", s.start_block);
    v.req("goalBlock", s.goal_block);
    v.req("blocks", s.blocks);
    v.req("inputs", s.inputs);
    v.req("objective", s.objective);
    v.req("maxJumps", s.max_jumps);
    v.req("maxPrefixes", s.max_prefixes);
    v.req("maxQueuedPrefixes", s.max_queued_prefixes);
    v.req("maxRunTicksPerJump", s.max_run_ticks_per_jump);
    v.req("maxTotalRunTicks", s.max_total_run_ticks);
    v.req("maxFlightInputs", s.max_flight_inputs);
    v.req("stairBoost", s.stair_boost);
    v.opt("collisionScene", s.collision_scene);
    v.opt("maxWallHits", s.max_wall_hits);
    v.opt("maxWallHitCandidates", s.max_wall_hit_candidates);
    v.opt("maxContactCombinations", s.max_contact_combinations);
    v.opt("maxSteppingProfiles", s.max_stepping_profiles);
    v.opt("maxCombinedEvents", s.max_combined_events);
    v.opt("ceilingHits", s.ceiling_hits);
    v.opt("climbableCells", s.climbable_cells);
    v.opt("ladderSearch", s.ladder_search);
    v.opt("movementSearch", s.movement_search);
}

}  // namespace pkc::codec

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
