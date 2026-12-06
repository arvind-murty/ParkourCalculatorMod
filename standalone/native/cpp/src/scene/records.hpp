// The field lists of the scene and route records, shared by their JSON conversions.
#pragma once

#include "../codec.hpp"
#include "../program_records.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/scene/static_collision.hpp"

namespace pkc::codec {

template <>
struct EnumNames<DerivationKind> {
    inline static constexpr std::array<std::pair<DerivationKind, std::string_view>, 1> values{{
        {DerivationKind::selected_height_profiles, "selected_height_profiles"}}};
};

template <>
struct EnumNames<ProfileKind> {
    inline static constexpr std::array<std::pair<ProfileKind, std::string_view>, 8> values{{
        {ProfileKind::ceiling, "ceiling"},
        {ProfileKind::contacts, "contacts"},
        {ProfileKind::ladder, "ladder"},
        {ProfileKind::movement, "movement"},
        {ProfileKind::ordinary, "ordinary"},
        {ProfileKind::run_off, "run_off"},
        {ProfileKind::stair, "stair"},
        {ProfileKind::step, "step"}}};
};

template <>
struct EnumNames<RouteKind> {
    inline static constexpr std::array<std::pair<RouteKind, std::string_view>, 4> values{{
        {RouteKind::jump, "jump"}, {RouteKind::movement, "movement"},
        {RouteKind::step, "step"}, {RouteKind::walk_off, "walk_off"}}};
};

template <>
struct EnumNames<SupportKind> {
    inline static constexpr std::array<std::pair<SupportKind, std::string_view>, 4> values{{
        {SupportKind::contact, "contact"}, {SupportKind::initial, "initial"},
        {SupportKind::landing, "landing"}, {SupportKind::run, "run"}}};
};

template <>
struct EnumNames<SceneModel> {
    inline static constexpr std::array<std::pair<SceneModel, std::string_view>, 3> values{{
        {SceneModel::collision_boxes, "collision_boxes"},
        {SceneModel::coplanar_support_planes, "coplanar_support_planes"},
        {SceneModel::support_planes, "support_planes"}}};
};

template <>
struct EnumNames<ScheduleStage> {
    inline static constexpr std::array<std::pair<ScheduleStage, std::string_view>, 2> values{{
        {ScheduleStage::jump, "jump"}, {ScheduleStage::run, "run"}}};
};

template <>
struct EnumNames<ObjectiveSense> {
    inline static constexpr std::array<std::pair<ObjectiveSense, std::string_view>, 2> values{{
        {ObjectiveSense::maximize, "MAX"}, {ObjectiveSense::minimize, "MIN"}}};
};

PKC_RECORD(Support);
PKC_RECORD(CollisionScene);
PKC_RECORD(SceneInitial);
PKC_RECORD(InputPolicy);
PKC_RECORD(Objective);
PKC_RECORD(LadderSettings);
PKC_RECORD(MovementSearch);
PKC_RECORD(Scene);

template <class R, class V>
void describe(R& s, V& v, LadderSettings*) {
    v.req("maxEntryInputs", s.max_entry_inputs);
    v.req("maxInputs", s.max_inputs);
    v.req("entryDelay", s.entry_delay);
    v.req("maxSkeletons", s.max_skeletons);
    v.req("maxSchedules", s.max_schedules);
    v.req("maxMaskWork", s.max_mask_work);
    v.req("maxRanked", s.max_ranked);
    v.req("representatives", s.representatives);
    v.req("maxNumericalSchedules", s.max_numerical_schedules);
    v.req("maxOrdinaryPaths", s.max_ordinary_paths);
    v.req("maxSuffixPaths", s.max_suffix_paths);
    v.req("maxRouteContexts", s.max_route_contexts);
    v.req("maxRunAllocations", s.max_run_allocations);
    v.req("minClimbInputs", s.min_climb_inputs);
    v.req("maxInteractions", s.max_interactions);
    v.req("requireLadder", s.require_ladder);
    v.req("maxContactVariants", s.max_contact_variants);
    v.req("maxMixedContacts", s.max_mixed_contacts);
    v.req("maxTransferPrograms", s.max_transfer_programs);
    v.req("maxTransferWindows", s.max_transfer_windows);
    v.req("maxTransferPrefixes", s.max_transfer_prefixes);
    v.req("maxTransferQueuedPrefixes", s.max_transfer_queued_prefixes);
}

template <class R, class V>
void describe(R& s, V& v, MovementSearch*) {
    v.opt("maxInputs", s.max_inputs);
    v.opt("maxPrefixes", s.max_prefixes);
    v.opt("maxQueuedPrefixes", s.max_queued_prefixes);
    v.opt("maxChoicesPerType", s.max_choices_per_type);
    v.opt("maxInteractions", s.max_interactions);
    v.opt("maxEntryInputs", s.max_entry_inputs);
    v.opt("expansionsPerProposal", s.expansions_per_proposal);
    v.opt("types", s.types);
}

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
    v.opt("onGround", i.on_ground);
    v.opt("previousHorizontalCollision", i.previous_horizontal_collision);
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
    v.opt("customYaw", o.custom_yaw);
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


PKC_RECORD(RouteBlock);
PKC_RECORD(ContactEntry);
PKC_RECORD(WalkOffExit);
PKC_RECORD(ProfileDerivation);
PKC_RECORD(LegProfile);
PKC_RECORD(CeilingEvent);
PKC_RECORD(Route);
PKC_RECORD(VerticalSetup);
PKC_RECORD(PlanEvent);
PKC_RECORD(HorizontalContact);
PKC_RECORD(SceneContact);
PKC_RECORD(SceneClip);

template <>
struct EnumNames<SceneCheckReason> {
    inline static constexpr std::array<std::pair<SceneCheckReason, std::string_view>, 5> values{{
        {SceneCheckReason::initial_ladder_membership, "initial_ladder_membership"},
        {SceneCheckReason::ladder_cap_contract, "ladder_cap_contract"},
        {SceneCheckReason::scene_collision, "scene_collision"},
        {SceneCheckReason::scene_query, "scene_query"},
        {SceneCheckReason::unplanned_step, "unplanned_step"}}};
};

PKC_RECORD(SceneCheck);

template <class R, class V>
void describe(R& c, V& v, HorizontalContact*) {
    v.req("state", c.state);
    v.req("axis", c.axis);
    v.req("plane", c.plane);
    v.req("direction", c.direction);
}

template <class R, class V>
void describe(R& c, V& v, SceneClip*) {
    v.req("box", c.box);
    v.req("axis", c.axis);
}

template <class R, class V>
void describe(R& c, V& v, SceneCheck*) {
    v.req("feasible", c.feasible);
    v.opt("tick", c.tick);
    v.opt("ticks", c.ticks);
    v.opt("reason", c.reason);
    v.opt("message", c.message);
    v.opt("positionError", c.position_error);
    v.opt("contactMismatch", c.contact_mismatch);
    v.opt("occupancyMismatch", c.occupancy_mismatch);
    v.opt("velocityError", c.velocity_error);
    v.opt("actualPosition", c.actual_position);
    v.opt("clips", c.clips);
    v.opt("solidIndex", c.solid_index);
    v.opt("axis", c.axis);
}

template <class R, class V>
void describe(R& c, V& v, SceneContact*) {
    v.req("state", c.state);
    v.req("axis", c.axis);
    v.req("plane", c.plane);
    v.req("direction", c.direction);
    v.req("boxes", c.boxes);
    v.opt("regions", c.regions);
    v.opt("step", c.step);
    v.opt("movementCase", c.movement_case);
}

template <class R, class V>
void describe(R& s, V& v, VerticalSetup*) {
    v.req("profile", s.profile);
    v.req("position", s.position);
    v.req("velocity", s.velocity);
    v.req("onGround", s.on_ground);
    v.req("previousHorizontalCollision", s.previous_horizontal_collision);
    v.req("threshold", s.threshold);
    v.req("jumpVelocity", s.jump_velocity);
    v.req("sneak", s.sneak);
    v.req("contacts", s.contacts);
    v.opt("referencePosition", s.reference_position);
    v.opt("referenceVelocity", s.reference_velocity);
}
PKC_RECORD(Plan);

template <class R, class V>
void describe(R& e, V& v, PlanEvent*) {
    v.req("leg", e.leg);
    v.req("landed", e.landed);
    v.req("jump", e.jump);
    v.req("landing", e.landing);
    v.req("runTicks", e.run_ticks);
    v.req("kind", e.kind);
}

template <class R, class V>
void describe(R& p, V& v, Plan*) {
    v.req("ticks", p.ticks);
    v.req("grounded", p.grounded);
    v.req("jump", p.jump);
    v.req("events", p.events);
    v.req("supportChecks", p.support_checks);
    v.req("exitChecks", p.exit_checks);
    v.req("walls", p.walls);
    v.req("allocation", p.allocation);
    v.req("stage", p.stage);
    v.req("contacts", p.contacts);
    v.req("sceneContacts", p.scene_contacts);
    v.opt("ladderTicks", p.ladder_ticks);
    v.opt("sneak", p.sneak);
    v.opt("verticalContacts", p.vertical_contacts);
    v.req("movementUnits", p.movement_units);
    v.opt("vertical", p.vertical);
}

template <class R, class V>
void describe(R& b, V& v, RouteBlock*) {
    v.req("id", b.id);
    v.opt("bounds", b.bounds);
    v.opt("centerBounds", b.center_bounds);
    v.opt("standingBounds", b.standing_bounds);
    v.req("top", b.top);
    v.opt("_derivedFootprint", b.derived_footprint);
    v.opt("_derivedStandingFootprint", b.derived_standing_footprint);
}

template <class R, class V>
void describe(R& e, V& v, ContactEntry*) {
    v.req("axis", e.axis);
    v.req("direction", e.direction);
    v.req("outsideFrom", e.outside_from);
    v.req("outsideThrough", e.outside_through);
    v.req("enter", e.enter);
}

template <class R, class V>
void describe(R& e, V& v, WalkOffExit*) {
    v.req("axis", e.axis);
    v.req("direction", e.direction);
}

template <class R, class V>
void describe(R& p, V& v, LegProfile*) {
    describe(p.profile, v, static_cast<Profile*>(nullptr));
    v.opt("sourceBlock", p.source_block);
    v.opt("targetBlock", p.target_block);
    v.opt("profileKind", p.profile_kind);
}

template <class R, class V>
void describe(R& d, V& v, ProfileDerivation*) {
    v.req("kind", d.kind);
    v.req("suppliedAirtimes", d.supplied_airtimes);
    v.req("verticalModel", d.vertical_model);
    v.req("solidSideFaces", d.solid_side_faces);
}

template <class R, class V>
void describe(R& c, V& v, CeilingEvent*) {
    v.req("leg", c.leg);
    v.req("offset", c.offset);
    v.req("plane", c.plane);
    v.req("boxes", c.boxes);
    v.req("regions", c.regions);
    v.opt("avoidBefore", c.avoid_before);
}

template <class R, class V>
void describe(R& r, V& v, Route*) {
    v.req("version", r.version);
    v.req("initial", r.initial);
    v.req("blocks", r.blocks);
    v.req("inputs", r.inputs);
    v.req("objective", r.objective);
    v.req("airtimes", r.airtimes);
    v.req("kinds", r.kinds);
    v.req("landingPhases", r.landing_phases);
    v.req("contactEntries", r.contact_entries);
    v.req("walkOffExits", r.walk_off_exits);
    v.req("maxTotalRunTicks", r.max_total_run_ticks);
    v.req("runBounds", r.run_bounds);
    v.req("constraints", r.constraints);
    v.req("ceilingEvents", r.ceiling_events);
    v.req("ladderEvents", r.ladder_events);
    v.opt("movementUnits", r.movement_units);
    v.req("contactEvents", r.contact_events);
    v.opt("profileDerivation", r.profile_derivation);
    v.opt("sharedMovement", r.shared_movement);
    v.opt("verticalProfiles", r.vertical_profiles);
    v.opt("terminalSupportRequired", r.terminal_support_required);
    v.opt("physicsThreshold", r.physics_threshold);
    v.opt("warmYaw", r.warm_yaw);
    v.opt("guideObjective", r.guide_objective);
}

}  // namespace pkc::codec
