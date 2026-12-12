// The field lists of the program's records, shared by their JSON conversions.
#pragma once

#include "codec.hpp"
#include "pkc/canonical.hpp"
#include "pkc/program.hpp"
#include "value_ops.hpp"

namespace pkc::codec {

template <>
struct EnumNames<EntryKind> {
    inline static constexpr std::array<std::pair<EntryKind, std::string_view>, 9> values{{
        {EntryKind::anchor, "anchor"},
        {EntryKind::ceiling, "ceiling"},
        {EntryKind::corner_jump_cancel, "corner_jump_cancel"},
        {EntryKind::grind, "grind"},
        {EntryKind::landing, "landing"},
        {EntryKind::same_face, "same_face"},
        {EntryKind::scan, "scan"},
        {EntryKind::slab_boost, "slab_boost"},
        {EntryKind::step, "step"}}};
};

PKC_TEXT_CODED(EntryKey);

template <>
struct TextCodec<EntryKey> {
    static std::string to_text(const EntryKey& key) {
        return dumps(array({encode(key.kind), key.name ? text(*key.name) : Value{nullptr}}), false, false);
    }
    static EntryKey from_text(const std::string& saved) {
        const Value list = loads(saved);
        const Array& parts = items(list);
        if (parts.size() != 2) throw std::invalid_argument("an entry key is a [kind, name] list");
        const EntryKind kind = from_value<EntryKind>(parts[0], "kind");
        return {kind, is_null(parts[1]) ? std::nullopt : std::optional<std::string>(as_text(parts[1]))};
    }
};

PKC_RECORD(SideVariant);
PKC_RECORD(BackwardMeasures);
PKC_RECORD(BackwardVerdict);

template <>
struct EnumNames<BackwardReason> {
    inline static constexpr std::array<std::pair<BackwardReason, std::string_view>, 4> values{{
        {BackwardReason::entry_against_guide, "entry_against_guide"},
        {BackwardReason::closer, "closer"},
        {BackwardReason::arrives_away, "arrives_away"},
        {BackwardReason::side_behind, "side_behind"}}};
};

template <>
struct EnumNames<Axis> {
    inline static constexpr std::array<std::pair<Axis, std::string_view>, 3> values{{
        {Axis::x, "X"}, {Axis::y, "Y"}, {Axis::z, "Z"}}};
};

template <>
struct EnumNames<AxisSide> {
    inline static constexpr std::array<std::pair<AxisSide, std::string_view>, 4> values{{
        {AxisSide::x_plus, "X+"}, {AxisSide::x_minus, "X-"}, {AxisSide::z_plus, "Z+"}, {AxisSide::z_minus, "Z-"}}};
};

template <>
struct EnumNames<ConstraintMode> {
    inline static constexpr std::array<std::pair<ConstraintMode, std::string_view>, 6> values{{
        {ConstraintMode::dxz, "DXZ"}, {ConstraintMode::dzx, "DZX"}, {ConstraintMode::facing, "F"},
        {ConstraintMode::x, "X"}, {ConstraintMode::y, "Y"}, {ConstraintMode::z, "Z"}}};
};

template <>
struct EnumNames<MovementPhase> {
    inline static constexpr std::array<std::pair<MovementPhase, std::string_view>, 4> values{{
        {MovementPhase::x, "X"}, {MovementPhase::y, "Y"}, {MovementPhase::z, "Z"}, {MovementPhase::state, "state"}}};
};

template <>
struct EnumNames<LandingPhase> {
    inline static constexpr std::array<std::pair<LandingPhase, std::string_view>, 2> values{{
        {LandingPhase::post, "post"}, {LandingPhase::pre, "pre"}}};
};

template <>
struct EnumNames<Comparison> {
    inline static constexpr std::array<std::pair<Comparison, std::string_view>, 3> values{{
        {Comparison::equal, "EQ"}, {Comparison::greater_equal, "GE"}, {Comparison::less_equal, "LE"}}};
};

template <>
struct EnumNames<RowOperation> {
    inline static constexpr std::array<std::pair<RowOperation, std::string_view>, 2> values{{
        {RowOperation::minus, "MINUS"}, {RowOperation::plus, "PLUS"}}};
};

template <>
struct EnumNames<RouteRowPhase> {
    inline static constexpr std::array<std::pair<RouteRowPhase, std::string_view>, 2> values{{
        {RouteRowPhase::departure, "departure"}, {RouteRowPhase::run, "run"}}};
};

template <>
struct EnumNames<ComparisonMode> {
    inline static constexpr std::array<std::pair<ComparisonMode, std::string_view>, 2> values{{
        {ComparisonMode::ordinary, "ordinary"}, {ComparisonMode::turnaround, "turnaround"}}};
};

template <>
struct EnumNames<ProgramTerminal> {
    inline static constexpr std::array<std::pair<ProgramTerminal, std::string_view>, 2> values{{
        {ProgramTerminal::landed, "landed"}, {ProgramTerminal::open, "open"}}};
};

template <>
struct EnumNames<MovementType> {
    inline static constexpr std::array<std::pair<MovementType, std::string_view>, 6> values{{
        {MovementType::ceiling, "ceiling"}, {MovementType::ladder_ceiling, "ladder_ceiling"},
        {MovementType::ladder_climb, "ladder_climb"}, {MovementType::ladder_fall, "ladder_fall"},
        {MovementType::normal, "normal"}, {MovementType::stepping, "stepping"}}};
};

template <>
struct EnumNames<ContactRole> {
    inline static constexpr std::array<std::pair<ContactRole, std::string_view>, 6> values{{
        {ContactRole::ceiling, "ceiling"}, {ContactRole::climb, "climb"}, {ContactRole::contact, "contact"},
        {ContactRole::landing, "landing"}, {ContactRole::reversal, "reversal"}, {ContactRole::step, "step"}}};
};

template <>
struct EnumNames<ContactEffect> {
    inline static constexpr std::array<std::pair<ContactEffect, std::string_view>, 1> values{{
        {ContactEffect::ladder_ceiling, "ladder_ceiling"}}};
};

template <>
struct EnumNames<MovementCase> {
    inline static constexpr std::array<std::pair<MovementCase, std::string_view>, 9> values{{
        {MovementCase::blip, "blip"},
        {MovementCase::blip_up, "blip_up"},
        {MovementCase::ceiling_hit, "ceiling_hit"},
        {MovementCase::corner_blip, "corner_blip"},
        {MovementCase::corner_blip_up, "corner_blip_up"},
        {MovementCase::corner_jump_cancel, "corner_jump_cancel"},
        {MovementCase::grind, "grind"},
        {MovementCase::normal_step, "normal_step"},
        {MovementCase::slab_boost, "slab_boost"}}};
};

template <>
struct EnumNames<TraceStatus> {
    inline static constexpr std::array<std::pair<TraceStatus, std::string_view>, 3> values{{
        {TraceStatus::invalid, "invalid"}, {TraceStatus::landed, "landed"},
        {TraceStatus::simulated, "simulated"}}};
};

template <>
struct EnumNames<ClimbWallMode> {
    inline static constexpr std::array<std::pair<ClimbWallMode, std::string_view>, 1> values{{
        {ClimbWallMode::fall_only, "fall_only"}}};
};

template <>
struct EnumNames<LadderEntryFamily> {
    inline static constexpr std::array<std::pair<LadderEntryFamily, std::string_view>, 2> values{{
        {LadderEntryFamily::front, "front"}, {LadderEntryFamily::side, "side"}}};
};

template <>
struct EnumNames<LadderExitKind> {
    inline static constexpr std::array<std::pair<LadderExitKind, std::string_view>, 3> values{{
        {LadderExitKind::bottom, "bottom"}, {LadderExitKind::side, "side"}, {LadderExitKind::top, "top"}}};
};

template <>
struct EnumNames<LadderTerminal> {
    inline static constexpr std::array<std::pair<LadderTerminal, std::string_view>, 2> values{{
        {LadderTerminal::airborne, "airborne"}, {LadderTerminal::landed, "landed"}}};
};

template <>
struct EnumNames<TakeoffSearchKind> {
    inline static constexpr std::array<std::pair<TakeoffSearchKind, std::string_view>, 5> values{{
        {TakeoffSearchKind::dominated, "dominated"}, {TakeoffSearchKind::ladder, "ladder"},
        {TakeoffSearchKind::next, "next"},
        {TakeoffSearchKind::scan, "scan"}, {TakeoffSearchKind::widen, "widen"}}};
};

template <>
struct EnumNames<ScanTarget> {
    inline static constexpr std::array<std::pair<ScanTarget, std::string_view>, 2> values{
        {{ScanTarget::block, "block"}, {ScanTarget::next, "next"}}};
};
PKC_RECORD(RestoredRun);
PKC_RECORD(ScalarState);
PKC_RECORD(ConstraintRow);
PKC_RECORD(VerticalContact);
PKC_RECORD(ContactEvent);
PKC_RECORD(CaseEvent);
PKC_RECORD(MovementUnit);
PKC_RECORD(RegionChoice);
PKC_RECORD(WalkOff);
PKC_RECORD(TurnedSide);
PKC_RECORD(Profile);

template <>
struct EnumNames<VerticalFailureReason> {
    inline static constexpr std::array<std::pair<VerticalFailureReason, std::string_view>, 5> values{{
        {VerticalFailureReason::invalid_movement_case, "invalid_movement_case"},
        {VerticalFailureReason::invalid_step, "invalid_step"},
        {VerticalFailureReason::jump_requires_ground, "jump_requires_ground"},
        {VerticalFailureReason::missed_vertical_contact, "missed_vertical_contact"},
        {VerticalFailureReason::occupied_y_outside_region, "occupied_y_outside_region"}}};
};

PKC_RECORD(VerticalFailure);
PKC_RECORD(TraceResume);
PKC_RECORD(VerticalTrace);
PKC_RECORD(Trace);
PKC_RECORD(TakeoffEntry);
PKC_RECORD(KeptRun);
PKC_RECORD(LandedOwner);
PKC_RECORD(ExpansionLanding);
PKC_RECORD(HeldEntry);
PKC_RECORD(TakeoffSearch);
PKC_RECORD(LadderNote);
PKC_RECORD(Program);
PKC_RECORD(MovementChoice);
// The search's checkpoints encode the same programs again and again (search/dfs_state.cpp).
PKC_MEMOIZED(MovementUnit);
PKC_MEMOIZED(Profile);
PKC_MEMOIZED(Trace);
PKC_MEMOIZED(Program);

template <class R, class V>
void describe(R& s, V& v, SideVariant*) {
    v.req("key", s.key);
    v.req("forward", s.forward);
    v.req("row", s.row);
    v.req("case", s.movement_case);
    v.req("face", s.face);
    v.req("side", s.side);
}

template <class R, class V>
void describe(R& m, V& v, BackwardMeasures*) {
    v.opt("closer", m.closer);
    v.opt("arrivesAway", m.arrives_away);
}

template <class R, class V>
void describe(R& p, V& v, BackwardVerdict*) {
    v.req("reason", p.reason);
    v.opt("side", p.side);
    v.opt("need", p.need);
    v.opt("margin", p.margin);
    v.opt("measures", p.measures);
}

template <class R, class V>
void describe(R& e, V& v, TakeoffEntry*) {
    v.req("key", e.key);
    v.req("A", e.airtime);
    v.req("via", e.via);
    v.opt("limit", e.limit);
}

template <class R, class V>
void describe(R& k, V& v, KeptRun*) {
    v.req("key", k.key);
    v.req("total", k.total);
    v.req("A", k.airtime);
    v.req("nodes", k.nodes);
}

template <class R, class V>
void describe(R& l, V& v, LandedOwner*) {
    v.req("owner", l.owner);
    v.req("node", l.node);
}

template <class R, class V>
void describe(R& l, V& v, ExpansionLanding*) {
    v.req("ticks", l.ticks);
    v.req("owner", l.owner);
    v.opt("node", l.node);
}

template <class R, class V>
void describe(R& h, V& v, HeldEntry*) {
    v.req("entry", h.entry);
    v.req("start", h.start);
}

template <class R, class V>
void describe(R& s, V& v, TakeoffSearch*) {
    v.req("node", s.node);
    v.req("kind", s.kind);
    v.opt("entry", s.entry);
    v.opt("entries", s.entries);
    v.opt("target", s.target);
    v.opt("dead", s.dead);
    v.opt("landings", s.landings);
    v.opt("start", s.start);
    v.opt("N", s.landing_limit);
    v.opt("lower", s.lower);
    v.opt("kept", s.kept);
    v.opt("landed", s.landed);
    v.req("round", s.round);
    v.opt("strat", s.strat);
}

template <class R, class V>
void describe(R& l, V& v, LadderNote*) {
    v.req("ladder", l.ladder);
    v.req("strat", l.strat);
    v.req("runs", l.runs);
    v.req("steps", l.steps);
    v.req("jumps", l.jumps);
    v.req("face", l.face);
}

template <class R, class V>
void describe(R& r, V& v, RestoredRun*) {
    v.req("frame", r.frame);
    v.req("candidate", r.candidate);
}

template <class R, class V>
void describe(R& s, V& v, ScalarState*) {
    v.req("onGround", s.on_ground);
    v.req("position", s.position);
    v.req("previousHorizontalCollision", s.previous_horizontal_collision);
    v.req("velocity", s.velocity);
}

template <class R, class V>
void describe(R& c, V& v, ConstraintRow*) {
    v.req("cmp", c.cmp);
    v.req("mode", c.mode);
    v.opt("name", c.name);
    v.req("rhs", c.rhs);
    v.opt("t1", c.t1);
    v.opt("t2", c.t2);
    v.opt("op", c.op);
    v.opt("leg", c.leg);
    v.opt("offset", c.offset);
    v.opt("phase", c.phase);
}

template <class R, class V>
void describe(R& c, V& v, VerticalContact*) {
    v.req("state", c.state);
    v.req("direction", c.direction);
    v.req("plane", c.plane);
    v.opt("case", c.movement_case);
    v.opt("clearance", c.clearance);
    v.opt("lowerHeight", c.lower_height);
    v.opt("higherHeight", c.higher_height);
    v.opt("step", c.step);
}

template <class R, class V>
void describe(R& e, V& v, ContactEvent*) {
    v.req("axis", e.axis);
    v.req("direction", e.direction);
    v.req("offset", e.offset);
    v.opt("state", e.state);
    v.opt("solidIndex", e.solid_index);
    v.opt("plane", e.plane);
    v.opt("box", e.box);
    v.opt("boxes", e.boxes);
    v.opt("regions", e.regions);
    v.opt("face", e.face);
    v.opt("role", e.role);
    v.opt("blockId", e.block_id);
    v.opt("effect", e.effect);
    v.opt("ownerRegion", e.owner_region);
    v.opt("ownerType", e.owner_type);
    v.opt("successorType", e.successor_type);
    v.opt("avoidOffsets", e.avoid_offsets);
    v.opt("avoidBefore", e.avoid_before);
    v.opt("avoidAfter", e.avoid_after);
}

template <class R, class V>
void describe(R& e, V& v, CaseEvent*) {
    v.req("type", e.type);
    v.req("case", e.movement_case);
    v.req("input", e.input);
    v.req("plane", e.plane);
    v.req("anchors", e.anchors);
    v.opt("face", e.face);
    v.opt("lowerFace", e.lower_face);
    v.opt("clearance", e.clearance);
    v.opt("lowerHeight", e.lower_height);
    v.opt("higherHeight", e.higher_height);
}

template <class R, class V>
void describe(R& u, V& v, MovementUnit*) {
    v.req("type", u.type);
    v.req("start", u.start);
    v.req("end", u.end);
    v.opt("groundedInputs", u.grounded_inputs);
    v.opt("jumpInputs", u.jump_inputs);
    v.opt("sneakInputs", u.sneak_inputs);
    v.opt("hitInputs", u.hit_inputs);
    v.opt("hitWindow", u.hit_window);
    v.opt("occupiedStates", u.occupied_states);
    v.opt("stopInputs", u.stop_inputs);
    v.opt("additionalOccupiedStates", u.additional_occupied_states);
    v.opt("case", u.movement_case);
    v.opt("region", u.region);
    v.opt("successorType", u.successor_type);
    v.opt("anchors", u.anchors);
    v.opt("plane", u.plane);
    v.opt("boxes", u.boxes);
    v.opt("regions", u.regions);
    v.opt("surface", u.surface);
    v.opt("effects", u.effects);
}

template <class R, class V>
void describe(R& c, V& v, RegionChoice*) {
    v.req("offset", c.offset);
    v.req("face", c.face);
    v.req("options", c.options);
}

template <class R, class V>
void describe(R& w, V& v, WalkOff*) {
    v.req("offset", w.offset);
    v.req("options", w.options);
    v.req("face", w.face);
}

template <class R, class V>
void describe(R& t, V& v, TurnedSide*) {
    v.req("corner", t.corner);
    v.req("face", t.face);
}

template <class R, class V>
void describe(R& p, V& v, Profile*) {
    v.req("duration", p.duration);
    v.req("position", p.position);
    v.req("velocity", p.velocity);
    v.req("grounded", p.grounded);
    v.req("jump", p.jump);
    v.req("sneak", p.sneak);
    v.req("ladderTicks", p.ladder_ticks);
    v.req("contacts", p.contacts);
    v.req("contactEvents", p.contact_events);
    v.req("caseEvents", p.case_events);
    v.req("positionConstraints", p.position_constraints);
    v.opt("constraintOwners", p.constraint_owners);
    v.req("generatedUnits", p.generated_units);
    v.opt("regionChoices", p.region_choices);
    v.req("landingPhase", p.landing_phase);
    v.opt("threshold", p.threshold);
}

template <class R, class V>
void describe(R& f, V& v, VerticalFailure*) {
    v.req("state", f.state);
    v.req("reason", f.reason);
    v.opt("case", f.movement_case);
    v.opt("shortBy", f.short_by);
}

template <class R, class V>
void describe(R& r, V& v, TraceResume*) {
    v.req("onGround", r.on_ground);
    v.req("onLadder", r.on_ladder);
    v.req("previousHorizontalCollision", r.previous_horizontal_collision);
    v.req("position", r.position);
    v.req("velocity", r.velocity);
}

template <class R, class V>
void describe(R& t, V& v, VerticalTrace*) {
    v.req("contacts", t.contacts);
    v.req("jumpVelocity", t.jump_velocity);
    v.req("sneak", t.sneak);
    v.req("onGround", t.on_ground);
    v.req("previousHorizontalCollision", t.previous_horizontal_collision);
    v.req("position", t.position);
    v.req("velocity", t.velocity);
    v.req("threshold", t.threshold);
    v.req("profile", t.profile);
}

template <class R, class V>
void describe(R& t, V& v, Trace*) {
    v.req("status", t.status);
    v.req("ticks", t.ticks);
    v.req("position", t.position);
    v.req("velocity", t.velocity);
    v.req("movement", t.movement);
    v.req("onGround", t.on_ground);
    v.req("ladderTicks", t.ladder_ticks);
    v.req("hit", t.hit);
    v.req("sneak", t.sneak);
    v.req("climbRefreshed", t.climb_refreshed);
    v.req("failures", t.failures);
    v.req("resume", t.resume);
    v.req("vertical", t.vertical);
}

template <class R, class V>
void describe(R& p, V& v, Program*) {
    v.req("initial", p.initial);
    v.req("profile", p.profile);
    v.req("movementUnits", p.movement_units);
    v.req("ladderEvents", p.ladder_events);
    v.req("terminal", p.terminal);
    v.req("terminalSupport", p.terminal_support);
    v.req("interactions", p.interactions);
    v.req("trace", p.trace);
    v.opt("threshold", p.threshold);
    v.opt("guideSeedYaw", p.guide_seed_yaw);
    v.opt("committedThrough", p.committed_through);
    v.opt("turned", p.turned);
    v.opt("walkOffs", p.walk_offs);
    v.opt("repairState", p.repair_state);
    v.opt("parentTicks", p.parent_ticks);
    v.opt("prefixChain", p.prefix_chain);
    // The notes follow the order the search sets them in.
    auto& n = p.notes;
    v.opt("decisionPoint", n.decision_point);
    v.opt("decisionVelocity", n.decision_velocity);
    v.opt("decisionPointSource", n.decision_point_source);
    v.opt("decisionPointTick", n.decision_point_tick);
    v.opt("deferredSide", n.deferred_side);
    v.opt("decisionTurnaround", n.decision_turnaround);
    v.opt("priorityTurnaround", n.priority_turnaround);
    v.opt("ownedEndpoint", n.owned_endpoint);
    v.opt("comparisonCacheToken", n.comparison_cache_token);
    v.opt("comparisonDecision", n.comparison_decision);
    v.opt("decisionDepth", n.decision_depth);
    v.opt("lastSolvedDepth", n.last_solved_depth);
    v.opt("decisionParent", n.decision_parent);
    v.opt("decisionNode", n.decision_node);
    v.opt("needsNodeSolve", n.needs_node_solve);
    v.opt("searchParent", n.search_parent);
    v.opt("takeoffSearch", n.takeoff_search);
    v.opt("sideVariant", n.side_variant);
    v.opt("alternativeOf", n.alternative_of);
    v.opt("restoredRun", n.restored_run);
    v.opt("ladder", n.ladder);
    v.opt("heldBackward", n.held_backward);
}

template <class R, class V>
void describe(R& c, V& v, MovementChoice*) {
    v.req("unit", c.unit);
    v.req("units", c.units);
    v.req("initial", c.initial);
    v.req("profile", c.profile);
    v.req("ladderEvents", c.ladder_events);
    v.req("terminalSupport", c.terminal_support);
    v.req("interaction", c.interaction);
    v.opt("sideVariant", c.side_variant);
    v.opt("backwardVerdict", c.backward_verdict);
}

PKC_RECORD(LadderRegion);
PKC_RECORD(WallPart);
PKC_RECORD(ClimbWall);
PKC_RECORD(LadderFace);
PKC_RECORD(LadderSchedule);
PKC_RECORD(LadderEvent);

template <class R, class V>
void describe(R& r, V& v, LadderRegion*) {
    v.req("id", r.id);
    v.req("x", r.x);
    v.req("z", r.z);
    v.req("minY", r.min_y);
    v.req("maxY", r.max_y);
    v.opt("maxX", r.max_x);
    v.opt("maxZ", r.max_z);
    v.opt("volumes", r.volumes);
}

template <class R, class V>
void describe(R& p, V& v, WallPart*) {
    v.req("solidIndex", p.solid_index);
    v.req("box", p.box);
}

template <class R, class V>
void describe(R& w, V& v, ClimbWall*) {
    v.opt("mode", w.mode);
    v.req("axis", w.axis);
    v.req("direction", w.direction);
    v.req("plane", w.plane);
    v.req("parts", w.parts);
}

template <class R, class V>
void describe(R& f, V& v, LadderFace*) {
    v.opt("family", f.family);
    v.opt("channel", f.channel);
    v.req("axis", f.axis);
    v.req("direction", f.direction);
    v.req("plane", f.plane);
}

template <class R, class V>
void describe(R& s, V& v, LadderSchedule*) {
    v.req("entryFamily", s.entry_family);
    v.req("entryChannel", s.entry_channel);
    v.req("entryState", s.entry_state);
    v.req("entryDelay", s.entry_delay);
    v.opt("allowPrimaryClimb", s.allow_primary_climb);
    v.opt("firstHitLowerBound", s.first_hit_lower_bound);
    v.req("exitState", s.exit_state);
    v.req("exitKind", s.exit_kind);
    v.req("ticks", s.ticks);
    v.req("contactEvents", s.contact_events);
    v.req("hit", s.hit);
    v.opt("climbWindow", s.climb_window);
    v.opt("stopInputs", s.stop_inputs);
    v.opt("beginningStop", s.beginning_stop);
    v.opt("endStop", s.end_stop);
    v.req("sneak", s.sneak);
    v.req("ladderTicks", s.ladder_ticks);
    v.req("trace", s.trace);
    v.req("postExitTicks", s.post_exit_ticks);
    v.req("firstClampedInput", s.first_clamped_input);
    v.req("exitInput", s.exit_input);
    v.req("lastClimbEligibleInput", s.last_climb_eligible_input);
    v.opt("movementUnits", s.movement_units);
    v.opt("generatedUnits", s.generated_units);
    v.opt("terminal", s.terminal);
    v.opt("ladderCeilingEvents", s.ladder_ceiling_events);
    v.opt("constraintStart", s.constraint_start);
    v.opt("constraintEnd", s.constraint_end);
    v.opt("corridorChoices", s.corridor_choices);
    v.opt("faceCorridorChoices", s.face_corridor_choices);
}

template <class R, class V>
void describe(R& e, V& v, LadderEvent*) {
    v.opt("leg", e.leg);
    v.req("schedule", e.schedule);
    v.req("column", e.column);
    v.req("wall", e.wall);
    v.req("entryFace", e.entry_face);
    v.req("exitFace", e.exit_face);
}

}  // namespace pkc::codec
